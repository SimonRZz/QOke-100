// SX1280 transmitter on its own SPI bus: full duplex (the LR2021 receives on SPI2 meanwhile).
//
// Wiring (ESP32-P4-NANO, right header): SCK GPIO6, MOSI GPIO3, MISO GPIO48, NSS GPIO45,
// BUSY GPIO2, NRESET GPIO54 (GPIO54 has a pull-up and a capacitor on the NANO: edges of
// 15-25 us, too slow for SPI, fine for reset; the module leaves reset at power-up until
// board_init pulls it low, no RF without a command). Clock: 52 MHz from Si5351 CLK4 into XTA (module TCXO removed).
// board.c holds NRESET low until a run. GPIO23 (the old NSS) is the PA PTT now (board_pa_ptt).
//
// Modulation as in SP8ESA's SX1280 SSB transmitter, here driven by a hardware timer:
//   frequency: SetRfFrequency in 198.4 Hz steps (52 MHz / 2^18), retuned live during TX;
//              SSB: a phase loop picks the steps so that the sent phase follows the
//              analytic signal (the quantisation error is carried, also the carrier's
//              fraction of a step); CW: the nearest step, no dithering.
//   amplitude: SetTxParams in 1 dB steps, -18..+13 dBm (below -18 dBm: -18 dBm).
// 32000 updates per second (sx rate 8000|16000|32000): the SX task computes the updates ahead into a ring,
// the timer ISR sends them (frequency at the start of each update, power sx_pdelay later, register-level
// SPI writes). Defaults from the RTL measurements of 23./24.12.2026:
// table predistortion (sx lut 1, peak +8 dBm), transient compensation (sx dyn), static AM->PM correction
// below -1 dBm only (sx sknee/sw), amplitude slightly ahead (sx afrac), amp_gain about 1.1.
#include "sx_tx.h"
#include "board.h"
#include "tx_dsp.h"
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "driver/spi_master.h"
#include "hal/spi_ll.h"
#include "hal/gpio_ll.h"
#include "esp_cpu.h"
#include "esp_private/esp_clk.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define SX_HOST SPI3_HOST
#define SX_SCK 6
#define SX_MOSI 3
#define SX_MISO 48
#define SX_NSS 45
#define SX_BUSY 2
#define SX_RESET 54
#define SX_SPI_HZ 16000000
#define SX_RATE 32000
#define SX_MIN_DBM (-18)
#define SX_MAX_DBM 13
#define SX_MAX_DEV_HZ 4000.0
#define CW_RAMP_SAMPLES 40           // 5 ms raised cosine
#define SSB_TOT_S 300                // carrier-on time per run, as lr_ssb
#define AUDIO_HIGH 1200              // samples buffered: drop one (the source runs fast)
#define SX_AUDIO_DEPTH 800           // buffered at the start: 100 ms

static spi_device_handle_t dev;
static bool sx_up;                   // out of reset and set up (NRESET is output-only)
static TaskHandle_t task;
static QueueHandle_t start_q;
static gptimer_handle_t timer;
static atomic_bool active, abort_req;
static volatile uint32_t late, busy_to, underruns, updates;
// tick timing (CPU cycles): BUSY wait, send, compute; max values and ticks over the period
static uint32_t t_busy_max, t_send_max, t_calc_max, t_over;
static uint64_t t_busy_sum, t_send_sum, t_calc_sum, t_dsp_sum;
static uint32_t t_dsp_max, t_calc_at, t_ctl_max;
int sx_rate = SX_RATE;                // updates per second: 8000 or 16000 (sx rate)
// The tables are those of one chip; other chips: p4_cal.py measures them, chipcal.c stores them.
// Measured SX1280 output per power setting -18..+8 dBm while switching every 5 ms (RTL, 23.12.2026):
// level in dB and phase in degrees relative to the +8 dBm setting. +9..+12 dBm are unstable when switched fast.
#define SX_LUT_TOP 8
float sx_lut_db[27] = {-28.99f, -27.58f, -26.28f, -25.03f, -23.92f, -22.84f, -21.84f, -20.91f, -20.05f,
    -18.47f, -17.75f, -16.49f, -15.32f, -14.28f, -12.89f, -11.67f, -10.58f, -9.34f, -8.22f, -7.01f, -5.96f, -4.86f,
    -3.90f, -2.80f, -1.84f, -0.90f, 0.0f};
float sx_lut_ph[27] = {-47.51f, -41.17f, -36.11f, -32.23f, -29.00f, -26.45f, -24.31f, -22.40f, -20.96f,
    -18.30f, -17.27f, -15.53f, -14.11f, -12.77f, -11.21f, -10.01f, -8.91f, -7.77f, -6.61f, -5.62f, -4.63f, -3.71f,
    -2.72f, -1.89f, -1.06f, -0.39f, 0.0f};
// Phase transient after a power change (VCO pulling, settles in ~40 us): area in deg*us, modelled as
// LUT_S[to] - LUT_S[from], measured for steps from/to +8 dBm (mean of down and up steps), settings -18..+8 dBm.
float sx_lut_s[27] = {799, 880, 945, 1036, 1089, 1147, 1183, 1171, 1250, 1366, 1400, 1515, 1618, 1692,
    1848, 1993, 2090, 2190, 2276, 2342, 2271, 2091, 1799, 1412, 1012, 560, 0};
// The same from neighbour steps L <-> L+1 (sx ptest 5, 24.12.2026): cumulative areas, sx stab 1.
static const float LUT_S2[27] = {1239, 1225, 1218, 1255, 1256, 1273, 1272, 1281, 1296, 1369, 1370, 1458, 1551, 1637,
    1749, 1863, 1973, 2093, 2144, 2153, 2066, 1865, 1587, 1214, 878, 479, 0};
// SG Labs PA v3 (28 V, PTT) alone: staircase through PA minus LUT_DB/LUT_PH, 24.12.2026 (sx ptest 1, +8 dBm,
// 60+30 dB, RTL). Gain compresses 1.7 dB towards the top, phase turns -9.4 deg at the bottom. Index = SX setting -18..+8.
float sx_pa_db[27] = {1.67f, 1.59f, 1.54f, 1.51f, 1.46f, 1.43f, 1.40f, 1.37f, 1.34f, 1.28f, 1.25f, 1.21f, 1.15f,
    1.12f, 1.06f, 1.01f, 0.96f, 0.90f, 0.84f, 0.77f, 0.69f, 0.61f, 0.52f, 0.40f, 0.28f, 0.15f, 0.00f};
float sx_pa_ph[27] = {-9.38f, -9.03f, -8.99f, -8.61f, -8.48f, -8.10f, -7.72f, -7.63f, -7.40f, -6.90f, -6.74f,
    -6.31f, -5.93f, -5.62f, -5.09f, -4.57f, -4.11f, -3.42f, -3.04f, -2.32f, -1.82f, -1.15f, -0.88f, -0.47f, -0.37f, -0.32f, 0.00f};
float sx_pa, sx_paph;                 // weights of the PA AM/AM and AM/PM tables (0 = no PA behind the SX1280; set by "pa")
int sx_stab;                          // transient table: 0 sx_lut_s (steps to/from +8 dBm), 1 LUT_S2 (neighbour steps)
float sx_dyn = 1.0f;                  // scale of the transient compensation (lut mode; 0 = off); best measured 1.0 (32 kHz)
int sx_lut = 1;                       // 0 off, 1 table predistortion (levels, sigma-delta, transient compensation)
float sx_dsplit = 0.1f;               // share of the transient compensation applied one update later (32 kHz: the transient outlasts an update)
int sx_sknee = 17;                    // static AM->PM correction only below this level index (17 = -1 dBm; 0 = -18 dBm)
float sx_sw = 0.7f;                   // weight of the static AM->PM correction (below sx_sknee) in dyn mode, measured 24.12.2026
int sx_salign;                        // test: static correction from 0 mean(sent, next), 1 sent level, 2 next level
int sx_phalf;                         // test (8 kHz): phase target half an update ahead of the amplitude
float sx_afrac = -0.45f;              // amplitude delayed by this fraction of an update (<0: ahead; the power command follows the frequency by sx_pdelay)
float sx_ampm;                        // test: AM->PM predistortion, degrees per dB below full power
// CW/TUNE up to SX_LUT_TOP through the phase loop of SSB: exact frequency (else the nearest 198 Hz step, up to 99 Hz
// off) and edges with the measured level and phase tables. Above that power, or with sx cwp 0: plain steps.
int sx_cwp = 1;
int sx_ptest;                         // test (CW/TUNE): 1 staircase, 2-4 power/frequency steps, 5/6 neighbour level steps, 100+N frequency
int sx_adelay;                        // test: SSB amplitude delayed by n updates (-2..2; <0 delays the frequency)

int sx_ramp = 0xE0;
int sx_fast = 1;                      // register-level SPI writes during a run (sx fast 0: driver only)                   // SetTxParams ramp time byte (sx ramp)

// Measured best settings per update rate (two-tone into the 60 dB chain, 24.12.2026); sx rate sets them.
void sx_rate_defaults(int rate)
{
    sx_rate = rate;
    if (rate == 32000) { sx_dyn = 1.0f; sx_afrac = -0.45f; sx_dsplit = 0.1f; }
    else if (rate == 16000) { sx_dyn = 1.15f; sx_afrac = 0.45f; sx_dsplit = 0; }
    else { sx_dyn = 1.0f; sx_afrac = 0; sx_dsplit = 0; }
}

// ---- low level -------------------------------------------------------------
static bool wait_busy_us(int64_t us)
{
    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(SX_BUSY))
        if (esp_timer_get_time() - t0 > us) return false;
    return true;
}
static bool wait_busy_ms(int ms)
{
    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(SX_BUSY)) {
        if (esp_timer_get_time() - t0 > ms * 1000) return false;
        vTaskDelay(1);
    }
    return true;
}
static bool xfer(const uint8_t *tx, uint8_t *rx, size_t n)
{
    spi_transaction_t t = {.length = n * 8, .tx_buffer = tx, .rx_buffer = rx};
    return spi_device_polling_transmit(dev, &t) == ESP_OK;
}
// Fast write during a run: the bus is held (spi_device_acquire_bus) and a driver transaction
// to this device has set mode, clock, CS and full duplex; only data, length and start remain.
// Saves ~10 us of driver overhead per command (16 kHz updates leave 62.5 us per tick).
static void IRAM_ATTR fast_write(const uint8_t *tx, size_t n)
{
    spi_dev_t *hw = SPI_LL_GET_HW(SX_HOST);
    spi_ll_write_buffer(hw, tx, n * 8);
    spi_ll_set_mosi_bitlen(hw, n * 8);
    spi_ll_clear_int_stat(hw);
    spi_ll_apply_config(hw);
    spi_ll_user_start(hw);
    while (!spi_ll_usr_is_done(hw)) { }
}
// one command; spin: wait for BUSY by spinning (in a run) instead of sleeping
static bool cmd(uint8_t op, const uint8_t *p, size_t n, uint8_t *st, bool spin)
{
    if (!dev || n > 8) return false;
    uint32_t c0 = esp_cpu_get_cycle_count();
    if (spin ? !wait_busy_us(300) : !wait_busy_ms(20)) { busy_to++; return false; }
    if (spin) { uint32_t dc = esp_cpu_get_cycle_count() - c0; t_busy_sum += dc; if (dc > t_busy_max) t_busy_max = dc; }
    uint8_t tx[12] = {op}, rx[12] = {0};
    if (n) memcpy(tx + 1, p, n);
    if (!xfer(tx, rx, n + 1)) return false;
    if (st) *st = rx[0];
    return true;
}
static bool status(uint8_t *st)
{
    if (!dev || !wait_busy_ms(20)) return false;
    uint8_t tx[2] = {0xC0, 0}, rx[2] = {0};
    if (!xfer(tx, rx, 2)) return false;
    *st = rx[1];
    return rx[1] != 0x00 && rx[1] != 0xFF;
}
static bool reg(uint16_t a, uint8_t *v)
{
    if (!dev || !wait_busy_ms(20)) return false;
    uint8_t tx[5] = {0x19, (uint8_t)(a >> 8), (uint8_t)a, 0, 0}, rx[5] = {0};
    if (!xfer(tx, rx, 5)) return false;
    *v = rx[4];
    return true;
}
static const char *mode_name(uint8_t st)
{
    static const char *const m[8] = {"?0", "?1", "STDBY_RC", "STDBY_XOSC", "FS", "RX", "TX", "?7"};
    return m[(st >> 5) & 7];
}
static bool set_freq(uint32_t w, bool spin)
{
    const uint8_t f[3] = {(uint8_t)(w >> 16), (uint8_t)(w >> 8), (uint8_t)w};
    return cmd(0x86, f, 3, NULL, spin);
}
static bool set_power(int dbm, bool spin)
{
    const uint8_t p[2] = {(uint8_t)(dbm + 18), (uint8_t)sx_ramp};   // ramp time (0xE0 = 20 us)
    return cmd(0x8E, p, 2, NULL, spin);
}
static bool standby(bool spin) { const uint8_t rc = 0; return cmd(0x80, &rc, 1, NULL, spin); }

void sx_tx_reset(bool asserted)
{
    gpio_set_level(SX_RESET, asserted ? 0 : 1);
    if (asserted) sx_up = false;
}

// reset, check, standby RC, packet type GFSK (needed for SetTxContinuousWave)
static bool bring_up(uint8_t *st, uint8_t *v1, uint8_t *v2, bool *busy_ok)
{
    sx_tx_reset(true); vTaskDelay(pdMS_TO_TICKS(2)); sx_tx_reset(false);
    vTaskDelay(pdMS_TO_TICKS(5));
    *busy_ok = wait_busy_ms(100);
    const uint8_t gfsk = 0;
    bool ok = *busy_ok && status(st) && reg(0x0153, v1) && reg(0x0154, v2) &&
              standby(false) && cmd(0x8A, &gfsk, 1, NULL, false) && status(st);
    if (!ok) sx_tx_reset(true);
    sx_up = ok;
    return ok;
}

bool sx_tx_on(char *out, size_t size)
{
    if (atomic_load(&active)) { snprintf(out, size, "ERR: SX1280 is transmitting\r\n"); return false; }
    uint8_t st = 0, v1 = 0, v2 = 0; bool b = false;
    bool ok = bring_up(&st, &v1, &v2, &b);
    snprintf(out, size, "SX: %s busy_low=%d status=0x%02X mode=%s fw=%02X%02X (SPI3 SCK%d MOSI%d MISO%d NSS%d)\r\n",
             ok ? "on (standby, no RF)" : "FAIL", b, st, mode_name(st), v1, v2, SX_SCK, SX_MOSI, SX_MISO, SX_NSS);
    return ok;
}

bool sx_tx_cw_test(double hz, int dbm, char *out, size_t size)
{
    uint8_t st = 0;
    if (atomic_load(&active)) { snprintf(out, size, "ERR: SX1280 is transmitting\r\n"); return false; }
    if (!sx_up || !status(&st)) { snprintf(out, size, "SX: not on (sx on first)\r\n"); return false; }
    bool ok = set_freq((uint32_t)llround(hz / SX_STEP_HZ), false) && set_power(dbm, false) &&
              cmd(0xD1, NULL, 0, NULL, false) && status(&st);
    snprintf(out, size, "SX: carrier %s %.6f MHz %+d dBm status=0x%02X mode=%s\r\n",
             ok ? "ON" : "FAIL", hz / 1e6, dbm, st, mode_name(st));
    if (!ok) sx_tx_reset(true);
    return ok;
}

// ---- run -------------------------------------------------------------------
// ---- ISR sender --------------------------------------------------------------
// Ring of prepared updates (single producer: the SX task, single consumer: the timer ISR).
#define RING_N 64
typedef struct { uint32_t w; int8_t d; uint8_t on; } sx_upd_t;
static sx_upd_t ring[RING_N * 2];
static volatile uint32_t ring_wr, ring_rd;
static uint32_t ring_count(void) { return ring_wr - ring_rd; }
static void ring_push(uint32_t w, int d, bool on)
{
    sx_upd_t *u = &ring[ring_wr % (RING_N * 2)];
    u->w = w; u->d = (int8_t)d; u->on = on;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    ring_wr++;
}
int sx_pdelay_us = 15;                // power command this long after the frequency command (BUSY of SetRfFrequency ~10 us)
static uint32_t sx_pdelay_ticks(int rate)
{
    uint32_t p = 8000000 / rate, t = (uint32_t)sx_pdelay_us * 8;
    return t < 16 ? 16 : t > p - 40 ? p - 40 : t;
}
static uint32_t isr_period, isr_pdel, isr_slot, isr_sent_w, isr_under, isr_updates, isr_busy_to, isr_busy_hi, isr_busy_max;
static uint32_t isr_spin_f, isr_spin_p, isr_n_f, isr_n_p, isr_spin_which;
static int isr_sent_d, isr_pend_d;
static bool isr_rf, isr_pend;
// Fault seen by the ISR: 1 BUSY stuck (no clock / chip gone), 2 the task delivered nothing for ISR_STARVE_MS.
// Case 2 takes the carrier away right here (NRESET and PA PTT low), whatever the task does.
#define ISR_BUSY_FAULT 16              // commands in a row without BUSY going low
#define ISR_STARVE_MS 100
static volatile uint32_t isr_fault;
static uint32_t isr_busy_row, isr_under_row, isr_starve;
static atomic_uint fails;              // runs in a row that failed (chip did not answer, BUSY stuck)
static uint64_t isr_base;
static void isr_reset(uint32_t period, uint32_t pdel)
{
    ring_wr = ring_rd = 0;
    isr_period = period; isr_pdel = pdel; isr_slot = 0; isr_base = period;
    isr_under = isr_updates = isr_busy_to = isr_busy_hi = isr_busy_max = 0;
    isr_spin_f = isr_spin_p = isr_n_f = isr_n_p = isr_spin_which = 0;
    isr_rf = isr_pend = false; isr_sent_w = 0; isr_sent_d = 99;
    isr_fault = isr_busy_row = isr_under_row = 0; isr_starve = 8000000 / period * ISR_STARVE_MS / 1000;
}
static inline bool IRAM_ATTR busy_now(void) { return gpio_ll_get_level(&GPIO, SX_BUSY); }
static bool isr_after_start;          // the first command after SetTxContinuousWave may wait longer
// wait for BUSY low in the ISR, at most ~40 us
static bool IRAM_ATTR isr_wait_busy(void)
{
    if (!busy_now()) { isr_busy_row = 0; return true; }
    isr_busy_hi++;
    uint32_t c0 = esp_cpu_get_cycle_count(), lim = (isr_after_start ? 200 : 40) * 400;
    isr_after_start = false;
    while (busy_now())
        if (esp_cpu_get_cycle_count() - c0 > lim) {
            isr_busy_to++;
            if (++isr_busy_row >= ISR_BUSY_FAULT) isr_fault = 1;
            return false;
        }
    isr_busy_row = 0;
    uint32_t dc = esp_cpu_get_cycle_count() - c0; if (dc > isr_busy_max) isr_busy_max = dc;
    if (isr_spin_which == 1) isr_spin_f += dc; else if (isr_spin_which == 2) isr_spin_p += dc;
    return true;
}
static void IRAM_ATTR isr_cmd(uint8_t op, const uint8_t *p, int n)
{
    uint8_t tx[8] = {op};
    for (int i = 0; i < n; i++) tx[1 + i] = p[i];
    if (isr_wait_busy()) fast_write(tx, n + 1);
}
static void IRAM_ATTR isr_freq(uint32_t w) { const uint8_t f[3] = {(uint8_t)(w >> 16), (uint8_t)(w >> 8), (uint8_t)w}; isr_spin_which = 1; isr_n_f++; isr_cmd(0x86, f, 3); isr_spin_which = 0; }
static void IRAM_ATTR isr_power(int dbm) { const uint8_t p[2] = {(uint8_t)(dbm + 18), (uint8_t)sx_ramp}; isr_spin_which = 2; isr_n_p++; isr_cmd(0x8E, p, 2); isr_spin_which = 0; }

static bool IRAM_ATTR on_tick(gptimer_handle_t t, const gptimer_alarm_event_data_t *e, void *arg)
{
    BaseType_t hp = pdFALSE;
    uint64_t next;
    if (isr_slot == 0) {                               // start of an update: frequency (or start/stop)
        isr_updates++;
        sx_upd_t u;
        if (ring_wr != ring_rd) { u = ring[ring_rd % (RING_N * 2)]; ring_rd++; isr_under_row = 0; }
        else {
            if (isr_rf) isr_under++;                   // empty ring with the carrier off (run ending): no fault
            if (++isr_under_row > isr_starve && !isr_fault) {
                gpio_ll_set_level(&GPIO, SX_RESET, 0); gpio_ll_set_level(&GPIO, PA_PTT_GPIO, 0);
                isr_rf = false; isr_fault = 2;
            }
            u.w = isr_sent_w; u.d = (int8_t)isr_sent_d; u.on = isr_rf; }
        isr_pend = false;
        if (isr_fault == 2) u.on = 0;
        if (!u.on) {
            if (isr_rf) { const uint8_t rc = 0; isr_cmd(0x80, &rc, 1); isr_rf = false; }
        } else if (!isr_rf) {                          // carrier on: frequency, power, SetTxContinuousWave
            isr_freq(u.w); isr_power(u.d); isr_cmd(0xD1, NULL, 0);
            isr_after_start = true; isr_rf = true; isr_sent_w = u.w; isr_sent_d = u.d;
        } else {
            if (u.w != isr_sent_w) { isr_freq(u.w); isr_sent_w = u.w; }
            if (u.d != isr_sent_d) { isr_pend = true; isr_pend_d = u.d; }
        }
        if (isr_pend) { next = isr_base + isr_pdel; isr_slot = 1; }
        else { isr_base += isr_period; next = isr_base; }
        if (ring_wr - ring_rd <= RING_N * 3 / 4) vTaskNotifyGiveFromISR(task, &hp);
    } else {                                           // power, a fixed time after the frequency
        isr_power(isr_pend_d); isr_sent_d = isr_pend_d; isr_pend = false;
        isr_base += isr_period; next = isr_base; isr_slot = 0;
    }
    gptimer_alarm_config_t al = {.alarm_count = next, .flags.auto_reload_on_alarm = false};
    gptimer_set_alarm_action(t, &al);
    return hp == pdTRUE;
}

// 8 kHz analytic signal -> 16 kHz: midpoint of an 8-tap Kaiser windowed sinc (images <= -34 dB
// at the 2.7 kHz band edge, -61 dB for 1.9 kHz), the even samples are the input delayed by 4.
static const float HB[8] = {-0.0125955f, 0.0512173f, -0.1557458f, 0.6171240f, 0.6171240f, -0.1557458f, 0.0512173f, -0.0125955f};

// Polyphase interpolator 8 kHz -> 8 kHz * up (up 2 or 4): phase p is the input at n - 4 + p/up,
// Kaiser windowed sinc (half width 4, beta 4.75; for up 2 this is HB within 0.001).
static float IP[4][8];
static void ip_init(int up)
{
    for (int p = 0; p < up; p++) {
        float s = 0;
        for (int i = 0; i < 8; i++) {
            float x = i - 4 + (float)p / up, t = x / 4, w = 1 - t * t, si = fabsf(x) < 1e-6f ? 1 : sinf(3.14159265f * x) / (3.14159265f * x);
            float arg = 4.75f * sqrtf(w > 0 ? w : 0), i0 = 1, term = 1;   // I0 by its series
            for (int k = 1; k < 20; k++) { term *= (arg / 2 / k) * (arg / 2 / k); i0 += term; }
            IP[p][i] = si * i0; s += IP[p][i];
        }
        for (int i = 0; i < 8; i++) IP[p][i] /= s;
    }
}

static int amp_dbm(float a, int pwr)
{
    if (a <= 0) return SX_MIN_DBM;
    int d = (int)lroundf(pwr + 20.0f * log10f(a));
    return d < SX_MIN_DBM ? SX_MIN_DBM : d > pwr ? pwr : d;
}

static void run(const sx_tx_run *r)
{
    const int ptest = r->ptest ? r->ptest : sx_ptest;
    char msg[220];
    uint8_t st = 0, v1, v2; bool b;
    if (!bring_up(&st, &v1, &v2, &b)) {
        snprintf(msg, sizeof(msg), "SX: TX not started, the SX1280 does not answer on SPI3 (busy_low=%d status=0x%02X)", b, st);
        atomic_fetch_add(&fails, 1);
        r->say(msg); return;
    }
    double hz = r->hz; int dbm = r->dbm;
    int pwr = r->dbm < SX_MIN_DBM ? SX_MIN_DBM : r->dbm > SX_MAX_DBM ? SX_MAX_DBM : r->dbm;
    const int rate = sx_rate == 32000 ? 32000 : sx_rate == 16000 ? 16000 : 8000, up = rate / 8000;
    ip_init(up > 1 ? up : 2);
    const float afrac = sx_afrac, dsplit = sx_dsplit;
    const double T = 1.0 / rate;
    const bool ph_half = sx_phalf && up == 1;
    const bool cwp = r->cw && sx_cwp && sx_lut && pwr <= SX_LUT_TOP && !ptest;
    const bool plain = r->cw && !cwp;                  // CW without the phase loop
    const int lut = plain ? 0 : (sx_lut > 0) - (sx_lut < 0);
    if (lut && pwr > SX_LUT_TOP) pwr = SX_LUT_TOP;
    float lin[27], lacc = 0, dd_last = 0, dd_prev = 0, od_prev = 0; int lp = 0;
    for (int i = 0; i < 27; i++) lin[i] = powf(10.0f, (sx_lut_db[i] + sx_pa * sx_pa_db[i]) / 20.0f);
    float hi[8] = {0}, hq[8] = {0}, ampm_prev = 0, a_prev = 0; int sub = 0;
    uint32_t k0 = (uint32_t)llround(hz / SX_STEP_HZ);
    double resid = hz - k0 * SX_STEP_HZ;            // SSB: carried by the phase loop
    // phase loop in float (the P4 has no double FPU): accumulators in cycles, kept within 0..1
    float resid_c = (float)(resid * T);
    const float step_c = (float)(SX_STEP_HZ * T), max_steps = SX_MAX_DEV_HZ / SX_STEP_HZ;
    float ph_t = 0, ph_s = 0, prev_th = 0;
    int rc = 0;                                        // ramp position 0..ramp (CW keying, SSB start and end)
    const int ramp = CW_RAMP_SAMPLES * up;
    bool key = false, want = false;
    uint32_t w = k0; int d = SX_MIN_DBM;
    uint32_t quiet = 0, on_samples = 0, n = 0;
    float floor_a = powf(10.0f, (SX_MIN_DBM - pwr) / 20.0f);
    late = busy_to = underruns = updates = 0;
    t_busy_max = t_send_max = t_calc_max = t_over = t_busy_sum = t_send_sum = t_calc_sum = t_dsp_sum = t_dsp_max = t_ctl_max = 0;
    const uint32_t mhz = esp_clk_cpu_freq() / 1000000;
    if (!r->cw && !r->iq) tx_dsp_reset();
    // audio: start with SX_AUDIO_DEPTH samples buffered (as lr_ssb), so late PC frames do not underrun
    if (!r->cw && r->level) {
        int16_t x;
        while (r->level() > SX_AUDIO_DEPTH && r->pop(&x)) { }
        for (int i = 0; i < 50 && r->level() < SX_AUDIO_DEPTH; i++) vTaskDelay(pdMS_TO_TICKS(10));
    }
    snprintf(msg, sizeof(msg), "SX: TX %s %.6f MHz %+d dBm (step %+.1f Hz off, %d updates/s)", r->cw ? "CW" : r->iq ? "FT" : "SSB",
             r->hz / 1e6, pwr, plain ? -resid : 0.0, rate);
    r->say(msg);
    spi_device_acquire_bus(dev, portMAX_DELAY);
    // The timer ISR sends (on_tick): frequency at the start of each update, power sx_pdelay later;
    // this task computes the updates ahead into the ring (RING_N deep) and sleeps in between.
    isr_reset(8000000 / rate, sx_pdelay_ticks(rate));
    ulTaskNotifyTake(pdTRUE, 0);
    gptimer_set_raw_count(timer, 0);
    gptimer_alarm_config_t al = {.alarm_count = 8000000 / rate, .reload_count = 0, .flags.auto_reload_on_alarm = false};
    gptimer_set_alarm_action(timer, &al);
    const char *why = "ended";
    char why_buf[120] = "";
    bool started = false, stop = false, ending = false;
    while (!stop) {
        while (!stop && ring_count() < RING_N) {
            uint32_t c_b = esp_cpu_get_cycle_count();
            const bool ctl_now = n++ % (rate / 1000) == 0;
            if (ctl_now) {
                uint32_t cc = esp_cpu_get_cycle_count();
                if (atomic_load(&abort_req)) { why = "aborted"; stop = true; break; }
                if (isr_fault) { why = isr_fault == 1 ? "stopped: BUSY stuck (no clock?)" : "stopped: task too late"; stop = true; break; }
                if (!ending && !r->allowed()) {
                    if (r->why) { snprintf(why_buf, sizeof(why_buf), "ended (%s)", r->why()); why = why_buf; }
                    ending = true;                     // ramp down first
                }
                if (ending && rc == 0) { stop = true; break; }
                if (r->live) {                         // frequency / power changed while transmitting
                    double h2 = hz; int p2 = dbm;
                    r->live(&h2, &p2);
                    if (h2 != hz) {
                        hz = h2; k0 = (uint32_t)llround(hz / SX_STEP_HZ); resid = hz - k0 * SX_STEP_HZ;
                        resid_c = (float)(resid * T); ph_s = ph_t;
                    }
                    if (p2 != dbm) {
                        dbm = p2;
                        pwr = dbm < SX_MIN_DBM ? SX_MIN_DBM : dbm > SX_MAX_DBM ? SX_MAX_DBM : dbm;
                        if (lut && pwr > SX_LUT_TOP) pwr = SX_LUT_TOP;
                        floor_a = powf(10.0f, (SX_MIN_DBM - pwr) / 20.0f);
                    }
                }
                if (r->cw) key = !ending && r->key();
                else if (r->level && r->level() > AUDIO_HIGH) { int16_t x; r->pop(&x); }
                if (!r->cw && on_samples > (uint32_t)SSB_TOT_S * rate) { why = "time-out (300 s)"; stop = true; break; }
                cc = esp_cpu_get_cycle_count() - cc; if (cc > t_ctl_max) t_ctl_max = cc;
            }
            // next update
            if (plain) {
                if (key && rc < ramp) rc++;
                if (!key && rc > 0) rc--;
                float a = 0.5f - 0.5f * cosf(3.14159265f * rc / ramp);
                want = rc > 0; w = k0; d = amp_dbm(a, pwr);
                if (ptest == 1 && rc >= ramp) {
                    uint32_t k = n / (rate / 200);         // 5 ms segments
                    d = (k & 1) ? SX_MIN_DBM + (int)((k / 2) % (uint32_t)(pwr - SX_MIN_DBM + 1)) : pwr;
                }
                if (ptest >= 5 && ptest <= 6 && rc >= ramp) {   // 5/6: neighbour steps L <-> L+1 (5) or L+2 (6),
                    uint32_t k = n / (rate / 200);         // 5 ms each, 40 cycles (0.4 s) per L, L = -18 upwards
                    int span = ptest - 4, np = pwr - SX_MIN_DBM - span + 1;
                    if (np > 0) d = SX_MIN_DBM + (int)((k / 80) % (uint32_t)np) + ((k & 1) ? 0 : span);
                }
                if (ptest >= 100 && ptest < 200 && rc >= ramp) {   // 100+N: frequency only, N steps (N up to 99)
                    uint32_t k = n / (rate / 200);
                    if (k & 1) w = k0 + (ptest - 100);
                }
                if (ptest >= 2 && ptest <= 4 && rc >= ramp) {         // 2: power and frequency together, 3: frequency only, 4: power only
                    uint32_t k = n / (rate / 200);
                    if (k & 1) {
                        if (ptest != 4) w = k0 + 20;    // +3.97 kHz
                        if (ptest != 3) d = pwr - 10;
                    }
                }
            } else {
                float I, Q;
                const bool up_ = r->cw ? key : !ending;
                if (up_ && rc < ramp) rc++;
                if (!up_ && rc > 0) rc--;
                if (cwp) { I = 1; Q = 0; }                 // the envelope comes from rc alone
                else if (sub == 0) {                            // a new 8 kHz audio sample (normally prefetched)
                    int16_t pcm = 0;
                    if (!r->iq && !r->pop(&pcm)) { pcm = 0; underruns++; }
                    uint32_t cd = esp_cpu_get_cycle_count();
                    if (!r->iq) tx_dsp_analytic(pcm, &I, &Q);
                    else if (!r->iq(&I, &Q)) { ending = true; why = "done"; }
                    cd = esp_cpu_get_cycle_count() - cd; t_dsp_sum += cd; if (cd > t_dsp_max) t_dsp_max = cd;
                    if (up > 1 || ph_half) {
                        for (int i = 7; i > 0; i--) { hi[i] = hi[i - 1]; hq[i] = hq[i - 1]; }
                        hi[0] = I; hq[0] = Q; I = hi[4]; Q = hq[4];
                    }
                } else {                                   // 16/32 kHz: interpolated between hi[4] and hi[3]
                    I = Q = 0;
                    for (int i = 0; i < 8; i++) { I += IP[sub][i] * hi[i]; Q += IP[sub][i] * hq[i]; }
                }
                if (++sub >= up) sub = 0;
                float a = cwp ? 1.0f : sqrtf(I * I + Q * Q) * r->amp_gain;
                if (a > 1) a = 1;
                if (rc < ramp) a *= 0.5f - 0.5f * cosf(3.14159265f * rc / ramp);
                if (ph_half) {                             // phase from the point half an update later
                    I = Q = 0;
                    for (int i = 0; i < 8; i++) { I += HB[i] * hi[i]; Q += HB[i] * hq[i]; }
                }
                if (a >= r->amp_min) {
                    float th = atan2f(Q, I) / 6.28318530718f, dd = th - prev_th;
                    if (dd > 0.5f) dd -= 1.0f;
                    if (dd < -0.5f) dd += 1.0f;
                    ph_t += dd; prev_th = th; dd_last = dd;
                }
                float a_use = a + afrac * (a_prev - a); a_prev = a;
                int dn;
                float pc = 0;
                if (lut && sx_dyn != 0) {                  // one update late, so the next level change is known
                    const int top = pwr - SX_MIN_DBM;
                    float tgt = a_use * lin[top];
                    int L = 0;
                    while (L < top && lin[L + 1] <= tgt) L++;
                    int ch = L;
                    if (L < top) {
                        float fr = (tgt - lin[L]) / (lin[L + 1] - lin[L]);
                        lacc += fr > 0 ? fr : 0;
                        if (lacc >= 1) { ch = L + 1; lacc -= 1; }
                    }
                    // phase one sample late: undo this sample's increment, apply the previous one
                    if (a >= r->amp_min) { ph_t -= dd_last; }
                    ph_t += dd_prev; dd_prev = a >= r->amp_min ? dd_last : 0;
                    dn = SX_MIN_DBM + lp;                  // level of the previous sample is sent now
                    const int K = sx_sknee < top ? (sx_sknee < 0 ? 0 : sx_sknee) : top;   // static correction below level K only
                    const float pl = sx_lut_ph[lp < K ? lp : K], pn = sx_lut_ph[ch < K ? ch : K];
                    float ref = sx_salign == 1 ? pl : sx_salign == 2 ? pn : 0.5f * (pl + pn);
                    float os = lut * sx_sw * (sx_lut_ph[K] - ref);
                    os -= sx_paph * (0.5f * (sx_pa_ph[lp] + sx_pa_ph[ch]) - sx_pa_ph[top]);   // PA AM->PM, all levels
                    const float *S = sx_stab ? LUT_S2 : sx_lut_s;
                    float od = -sx_dyn * (S[ch] - S[lp]) * (float)rate * 1e-6f;
                    pc = (os + (1 - dsplit) * od + dsplit * od_prev) / 360.0f;   // a share in the next update
                    od_prev = od;
                    lp = ch;
                } else if (lut) {                          // nearest two real levels, sigma-delta between them
                    const int top = pwr - SX_MIN_DBM;
                    float tgt = a_use * lin[top];
                    int L = 0;
                    while (L < top && lin[L + 1] <= tgt) L++;
                    int ch = L;
                    if (L < top) {
                        float fr = (tgt - lin[L]) / (lin[L + 1] - lin[L]);
                        lacc += fr > 0 ? fr : 0;
                        if (lacc >= 1) { ch = L + 1; lacc -= 1; }
                    }
                    dn = SX_MIN_DBM + ch;
                    pc = (lut * (sx_lut_ph[top] - sx_lut_ph[ch]) - sx_paph * (sx_pa_ph[ch] - sx_pa_ph[top])) / 360.0f;
                } else {
                    dn = amp_dbm(a_use, pwr);
                    pc = sx_ampm * (pwr - dn) / 360.0f;
                }
                ph_t += pc - ampm_prev; ampm_prev = pc;
                ph_t += resid_c;
                float x = (ph_t - ph_s) / step_c;
                if (x > max_steps) x = max_steps;
                if (x < -max_steps) x = -max_steps;
                long off = lroundf(x);
                ph_s += off * step_c;
                float wh = floorf(ph_s); ph_s -= wh; ph_t -= wh;   // keep the accumulators small
                uint32_t wn = (uint32_t)((long)k0 + off);
                static uint32_t wq[3]; static int dq[3];
                int ad = sx_adelay < -2 ? -2 : sx_adelay > 2 ? 2 : sx_adelay;
                dq[2] = dq[1]; dq[1] = dq[0]; dq[0] = dn; wq[2] = wq[1]; wq[1] = wq[0]; wq[0] = wn;
                d = ad > 0 ? dq[ad] : dn; w = ad < 0 ? wq[-ad] : wn;
                quiet = a > floor_a ? 0 : quiet + 1;
                if (cwp) want = rc > 0;
                else want = (!r->vox || quiet < r->vox_ms * (uint32_t)(rate / 1000)) && !(ending && rc == 0);
            }
            if (want) on_samples++;
            ring_push(w, d, want);
            uint32_t dc = esp_cpu_get_cycle_count() - c_b;
            t_calc_sum += dc; if (dc > t_calc_max) { t_calc_max = dc; t_calc_at = n; }
        }
        if (stop) break;
        if (!started) { gptimer_start(timer); started = true; }
        if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5))) { why = "timer stopped"; break; }
    }
    // let the ISR send what is still in the ring (the end of the ramp and the carrier-off entry)
    if (started && ending && !isr_fault) for (int i = 0; i < 6 && ring_count(); i++) vTaskDelay(1);
    if (started) gptimer_stop(timer);
    if (isr_fault == 1) atomic_fetch_add(&fails, 1); else if (isr_updates) atomic_store(&fails, 0);
    if (isr_rf) standby(true);
    updates = isr_updates; late = isr_under; busy_to += isr_busy_to;
    spi_device_release_bus(dev);
    sx_tx_reset(true);                                 // no RF for sure
    snprintf(msg, sizeof(msg), "SX: TX %s after %.1f s (ring underruns %lu, busy high %lu max %.1f us timeouts %lu, audio underruns %lu)",
             why, updates / (double)rate, (unsigned long)isr_under, (unsigned long)isr_busy_hi, isr_busy_max / 400.0f,
             (unsigned long)isr_busy_to, (unsigned long)underruns);
    r->say(msg);
    snprintf(msg, sizeof(msg), "SX: ISR freq cmds %lu spin mean %.2f us | power cmds %lu spin mean %.2f us",
             (unsigned long)isr_n_f, isr_spin_f / 400.0f / (isr_n_f ? isr_n_f : 1), (unsigned long)isr_n_p, isr_spin_p / 400.0f / (isr_n_p ? isr_n_p : 1));
    r->say(msg);
    uint32_t u = n ? n : 1;
    snprintf(msg, sizeof(msg), "SX: task us per update: calc max %.1f mean %.2f | dsp max %.1f | ctl max %.1f",
             t_calc_max / (float)mhz, t_calc_sum / (float)mhz / u, t_dsp_max / (float)mhz, t_ctl_max / (float)mhz);
    r->say(msg);
}

static void sx_task(void *arg)
{
    sx_tx_run r;
    while (true) {
        if (xQueueReceive(start_q, &r, portMAX_DELAY) != pdTRUE) continue;
        atomic_store(&abort_req, false);
        run(&r);
        atomic_store(&active, false);
    }
}

bool sx_tx_begin(const sx_tx_run *r)
{
    if (!task || !r || !r->allowed || !r->say || (r->cw ? !r->key : !r->pop && !r->iq)) return false;
    bool idle = false;
    if (!atomic_compare_exchange_strong(&active, &idle, true)) return false;
    if (xQueueSend(start_q, r, 0) != pdTRUE) { atomic_store(&active, false); return false; }
    return true;
}
bool sx_tx_active(void) { return atomic_load(&active); }
unsigned sx_tx_fails(void) { return atomic_load(&fails); }
void sx_tx_fails_clear(void) { atomic_store(&fails, 0); }
unsigned sx_tx_underruns(void) { return underruns; }
void sx_tx_abort(void) { atomic_store(&abort_req, true); }

void sx_tx_stats(char *out, size_t size)
{
    snprintf(out, size, "SX: active=%d up=%d updates=%lu late=%lu busy_timeouts=%lu underruns=%lu\r\n",
             atomic_load(&active), sx_up, (unsigned long)updates, (unsigned long)late,
             (unsigned long)busy_to, (unsigned long)underruns);
}

// Give SPI3 back (wiring test); the SX1280 path stays dead until reboot.
void sx_tx_release(void)
{
    sx_tx_reset(true);
    if (dev) { spi_bus_remove_device(dev); dev = NULL; spi_bus_free(SX_HOST); }
}

bool sx_tx_init(void)
{
    gpio_config_t in = {.pin_bit_mask = 1ULL << SX_BUSY, .mode = GPIO_MODE_INPUT};
    gpio_config(&in);
    gpio_set_level(SX_RESET, 0);                       // board.c configured it (output, low)
    spi_bus_config_t bus = {.sclk_io_num = SX_SCK, .mosi_io_num = SX_MOSI, .miso_io_num = SX_MISO,
                            .quadwp_io_num = -1, .quadhd_io_num = -1};
    if (spi_bus_initialize(SX_HOST, &bus, SPI_DMA_DISABLED) != ESP_OK) return false;
    spi_device_interface_config_t d = {.clock_speed_hz = SX_SPI_HZ, .mode = 0, .spics_io_num = SX_NSS, .queue_size = 1};
    if (spi_bus_add_device(SX_HOST, &d, &dev) != ESP_OK) { dev = NULL; return false; }
    gptimer_config_t tc = {.clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP, .resolution_hz = 8000000};
    if (gptimer_new_timer(&tc, &timer) != ESP_OK) return false;
    gptimer_event_callbacks_t cb = {.on_alarm = on_tick};
    gptimer_alarm_config_t al = {.alarm_count = 8000000 / SX_RATE, .reload_count = 0, .flags.auto_reload_on_alarm = true};
    if (gptimer_register_event_callbacks(timer, &cb, NULL) != ESP_OK || gptimer_set_alarm_action(timer, &al) != ESP_OK ||
        gptimer_enable(timer) != ESP_OK) return false;
    start_q = xQueueCreate(1, sizeof(sx_tx_run));
    return start_q && xTaskCreatePinnedToCore(sx_task, "sx_tx", 4096, NULL, configMAX_PRIORITIES - 2, &task, 0) == pdPASS;
}
