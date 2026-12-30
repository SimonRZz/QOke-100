#include "board.h"
#include "sx_tx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "driver/spi_master.h"
#include "esp_rom_sys.h"
#include "esp_rom_gpio.h"
#include "soc/gpio_sig_map.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define GPS_UART UART_NUM_1
#define SI_SDA 7
#define SI_SCL 8
#define SI_ADDR_FIRST 0x60
// SPI2: GPIO20 SCK, 21 MOSI, 22 MISO (Core2021, alone on this bus). The SX1280 has its own bus
// (SPI3, sx_tx.c); NRESET 54 and BUSY 2 are its, GPIO23 (old NSS) and TCXO_EN 32 are only parked (high/low).
// GPIO54 has a strong pull-up and a capacitor on the NANO (slow edges, fine for NRESET only).
#define BUS_SPI SPI2_HOST
#define BUS_SCK 20
#define BUS_MOSI 21
#define BUS_MISO 22
// PA PTT (SG Labs PA v3): GPIO23 (old SX1280 NSS, free since the move to SPI3) drives the gate of a BS170
// (source to ground, drain to the PA's PTT pin, 100 k gate pull-down). High = PA keyed. Low from boot on.
// PA_PTT_GPIO: board.h
#define OLD_SX_RESET 54
#define OLD_SX_TCXO_EN 32
// Software GPSDO: the SI5351 runs from its own 25 MHz crystal (clean phase
// noise). The GPS TIMEPULSE no longer feeds the SI5351; it is a 1 PPS on
// GPS_GATE_GPIO. PCNT counts SI5351 CLK2 (PLL A / 88) on CNT_GPIO
// continuously; the PPS interrupt snapshots the count. Every N seconds the
// PLL A fraction is corrected in small, smooth steps.
#define GPS_GATE_GPIO 46
#define CNT_GPIO 47
// Reference of PLL A (Si5351C, Etherkit breakout), chosen at boot from NVS:
//  gpsref 25 = the board's own 25 MHz TCXO at XA: PLL A 832 MHz (x33.28),
//              CLK0 /26 = 32 MHz, CLK2 /80 = 10.4 MHz.
//  gpsref 30 = 3rd harmonic of the 10 MHz OCXO (CTI OSC5A2B02), picked out by a
//              30 MHz tank (47 R + 1k in series, 100 nF to CLKIN): PLL A 840 MHz
//              (x28, the GPS correction only moves it by ppm), CLK0 /26.25 = 32 MHz,
//              CLK2 /84 = 10.0 MHz.
//  gpsref 20 = the OCXO doubled to 20 MHz by an ATtiny1614 (CCL XOR, attiny_doubler):
//              PLL A 840 MHz (x42 integer), CLK0 /26.25, CLK2 /84, steering in MS0 as for 30.
//  gpsref 10 = the OCXO directly at CLKIN: PLL A 832 MHz (x83.2). Kept for tests
//              only: with a 10 MHz PFD the Si5351 PLL carries a ~300-400 kHz
//              wobble (-32..-36 dBc at CLK0) and the LR2021 PLL calibration
//              fails; from 20 MHz PFD on it works.
//              A large PLL fraction (x27.73 at 30 MHz) also hurt (6/14 starts),
//              hence the near-integer x28 for gpsref 30.
// Switching (gpsref) works at run time; the choice is stored. Fallback (gpsfb on,
// stored): with an OCXO reference chosen and its signal lost at CLKIN (LOS_CLKIN,
// 1.5 s) PLL A goes to the TCXO; once CLKIN is back for FB_BACK_S it returns.
// Each oscillator keeps its own learned frequency (NVS x10/x25/x30).
// CLK0 (LR2021 reference) is off unless enabled; CLK1 (formerly 52 MHz for the
// SX1280) is powered down. CLK0 and CLK2 follow the GPS correction of PLL A.
static double ref_hz = 25000000.0;    // active reference
static unsigned ref_cfg = 25;           // chosen reference (NVS ref), MHz
static volatile unsigned ref_req;       // switch request from a command, applied in board_poll
static bool fb_en = true, fb_active;    // TCXO fallback enabled (NVS fb) / in use
static volatile unsigned ref_epoch;     // counts reference switches (the LR2021 restarts)
static int64_t clkin_ok_since, clkin_bad_since;
#define FB_BACK_S 30
#define XTAL_HZ ref_hz
#define OCXO (ref_hz != 25e6)      // CLKIN reference (10 or 30 MHz from the OCXO)
#define WIN_MAX 256            // longest window (OCXO), seconds
static double PLLA_HZ = 832000000.0;
static double CLK2_DIV = 80.0;
static uint8_t clk0_ctl = 0x4D;   // CLK0 control: MS0 integer (0x4D) or fractional (0x0D)
static void ref_plan(void)
{
    bool h3 = ref_hz == 30e6 || ref_hz == 20e6;   // integer PLL A, steering in MS0
    PLLA_HZ = h3 ? 840000000.0 : 832000000.0;
    CLK2_DIV = h3 ? 84.0 : 80.0;
    clk0_ctl = h3 ? 0x0D : 0x4D;
}
#define FLL_LOCK_PPM 0.05
#define HIST 12                // window estimates kept for the frequency/drift fit
#define HIST_TAU_S 900.0       // their weight decays with this time constant
#define SLEW_PPB_S 0.3         // locked: the output moves at most this fast (ppb per second)
#define STEER_MIN 0.02e-9      // smallest PLL change worth an I2C write

static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t si;
// Core2021-HF (LR2021) on SPI2. Held in reset until "lr" / the receiver / a transmitter opens it.
#define LR_NSS 24     // USB-Serial-JTAG D- pad, used as GPIO
#define LR_BUSY 25    // USB-Serial-JTAG D+ pad, used as GPIO
#define LR_RESET 26
#define LR_IRQ 27     // Core2021 DIO11
static spi_device_handle_t lr;
// The receiver's device (board_lr_add_device). Both use LR_NSS: while a second
// device on the same CS pin exists, the first one gets no chip select any more
// and reads zeros. So only one of the two exists at a time.
static spi_device_handle_t *lr_owner;
static unsigned si_lost, si_restores;   // Si5351 settings lost (supply dip) and written again
static board_gps_t gps = {.utc = "--:--:--", .locator = "------", .clock_state = "fail"};
static int64_t last_gga_us, last_rmc_us, last_nmea_us, lost_start_us, last_si_us;
static bool rmc_valid, ever_ready;
static char nmea[128];
static size_t nmea_len;

// CFG-TP5: 1 PPS (100 ms pulse) while GPS-locked, no pulse otherwise.
// Only the rising edge is GPS-exact; the pulse length is not (measured
// 0.3-0.4 % short and wandering with a 4 s pulse), so it is never used.
static const uint8_t tp_pps[] = {
    0xB5,0x62,0x06,0x31,0x20,0x00,0x00,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x40,0x42,
    0x0F,0x00,0x40,0x42,0x0F,0x00,0x00,0x00,0x00,0x00,0xA0,0x86,0x01,0x00,0x00,0x00,
    0x00,0x00,0x77,0x00,0x00,0x00,0x18,0x3E
};

static pcnt_unit_handle_t cnt;
static double plla_mult;   // currently programmed a+b/c
// Effective CLK0 multiplier: the reference times this gives PLLA_HZ-equivalent
// output, i.e. CLK0 = ref * out_mult * 32 MHz / PLLA_HZ. The GPS correction
// steers this. gpsref 10/25: it is the PLL A multiplier itself. gpsref 30:
// PLL A stays at exactly 28 (integer, the calm state the LR2021 calibration
// needs) and the correction goes into the fractional MS0 divider instead.
static double out_mult;
#define MS0_NOM 26.25          // gpsref 30: 840 MHz / 32 MHz
#define STEER_MS0 (ref_hz == 30e6 || ref_hz == 20e6)
static bool clk0_on;       // CLK0 32 MHz for the LR2021 (NVS gpsdo/clk0)
static bool clk4_on;       // CLK4 52 MHz for the SX1280 (NVS gpsdo/clk4)
// Written by the PPS interrupt: counter value and time at each rising edge.
static volatile uint32_t pps_seq;
static volatile int pps_count;
static volatile int64_t pps_us;
static struct {
    bool locked, have_prev, have_start;
    uint32_t seq;
    int prev_count, start_count;
    int64_t prev_us, last_pps_us;
    double err_ppm, xtal_hz, last_delta, jit_min, jit_max;
    double mult_sum;         // sum of the PLL multiplier over the window seconds (counter)
    double out_sum;          // sum of out_mult over the window seconds (CLK0 error)
    double drift;            // crystal drift estimate, Hz (at 25 MHz) per second
    int64_t xtal_us;         // time the xtal_hz estimate refers to (window centre)
    int64_t start_us;
    int64_t saved_us;        // last time xtal_hz was written to NVS
    bool hold;               // holdover active (PPS missing, still trusted)
    unsigned hold_s;         // allowed holdover after the last PPS, seconds
    int secs, need, jit_n;
    unsigned bad, corrections;
    // Window points: counts since the window start and the summed PLL
    // multiplier up to each PPS edge. A late PPS snapshot shifts one point
    // only; the line fit drops it instead of letting it steer the PLL.
    uint32_t pt_cnt[WIN_MAX + 1];
    double pt_m[WIN_MAX + 1];
    int64_t warm_us;         // OCXO: since when the drift has been small
    unsigned rejected;
    // Recent window estimates (centre time, crystal Hz, seconds). A weighted
    // line through them gives frequency and drift; one noisy window moves
    // the result only a little (single windows jumped the output by ~0.01 ppm).
    struct { int64_t t; double x, w; } h[HIST];
    int hn, resets;
    bool enabled;            // GPS discipline (NVS gpsdo/en)
} fll = {.need = 4, .hold_s = 60, .enabled = true};
static bool (*flash_busy)(void);
void board_flash_guard(bool (*busy)(void)) { flash_busy = busy; }
bool board_flash_ok(void) { return !(flash_busy && flash_busy()); }

#define GPSDO_NVS "gpsdo"
#define HOLD_MAX_S 3600

static void mult_init(double x)
{
    out_mult = PLLA_HZ / x;
    plla_mult = STEER_MS0 ? PLLA_HZ / ref_hz : out_mult;   // exactly 28 (30 MHz) or 42 (20 MHz)
}

static void xtal_key(char *k, unsigned mhz) { snprintf(k, 8, "x%u", mhz); }

// Last learned frequency of an oscillator (0: none). A cold crystal can be
// tens of ppm off; starting from it shortens the first lock considerably.
static double xtal_learned(unsigned mhz)
{
    nvs_handle_t h;
    double x = 0;
    size_t n = sizeof(x);
    char k[8];
    xtal_key(k, mhz);
    if (nvs_open(GPSDO_NVS, NVS_READONLY, &h) != ESP_OK) return 0;
    if (nvs_get_blob(h, k, &x, &n) != ESP_OK || n != sizeof(x) || fabs(x / (mhz * 1e6) - 1.0) >= 200e-6) x = 0;
    nvs_close(h);
    return x;
}

static void gpsdo_load(void)
{
    nvs_handle_t h;
    ref_plan();
    mult_init(ref_hz);
    if (nvs_open(GPSDO_NVS, NVS_READWRITE, &h) != ESP_OK) return;
    uint8_t ref;
    if (nvs_get_u8(h, "ref", &ref) == ESP_OK && (ref == 10 || ref == 20 || ref == 25 || ref == 30)) {
        ref_cfg = ref;
        ref_hz = ref * 1e6;
        ref_plan();
        mult_init(ref_hz);
    }
    double x = 0;
    size_t n = sizeof(x);
    char k[8];
    xtal_key(k, ref_cfg);
    if (nvs_get_blob(h, "xtal", &x, &n) == ESP_OK && n == sizeof(x)) {   // old key: the stored reference
        nvs_set_blob(h, k, &x, sizeof(x));
        nvs_erase_key(h, "xtal");
        nvs_commit(h);
    }
    uint8_t fb;
    if (nvs_get_u8(h, "fb", &fb) == ESP_OK) fb_en = fb != 0;
    x = 0; n = sizeof(x);
    if (nvs_get_blob(h, k, &x, &n) == ESP_OK && n == sizeof(x) &&
        fabs(x / XTAL_HZ - 1.0) < 200e-6) {
        mult_init(x);
        fll.xtal_hz = x;
    }
    uint8_t disc;
    if (nvs_get_u8(h, "en", &disc) == ESP_OK) fll.enabled = disc != 0;
    uint16_t hold;
    if (nvs_get_u16(h, "hold", &hold) == ESP_OK && hold <= HOLD_MAX_S) fll.hold_s = hold;
    uint8_t c0;
    if (nvs_get_u8(h, "clk0", &c0) == ESP_OK) clk0_on = c0 != 0;
    if (nvs_get_u8(h, "clk4", &c0) == ESP_OK) clk4_on = c0 != 0;
    nvs_close(h);
}

static void gpsdo_save_xtal(double x)
{
    nvs_handle_t h;
    if (nvs_open(GPSDO_NVS, NVS_READWRITE, &h) != ESP_OK) return;
    char k[8];
    xtal_key(k, board_gpsdo_ref());
    nvs_set_blob(h, k, &x, sizeof(x));
    nvs_commit(h);
    nvs_close(h);
}

// Reference of PLL A (25 MHz TCXO at XA, 30/10 MHz OCXO at CLKIN). Stored and
// switched at run time (board_poll); ends a running fallback.
bool board_gpsdo_set_ref(unsigned mhz)
{
    if (mhz != 10 && mhz != 20 && mhz != 25 && mhz != 30) return false;
    nvs_handle_t h;
    if (nvs_open(GPSDO_NVS, NVS_READWRITE, &h) != ESP_OK) return false;
    nvs_erase_key(h, "tc");
    nvs_erase_key(h, "tc_en");
    bool ok = nvs_set_u8(h, "ref", (uint8_t)mhz) == ESP_OK &&
              (mhz == 25 || nvs_set_u8(h, "ocx", (uint8_t)mhz) == ESP_OK) && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    if (ok) ref_req = mhz;
    return ok;
}

unsigned board_gpsdo_ref(void) { return (unsigned)(ref_hz / 1e6 + 0.5); }
unsigned board_gpsdo_ref_cfg(void) { return ref_cfg; }
// OCXO path last chosen (gpsref 20/30/10; "gpsref ocxo" uses it), default 30
unsigned board_gpsdo_ocxo_ref(void)
{
    nvs_handle_t h;
    uint8_t v = 30;
    if (nvs_open(GPSDO_NVS, NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "ocx", &v); nvs_close(h); }
    return v == 10 || v == 20 || v == 30 ? v : 30;
}
bool board_gpsdo_fallback(void) { return fb_active; }
bool board_gpsdo_fallback_enabled(void) { return fb_en; }
unsigned board_gpsdo_ref_epoch(void) { return ref_epoch; }
unsigned board_si_restores(void) { return si_restores; }
static volatile bool si_again;
void board_si_rewrite(void) { si_again = true; }
bool board_gpsdo_ref_pending(void) { return ref_req != 0; }

bool board_gpsdo_set_fallback(bool on)
{
    if (!board_flash_ok()) return false;
    nvs_handle_t h;
    if (nvs_open(GPSDO_NVS, NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = nvs_set_u8(h, "fb", on) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    if (ok) fb_en = on;
    return ok;
}

bool board_gpsdo_set_hold(unsigned seconds)
{
    if (seconds > HOLD_MAX_S || !board_flash_ok()) return false;
    nvs_handle_t h;
    if (nvs_open(GPSDO_NVS, NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = nvs_set_u16(h, "hold", (uint16_t)seconds) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    if (ok) fll.hold_s = seconds;
    return ok;
}

unsigned board_gpsdo_hold(void) { return fll.hold_s; }

bool board_gpsdo_set_enabled(bool on)
{
    if (!board_flash_ok()) return false;
    nvs_handle_t h;
    if (nvs_open(GPSDO_NVS, NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = nvs_set_u8(h, "en", on ? 1 : 0) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    if (ok) fll.enabled = on;
    return ok;
}
bool board_gpsdo_enabled(void) { return fll.enabled; }
static unsigned si_bad_reads;
static const uint8_t stationary[] = {
    0xB5,0x62,0x06,0x24,0x24,0x00,0xFF,0xFF,0x02,0x03,0x00,0x00,0x00,0x00,0x10,0x27,
    0x00,0x00,0x05,0x00,0xFA,0x00,0xFA,0x00,0x64,0x00,0x2C,0x01,0x00,0x3C,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x4E,0x60
};

i2c_master_bus_handle_t board_i2c_bus(void) { return i2c_bus; }

static bool si_write(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {reg, value};
    return si && i2c_master_transmit(si, data, sizeof(data), 100) == ESP_OK;
}

static bool si_block(uint8_t reg, const uint8_t *data, size_t count)
{
    if (!si || count > 8) return false;
    uint8_t bytes[9] = {reg};
    memcpy(bytes + 1, data, count);
    return i2c_master_transmit(si, bytes, count + 1, 100) == ESP_OK;
}

bool board_si_write(uint8_t reg, uint8_t value)
{
    return si_write(reg, value);
}

bool board_si_read(uint8_t reg, uint8_t *value)
{
    return si && i2c_master_transmit_receive(si, &reg, 1, value, 1, 100) == ESP_OK;
}

// Best rational approximation n/d of x in [0,1) with d <= maxd.
static void frac_approx(double x, uint32_t maxd, uint32_t *n, uint32_t *d)
{
    uint64_t p0 = 0, q0 = 1, p1 = 1, q1 = 0;
    double y = x;
    for (int i = 0; i < 40; i++) {
        double fa = floor(y);
        uint64_t ai = (uint64_t)fa;
        uint64_t q2 = q0 + ai * q1;
        if (q2 > maxd) break;
        uint64_t p2 = p0 + ai * p1;
        p0 = p1; q0 = q1; p1 = p2; q1 = q2;
        if (y - fa < 1e-15) break;
        y = 1.0 / (y - fa);
    }
    if (q1 == 0) { *n = 0; *d = 1; return; }
    uint64_t k = (maxd - q0) / q1;
    double c1 = (double)(p0 + k * p1) / (q0 + k * q1), c2 = (double)p1 / q1;
    if (fabs(c1 - x) < fabs(c2 - x)) { *n = p0 + k * p1; *d = q0 + k * q1; }
    else { *n = p1; *d = q1; }
}

// Programs PLL A = XTAL * mult. The fraction b/c is the best approximation
// with c < 2^20, so the PLL lands within ~1e-12 of the wanted value (a fixed
// c would only give 0.027 ppm steps). Rewriting the PLL registers without a
// PLL reset moves the frequency smoothly; the GPS correction relies on it.
static bool si_set_plla(double mult)
{
    uint32_t a = (uint32_t)mult, b, c;
    frac_approx(mult - a, 1048575, &b, &c);
    if (b >= c) { a++; b = 0; c = 1; }
    uint32_t f = (uint32_t)((128ull * b) / c);
    uint32_t p1 = 128 * a + f - 512, p2 = 128 * b - c * f, p3 = c;
    uint8_t r[8] = {(uint8_t)(p3 >> 8), (uint8_t)p3, (uint8_t)((p1 >> 16) & 3), (uint8_t)(p1 >> 8),
                    (uint8_t)p1, (uint8_t)(((p3 >> 12) & 0xF0) | ((p2 >> 16) & 0x0F)),
                    (uint8_t)(p2 >> 8), (uint8_t)p2};
    if (!si_block(26, r, sizeof(r))) return false;
    plla_mult = a + (double)b / c;
    return true;
}

// gpsref 30: MS0 = div (fractional, MS0_INT clear in CLK0 control 0x0D), no
// R divider. Rewritten on the fly like PLL A; returns false on I2C error.
static bool si_set_ms0(double div, double *actual)
{
    uint32_t a = (uint32_t)div, b, c;
    frac_approx(div - a, 1048575, &b, &c);
    if (b >= c) { a++; b = 0; c = 1; }
    uint32_t f = (uint32_t)((128ull * b) / c);
    uint32_t p1 = 128 * a + f - 512, p2 = 128 * b - c * f, p3 = c;
    uint8_t r[8] = {(uint8_t)(p3 >> 8), (uint8_t)p3, (uint8_t)((p1 >> 16) & 3), (uint8_t)(p1 >> 8),
                    (uint8_t)p1, (uint8_t)(((p3 >> 12) & 0xF0) | ((p2 >> 16) & 0x0F)),
                    (uint8_t)(p2 >> 8), (uint8_t)p2};
    if (!si_block(42, r, sizeof(r))) return false;
    if (actual) *actual = a + (double)b / c;
    return true;
}

// Sets the effective CLK0 multiplier (see out_mult): PLL A, or MS0 for gpsref 30.
static bool steer_set(double m)
{
    if (!STEER_MS0) {
        if (!si_set_plla(m)) return false;
        out_mult = plla_mult;
        return true;
    }
    double d;
    if (!si_set_ms0(plla_mult * MS0_NOM / m, &d)) return false;
    out_mult = plla_mult * MS0_NOM / d;
    return true;
}

// Output enable (reg 3, 0 = on): CLK2 always, CLK0 and CLK4 as set.
static uint8_t si_oe(void)
{
    return (uint8_t)(0xFF & ~0x04 & ~(clk0_on ? 0x01 : 0) & ~(clk4_on ? 0x10 : 0));
}

// CLK4 = 52 MHz for the SX1280 from PLL A: /16 integer on the TCXO (832 MHz, GPS
// correction in PLL A), 840/52 fractional on the OCXO plans (there the GPS
// steering goes to MS0 only, CLK4 carries the raw OCXO error).
#define CLK4_CTL (PLLA_HZ == 832e6 ? 0x4D : 0x0D)
static bool si_set_ms4(void)
{
    double d = PLLA_HZ / 52e6;
    uint32_t a = (uint32_t)d, c = 1048575, b = (uint32_t)llround((d - a) * c);
    if (b >= c) { a++; b = 0; }
    if (!b) c = 1;
    uint32_t f = (uint32_t)((128ull * b) / c);
    uint32_t p1 = 128 * a + f - 512, p2 = 128 * b - c * f, p3 = c;
    const uint8_t r[8] = {(uint8_t)(p3 >> 8), (uint8_t)p3, (uint8_t)((p1 >> 16) & 3), (uint8_t)(p1 >> 8), (uint8_t)p1,
                          (uint8_t)((((p3 >> 16) & 0xF) << 4) | ((p2 >> 16) & 0xF)), (uint8_t)(p2 >> 8), (uint8_t)p2};
    return si_block(74, r, 8);
}

bool board_si_clk4(bool on)
{
    if (!board_flash_ok()) return false;               // also: never take the clock from a running transmitter
    clk4_on = on;
    bool ok = si_set_ms4() && si_write(20, on ? CLK4_CTL : 0x80) && si_write(3, si_oe());
    nvs_handle_t h;
    if (nvs_open(GPSDO_NVS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "clk4", on); nvs_commit(h); nvs_close(h);
    }
    return ok;
}
bool board_si_clk4_on(void) { return clk4_on; }

// CLK0 on/off at run time; the setting is stored and applied at boot.
bool board_si_clk0(bool on)
{
    if (!board_flash_ok()) return false;
    clk0_on = on;
    bool ok = si_write(16, on ? clk0_ctl : 0x80) && si_write(3, si_oe());
    nvs_handle_t h;
    if (nvs_open(GPSDO_NVS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "clk0", on); nvs_commit(h); nvs_close(h);
    }
    return ok;
}
bool board_si_clk0_on(void) { return clk0_on; }

static bool si_configure(void)
{
    // Reference -> PLL A -> CLK2 (counter), CLK0 = 32 MHz (LR2021 XTA, enabled by
    // board_si_clk0); CLK1 powered down. P1 = 128*a + floor(128*b/c) - 512.
    static const uint8_t ms0_26[] = {0x00,0x01,0x00,0x0B,0x00,0x00,0x00,0x00};   // /26 (integer)
    static const uint8_t ms1[] = {0x00,0x01,0x00,0x06,0x00,0x00,0x00,0x00};      // /16
    static const uint8_t ms2_80[] = {0x00,0x01,0x00,0x26,0x00,0x00,0x00,0x00};   // /80
    static const uint8_t ms2_84[] = {0x00,0x01,0x00,0x28,0x00,0x00,0x00,0x00};   // /84
    bool h3 = STEER_MS0;
    return si_write(3, 0xFF) && si_write(16, clk0_on ? clk0_ctl : 0x80) && si_write(18, 0x4D) &&
           si_write(17, 0x80) && si_write(183, OCXO ? 0x52 : 0xD2) &&
           si_write(15, OCXO ? 0x04 : 0x00) &&          // PLL A from CLKIN (OCXO) or XA (TCXO)
           si_set_plla(plla_mult) &&
           (h3 ? steer_set(out_mult) : si_block(42, ms0_26, 8)) &&
           si_block(50, ms1, sizeof(ms1)) && si_block(58, h3 ? ms2_84 : ms2_80, 8) &&
           si_set_ms4() && si_write(20, clk4_on ? CLK4_CTL : 0x80) &&
           si_write(177, 0xA0) && si_write(3, si_oe());
}

static void IRAM_ATTR pps_isr(void *arg)
{
    int c = 0;
    pcnt_unit_get_count(cnt, &c);
    pps_count = c;
    pps_us = esp_timer_get_time();
    pps_seq++;
}

// Steers PLL A to the predicted crystal frequency: the fitted value plus its
// drift (only up to the last PPS: no blind extrapolation in holdover).
// Called right after each PPS, and once a second while the PPS is missing.
// Once locked the output glides: at most SLEW_PPB_S per call (= per second),
// so the frequency stays continuous for FT8 and the like; far off (start,
// new oscillator) it jumps.
static void fll_steer(int64_t now)
{
    if (fll.xtal_hz <= 0 || !fll.enabled) return;
    int64_t te = fll.last_pps_us && now > fll.last_pps_us ? fll.last_pps_us : now;
    double xp = fll.xtal_hz + fll.drift * ((te - fll.xtal_us) / 1e6);
    double m = PLLA_HZ / xp, rel = m / out_mult - 1.0;
    if (fll.locked && fabs(rel) < 0.2e-6) {
        double lim = SLEW_PPB_S * 1e-9;
        if (rel > lim) m = out_mult * (1.0 + lim);
        else if (rel < -lim) m = out_mult * (1.0 - lim);
    }
    if (fabs(m / out_mult - 1.0) > STEER_MIN && steer_set(m)) fll.corrections++;
}

// Weighted line through the recent window estimates: frequency at time t
// and drift (Hz/s). A new estimate far off the line (> 0.2 ppm: other
// oscillator, warm-up jump) restarts the history.
static void fll_fit(int64_t tc, double x, int secs)
{
    if (fll.hn > 0) {
        double pred = fll.xtal_hz + fll.drift * ((tc - fll.xtal_us) / 1e6);
        if (fabs(x / pred - 1.0) > 0.2e-6) { fll.hn = 0; fll.resets++; }
    }
    if (fll.hn == HIST) { memmove(fll.h, fll.h + 1, sizeof(fll.h[0]) * (HIST - 1)); fll.hn--; }
    fll.h[fll.hn].t = tc; fll.h[fll.hn].x = x; fll.h[fll.hn].w = secs; fll.hn++;
    double sw = 0, st = 0, sx = 0, stt = 0, stx = 0;
    for (int i = 0; i < fll.hn; i++) {
        double t = (fll.h[i].t - tc) / 1e6;                  // seconds, <= 0
        double w = fll.h[i].w * exp(t / HIST_TAU_S);
        double xr = fll.h[i].x - x;
        sw += w; st += w * t; sx += w * xr; stt += w * t * t; stx += w * t * xr;
    }
    double var = stt / sw - (st / sw) * (st / sw);
    double span = (tc - fll.h[0].t) / 1e6;
    // Drift only from >= 3 windows over >= 2 min, else the slope is noise.
    double b = fll.hn >= 3 && span >= 120 && var > 0 ? (stx / sw - (st / sw) * (sx / sw)) / var : 0;
    fll.xtal_hz = x + sx / sw - b * (st / sw);              // line value at tc
    fll.drift = b;
    fll.xtal_us = tc;
}

// Least-squares line through the window points; points more than 4 counts
// off the line (late PPS snapshots) are dropped, at most 3 per window.
// Returns the crystal frequency, or 0 if the window is unusable.
static double fit_xtal(int n)
{
    static bool use[WIN_MAX + 1];
    for (int i = 0; i < n; i++) use[i] = true;
    int used = n;
    for (int pass = 0; pass < 4; pass++) {
        double sw = 0, sm = 0, sc = 0, smm = 0, smc = 0;
        for (int i = 0; i < n; i++) if (use[i]) {
            double m = fll.pt_m[i], c = fll.pt_cnt[i];
            sw++; sm += m; sc += c; smm += m * m; smc += m * c;
        }
        double den = sw * smm - sm * sm;
        if (used < 4 || den <= 0) return 0;
        double slope = (sw * smc - sm * sc) / den, c0 = (sc - slope * sm) / sw;
        int worst = -1;
        double wr = 4.0;
        for (int i = 0; i < n; i++) if (use[i]) {
            double r = fabs(fll.pt_cnt[i] - c0 - slope * fll.pt_m[i]);
            if (r > wr) { wr = r; worst = i; }
        }
        if (worst < 0) return slope * CLK2_DIV;
        if (pass == 3) return 0;
        use[worst] = false; used--; fll.rejected++;
    }
    return 0;
}

static void pps_install_task(void *arg)
{
    esp_err_t e = gpio_install_isr_service(ESP_INTR_FLAG_LEVEL3 | ESP_INTR_FLAG_IRAM);
    if ((e == ESP_OK || e == ESP_ERR_INVALID_STATE) &&
        gpio_isr_handler_add(GPS_GATE_GPIO, pps_isr, NULL) == ESP_OK)
        gpio_intr_enable(GPS_GATE_GPIO);
    xTaskNotifyGive((TaskHandle_t)arg);
    vTaskDelete(NULL);
}

// Called every main-loop pass (20 ms). Evaluates each new PPS edge: the
// counter runs continuously, so only the interrupt latency at the window
// ends enters the measurement (~0.1 us / N s).
static void fll_poll(void)
{
    if (!cnt || pps_seq == fll.seq) return;
    uint32_t seq = pps_seq;
    int count = pps_count;
    int64_t t = pps_us;
    if (seq != pps_seq) return;              // edge arrived while reading; next pass
    bool missed = seq - fll.seq != 1;
    fll.seq = seq;
    double expect = PLLA_HZ / CLK2_DIV;     // counts per second at the target
    if (fll.have_prev && !missed && llabs(t - fll.prev_us - 1000000) < 50000) {
        double d = (double)(uint32_t)((uint32_t)count - (uint32_t)fll.prev_count);
        fll.last_delta = d;
        if (fabs(d / expect - 1.0) > 300e-6) { fll.bad++; fll.have_start = false; }
        else {
            fll.last_pps_us = t;
            // Spread of the 1 s counts: shows the interrupt latency jitter.
            double r = d - expect;
            if (!fll.jit_n || r < fll.jit_min) fll.jit_min = r;
            if (!fll.jit_n || r > fll.jit_max) fll.jit_max = r;
            if (++fll.jit_n > 16) { fll.jit_n = 1; fll.jit_min = fll.jit_max = r; }
            fll.secs++;
        }
    } else {
        if (fll.have_prev) fll.bad++;
        fll.have_start = false;
    }
    fll.have_prev = true; fll.prev_count = count; fll.prev_us = t;
    if (!fll.have_start) {
        fll.have_start = true; fll.start_count = count; fll.start_us = t;
        fll.secs = 0; fll.mult_sum = 0; fll.out_sum = 0;
        fll.pt_cnt[0] = 0; fll.pt_m[0] = 0;
        return;
    }
    fll.mult_sum += plla_mult;    // multiplier that was active during this second
    fll.out_sum += out_mult;
    if (fll.secs <= WIN_MAX) {
        fll.pt_cnt[fll.secs] = (uint32_t)count - (uint32_t)fll.start_count;
        fll.pt_m[fll.secs] = fll.mult_sum;
    }
    if (fll.secs >= fll.need) {
        // Crystal frequency: counts = c0 + (x / 88) * summed multiplier,
        // correct even though the multiplier changed every second.
        double x = fit_xtal(fll.secs + 1);
        if (x <= 0) {   // too many bad edges: discard the window
            fll.bad++;
            fll.start_count = count; fll.start_us = t; fll.secs = 0; fll.mult_sum = 0; fll.out_sum = 0;
            fll.pt_cnt[0] = 0; fll.pt_m[0] = 0;
            fll_steer(t);
            return;
        }
        // Residual error of the output over the window (what was transmitted).
        fll.err_ppm = (x * fll.out_sum / fll.secs / PLLA_HZ - 1.0) * 1e6;
        int64_t tc = (fll.start_us + t) / 2;
        fll_fit(tc, x, fll.secs);
        double a = fabs(fll.err_ppm);
        // Hysteresis: lock below 0.05 ppm, drop only above 0.5 ppm.
        if (a < FLL_LOCK_PPM) fll.locked = true;
        else if (a > 0.5) fll.locked = false;
        // Adaptive window: short while the frequency moves (wind, PA heat),
        // long when quiet. Fast drift (> 2 ppb/s) caps it at 8 s.
        double dr = fabs(fll.drift) / ref_hz;   // relative drift per second
        // TCXO: up to 64 s (+-1 count PPS jitter: ~0.02 ppm per 16 s window);
        // the fit over several windows averages further.
        if (!OCXO) fll.need = a > 0.1 ? 4 : (a > 0.03 || dr > 2e-9) ? 8 : (a > 0.015 || dr > 1e-9) ? 16 :
                              (a > 0.008 || dr > 0.5e-9) ? 32 : 64;
        // OCXO: only the PPS jitter limits; long windows average it down
        // (line fit, +-1 count: ~5 ppb at 16 s, ~0.2 ppb at 128 s).
        else fll.need = a > 0.1 ? 4 : a > 0.03 ? 8 : (a > 0.01 || dr > 1e-9) ? 16 :
                        (a > 0.003 || dr > 1e-10) ? 64 : a > 0.001 ? 128 : WIN_MAX;
        // OCXO warm: drift below 0.5 ppb/s for 2 min (oven settled).
        if (!OCXO || dr > 0.5e-9 || isnan(dr)) fll.warm_us = 0;
        else if (!fll.warm_us) fll.warm_us = t;
        // Crystal value every 30 min: survives a power cut (outdoor unit).
        if (fll.locked && fll.need >= 16 && !(flash_busy && flash_busy()) &&
            (!fll.saved_us || t - fll.saved_us > 1800000000LL)) {
            gpsdo_save_xtal(x);
            fll.saved_us = t;
        }
        fll.start_count = count; fll.start_us = t; fll.secs = 0; fll.mult_sum = 0; fll.out_sum = 0;
        fll.pt_cnt[0] = 0; fll.pt_m[0] = 0;
    }
    fll_steer(t);
}

static int hex(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// UTC of the PPS edges: the RMC sentence names the second that began with the last edge. Accepted after 3
// sentences in a row that agree with the seconds counted by esp_timer.
static portMUX_TYPE utc_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t utc_epoch, utc_us;        // second and the esp_timer time of its edge
static int utc_good;
static void utc_from_rmc(const char *t, const char *d, int64_t now)
{
    int64_t edge = pps_us;
    if (strlen(t) < 6 || strlen(d) < 6 || !edge || now - edge < 0 || now - edge > 950000) return;
    for (int i = 0; i < 6; i++) if (t[i] < '0' || t[i] > '9' || d[i] < '0' || d[i] > '9') return;
    #define N2(p) ((p)[0] * 10 + (p)[1] - 11 * '0')
    int y = 2000 + N2(d + 4), m = N2(d + 2), dd = N2(d);
    if (y < 2025 || m < 1 || m > 12) return;              // week roll-over of an old receiver
    int a = y - (m <= 2), era = a / 400, yoe = a - era * 400, doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + dd - 1;
    int64_t days = era * 146097LL + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468;
    int64_t e = days * 86400 + N2(t) * 3600 + N2(t + 2) * 60 + N2(t + 4);
    portENTER_CRITICAL(&utc_lock);
    int64_t err = (edge - utc_us) - (e - utc_epoch) * 1000000;
    utc_good = utc_us && err > -20000 && err < 20000 ? utc_good + 1 : 0;
    utc_epoch = e; utc_us = edge;
    portEXIT_CRITICAL(&utc_lock);
}
// UTC in us since 1970 now, 0 = unknown. Runs on without GPS for an hour (crystal: some 10 ms off by then).
int64_t board_utc_us(void)
{
    portENTER_CRITICAL(&utc_lock);
    int64_t now = esp_timer_get_time(), r = utc_good >= 3 && now - utc_us < 3600000000LL ? utc_epoch * 1000000 + (now - utc_us) : 0;
    portEXIT_CRITICAL(&utc_lock);
    return r;
}

static void locator_from_nmea(const char *lat, const char *ns, const char *lon, const char *ew)
{
    if (strlen(lat) < 4 || strlen(lon) < 5 || !*ns || !*ew) return;
    double la = floor(atof(lat) / 100.0);
    la += (atof(lat) - la * 100.0) / 60.0;
    double lo = floor(atof(lon) / 100.0);
    lo += (atof(lon) - lo * 100.0) / 60.0;
    if (*ns == 'S') la = -la;
    if (*ew == 'W') lo = -lo;
    if (la < -90 || la > 90 || lo < -180 || lo > 180) return;
    lo += 180.0;
    la += 90.0;
    int a = (int)(lo / 20), b = (int)(la / 10);
    int c = (int)(fmod(lo, 20) / 2), d = (int)fmod(la, 10);
    int e = (int)(fmod(lo, 2) * 12), f = (int)(fmod(la, 1) * 24);
    snprintf(gps.locator, sizeof(gps.locator), "%c%c%d%d%c%c",
             'A' + a, 'A' + b, c, d, 'a' + e, 'a' + f);
}

static void nmea_parse(void)
{
    char *star = strchr(nmea, '*');
    if (!star || !star[1] || !star[2]) return;
    int hi = hex(star[1]), lo = hex(star[2]);
    if (hi < 0 || lo < 0) return;
    uint8_t check = 0;
    for (char *p = nmea + 1; p < star; p++) check ^= (uint8_t)*p;
    if (check != (uint8_t)((hi << 4) | lo)) return;
    *star = 0;
    char *fields[20] = {0};
    size_t count = 0;
    fields[count++] = nmea + 1;
    for (char *p = nmea + 1; *p && count < 20; p++) {
        if (*p == ',') { *p = 0; fields[count++] = p + 1; }
    }
    if (strlen(fields[0]) != 5) return;
    int64_t now = esp_timer_get_time();
    last_nmea_us = now;
    if (strcmp(fields[0] + 2, "GGA") == 0 && count > 10) {
        gps.fix = atoi(fields[6]) > 0;
        gps.satellites = atoi(fields[7]);
        gps.altitude_m = atoi(fields[9]);
        if (strlen(fields[1]) >= 6)
            snprintf(gps.utc, sizeof(gps.utc), "%.2s:%.2s:%.2s", fields[1], fields[1]+2, fields[1]+4);
        if (gps.fix) locator_from_nmea(fields[2], fields[3], fields[4], fields[5]);
        last_gga_us = now;
    } else if (strcmp(fields[0] + 2, "RMC") == 0 && count > 2) {
        rmc_valid = fields[2][0] == 'A';
        if (rmc_valid && count > 9) utc_from_rmc(fields[1], fields[9], now);
        last_rmc_us = now;
    } else if (strcmp(fields[0] + 2, "GSV") == 0 && count > 3) {
        gps.visible = atoi(fields[3]);
    }
}

static void nmea_feed(uint8_t c)
{
    if (c == '$') nmea_len = 0;
    if (!nmea_len && c != '$') return;
    if (nmea_len >= sizeof(nmea) - 1) { nmea_len = 0; return; }
    nmea[nmea_len++] = c;
    nmea[nmea_len] = 0;
    if (c == '\n') { nmea_parse(); nmea_len = 0; }
}

// Switches PLL A to another reference now: new plan, the loop starts over from
// the oscillator's learned frequency (or nominal), the Si5351 is reprogrammed.
static void ref_apply(unsigned mhz)
{
    ref_hz = mhz * 1e6;
    ref_plan();
    double x = xtal_learned(mhz);
    mult_init(x > 0 ? x : ref_hz);
    fll.xtal_hz = x; fll.drift = 0; fll.xtal_us = esp_timer_get_time();
    fll.locked = fll.hold = false; fll.have_start = fll.have_prev = false; fll.hn = 0; fll.need = 4;
    fll.warm_us = 0; fll.saved_us = 0; fll.err_ppm = 0; fll.last_pps_us = 0;
    si_bad_reads = 0;
    if (si) si_configure();
    ref_epoch++;
}

void board_poll(void)
{
    uint8_t data[128];
    int n;
    while ((n = uart_read_bytes(GPS_UART, data, sizeof(data), 0)) > 0)
        for (int i = 0; i < n; i++) nmea_feed(data[i]);
    int64_t now = esp_timer_get_time();
    if (now - last_si_us >= 500000) {
        last_si_us = now;
        uint8_t status = 0xFF;
        const char *state;
        if (!board_si_read(0, &status)) state = "fail";
        else if (status & (OCXO ? 0x10 : 0x08)) state = "los";   // LOS_CLKIN / LOS_XTAL
        else if (status & 0x20) state = "lol";
        else if (status & 0x80) state = "wait";
        else state = "ok";
        // Single SYS_INIT/LOL readings occur (~1 in 40) without any real
        // dropout; only three bad reads in a row (1.5 s) count.
        if (!strcmp(state, "ok")) si_bad_reads = 0;
        else si_bad_reads++;
        if (!strcmp(state, "ok") || si_bad_reads >= 3) gps.clock_state = state;
        gps.clock_ok = strcmp(gps.clock_state, "ok") == 0;
        // OCXO signal at CLKIN (LOS_CLKIN is watched whichever input PLL A uses)
        bool clkin = status != 0xFF && !(status & 0x10);
        if (clkin) { clkin_bad_since = 0; if (!clkin_ok_since) clkin_ok_since = now; }
        else { clkin_ok_since = 0; if (!clkin_bad_since) clkin_bad_since = now; }
        // Settings lost (a supply dip puts the Si5351 back to its power-on values,
        // CLK0 off): write them again. Two reads in a row, single I2C glitches happen.
        uint8_t oe = 0, c0 = 0;
        if (status != 0xFF && board_si_read(3, &oe) && board_si_read(16, &c0) &&
            (oe != si_oe() || c0 != (clk0_on ? clk0_ctl : 0x80))) {
            if (++si_lost >= 2) {
                si_lost = 0;
                si_configure();
                si_restores++;
                ref_epoch++;           // the LR2021 lost its clock: restart its session
            }
        } else si_lost = 0;
        if (si_again && status != 0xFF && !sx_tx_active()) { si_again = false; si_configure(); ref_epoch++; }
        unsigned req = ref_req;
        if (req) {
            ref_req = 0;
            ref_cfg = req;
            fb_active = false;
            if (req != board_gpsdo_ref()) ref_apply(req);
        } else if (ref_cfg != 25 && !fb_active && fb_en && clkin_bad_since && now - clkin_bad_since >= 1500000) {
            fb_active = true;                  // OCXO gone: TCXO
            ref_apply(25);
        } else if (fb_active && (!fb_en || (clkin_ok_since && now - clkin_ok_since >= FB_BACK_S * 1000000LL))) {
            fb_active = false;                 // OCXO back (or fallback switched off)
            ref_apply(ref_cfg);
        }
    }
    gps.gps_stale = !last_nmea_us || now - last_nmea_us > 3000000;
    fll_poll();
    static int64_t last_steer_us;
    if (fll.last_pps_us && now - fll.last_pps_us > 1500000 && now - last_steer_us >= 1000000) {
        last_steer_us = now;
        fll_steer(now);
    }
    // The GPS may power up after us or lose its RAM config: repeat the
    // TIMEPULSE setup every 10 s while no gate has arrived recently.
    static int64_t last_tp_us;
    if ((!fll.last_pps_us || now - fll.last_pps_us > 15000000) && now - last_tp_us > 10000000) {
        last_tp_us = now;
        uart_write_bytes(GPS_UART, tp_pps, sizeof(tp_pps));
    }
    // Holdover: after the PPS stops (antenna covered, GPS reset) a locked
    // loop keeps the last correction for hold_s seconds and TX stays
    // allowed; after that, or with hold_s = 0 after 5 s, the lock is gone.
    int64_t gap = fll.last_pps_us ? now - fll.last_pps_us : 0;
    int64_t limit = (int64_t)(fll.hold_s > 5 ? fll.hold_s : 5) * 1000000;
    if (fll.locked && gap > limit) fll.locked = false;
    fll.hold = fll.locked && fll.hold_s > 0 && gap > 3000000;
    gps.fll_locked = fll.locked;
    gps.fll_hold = fll.hold;
    bool warm = !OCXO || (fll.warm_us && now - fll.warm_us > 120000000LL);
    gps.ocxo_cold = !warm;
    bool gps_ok = fll.locked && warm && !fll.hold && gps.fix && gps.satellites >= 3 && rmc_valid &&
                  now - last_gga_us < 5000000 && now - last_rmc_us < 5000000;
    gps.gps_ready = gps.clock_ok && (gps_ok || fll.hold);
    if (gps.gps_ready) { ever_ready = true; lost_start_us = 0; }
    else if (ever_ready && !lost_start_us) lost_start_us = now;
    gps.gps_lost = lost_start_us && now - lost_start_us > 10000000;
}

board_gps_t board_gps(void) { return gps; }

void board_gps_line(char *out, size_t size)
{
    board_gps_t g = board_gps();
    snprintf(out, size, "GPSDO: sig=%s fix=%s sats=%u vis=%u clk1=%s utc=%s loc=%s alt=%dm lost=%u "
             "fll=%s err=%+.4fppm xtal=%.2fHz drift=%+.4fHz/s avg=%ds hold=%us/%us corr=%u bad=%u rej=%u pps=%d d1=%.0f jit=%.0f..%.0f "
             "ref=%uMHz osc=%s fit=%d/%u disc=%s cfg=%uMHz fb=%s\r\n",
             g.gps_stale ? "stale" : g.gps_lost ? "lost" : g.fll_hold ? "hold" : g.gps_ready ? "stable" : "wait",
             g.fix ? "locked" : "wait", g.satellites, g.visible, g.clock_state,
             g.utc, g.locator, g.altitude_m, g.gps_lost ? 1 : 0,
             !fll.enabled ? "free" : fll.hold ? "hold" : fll.locked ? "lock" : fll.last_pps_us ? "track" : "wait", fll.err_ppm,
             fll.xtal_hz, fll.drift, fll.need,
             fll.hold ? (unsigned)((esp_timer_get_time() - fll.last_pps_us) / 1000000) : 0u, fll.hold_s,
             fll.corrections, fll.bad, fll.rejected,
             gpio_get_level(GPS_GATE_GPIO), fll.last_delta, fll.jit_min, fll.jit_max,
             board_gpsdo_ref(), !OCXO ? "xtal" : g.ocxo_cold ? "warmup" : "warm",
             fll.hn, (unsigned)fll.resets,
             fll.enabled ? "on" : "off", ref_cfg, fb_active ? "active" : fb_en ? "on" : "off");
}

static volatile bool pa_ptt_state;
void board_pa_ptt(bool on) { gpio_set_level(PA_PTT_GPIO, on); pa_ptt_state = on; }
bool board_pa_ptt_get(void) { return pa_ptt_state; }

// First thing after a reset (also done by the bootloader hook): a carrier or PTT left over from a crash ends.
void board_tx_off(void)
{
    gpio_set_level(OLD_SX_RESET, 0); gpio_set_level(PA_PTT_GPIO, 0);
    gpio_config_t o = {.pin_bit_mask = (1ULL << OLD_SX_RESET) | (1ULL << PA_PTT_GPIO), .mode = GPIO_MODE_OUTPUT};
    gpio_config(&o);
    gpio_set_level(OLD_SX_RESET, 0); gpio_set_level(PA_PTT_GPIO, 0);
}

bool board_init(void)
{
    // SX1280: in reset until a run (sx_tx.c), TCXO off; PA PTT released.
    gpio_set_level(PA_PTT_GPIO, 0);
    gpio_config_t old = {.pin_bit_mask = (1ULL << OLD_SX_RESET) | (1ULL << OLD_SX_TCXO_EN) | (1ULL << PA_PTT_GPIO),
                         .mode = GPIO_MODE_OUTPUT};
    gpio_config(&old);
    gpio_set_level(OLD_SX_RESET, 0);
    gpio_set_level(OLD_SX_TCXO_EN, 0);
    gpio_set_level(PA_PTT_GPIO, 0);

    i2c_master_bus_config_t bus = {.i2c_port = I2C_NUM_0, .sda_io_num = SI_SDA,
        .scl_io_num = SI_SCL, .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true};
    if (i2c_new_master_bus(&bus, &i2c_bus) != ESP_OK) return false;
    for (uint8_t addr = SI_ADDR_FIRST; addr <= 0x63; addr++) {
        if (i2c_master_probe(i2c_bus, addr, 100) == ESP_OK) {
            i2c_device_config_t dev = {.dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = addr, .scl_speed_hz = 100000};
            if (i2c_master_bus_add_device(i2c_bus, &dev, &si) == ESP_OK) break;
        }
    }
    gpsdo_load();
    if (si) si_configure();

    uart_config_t gps_uart = {.baud_rate = 9600, .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE};
    if (uart_param_config(GPS_UART, &gps_uart) != ESP_OK ||
        uart_set_pin(GPS_UART, 5, 4, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK ||
        uart_driver_install(GPS_UART, 2048, 0, 0, NULL, 0) != ESP_OK) return false;
    uart_write_bytes(GPS_UART, tp_pps, sizeof(tp_pps));

    // PPS input from GPS TIMEPULSE, counter input from SI5351 CLK2.
    gpio_config_t gate = {.pin_bit_mask = 1ULL << GPS_GATE_GPIO, .mode = GPIO_MODE_INPUT,
                          .pull_down_en = GPIO_PULLDOWN_ENABLE};
    gpio_config(&gate);
    pcnt_unit_config_t uc = {.low_limit = -30000, .high_limit = 30000, .flags.accum_count = 1};
    pcnt_chan_config_t cc = {.edge_gpio_num = CNT_GPIO, .level_gpio_num = -1};
    pcnt_channel_handle_t ch = NULL;
    if (pcnt_new_unit(&uc, &cnt) == ESP_OK && pcnt_new_channel(cnt, &cc, &ch) == ESP_OK &&
        pcnt_channel_set_edge_action(ch, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD) == ESP_OK &&
        pcnt_unit_add_watch_point(cnt, 30000) == ESP_OK && pcnt_unit_add_watch_point(cnt, -30000) == ESP_OK &&
        pcnt_unit_enable(cnt) == ESP_OK && pcnt_unit_clear_count(cnt) == ESP_OK &&
        pcnt_unit_start(cnt) == ESP_OK) {
        gpio_set_intr_type(GPS_GATE_GPIO, GPIO_INTR_POSEDGE);
        // The PPS interrupt lives on core 1, away from Ethernet/lwIP (core 0):
        // over Ethernet, core-0 critical sections delayed it by up to 5 us
        // (= 50 counts). IRAM-resident, so flash/cache activity cannot delay it.
        TaskHandle_t me = xTaskGetCurrentTaskHandle();
        xTaskCreatePinnedToCore(pps_install_task, "pps_inst", 3072, me, 10, NULL, 1);
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
    } else cnt = NULL;
    uart_write_bytes(GPS_UART, stationary, sizeof(stationary));

    spi_bus_config_t spi_bus = {.mosi_io_num = BUS_MOSI, .miso_io_num = BUS_MISO,
        .sclk_io_num = BUS_SCK, .quadwp_io_num = -1, .quadhd_io_num = -1};
    if (spi_bus_initialize(BUS_SPI, &spi_bus, SPI_DMA_DISABLED) != ESP_OK) return false;

    // LR2021: reset low (chip silent). BUSY pulled UP: an undriven line must read
    // "busy", otherwise a just-reset chip looks ready before it drives BUSY.
    gpio_config_t lr_rst = {.pin_bit_mask = 1ULL << LR_RESET, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&lr_rst);
    gpio_set_level(LR_RESET, 0);
    gpio_config_t lr_busy = {.pin_bit_mask = 1ULL << LR_BUSY, .mode = GPIO_MODE_INPUT,
                             .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&lr_busy);
    gpio_config_t lr_irq = {.pin_bit_mask = 1ULL << LR_IRQ, .mode = GPIO_MODE_INPUT,
                            .pull_down_en = GPIO_PULLDOWN_ENABLE};
    gpio_config(&lr_irq);
    spi_device_interface_config_t lr_dev = {.clock_speed_hz = 1000000, .mode = 0,
        .spics_io_num = LR_NSS, .queue_size = 1};
    if (spi_bus_add_device(BUS_SPI, &lr_dev, &lr) != ESP_OK) lr = NULL;
    return true;
}

// ---- LR2021 (Core2021-HF): first contact only, no RF ----
static int busy_wait_driven_low_pin(int pin, int ms);
static bool lr_wait_idle(int timeout_us)
{
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(LR_BUSY)) {
        if (esp_timer_get_time() - start > timeout_us) return false;
        taskYIELD();
    }
    return true;
}

static bool lr_xfer(const uint8_t *tx, uint8_t *rx, size_t n)
{
    if (!lr || n > 16 || !lr_wait_idle(100000)) return false;
    uint8_t zero[16] = {0};
    spi_transaction_t t = {.length = n * 8, .tx_buffer = tx ? tx : zero, .rx_buffer = rx};
    return spi_device_polling_transmit(lr, &t) == ESP_OK;
}

// Read command: opcode frame, wait for BUSY low, then clock out Stat + n data bytes.
static bool lr_read(uint16_t op, uint8_t *stat_and_data, size_t n)
{
    uint8_t cmd[2] = {op >> 8, op & 0xFF}, st[2];
    return lr_xfer(cmd, st, 2) && lr_xfer(NULL, stat_and_data, n + 2);
}

static const char *lr_cmd_status(unsigned c)
{
    static const char *const s[] = {"FAIL", "PERR", "OK", "DAT"};
    return c < 4 ? s[c] : "?";
}

static const char *lr_mode(unsigned m)
{
    static const char *const s[] = {"SLEEP", "STDBY_RC", "STDBY_XOSC", "FS", "RX", "TX"};
    return m < 6 ? s[m] : "?";
}


// Pin check: is something driving the line? Read it with pull-down and with pull-up.
static const char *lr_probe(int gpio)
{
    gpio_set_pull_mode(gpio, GPIO_PULLDOWN_ONLY); esp_rom_delay_us(200);
    int lo = gpio_get_level(gpio);
    gpio_set_pull_mode(gpio, GPIO_PULLUP_ONLY); esp_rom_delay_us(200);
    int hi = gpio_get_level(gpio);
    gpio_set_pull_mode(gpio, gpio == LR_BUSY ? GPIO_PULLUP_ONLY : GPIO_PULLDOWN_ONLY);
    return lo == hi ? (lo ? "driven-HIGH" : "driven-LOW") : "open";
}

void board_lr_pins(char *out, size_t size)
{
    gpio_set_level(LR_RESET, 0); vTaskDelay(pdMS_TO_TICKS(5));
    const char *b_rst = lr_probe(LR_BUSY), *i_rst = lr_probe(LR_IRQ);
    gpio_set_level(LR_RESET, 1); vTaskDelay(pdMS_TO_TICKS(50));
    const char *b_run = lr_probe(LR_BUSY), *i_run = lr_probe(LR_IRQ);
    const char *miso = lr_probe(BUS_MISO);   // chip deselected: nobody should drive it
    gpio_set_pull_mode(BUS_MISO, GPIO_FLOATING);
    snprintf(out, size, "PINS: LR busy(GPIO%d) in_reset=%s running=%s | LR irq(GPIO%d) in_reset=%s running=%s | "
             "MISO(GPIO%d) idle=%s\r\n", LR_BUSY, b_rst, b_run, LR_IRQ, i_rst, i_run, BUS_MISO, miso);
}

// The receiver gives its device up: it opens the radio again at the next start.
static void lr_release_owner(void)
{
    if (lr_owner && *lr_owner) { spi_bus_remove_device(*lr_owner); *lr_owner = NULL; }
    lr_owner = NULL;
}

// Diagnostic device at khz (0: the speed used last).
static spi_device_handle_t lr_dev_at(int khz)
{
    static int cur_khz = 1000;
    if (khz <= 0) khz = cur_khz;
    lr_release_owner();
    if (lr && khz == cur_khz) return lr;
    if (lr) spi_bus_remove_device(lr);
    spi_device_interface_config_t d = {.clock_speed_hz = khz * 1000, .mode = 0,
        .spics_io_num = LR_NSS, .queue_size = 1};
    lr = spi_bus_add_device(BUS_SPI, &d, &lr) == ESP_OK ? lr : NULL;
    cur_khz = khz;
    return lr;
}

void board_lr_info_ex(char *out, size_t size, int khz)
{
    lr_dev_at(khz);
    board_lr_info(out, size);
    size_t n = strlen(out);
    if (n >= 2) snprintf(out + n - 2, size - n + 2, " [%d kHz]\r\n", khz);
}

void board_lr_info(char *out, size_t size)
{
    if (!lr_dev_at(0)) { snprintf(out, size, "LR2021: SPI device missing\r\n"); return; }
    gpio_set_level(LR_RESET, 0);
    vTaskDelay(pdMS_TO_TICKS(2));
    gpio_set_level(LR_RESET, 1);
    // BUSY has a pull-down, so "0" alone does not mean ready: wait until the
    // LR2021 actively drives it low (about 20 ms after reset).
    int busy_after_reset = busy_wait_driven_low_pin(LR_BUSY, 500);
    bool idle = busy_after_reset >= 0;
    uint8_t st[6] = {0}, ver[4] = {0}, err[4] = {0};
    uint8_t get_status[6] = {0x01, 0x00, 0, 0, 0, 0};
    bool ok_st = idle && lr_xfer(get_status, st, 6);
    bool ok_ver = ok_st && lr_read(0x0101, ver, 2);
    bool ok_err = ok_ver && lr_read(0x0110, err, 2);
    unsigned stat = (st[0] << 8) | st[1];
    bool bus_dead = (st[0] == 0x00 && st[1] == 0x00) || (st[0] == 0xFF && st[1] == 0xFF);
    snprintf(out, size,
             "LR2021: ready_after=%dms idle=%d irq=%d raw_stat=%02X%02X irq_stat=%02X%02X%02X%02X "
             "cmd=%s reset_src=%u mode=%s | ver_raw=%02X%02X%02X%02X fw=%u.%u%s | errors=0x%04X%s%s\r\n",
             busy_after_reset, idle, gpio_get_level(LR_IRQ), st[0], st[1], st[2], st[3], st[4], st[5],
             lr_cmd_status((stat >> 9) & 7), (stat >> 4) & 0xF, lr_mode(stat & 7),
             ver[0], ver[1], ver[2], ver[3], ver[2], ver[3],
             (ver[2] == 0x01 && ver[3] == 0x18) ? " (LR2021, as lr2021-sdr)" : " (UNEXPECTED)",
             (err[2] << 8) | err[3], ok_err ? "" : " (read failed)",
             bus_dead || !ok_st ? " -- no chip answering: check wiring/3V3" : "");
}

// External 32 MHz check (TCXO mode, datasheet 6.11.3): reset, ClearErrors,
// SetTcxoMode(tune, start ticks), SetStandby(XOSC). The chip only reaches
// STDBY_XOSC without HF_XOSC_START (error bit 0) when it sees the clock at XTA.
void board_lr_tcxo_test(char *out, size_t size, uint32_t ticks, uint8_t tune)
{
    if (!lr_dev_at(0)) { snprintf(out, size, "LRTCXO: SPI device missing\r\n"); return; }
    gpio_set_level(LR_RESET, 0); vTaskDelay(pdMS_TO_TICKS(2)); gpio_set_level(LR_RESET, 1);
    int ready = busy_wait_driven_low_pin(LR_BUSY, 500);
    uint8_t e0[4] = {0}, e1[4] = {0}, e2[4] = {0}, st[6] = {0};
    uint8_t clr[2] = {0x01, 0x11};
    uint8_t tcxo[7] = {0x01, 0x20, tune, (uint8_t)(ticks >> 24), (uint8_t)(ticks >> 16), (uint8_t)(ticks >> 8), (uint8_t)ticks};
    uint8_t sb[3] = {0x01, 0x28, 0x01};
    uint8_t gs[6] = {0x01, 0x00, 0, 0, 0, 0};
    bool ok = ready >= 0 && lr_read(0x0110, e0, 2) && lr_xfer(clr, NULL, 2) &&
              lr_xfer(tcxo, NULL, sizeof(tcxo)) && lr_wait_idle(200000) && lr_read(0x0110, e1, 2) &&
              lr_xfer(sb, NULL, sizeof(sb));
    int64_t t0 = esp_timer_get_time();
    bool idle = ok && lr_wait_idle(200000);
    int wait_us = (int)(esp_timer_get_time() - t0);
    ok = idle && lr_xfer(gs, st, 6) && lr_read(0x0110, e2, 2);
    unsigned stat = (st[0] << 8) | st[1];
    unsigned err = (e2[2] << 8) | e2[3];
    // the library's next steps (lr2021_iq_setup): LDO, fallback RC, Calibrate 0x6F
    uint8_t ldo[3] = {0x01, 0x21, 0x00}, fb[3] = {0x02, 0x06, 0x01}, cal[3] = {0x01, 0x22, 0x6F}, e3[4] = {0}, st2[6] = {0}, st3[6] = {0}, st4[6] = {0};
    bool ok2 = ok && lr_xfer(ldo, NULL, 3) && lr_xfer(gs, st2, 6) && lr_xfer(fb, NULL, 3) && lr_xfer(gs, st3, 6) &&
               lr_xfer(cal, NULL, 3) && lr_wait_idle(200000) && lr_xfer(gs, st4, 6) && lr_read(0x0110, e3, 2);
    char extra[160];
    snprintf(extra, sizeof(extra), " | LDO %s, fallback %s, Calibrate %s mode=%s errors=0x%04X%s",
             lr_cmd_status(((st2[0] << 8 | st2[1]) >> 9) & 7), lr_cmd_status(((st3[0] << 8 | st3[1]) >> 9) & 7),
             lr_cmd_status(((st4[0] << 8 | st4[1]) >> 9) & 7), lr_mode((st4[0] << 8 | st4[1]) & 7),
             (e3[2] << 8) | e3[3], ok2 ? "" : " (steps failed)");
    snprintf(out, size, "LRTCXO: ticks=%lu tune=%u ok=%d after_reset_err=0x%04X after_tcxo_err=0x%04X "
             "standby_xosc: busy %d us, stat=%04X cmd=%s mode=%s errors=0x%04X -> %s\r\n",
             (unsigned long)ticks, tune, ok, (e0[2] << 8) | e0[3], (e1[2] << 8) | e1[3], wait_us, stat,
             lr_cmd_status((stat >> 9) & 7), lr_mode(stat & 7), err,
             !ok ? "SPI/BUSY failure" : (err & 1) ? "NO CLOCK SEEN at XTA (HF_XOSC_START)" :
             (stat & 7) == 2 ? "EXTERNAL CLOCK OK" : "unclear");
    size_t l = strlen(out);
    if (l >= 2 && l + strlen(extra) + 3 < size) { out[l - 2] = 0; strcat(out, extra); strcat(out, "\r\n"); }
}

// Exactly the library's order (lr2021_iq_setup): reset, standby RC, ClearErrors,
// SetTcxoMode, LDO, fallback RC, Calibrate 0x6F; status after each command.
void board_lr_tcxo_lib(char *out, size_t size, uint32_t ticks, uint8_t calmask, uint8_t tune)
{
    if (!lr_dev_at(0)) { snprintf(out, size, "LRLIB: SPI device missing\r\n"); return; }
    gpio_set_level(LR_RESET, 0); vTaskDelay(pdMS_TO_TICKS(2)); gpio_set_level(LR_RESET, 1);
    int ready = busy_wait_driven_low_pin(LR_BUSY, 500);
    uint8_t gs[6] = {0x01, 0x00, 0, 0, 0, 0};
    struct { const char *n; uint8_t c[7]; size_t len; } steps[] = {
        {"stbyRC", {0x01, 0x28, 0x00}, 3},
        {"clrErr", {0x01, 0x11}, 2},
        {"tcxo", {0x01, 0x20, tune, (uint8_t)(ticks >> 24), (uint8_t)(ticks >> 16), (uint8_t)(ticks >> 8), (uint8_t)ticks}, 7},
        {"ldo", {0x01, 0x21, 0x00}, 3},
        {"fallb", {0x02, 0x06, 0x01}, 3},
        {"calib", {0x01, 0x22, calmask}, 3},
    };
    int n = snprintf(out, size, "LRLIB: ready=%d", ready);
    for (size_t i = 0; i < sizeof(steps) / sizeof(steps[0]) && n < (int)size - 40; i++) {
        uint8_t st[6] = {0}, er[4] = {0};
        bool ok = lr_xfer(steps[i].c, NULL, steps[i].len) && lr_wait_idle(300000) && lr_xfer(gs, st, 6) && lr_read(0x0110, er, 2);
        unsigned s = st[0] << 8 | st[1];
        n += snprintf(out + n, size - n, " %s:%s/%s/0x%04X", steps[i].n, ok ? lr_cmd_status((s >> 9) & 7) : "IO",
                      lr_mode(s & 7), er[2] << 8 | er[3]);
    }
    snprintf(out + n, size - n, "\r\n");
}

// Wiring test: SCK, MOSI, NSS and RESET become plain GPIO outputs.
// Only a reboot gives the pins back to SPI.
static const int pintest_pins[] = {BUS_SCK, BUS_MOSI, LR_NSS, LR_RESET};
void board_pintest_level(int level)
{
    for (size_t i = 0; i < sizeof(pintest_pins) / sizeof(pintest_pins[0]); i++) {
        int pin = pintest_pins[i];
        gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT);
        esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false);
        gpio_set_level(pin, level);
    }
}

void board_pintest_inputs(char *out, size_t size)
{
    snprintf(out, size, "PINTEST inputs: LR busy(GPIO%d)=%s MISO(GPIO%d)=%s\r\n",
             LR_BUSY, lr_probe(LR_BUSY), BUS_MISO, lr_probe(BUS_MISO));
}

// Search: which SCK/MOSI assignment and clock make the LR2021 answer GetVersion?
// MISO stays on GPIO22 (input only, no contention). Runs on its own SPI device
// set-up; the bus is re-initialised, so reboot afterwards.
static int busy_wait_driven_low_pin(int pin, int ms)
{
    for (int t = 0; t < ms; t += 5) {
        if (!strcmp(lr_probe(pin), "driven-LOW")) return t;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return -1;
}

static int busy_wait_driven_low(int ms)
{
    for (int t = 0; t < ms; t += 10) {
        if (!strcmp(lr_probe(LR_BUSY), "driven-LOW")) return t;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return -1;
}

void board_lr_scan(void (*say)(const char *))
{
    char line[200];
    lr_release_owner();
    if (lr) spi_bus_remove_device(lr);
    lr = NULL;
    spi_bus_free(BUS_SPI);
    gpio_set_level(LR_RESET, 0); vTaskDelay(pdMS_TO_TICKS(5));
    gpio_set_level(LR_RESET, 1);
    int t = busy_wait_driven_low(3000);
    snprintf(line, sizeof(line), "SCAN: LR busy driven-LOW after %d ms (-1 = never)\r\n", t);
    say(line);
    // All six assignments of SCK/MOSI/MISO to GPIO20/21/22, weakest drive.
    const int combos[6][3] = {{20,21,22},{20,22,21},{21,20,22},{21,22,20},{22,20,21},{22,21,20}};
    const int clocks[] = {200000};
    for (int c = 0; c < 6; c++) for (int k = 0; k < 1; k++) for (int mode = 0; mode < 1; mode++) {
        spi_bus_config_t bus = {.sclk_io_num = combos[c][0], .mosi_io_num = combos[c][1],
            .miso_io_num = combos[c][2], .quadwp_io_num = -1, .quadhd_io_num = -1};
        spi_device_interface_config_t dev = {.clock_speed_hz = clocks[k], .mode = mode,
            .spics_io_num = LR_NSS, .queue_size = 1};
        if (spi_bus_initialize(BUS_SPI, &bus, SPI_DMA_DISABLED) != ESP_OK ||
            spi_bus_add_device(BUS_SPI, &dev, &lr) != ESP_OK) { say("SCAN: SPI init failed\r\n"); return; }
        gpio_set_drive_capability(combos[c][0], GPIO_DRIVE_CAP_0);
        gpio_set_drive_capability(combos[c][1], GPIO_DRIVE_CAP_0);
        uint8_t st[6] = {0}, ver[4] = {0}, gs[6] = {0x01, 0x00, 0, 0, 0, 0};
        bool ok = lr_xfer(gs, st, 6) && lr_read(0x0101, ver, 2);
        snprintf(line, sizeof(line), "SCAN: SCK=GPIO%d MOSI=GPIO%d MISO=GPIO%d %d kHz mode %d: %s stat=%02X%02X ver=%02X%02X%02X%02X%s\r\n",
                 combos[c][0], combos[c][1], combos[c][2], clocks[k] / 1000, mode, ok ? "xfer" : "busy-timeout",
                 st[0], st[1], ver[0], ver[1], ver[2], ver[3],
                 (ver[2] == 0x01 && ver[3] == 0x18) ? "  <== LR2021 1.24 FOUND" : "");
        say(line);
        spi_bus_remove_device(lr); lr = NULL; spi_bus_free(BUS_SPI);
        gpio_set_level(LR_RESET, 0); vTaskDelay(pdMS_TO_TICKS(5));
        gpio_set_level(LR_RESET, 1); busy_wait_driven_low(3000);
    }
    say("SCAN done - reboot to restore normal operation\r\n");
}

// Wiring cross-check after moving the SX1280 to its own bus: try the LR2021 and the SX1280
// with every mix of the old (20/21/22, NSS 23) and new (6/3/48, NSS 45) SPI pins. Shows
// which pin each wire really reaches. The caller frees SPI3 first; reboot afterwards.
void board_xscan(void (*say)(const char *))
{
    char line[200];
    const int SXR = OLD_SX_RESET;          // SX1280 NRESET
    lr_release_owner();
    if (lr) spi_bus_remove_device(lr);
    lr = NULL;
    spi_bus_free(BUS_SPI);
    const int cs_pins[] = {LR_NSS, 45};                 // GPIO23 is the PA PTT now: never touched here
    for (int i = 0; i < 2; i++) {
        gpio_reset_pin(cs_pins[i]);
        gpio_set_direction(cs_pins[i], GPIO_MODE_OUTPUT);
        gpio_set_level(cs_pins[i], 1);
    }
    // LR2021 (NSS 24)
    const int lsck[] = {20}, lmosi[] = {21, 3, 6, 48, 45}, lmiso[] = {22};
    for (int a = 0; a < 1; a++) for (int b = 0; b < 5; b++) for (int c = 0; c < 1; c++) {
        gpio_set_level(LR_RESET, 0); vTaskDelay(pdMS_TO_TICKS(5));
        gpio_set_level(LR_RESET, 1); busy_wait_driven_low(500);
        spi_bus_config_t bus = {.sclk_io_num = lsck[a], .mosi_io_num = lmosi[b], .miso_io_num = lmiso[c],
                                .quadwp_io_num = -1, .quadhd_io_num = -1};
        spi_device_interface_config_t d = {.clock_speed_hz = 1000000, .mode = 0, .spics_io_num = LR_NSS, .queue_size = 1};
        if (spi_bus_initialize(BUS_SPI, &bus, SPI_DMA_DISABLED) != ESP_OK ||
            spi_bus_add_device(BUS_SPI, &d, &lr) != ESP_OK) { say("XSCAN: SPI init failed\r\n"); return; }
        uint8_t st[6] = {0}, ver[4] = {0}, gs[6] = {0x01, 0x00, 0, 0, 0, 0};
        bool ok = lr_xfer(gs, st, 6) && lr_read(0x0101, ver, 2);
        snprintf(line, sizeof(line), "XSCAN LR2021: SCK=%d MOSI=%d MISO=%d: %s stat=%02X%02X ver=%02X%02X%02X%02X%s\r\n",
                 lsck[a], lmosi[b], lmiso[c], ok ? "xfer" : "busy-timeout", st[0], st[1], ver[0], ver[1], ver[2], ver[3],
                 (ver[2] == 0x01 && ver[3] == 0x18) ? "  <== LR2021 OK" : "");
        say(line);
        spi_bus_remove_device(lr); lr = NULL; spi_bus_free(BUS_SPI);
        gpio_reset_pin(LR_NSS); gpio_set_direction(LR_NSS, GPIO_MODE_OUTPUT); gpio_set_level(LR_NSS, 1);
    }
    // SX1280 (BUSY 2, NRESET 54): GetStatus and register 0x0153 (firmware, A9)
    // every order of the four new pins (a swapped wire shows up here)
    const int np[4] = {45, 6, 3, 48};
    for (int q = 0; q < 24; q++) {
        int idx[4] = {0, 1, 2, 3}, r = q;
        for (int i = 0; i < 4; i++) { int j = i + r % (4 - i); r /= (4 - i); int tmp = idx[i]; idx[i] = idx[j]; idx[j] = tmp; }
        const int snss[1] = {np[idx[0]]}, ssck[1] = {np[idx[1]]}, smosi[1] = {np[idx[2]]}, smiso[1] = {np[idx[3]]};
        const int e = 0, a = 0, b = 0, c = 0;
        gpio_set_level(SXR, 0); vTaskDelay(pdMS_TO_TICKS(2));
        gpio_set_level(SXR, 1); vTaskDelay(pdMS_TO_TICKS(10));
        int busy = gpio_get_level(2);
        spi_bus_config_t bus = {.sclk_io_num = ssck[a], .mosi_io_num = smosi[b], .miso_io_num = smiso[c],
                                .quadwp_io_num = -1, .quadhd_io_num = -1};
        spi_device_interface_config_t d = {.clock_speed_hz = 1000000, .mode = 0, .spics_io_num = snss[e], .queue_size = 1};
        spi_device_handle_t sx = NULL;
        if (spi_bus_initialize(BUS_SPI, &bus, SPI_DMA_DISABLED) != ESP_OK ||
            spi_bus_add_device(BUS_SPI, &d, &sx) != ESP_OK) { say("XSCAN: SPI init failed\r\n"); return; }
        uint8_t t1[2] = {0xC0, 0}, r1[2] = {0}, t2[5] = {0x19, 0x01, 0x53, 0, 0}, r2[5] = {0};
        spi_transaction_t x1 = {.length = 16, .tx_buffer = t1, .rx_buffer = r1};
        spi_transaction_t x2 = {.length = 40, .tx_buffer = t2, .rx_buffer = r2};
        spi_device_polling_transmit(sx, &x1);
        for (int t = 0; t < 20 && gpio_get_level(2); t++) vTaskDelay(1);
        spi_device_polling_transmit(sx, &x2);
        snprintf(line, sizeof(line), "XSCAN SX1280: NSS=%d SCK=%d MOSI=%d MISO=%d: busy=%d status=%02X%02X reg153=%02X%s\r\n",
                 snss[e], ssck[a], smosi[b], smiso[c], busy, r1[0], r1[1], r2[4], r2[4] == 0xA9 ? "  <== SX1280 OK" : "");
        if (!(r1[1] == 0xFF && r2[4] == 0xFF) && !(r1[1] == 0 && r2[4] == 0)) say(line);
        spi_bus_remove_device(sx); spi_bus_free(BUS_SPI);
        gpio_reset_pin(snss[e]); gpio_set_direction(snss[e], GPIO_MODE_OUTPUT); gpio_set_level(snss[e], 1);
    }
    // Is the SX1280 alive at all? After NRESET goes high it drives BUSY high while it boots.
    for (int i = 0; i < 3; i++) {
        gpio_set_level(SXR, 0); vTaskDelay(pdMS_TO_TICKS(2));
        int before = gpio_get_level(2);
        int64_t t0 = esp_timer_get_time(), first = -1, last = -1;
        gpio_set_level(SXR, 1);
        while (esp_timer_get_time() - t0 < 30000)
            if (gpio_get_level(2)) { int64_t t = esp_timer_get_time() - t0; if (first < 0) first = t; last = t; }
        snprintf(line, sizeof(line), "XSCAN SX1280 reset: BUSY in reset=%d, high after release from %lld to %lld us (-1 = never)\r\n",
                 before, (long long)first, (long long)last);
        say(line);
    }
    say("XSCAN SX1280: (orders where nothing answered are not listed)\r\n");
    // UART test: the SX1280 picks SPI or UART at reset. UART: 115200 8E1, its RX on MOSI (GPIO3),
    // its TX on MISO (GPIO48). GetStatus = 0xC0 -> one status byte; GetFirmware via ReadRegister
    // 0x19 0x01 0x53 0x01 (address, length) -> one byte (A9).
    for (int cmb = 0; cmb < 4; cmb++) {
        const int nss_lvl = !(cmb & 1), utx = (cmb & 2) ? 48 : 3, urx = (cmb & 2) ? 3 : 48;
        const int us = UART_NUM_2;
        gpio_reset_pin(45); gpio_set_direction(45, GPIO_MODE_OUTPUT); gpio_set_level(45, nss_lvl);
        gpio_reset_pin(6); gpio_set_direction(6, GPIO_MODE_OUTPUT); gpio_set_level(6, 0);
        gpio_reset_pin(3); gpio_reset_pin(48);
        uart_config_t uc = {.baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_EVEN,
                            .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT};
        if (uart_driver_install(us, 256, 0, 0, NULL, 0) != ESP_OK) { say("XUART: driver failed\r\n"); break; }
        uart_param_config(us, &uc);
        uart_set_pin(us, utx, urx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        vTaskDelay(pdMS_TO_TICKS(5));
        gpio_set_level(SXR, 0); vTaskDelay(pdMS_TO_TICKS(3)); gpio_set_level(SXR, 1);
        vTaskDelay(pdMS_TO_TICKS(10));
        uart_flush_input(us);
        uint8_t rx1[8] = {0}, rx2[8] = {0};
        const uint8_t gs[1] = {0xC0}, rr[4] = {0x19, 0x01, 0x53, 0x01};
        uart_write_bytes(us, gs, 1); int n1 = uart_read_bytes(us, rx1, sizeof(rx1), pdMS_TO_TICKS(50));
        for (int t = 0; t < 50 && gpio_get_level(2); t++) vTaskDelay(1);
        uart_write_bytes(us, rr, 4); int n2 = uart_read_bytes(us, rx2, sizeof(rx2), pdMS_TO_TICKS(50));
        snprintf(line, sizeof(line), "XUART tx=%d rx=%d NSS=%d at reset: GetStatus -> %d bytes %02X %02X | ReadReg 0x153 -> %d bytes %02X %02X %02X%s\r\n",
                 utx, urx, nss_lvl, n1, rx1[0], rx1[1], n2, rx2[0], rx2[1], rx2[2],
                 (n2 > 0 && (rx2[0] == 0xA9 || rx2[1] == 0xA9)) ? "  <== SX1280 IN UART MODE" : "");
        say(line);
        uart_driver_delete(us);
        gpio_reset_pin(3); gpio_reset_pin(48);
    }
    // Short finder: drive one pin low (others input, pull-up), then high (others pull-down);
    // a pin that follows both times shares a net with it. SX1280 held in reset meanwhile.
    {
        const int sp[] = {3, 6, 45, 48, 2, 54, 32, 53, 47, 46};
        const int ns = sizeof(sp) / sizeof(sp[0]);
        for (int d = 0; d < ns; d++) {
            char hits[96] = ""; size_t hl = 0;
            for (int lvl = 0; lvl < 2; lvl++) {
                for (int i = 0; i < ns; i++) {
                    if (sp[i] == 47 || sp[i] == 46) { gpio_set_direction(sp[i], GPIO_MODE_INPUT); continue; }   // counter/PPS: input only
                    gpio_reset_pin(sp[i]); gpio_set_direction(sp[i], GPIO_MODE_INPUT);
                    gpio_set_pull_mode(sp[i], lvl ? GPIO_PULLDOWN_ONLY : GPIO_PULLUP_ONLY);
                }
                if (sp[d] != 47 && sp[d] != 46) { gpio_set_direction(sp[d], GPIO_MODE_INPUT_OUTPUT); gpio_set_level(sp[d], lvl); }
                vTaskDelay(pdMS_TO_TICKS(5));
                for (int i = 0; i < ns; i++) {
                    if (i == d) continue;
                    int v = gpio_get_level(sp[i]);
                    if (v == lvl && lvl == 1) {
                        // followed high; check it also followed low
                        if (strstr(hits, "")) {}
                    }
                    if (lvl == 0 && v == 0) hl += snprintf(hits + hl, sizeof(hits) - hl, " L%d", sp[i]);
                    if (lvl == 1 && v == 1) hl += snprintf(hits + hl, sizeof(hits) - hl, " H%d", sp[i]);
                    if (hl >= sizeof(hits)) hl = sizeof(hits) - 1;
                }
            }
            if (sp[d] == 47 || sp[d] == 46) continue;
            snprintf(line, sizeof(line), "XSHORT drive GPIO%d: low pulls%s\r\n", sp[d], hits[0] ? hits : " nothing");
            say(line);
        }
        for (int i = 0; i < ns; i++) if (sp[i] != 47 && sp[i] != 46) gpio_set_pull_mode(sp[i], GPIO_FLOATING);
        gpio_set_direction(SXR, GPIO_MODE_OUTPUT); gpio_set_level(SXR, 0);
    }
    // Clean probe: every SX pin as plain GPIO. Reset via 54 with the other three outputs high,
    // then pull one pin low at a time and watch BUSY and MISO(48); then bit-bang all role orders.
    {
        const int pins[4] = {45, 6, 3, 48};
        for (int i = 0; i < 4; i++) { gpio_reset_pin(pins[i]); gpio_set_direction(pins[i], GPIO_MODE_INPUT_OUTPUT); gpio_set_level(pins[i], 1); }
        for (int p = 0; p < 4; p++) {
            gpio_set_level(SXR, 0); vTaskDelay(pdMS_TO_TICKS(3)); gpio_set_level(SXR, 1);
            int64_t t0 = esp_timer_get_time(), rdy = -1;
            while (esp_timer_get_time() - t0 < 30000) if (!gpio_get_level(2)) { rdy = esp_timer_get_time() - t0; break; }
            vTaskDelay(pdMS_TO_TICKS(3));
            gpio_set_level(pins[p], 0);
            int bz[4]; for (int k = 0; k < 4; k++) { esp_rom_delay_us(k ? 5000 : 50); bz[k] = gpio_get_level(2); }
            gpio_set_level(pins[p], 1);
            t0 = esp_timer_get_time(); int64_t back = -1;
            while (esp_timer_get_time() - t0 < 30000) if (!gpio_get_level(2)) { back = esp_timer_get_time() - t0; break; }
            snprintf(line, sizeof(line), "XPROBE GPIO%d low: ready after reset %lld us; BUSY at 50us/5/10/15ms = %d%d%d%d; after back high BUSY low at %lld us\r\n",
                     pins[p], (long long)rdy, bz[0], bz[1], bz[2], bz[3], (long long)back);
            say(line);
        }
        for (int q = 0; q < 24; q++) {
            int idx[4] = {0, 1, 2, 3}, r = q;
            for (int i = 0; i < 4; i++) { int j = i + r % (4 - i); r /= (4 - i); int tmp = idx[i]; idx[i] = idx[j]; idx[j] = tmp; }
            int NSS = pins[idx[0]], SCK = pins[idx[1]], MOSI = pins[idx[2]], MISO = pins[idx[3]];
            for (int i = 0; i < 4; i++) { gpio_set_direction(pins[i], GPIO_MODE_INPUT_OUTPUT); gpio_set_level(pins[i], 1); }
            gpio_set_direction(MISO, GPIO_MODE_INPUT); gpio_set_level(SCK, 0);
            gpio_set_level(SXR, 0); vTaskDelay(pdMS_TO_TICKS(3)); gpio_set_level(SXR, 1); vTaskDelay(pdMS_TO_TICKS(5));
            int b0 = gpio_get_level(2);
            const uint8_t fr[2][5] = {{0xC0, 0, 0, 0, 0}, {0x19, 0x01, 0x53, 0, 0}}; const int ln[2] = {2, 5};
            uint8_t rx[2][5] = {{0}};
            for (int f = 0; f < 2; f++) {
                gpio_set_level(NSS, 0); esp_rom_delay_us(20);
                for (int i = 0; i < ln[f]; i++) for (int b = 7; b >= 0; b--) {
                    gpio_set_level(MOSI, (fr[f][i] >> b) & 1); esp_rom_delay_us(20);
                    gpio_set_level(SCK, 1); esp_rom_delay_us(10);
                    rx[f][i] |= gpio_get_level(MISO) << b; esp_rom_delay_us(10);
                    gpio_set_level(SCK, 0);
                }
                esp_rom_delay_us(20); gpio_set_level(NSS, 1); gpio_set_level(MOSI, 1);
                for (int t = 0; t < 2000 && gpio_get_level(2); t++) esp_rom_delay_us(10);
            }
            snprintf(line, sizeof(line), "XPROBE NSS=%d SCK=%d MOSI=%d MISO=%d busy=%d: status %02X %02X  reg %02X %02X %02X %02X %02X%s\r\n",
                     NSS, SCK, MOSI, MISO, b0, rx[0][0], rx[0][1], rx[1][0], rx[1][1], rx[1][2], rx[1][3], rx[1][4],
                     rx[1][4] == 0xA9 ? "  <== SX1280 OK" : "");
            say(line);
        }
    }
    // Does GPIO3 (planned MOSI) still reach NRESET? NRESET (54) high, toggle GPIO3, watch BUSY.
    {
        gpio_reset_pin(3); gpio_set_direction(3, GPIO_MODE_OUTPUT);
        gpio_set_level(3, 1); gpio_set_level(SXR, 1); vTaskDelay(pdMS_TO_TICKS(20));
        int b_hi = gpio_get_level(2);
        gpio_set_level(3, 0); vTaskDelay(pdMS_TO_TICKS(5));
        int b_lo = gpio_get_level(2);
        int64_t t0 = esp_timer_get_time(), low_at = -1;
        gpio_set_level(3, 1);
        while (esp_timer_get_time() - t0 < 30000) if (!gpio_get_level(2)) { low_at = esp_timer_get_time() - t0; break; }
        snprintf(line, sizeof(line), "XSCAN GPIO3 vs NRESET: NRESET(54)=1; GPIO3=1 -> BUSY=%d, GPIO3=0 -> BUSY=%d, GPIO3 back to 1 -> BUSY low after %lld us%s\r\n",
                 b_hi, b_lo, (long long)low_at, b_lo && low_at > 500 ? "  <== GPIO3 IS WIRED TO NRESET" : "");
        say(line);
    }
    // Bit-banged at ~10 kHz on the planned pins (NSS 45, SCK 6, MOSI 3, MISO 48): MISO with NSS
    // high/low under both pulls, then the raw MISO bits of GetStatus and ReadRegister(0x0153).
    {
        const int NSS = 45, SCK = 6, MOSI = 3, MISO = 48;
        gpio_set_level(SXR, 0); vTaskDelay(pdMS_TO_TICKS(2)); gpio_set_level(SXR, 1); vTaskDelay(pdMS_TO_TICKS(10));
        int outs[3] = {NSS, SCK, MOSI};
        for (int i = 0; i < 3; i++) { gpio_reset_pin(outs[i]); gpio_set_direction(outs[i], GPIO_MODE_OUTPUT); }
        gpio_reset_pin(MISO); gpio_set_direction(MISO, GPIO_MODE_INPUT);
        gpio_set_level(SCK, 0); gpio_set_level(MOSI, 0);
        int lv[2][2];
        for (int cs = 1; cs >= 0; cs--) {
            gpio_set_level(NSS, cs); vTaskDelay(pdMS_TO_TICKS(2));
            gpio_set_pull_mode(MISO, GPIO_PULLDOWN_ONLY); vTaskDelay(pdMS_TO_TICKS(3)); lv[cs][0] = gpio_get_level(MISO);
            gpio_set_pull_mode(MISO, GPIO_PULLUP_ONLY); vTaskDelay(pdMS_TO_TICKS(3)); lv[cs][1] = gpio_get_level(MISO);
        }
        gpio_set_level(NSS, 1); gpio_set_pull_mode(MISO, GPIO_FLOATING);
        snprintf(line, sizeof(line), "XSCAN bitbang: MISO with NSS high pd/pu=%d/%d, NSS low pd/pu=%d/%d, BUSY=%d\r\n",
                 lv[1][0], lv[1][1], lv[0][0], lv[0][1], gpio_get_level(2));
        say(line);
        const uint8_t frames[2][5] = {{0xC0, 0, 0, 0, 0}, {0x19, 0x01, 0x53, 0, 0}};
        const int len[2] = {2, 5};
        for (int f = 0; f < 2; f++) {
            uint8_t rx[5] = {0};
            esp_rom_delay_us(50);
            gpio_set_level(NSS, 0); esp_rom_delay_us(50);
            for (int i = 0; i < len[f]; i++) for (int b = 7; b >= 0; b--) {
                gpio_set_level(MOSI, (frames[f][i] >> b) & 1); esp_rom_delay_us(50);
                gpio_set_level(SCK, 1); esp_rom_delay_us(25);
                rx[i] |= gpio_get_level(MISO) << b; esp_rom_delay_us(25);
                gpio_set_level(SCK, 0);
            }
            esp_rom_delay_us(50); gpio_set_level(NSS, 1);
            for (int t = 0; t < 2000 && gpio_get_level(2); t++) esp_rom_delay_us(10);
            snprintf(line, sizeof(line), "XSCAN bitbang %s: MISO bytes %02X %02X %02X %02X %02X%s\r\n",
                     f ? "ReadRegister(0x0153)" : "GetStatus", rx[0], rx[1], rx[2], rx[3], rx[4],
                     f && rx[4] == 0xA9 ? "  <== SX1280 OK" : "");
            say(line);
        }
    }
    // Pin edge test: how long until the pad follows the output (a heavy load on the board
    // side, e.g. an RC on a reset net, shows up as a slow edge)
    const int ep[] = {21, 20, 22, 3, 6, 48, 45};
    for (int i = 0; i < 7; i++) {
        int g = ep[i];
        gpio_reset_pin(g);
        gpio_set_direction(g, GPIO_MODE_INPUT_OUTPUT);
        long us_fall = -1, us_rise = -1;
        gpio_set_level(g, 1); vTaskDelay(pdMS_TO_TICKS(20));
        int64_t t0 = esp_timer_get_time(); gpio_set_level(g, 0);
        while (esp_timer_get_time() - t0 < 20000) if (!gpio_get_level(g)) { us_fall = (long)(esp_timer_get_time() - t0); break; }
        vTaskDelay(pdMS_TO_TICKS(20));
        t0 = esp_timer_get_time(); gpio_set_level(g, 1);
        while (esp_timer_get_time() - t0 < 20000) if (gpio_get_level(g)) { us_rise = (long)(esp_timer_get_time() - t0); break; }
        gpio_set_direction(g, GPIO_MODE_INPUT);
        gpio_set_pull_mode(g, GPIO_PULLDOWN_ONLY); vTaskDelay(pdMS_TO_TICKS(5)); int pd = gpio_get_level(g);
        gpio_set_pull_mode(g, GPIO_PULLUP_ONLY); vTaskDelay(pdMS_TO_TICKS(5)); int pu = gpio_get_level(g);
        gpio_set_pull_mode(g, GPIO_FLOATING);
        snprintf(line, sizeof(line), "XSCAN pin GPIO%d: fall %ld us, rise %ld us (-1 = >20 ms); input with pull-down=%d pull-up=%d\r\n",
                 g, us_fall, us_rise, pd, pu);
        say(line);
        if (g == 45) gpio_set_direction(g, GPIO_MODE_OUTPUT), gpio_set_level(g, 1);
    }
    gpio_set_level(SXR, 0);
    say("XSCAN done - reboot to restore normal operation\r\n");
}

// Loopback: with GPIO21 (MOSI) bridged to GPIO22 (MISO) at the NANO header,
// what is sent must come back. Uses the LR2021 device (its NSS is GPIO24).
void board_spi_loop(char *out, size_t size)
{
    if (!lr_dev_at(0)) { snprintf(out, size, "LOOP: no SPI device\r\n"); return; }
    uint8_t tx[4] = {0xA5, 0x5A, 0x0F, 0xF0}, rx[4] = {0};
    spi_transaction_t t = {.length = 32, .tx_buffer = tx, .rx_buffer = rx};
    esp_err_t e = spi_device_polling_transmit(lr, &t);
    snprintf(out, size, "LOOP: sent A55A0FF0 got %02X%02X%02X%02X -> %s\r\n", rx[0], rx[1], rx[2], rx[3],
             e != ESP_OK ? "SPI error" : !memcmp(tx, rx, 4) ? "OK, P4 side of SPI works" : "MISMATCH");
}

// ---- LR2021 bus access for the receive adapter (rx.c) ----
bool board_lr_add_device(int hz, spi_device_handle_t *out)
{
    // One device per chip-select pin: the diagnostic device ("lr info") goes away.
    if (lr) { spi_bus_remove_device(lr); lr = NULL; }
    spi_device_interface_config_t d = {.clock_speed_hz = hz, .mode = 0,
        .spics_io_num = LR_NSS, .queue_size = 1};
    bool ok = spi_bus_add_device(BUS_SPI, &d, out) == ESP_OK;
    lr_owner = ok ? out : NULL;
    return ok;
}
int board_lr_busy(void) { return gpio_get_level(LR_BUSY); }
int board_lr_irq(void) { return gpio_get_level(LR_IRQ); }
// Rising edges of the LR2021 IRQ line to fn (IRAM, ISR context); NULL removes the hook.
bool board_lr_irq_hook(void (*fn)(void *), void *arg)
{
    if (!fn) {
        gpio_isr_handler_remove(LR_IRQ);
        gpio_set_intr_type(LR_IRQ, GPIO_INTR_DISABLE);
        return true;
    }
    if (gpio_set_intr_type(LR_IRQ, GPIO_INTR_POSEDGE) != ESP_OK) return false;
    if (gpio_isr_handler_add(LR_IRQ, fn, arg) != ESP_OK) return false;
    return gpio_intr_enable(LR_IRQ) == ESP_OK;
}
void board_lr_reset(bool asserted) { gpio_set_level(LR_RESET, asserted ? 0 : 1); }
