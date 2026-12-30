// LR2021 (Core2021-HF) receiver: I/Q over UDP to the PC.
//
// The radio side is the portable lr2021_iq library (components/lr2021_iq, MIT,
// from lr2021-sdr). This file is the bus adapter for our shared SPI2 bus and
// the streaming glue. The SPI register path follows lr2021-sdr's
// firmware/esp32p4/main/radio.c (MIT), without its DMA part: our bus has no DMA.
//
// Packet to <host>:7302, little endian:
//   "LRIQ" | u32 seq | u64 first_pair | u32 rate_hz | u32 freq_hz | u16 flags | u16 n
//   followed by n bytes of IQ16 (I, Q int16 per pair).
// flags bit0: first packet of a session.
#include "net.h"
#include "rx.h"
#include "rx_audio.h"
#include "board.h"
#include "chipcal.h"

#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "hal/spi_ll.h"
#include "lr2021_iq.h"
#include "lr2021_iq_dev.h"
#include "lwip/sockets.h"
#include "nvs.h"

#define RX_PORT 7302
#define RX_SPI_HZ 8000000          // default; rx spi <kHz> changes it (jumper wires!)
#define BLOCK 1024                 // bytes per UDP payload (256 pairs)
#define RING_BYTES (96 * 1024)     // ~190 ms at 125000, ~95 ms at 250000 pairs/s (PSRAM)


// Large stream buffers live in PSRAM (FreeRTOS would put them in internal RAM).
static StreamBufferHandle_t psram_stream(size_t size, size_t trigger)
{
    uint8_t *mem = heap_caps_malloc(size + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    StaticStreamBuffer_t *ctl = heap_caps_malloc(sizeof(StaticStreamBuffer_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!mem || !ctl) { free(mem); free(ctl); return xStreamBufferCreate(size, trigger); }
    return xStreamBufferCreateStatic(size, trigger, mem, ctl);
}

static spi_device_handle_t spi;
static SemaphoreHandle_t mutex;
static lr2021_iq_dev dev;
static lr2021_iq_board chip_board;
static bool opened, bus_owned;
static atomic_bool paused;
static unsigned resumes;
static StreamBufferHandle_t ring;
static TaskHandle_t worker, sender;
static atomic_bool running, stop_req, tuning;
static atomic_uint gain_req;            // 0 none, else 0x100 | step<<4 | boost
static uint32_t dest_ip;                // network order
static uint32_t freq_hz;
static int32_t ppb = -34200;            // Core2021-HF measured 2026-12-01
static uint8_t gain_step;               // 0 = AGC
static int spi_hz = RX_SPI_HZ;
static uint32_t bw_hz = 31250;          // LoRa BW; pairs/s = 4 x BW
static unsigned max_read, level_every;  // session tuning, 0 = library default
static uint8_t stage[4096 + 1024];      // staging for max_read > 256
static volatile uint32_t pkts, drops, sess, send_err;
static atomic_bool resync, greet;      // stream gap (no network): sink -> sender
// The receiver should run (rx start until rx stop): a session that died (clock lost,
// failed auto-restart) is started again by rx_recover().
static atomic_bool want;
static unsigned recovers;
static volatile int last_error, last_capture, last_recovery;
static volatile uint64_t first_pair_next;
static volatile uint32_t last_tune_us;
static lr2021_iq_result last_res;

// ---- bus adapter -----------------------------------------------------------
#define SPI_PIECE 64
static DRAM_ATTR uint32_t piece_buf[SPI_PIECE / 4 + 1];
static void IRAM_ATTR ll_piece(spi_dev_t *hw, uint8_t *b, size_t m, bool keep)
{
    memcpy(piece_buf, b, m);
    spi_ll_dma_rx_enable(hw, false);
    spi_ll_dma_tx_enable(hw, false);
    spi_ll_clear_int_stat(hw);
    spi_ll_enable_mosi(hw, true);
    spi_ll_enable_miso(hw, true);
    spi_ll_set_mosi_bitlen(hw, m * 8);
    spi_ll_set_miso_bitlen(hw, m * 8);
    spi_ll_master_keep_cs(hw, keep);
    spi_ll_write_buffer(hw, (const uint8_t *)piece_buf, m * 8);
    spi_ll_apply_config(hw);
    spi_ll_user_start(hw);
    while (!spi_ll_usr_is_done(hw)) { }
    spi_ll_read_buffer(hw, (uint8_t *)piece_buf, m * 8);
    memcpy(b, piece_buf, m);
}
static int IRAM_ATTR bus_transfer(void *ctx, uint8_t *b, size_t n)
{
    (void)ctx;
    if (bus_owned) {
        spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
        for (size_t off = 0; off < n; off += SPI_PIECE) {
            size_t m = n - off > SPI_PIECE ? SPI_PIECE : n - off;
            ll_piece(hw, b + off, m, off + m < n);
        }
        return 0;
    }
    if (spi_device_acquire_bus(spi, portMAX_DELAY)) return LR2021_IQ_IO;
    int e = 0;
    for (size_t off = 0; !e && off < n; off += SPI_PIECE) {
        size_t m = n - off > SPI_PIECE ? SPI_PIECE : n - off;
        spi_transaction_t t = {.flags = off + m < n ? SPI_TRANS_CS_KEEP_ACTIVE : 0,
                               .length = m * 8, .tx_buffer = b + off, .rx_buffer = b + off};
        e = spi_device_polling_transmit(spi, &t);
    }
    spi_device_release_bus(spi);
    return e;
}
static int bus_busy(void *ctx) { (void)ctx; return board_lr_busy(); }
// Raw frame without the BUSY wait (lr_ssb.c streams WriteTxFifo while a PRAM command runs).
int rx_lr_raw(uint8_t *b, size_t n) { return bus_transfer(NULL, b, n); }
static int bus_reset(void *ctx, bool asserted) { (void)ctx; board_lr_reset(asserted); return 0; }
static int bus_fast(void *ctx, bool on)
{
    (void)ctx;
    if (on) {
        if (bus_owned) return LR2021_IQ_STATE;
        int e = spi_device_acquire_bus(spi, portMAX_DELAY);
        spi_transaction_t prime = {0};   // loads this device's clock/mode/CS into the peripheral
        if (!e) e = spi_device_polling_transmit(spi, &prime);
        if (!e) bus_owned = true;
        else spi_device_release_bus(spi);
        return e;
    }
    if (bus_owned) { spi_device_release_bus(spi); bus_owned = false; }
    return 0;
}
static void bus_lock(void *ctx) { (void)ctx; xSemaphoreTake(mutex, portMAX_DELAY); }
static void bus_unlock(void *ctx) { (void)ctx; xSemaphoreGive(mutex); }
static uint64_t bus_now(void *ctx) { (void)ctx; return esp_timer_get_time(); }
static void bus_sleep(void *ctx, unsigned us)
{
    (void)ctx;
    if (us >= 2000) vTaskDelay(pdMS_TO_TICKS(us / 1000));
    else esp_rom_delay_us(us);
}

static bool ext_ref;               // LR2021 on the external 32 MHz (TCXO mode), NVS lrrx/tcxo
static int32_t ppbx;                // reference correction in that mode, NVS lrrx/ppbx

static void load_settings(void)
{
    nvs_handle_t h;
    if (nvs_open("lrrx", NVS_READONLY, &h) == ESP_OK) {
        int32_t v;
        if (nvs_get_i32(h, "ppb", &v) == ESP_OK) ppb = v;
        if (nvs_get_i32(h, "ppbx", &v) == ESP_OK) ppbx = v;
        uint8_t t;
        if (nvs_get_u8(h, "tcxo", &t) == ESP_OK) ext_ref = t != 0;
        nvs_close(h);
    }
}

static int open_radio(void)
{
    // spi == NULL while opened: the diagnostics took the device and reset the chip
    if (opened && spi) return 0;
    opened = false;
    load_settings();
    if (!mutex) mutex = xSemaphoreCreateMutex();
    if (!spi && !board_lr_add_device(spi_hz, &spi)) return LR2021_IQ_IO;
    // External reference (Si5351 CLK0, 32 MHz via 10 pF + 220 R on XTA, XTB open):
    // TCXO mode, start time 1 ms; its own correction (GPS-locked: ~0).
    chip_board = ext_ref ? (lr2021_iq_board){.tcxo = 1, .tcxo_voltage = 0, .tcxo_ticks = 32000, .freq_ppb = ppbx}
                         : (lr2021_iq_board){.tcxo = 0, .freq_ppb = ppb};
    const lr2021_iq_bus bus = {.transfer = bus_transfer, .busy = bus_busy, .reset = bus_reset,
        .fast = bus_fast, .lock = bus_lock, .unlock = bus_unlock, .now_us = bus_now, .sleep_us = bus_sleep};
    const lr2021_iq_rx rx = {.frequency_hz = freq_hz ? freq_hz : 739500000, .bandwidth_hz = bw_hz,
        .gain_step = gain_step, .boost = 0, .path = LR2021_IQ_PATH_AUTO};
    int e = lr2021_iq_dev_open(&dev, &bus, &chip_board, &rx);   // takes the bus lock itself
    if (!e) opened = true;
    return e;
}

// ---- streaming -------------------------------------------------------------
static bool sink(void *ctx, const uint8_t *data, size_t n, uint64_t first)
{
    (void)ctx;
    if (atomic_load(&stop_req)) return false;
    chipcal_feed(data, n);
    rx_audio_feed(data, n);                                              // P4 audio (drops, never blocks)
    if (!dest_ip) return true;                                           // audio only, no PC stream
    if (!net_have_ip()) {                  // cable out / no address: keep the session (audio runs),
        send_err++;                        // drop the PC stream and start it as a new session later
        atomic_store(&resync, true);
        return true;
    }
    if (atomic_exchange(&resync, false)) { first_pair_next = first; atomic_store(&greet, true); }
    if (xStreamBufferSpacesAvailable(ring) < n) { drops++; return false; }  // overflow ends the session
    if (first_pair_next == UINT64_MAX) first_pair_next = first;
    xStreamBufferSend(ring, data, n, 0);
    return true;
}
static bool gain_cb(void *ctx, uint8_t *step, uint8_t *boost)
{
    (void)ctx;
    unsigned g = atomic_exchange(&gain_req, 0);
    if (!g) return false;
    *step = (g >> 4) & 0xF; *boost = g & 0xF;
    return true;
}

static volatile uint32_t auto_restarts;
static volatile int64_t sess_us;       // how long the last session ran

static void worker_task(void *arg)
{
    (void)arg;
    bool again = false;
    unsigned quick = 0;                    // sessions in a row that died within 2 s
    while (true) {
        if (!again) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        again = false;
        lr2021_iq_session s = {.duration_ms = 0, .fifo_capacity = 1024, .gain = gain_cb,
            .max_read = max_read, .check_bytes = max_read ? 4 * max_read : 0,
            .buffer = max_read ? stage : NULL, .buffer_size = sizeof(stage), .level_every = level_every};
        lr2021_iq_result r = {0};
        sess++;
        const int64_t t0 = esp_timer_get_time();
        int e = lr2021_iq_stream_session(&dev.hal, &s, sink, NULL, &r);
        sess_us = esp_timer_get_time() - t0;
        quick = sess_us < 2000000 ? quick + 1 : 0;
        last_error = e; last_capture = r.capture_error; last_recovery = r.recovery_error;
        last_res = r;
        // A session that ends by itself (FIFO overrun after a stall, e.g. a flash write)
        // is started again: a short gap instead of a dead receiver. rx stop/tune/pause
        // set stop_req and are not affected. If that does not hold (3 sessions gone at once), it is left to
        // rx_recover, which opens the chip from scratch: after a failed chip reset its profile is invalid, and
        // configuring it again never made it valid (25.12.: 700 restarts, no reception until the reboot).
        if (!e || atomic_load(&stop_req) || quick >= 3) quick = 0;
        else {
            rx_audio_retune_begin();
            vTaskDelay(pdMS_TO_TICKS(5));
            if (!atomic_load(&stop_req) && lr2021_iq_dev_configure(&dev, &dev.rx) == 0 && !atomic_load(&stop_req)) {
                auto_restarts++;
                rx_audio_session(lr2021_iq_rx_rate(&dev.rx), freq_hz, true);
                again = true;
                continue;
            }
        }
        atomic_store(&running, false);
    }
}

static void sender_task(void *arg)
{
    (void)arg;
    int sock = -1;
    static uint8_t pkt[32 + BLOCK];
    uint32_t seq = 0;
    uint64_t pair = 0;
    bool first = true, fresh = true;     // first: greet (hello, flag 1); fresh: new session
    while (true) {
        size_t got = 0;
        while (got < BLOCK) {
            size_t n = xStreamBufferReceive(ring, pkt + 32 + got, BLOCK - got, pdMS_TO_TICKS(50));
            got += n;
            if (!n && !atomic_load(&running)) break;
        }
        if (!got) {
            if (!atomic_load(&running) && !atomic_load(&tuning)) { first = fresh = true; seq = 0; }
            continue;                      // a retune keeps seq and the session flag
        }
        if (atomic_exchange(&greet, false)) first = fresh = true;   // after a gap without network
        if (fresh) { pair = first_pair_next; fresh = false; }
        if (sock < 0) sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
        if (first && sock >= 0) {
            // the first datagram to a new address waits for ARP and lwIP drops what
            // follows meanwhile: send a short hello and give ARP time (ring holds 95 ms)
            struct sockaddr_in to0 = {.sin_family = AF_INET, .sin_port = htons(RX_PORT), .sin_addr.s_addr = dest_ip};
            sendto(sock, "LRHI", 4, 0, (struct sockaddr *)&to0, sizeof(to0));
            vTaskDelay(pdMS_TO_TICKS(30));
        }
        uint32_t rate = lr2021_iq_rx_rate(&dev.rx);
        uint16_t flags = first ? 1 : 0, n = (uint16_t)got;
        memcpy(pkt, "LRIQ", 4);
        memcpy(pkt + 4, &seq, 4);
        memcpy(pkt + 8, &pair, 8);
        memcpy(pkt + 16, &rate, 4);
        memcpy(pkt + 20, &freq_hz, 4);
        memcpy(pkt + 24, &flags, 2);
        memcpy(pkt + 26, &n, 2);
        memset(pkt + 28, 0, 4);
        struct sockaddr_in to = {.sin_family = AF_INET, .sin_port = htons(RX_PORT), .sin_addr.s_addr = dest_ip};
        if (sock >= 0 && sendto(sock, pkt, 32 + got, 0, (struct sockaddr *)&to, sizeof(to)) > 0) { pkts++; first = false; }
        else send_err++;                   // never wait here: the ring holds only ~95 ms
        seq++; pair += got / 4;
    }
}

// ---- public ----------------------------------------------------------------
bool rx_active(void) { return atomic_load(&running); }
uint32_t rx_freq(void) { return freq_hz; }
bool rx_streaming(void) { return dest_ip != 0; }
uint32_t rx_rate(void) { return opened ? lr2021_iq_rx_rate(&dev.rx) : bw_hz * 4; }

// Starts come from several tasks (command, radio_task resume, main loop recover,
// rx_ctl autostart): only one at a time. A refused start returns LR2021_IQ_STATE;
// the callers try again later.
static atomic_int starting;
static int rx_start_one(uint32_t hz, uint32_t ip_net_order);
int rx_start(uint32_t hz, uint32_t ip_net_order)
{
    if (atomic_fetch_add(&starting, 1)) { atomic_fetch_sub(&starting, 1); return LR2021_IQ_STATE; }
    int e = rx_start_one(hz, ip_net_order);
    if (e) atomic_fetch_sub(&starting, 1);              // success: counted down in rx_start_one
    return e;
}
static int rx_start_one(uint32_t hz, uint32_t ip_net_order)
{
    if (atomic_load(&running)) return LR2021_IQ_STATE;
    if (!ring) {
        ring = psram_stream(RING_BYTES, 1);
        if (!ring) return LR2021_IQ_IO;
        xTaskCreatePinnedToCore(worker_task, "lr_rx", 8192, NULL, configMAX_PRIORITIES - 2, &worker, 1);
        xTaskCreatePinnedToCore(sender_task, "lr_udp", 4096, NULL, 9, &sender, 0);
    }
    freq_hz = hz;
    int e = open_radio();
    if (e) return e;
    lr2021_iq_rx rx = dev.rx;
    rx.frequency_hz = hz; rx.gain_step = gain_step; rx.bandwidth_hz = bw_hz;
    e = lr2021_iq_dev_configure(&dev, &rx);                      // takes the bus lock itself
    if (e) return e;
    dest_ip = ip_net_order;
    rx_audio_session(lr2021_iq_rx_rate(&dev.rx), hz, false);
    xStreamBufferReset(ring);
    first_pair_next = UINT64_MAX;
    pkts = drops = send_err = 0;
    atomic_store(&resync, false); atomic_store(&greet, false);
    atomic_store(&stop_req, false);
    atomic_store(&running, true);
    atomic_store(&want, true);
    // done before the worker wakes: on core 1 it can starve the caller (radio_task)
    // for the whole session
    atomic_fetch_sub(&starting, 1);
    xTaskNotifyGive(worker);
    return 0;
}

// Retune without ending the stream for the PC: the radio session restarts
// (the library ends a session on retuning), the UDP sequence continues.
int rx_tune(uint32_t hz)
{
    if (!atomic_load(&running)) return LR2021_IQ_STATE;
    int64_t t0 = esp_timer_get_time();
    rx_audio_retune_begin();                      // soft fade instead of a click
    atomic_store(&tuning, true);
    atomic_store(&stop_req, true);
    for (int i = 0; i < 200 && atomic_load(&running); i++) vTaskDelay(pdMS_TO_TICKS(1));
    if (atomic_load(&running)) { atomic_store(&tuning, false); return LR2021_IQ_TIMEOUT; }
    lr2021_iq_rx rx = dev.rx;
    rx.frequency_hz = hz; rx.gain_step = gain_step;
    int e = lr2021_iq_dev_configure(&dev, &rx);
    if (!e) {
        freq_hz = hz;
        rx_audio_session(lr2021_iq_rx_rate(&dev.rx), hz, true);
        atomic_store(&stop_req, false);
        atomic_store(&running, true);
        xTaskNotifyGive(worker);
    }
    atomic_store(&tuning, false);
    last_tune_us = (uint32_t)(esp_timer_get_time() - t0);
    return e;
}

static void stop_session(void)
{
    if (!atomic_load(&running)) return;
    atomic_store(&stop_req, true);
    for (int i = 0; i < 1000 && atomic_load(&running); i++) vTaskDelay(pdMS_TO_TICKS(1));
}

void rx_stop(void)
{
    atomic_store(&want, false);
    atomic_store(&paused, false);
    stop_session();
}

// TX/RX switching (main.c radio_task): pause ends the session and frees the
// LR2021 for a transmit run; resume starts it again on the same frequency
// and address. The PC sees a new session (flag 1) after the gap.
bool rx_pause(void)
{
    if (!atomic_load(&running)) return false;
    atomic_store(&paused, true);
    stop_session();
    return !atomic_load(&running);
}

// A failed start (LR2021 calibration, ~1 in 20 on the OCXO) stays paused and is
// tried again by the caller, up to RESUME_TRIES times; rx stop ends it.
#define RESUME_TRIES 10
static unsigned resume_fails;
int rx_resume(void)
{
    if (!atomic_load(&paused)) return 0;
    atomic_store(&paused, false);
    resumes++;
    int e = rx_start(freq_hz, dest_ip);
    if (!e) resume_fails = 0;
    else if (e != LR2021_IQ_STATE && ++resume_fails < RESUME_TRIES) atomic_store(&paused, true);
    else resume_fails = 0;
    return e;
}

bool rx_paused(void) { return atomic_load(&paused); }

// Restarts a receiver that should run but whose session ended by itself.
// The caller checks that the clock is good and nothing transmits.
bool rx_set_spi(int khz);
bool rx_dead(void) { return atomic_load(&want) && !atomic_load(&running) && !atomic_load(&paused); }
static unsigned recover_row;           // recoveries in a row without a session of 10 s
int rx_recover(void)
{
    if (!rx_dead()) return 0;
    recovers++;
    if (sess_us > 10000000) recover_row = 0;
    sess_us = 0;
    if (++recover_row % 5 == 0) board_si_rewrite();   // perhaps the 32 MHz: set the Si5351 up again
    // 16 MHz was too fast for the wires after a rebuild (25.12.: every third start failed, 8 MHz none)
    if (recover_row == 2 && spi_hz > 8000000 && bw_hz <= 31250) rx_set_spi(8000);
    opened = false;                                   // chip reset, reference and settings from scratch
    return rx_start(freq_hz, dest_ip);
}
unsigned rx_recover_row(void) { return recover_row; }
unsigned rx_recovers(void) { return recovers; }

bool rx_set_rate(uint32_t pairs_per_s)
{
    if (atomic_load(&running)) return false;
    uint32_t bw = lr2021_iq_bandwidth(pairs_per_s);
    if (!bw) return false;
    bw_hz = bw;
    return true;
}

bool rx_set_spi(int khz)
{
    if (atomic_load(&running) || khz < 1000 || khz > 40000) return false;
    spi_hz = khz * 1000;
    if (spi) { spi_bus_remove_device(spi); spi = NULL; }
    return board_lr_add_device(spi_hz, &spi);
}

bool rx_set_bus(unsigned mr, unsigned le)
{
    if (atomic_load(&running) || (mr && (mr % 4 || mr > 1020)) || le > 64) return false;
    max_read = mr; level_every = le;
    return true;
}

unsigned rx_gain(void) { return gain_step; }

bool rx_set_gain(unsigned step)
{
    if (step > 13) return false;
    gain_step = (uint8_t)step;
    if (atomic_load(&running)) atomic_store(&gain_req, 0x100u | (step << 4));
    return true;
}

bool rx_set_ppb(int32_t v)
{
    if (v < -LR2021_IQ_FREQ_PPB_MAX || v > LR2021_IQ_FREQ_PPB_MAX || atomic_load(&running) || !board_flash_ok()) return false;
    nvs_handle_t h;
    if (nvs_open("lrrx", NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = nvs_set_i32(h, ext_ref ? "ppbx" : "ppb", v) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    if (ok) { if (ext_ref) ppbx = v; else ppb = v; opened = false; }   // reopen on the next start
    return ok;
}

// Crystal (false) or external 32 MHz reference in TCXO mode (true); stored.
// Takes effect at the next rx start (the chip is reset and opened again).
bool rx_set_ext_ref(bool on)
{
    if (atomic_load(&running) || !board_flash_ok()) return false;
    load_settings();
    nvs_handle_t h;
    if (nvs_open("lrrx", NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = nvs_set_u8(h, "tcxo", on) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    if (ok) { ext_ref = on; opened = false; }
    return ok;
}
bool rx_ext_ref(void) { return ext_ref; }

int rx_borrow(const lr2021_iq_hal **hal, const lr2021_iq_board **board)
{
    // paused (TX wants the chip; rx_resume restarts later) is fine, a running session is not
    if (atomic_load(&running)) return LR2021_IQ_STATE;
    int e = open_radio();
    if (e) return e;
    *hal = &dev.hal;
    *board = &chip_board;
    return 0;
}
bool rx_xtal_fallback(void) { return opened && dev.xtal_fallback; }

void rx_status(char *out, size_t size)
{
    char ip[16];
    inet_ntoa_r(*(struct in_addr *)&dest_ip, ip, sizeof(ip));
    snprintf(out, size,
             "RX: active=%d auto=%lu freq=%lu rate=%u set_rate=%lu spi_khz=%d bus=%u/%u gain=%u ppm=%.3f dest=%s:%d net=%d pkts=%lu send_err=%lu drops=%lu sessions=%lu "
             "last_err=%d cap=%d rec=%d fifo_max=%lu flags=0x%02X gap_us=%llu lr_errors=0x%04X tune_us=%lu paused=%d resumes=%u recovers=%u\r\n",
             atomic_load(&running), (unsigned long)auto_restarts, (unsigned long)freq_hz, opened ? lr2021_iq_rx_rate(&dev.rx) : 0,
             (unsigned long)(bw_hz * 4), spi_hz / 1000, max_read, level_every, gain_step, (ext_ref ? ppbx : ppb) / 1000.0, ip, RX_PORT, net_have_ip(), (unsigned long)pkts, (unsigned long)send_err, (unsigned long)drops,
             (unsigned long)sess, last_error, last_capture, last_recovery,
             (unsigned long)last_res.max_fifo_level, last_res.fifo_flags,
             (unsigned long long)last_res.max_service_gap_us, dev.errors, (unsigned long)last_tune_us,
             (int)atomic_load(&paused), resumes, recovers);
}
