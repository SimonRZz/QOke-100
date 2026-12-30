// SSB through the LR2021, back end on the chip's own CPU (PRAM blob lr2021_patch/ssb.S).
//
// The blob plays 128-record chunks at a cycle-counted rate. Each record writes the
// synthesizer word and the PA code. The P4 streams the chunks with WriteTxFifo (0x0002)
// while the blob's command runs: the LR2021's SPI block writes the TX FIFO in hardware,
// even with BUSY high. At every chunk boundary the blob drops BUSY (0xF24004), and that
// falling edge asks for the next chunk. The IRQ line can't carry it (the Core2021 board
// leaves DIO11 unconnected: "lrssb irq" shows the P4 pin open), nor can the SPI status
// bytes (frozen while a command runs).
//
// Step 1 (this file): "lrssb test" without RF. The chip sits in FS (synthesizer on, PA
// off). The records carry a known pattern. The blob's record sum, chunk count and misses
// show whether the stream arrives whole and in time. The P4 times the IRQ edges, which
// gives the real update rate.
#include "lr_ssb.h"
#include "lr_ssb_blob.h"
#include "board.h"
#include "rx.h"
#include "lr_polar.h"
#include "lrtx.h"
#include "tx_dsp.h"

#include <math.h>

#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "esp_attr.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define CHUNK 128
#define IRQ_BIT (1u << 19)          // an IRQ bit nothing else raises in FS / test mode
#define DIO_IRQ 11                  // Core2021: DIO11 -> P4 GPIO 27
#define PRAM_HOST 0x801000u

static const lr2021_iq_hal *H;
static const lr2021_iq_board *B;
static atomic_bool running;

enum { SIG_PATTERN, SIG_CARRIER, SIG_PASQ, SIG_TWO, SIG_STOP };
static const char *SIG_NAMES[] = {"pattern", "carrier", "pasq", "two", "stop"};

static struct {
    uint32_t rate, chunks, ovh, bnd, maxmiss;
    uint8_t sig;                 // what the records carry (pattern = FS integrity test, no RF)
    uint32_t hz;                 // carrier, Hz (RF signals)
    int pwr;                     // SetTxParams power, 0.5 dB steps (-18 = -9 dBm)
    float f1, f2, amp;           // two-tone (Hz above the carrier, total drive 0..1); carrier: f1 offset
    uint32_t pa_lo, sq_ms;       // pasq: low PA code and period
    int adly;                    // PA code delay against the frequency word, updates (+: PA later)
    bool pd_lin;                 // two-tone: plain amplitude (no predistortion yet)
    uint8_t path;                // 0 SetTxTestMode carrier (2.4 GHz: PA fixed), 1 OOK packet run dry
    uint32_t prate;              // path 1: packet sample rate (32767 pairs: 13.6 s at 2400)
    uint32_t iq_rate, iq_count, iq_ms, iq_saw, iq_thr, iq_dry, iq_maxrest, iq_chunk, iq_rereq;
    uint8_t iq_src, iq_pd;       // iq_src 0 saw, 1 audio (PC/mic through tx_dsp), 2 two-tone f1/f2; iq_pd: lrtx pd table
    int iq_skip;
    uint32_t iq_stall, iq_stall_at;   // test: one stall of iq_stall us after iq_stall_at ms
    uint32_t iq_fade;            // us faded out/in around each packet restart (the carrier phase may jump there)
    float iq_qlvl;               // output radius below this counts as quiet (buffer regulation)                 // samples skipped at each packet boundary, -1 = round(64 us x rate)   // lrssb iq (packet restarts by the blob)
    uint32_t w800, w800_at;      // path 1 experiment: 0xF30800 = w800 (if nonzero), 0 before / 1 after SetTx
    uint8_t pamp, pre;           // path 1: prefill pairs of (pamp, 0); after them the FIFO runs dry
    uint8_t iq_pa[3], iq_ramp, iq_rfsw;   // lrssb iq: SetPaConfig bytes, SetTxParams ramp, board RF switch setup (leakage tests)
    uint8_t vox;                 // iq_src audio: carrier off in speech pauses (the LR2021 leaks ~-25 dBm at I/Q 0)
    uint32_t vox_ms;             // pause after this long below vox_thr
    int vox_thr;                 // |8 kHz sample| at or above this is speech
} P = {.rate = 40000, .chunks = 300, .ovh = 28, .bnd = 520, .maxmiss = 4, .sig = SIG_PATTERN,
       .hz = 2400400000u, .pwr = -18, .f1 = 700, .f2 = 1900, .amp = 0.9f, .pa_lo = 0, .sq_ms = 200, .adly = 0,
       .path = 1, .prate = 2400, .pamp = 48, .pre = 32,
       .iq_rate = 19200, .iq_count = 9600, .iq_ms = 3000, .iq_saw = 50, .iq_thr = 480, .iq_dry = 3000, .iq_maxrest = 100,
       .iq_chunk = 256, .iq_rereq = 8000, .iq_skip = -1, .iq_fade = 1000, .iq_qlvl = 2.0f,
       .vox = 1, .vox_ms = 800, .vox_thr = 64, .iq_pa = {0x80, 0x67, 28}, .iq_ramp = 4, .iq_rfsw = 1};

#define MAX_TX_S 30
static bool (*allowed_fn)(void);

static struct {
    int error, stage;
    char why[24];
    uint32_t cyc, cycf;
    uint32_t sent, sum_sent;
    uint32_t st[68];
    int stats_err; uint32_t eng_end;                 // blob statistics (17.. pktrun)
    uint32_t probe[8];
    uint64_t t_first, t_last;        // first and last edge
    uint32_t gap_min, gap_max, lat_max;
    uint32_t edges;
    uint16_t stat_fifo;              // status word answered on the last WriteTxFifo
    uint32_t polls;
    uint32_t code_full, base_word;   // PA code and synthesizer word of the set power / frequency
    uint32_t clamped, frozen;        // polar statistics
    uint32_t r800[4];                // path 1: 0xF30800 before / after SetTx, 0xF3003C before / 20 ms after 64 bytes
    uint16_t seen[8]; uint32_t seen_n[8]; int nseen;   // distinct status words while polling
} R;


static int put(uint16_t op, const uint8_t *a, size_t n) { return H->write(H->context, op, a, n); }

static int busy_low(unsigned us)
{
    uint64_t end = esp_timer_get_time() + us;
    while (board_lr_busy()) if (esp_timer_get_time() > end) return LR2021_IQ_TIMEOUT;
    return 0;
}

// A command with parameters and a response, as two raw frames.
static int call(const uint8_t *cmd, size_t n, uint8_t *out, size_t m)
{
    uint8_t b[300];
    if (n > sizeof(b) || m + 2 > sizeof(b)) return LR2021_IQ_ARGUMENT;
    int e = busy_low(1000000);
    memcpy(b, cmd, n);
    if (!e) e = rx_lr_raw(b, n) ? LR2021_IQ_IO : 0;
    if (!e) e = busy_low(1000000);
    memset(b, 0, m + 2);
    if (!e) e = rx_lr_raw(b, m + 2) ? LR2021_IQ_IO : 0;
    if (e) return e;
    unsigned s = ((unsigned)b[0] << 8) | b[1], st = (s >> 9) & 7;
    if (st != 2 && st != 3) return LR2021_IQ_DATA;
    memcpy(out, b + 2, m);
    return 0;
}

static int load_blob(void)
{
    const size_t nw = sizeof(lr_ssb_blob) / 4;
    uint8_t a[3 + 64];
    for (size_t i = 0; i < nw; i += 16) {
        size_t k = nw - i < 16 ? nw - i : 16;
        uint32_t addr = PRAM_HOST + 4 * i;
        a[0] = addr >> 16; a[1] = addr >> 8; a[2] = addr;
        for (size_t j = 0; j < k; j++) {
            uint32_t w = lr_ssb_blob[i + j];
            a[3 + 4 * j] = w >> 24; a[4 + 4 * j] = w >> 16; a[5 + 4 * j] = w >> 8; a[6 + 4 * j] = w;
        }
        int e = put(0x0104, a, 3 + 4 * k);
        if (e) return e;
    }
    const uint8_t act = 0;
    int e = put(0x012D, &act, 1);                     // ActivatePram: install (entry 0)
    uint8_t hello[4];
    const uint8_t c1[3] = {0x01, 0x2D, 0x01};
    if (!e) e = call(c1, 3, hello, 4);
    if (!e && memcmp(hello, "SSB1", 4)) e = LR2021_IQ_DATA;
    return e;
}

// DIO as IRQ output (SetDioFunction 0x0112: function 0x10 = IRQ, pull-down in sleep), then route mask
static int irq_route(int dio, uint32_t mask)
{
    const uint8_t f[2] = {(uint8_t)dio, 0x11};
    const uint8_t d[5] = {(uint8_t)dio, (mask >> 24) & 0xFF, (mask >> 16) & 0xFF, (mask >> 8) & 0xFF, mask & 0xFF};
    const uint8_t all[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    int e = put(0x0112, f, 2);
    if (!e) e = put(0x0115, d, 5);
    if (!e) e = put(0x0116, all, 4);
    return e;
}

// ---- record generator ----------------------------------------------------------------
static lr_polar pol;
static lr_polar_out pq[32];
static unsigned pq_n, pq_i;
static float ph1, ph2;
static uint32_t upd_n;
#define DLY_MAX 64
static uint16_t pa_hist[DLY_MAX];

static void gen_reset(void)
{
    pq_n = pq_i = 0; ph1 = ph2 = 0; upd_n = 0;
    memset(pa_hist, 0, sizeof(pa_hist));
    if (P.sig == SIG_TWO) {
        lr_polar_cfg pc;
        lr_polar_defaults(&pc, P.rate, (uint16_t)R.code_full);
        lr_polar_init(&pol, &pc);
    }
}

static uint32_t gen_record(uint32_t k, int i)
{
    int32_t off = 0;
    uint32_t pa = R.code_full;
    switch (P.sig) {
    case SIG_PATTERN:
        return (uint16_t)(int16_t)(((k * CHUNK + i) & 15) * 20 - 160) | (((k + i) & 0xFFFu) << 16);
    case SIG_CARRIER: case SIG_STOP:
        off = (int32_t)lroundf(P.f1 * 1.048576f);
        break;
    case SIG_PASQ: {
        uint32_t per = (uint32_t)((uint64_t)P.rate * P.sq_ms / 1000);
        if (per < 2) per = 2;
        pa = (upd_n % per) < per / 2 ? R.code_full : P.pa_lo;
        break;
    }
    case SIG_TWO:
        if (pq_i >= pq_n) {
            const float w1 = 6.2831853f * P.f1 / LR_POLAR_IN_RATE, w2 = 6.2831853f * P.f2 / LR_POLAR_IN_RATE;
            const float a = 0.5f * P.amp;
            float I = a * (cosf(ph1) + cosf(ph2)), Q = a * (sinf(ph1) + sinf(ph2));
            ph1 += w1; ph2 += w2;
            if (ph1 > 6.2831853f) ph1 -= 6.2831853f;
            if (ph2 > 6.2831853f) ph2 -= 6.2831853f;
            pq_n = lr_polar_push(&pol, I, Q, pq, 32); pq_i = 0;
        }
        off = pq[pq_i].freq_units; pa = pq[pq_i].pa_code; pq_i++;
        R.clamped = pol.clamped; R.frozen = pol.frozen;
        break;
    }
    // amplitude/frequency alignment: delay the PA code by adly updates (negative: not yet)
    if (P.adly > 0) {
        uint16_t d = pa_hist[upd_n % P.adly];
        pa_hist[upd_n % P.adly] = (uint16_t)pa;
        pa = d;
    }
    upd_n++;
    if (off > 32767) off = 32767;
    if (off < -32767) off = -32767;
    return (uint16_t)(int16_t)off | ((pa & 0xFFFu) << 16);
}

// TX path for the RF signals: endless carrier (SetTxTestMode 2) at P.hz, P.pwr, HF PA.
static int tx_setup(void)
{
    const uint32_t hz = lr2021_iq_correct_hz(P.hz, B->freq_ppb);
    const uint8_t freq[4] = {(uint8_t)(hz >> 24), (uint8_t)(hz >> 16), (uint8_t)(hz >> 8), (uint8_t)hz};
    const uint8_t type = 0x0A, pa[3] = {0x80, 0x67, 28}, power[2] = {(uint8_t)(int8_t)P.pwr, 4}, mode = 2;
    int e = lr2021_iq_board_rfsw(H, B);
    if (!e) e = put(0x0111, NULL, 0);
    if (!e) e = put(0x0207, &type, 1);
    if (!e) e = put(0x0200, freq, 4);
    if (P.path == 0) {
        if (!e) e = put(0x0202, pa, 3);
        if (!e) e = put(0x0203, power, 2);
        if (!e) e = put(0x020E, &mode, 1);           // SetTxTestMode: carrier (PA level fixed on 2.4 GHz)
    } else {
        // OOK packet of 32767 I/Q pairs at prate, as lrtx/lr2021-sdr. Only a few pairs are queued:
        // when the FIFO runs dry the packet goes on as a steady carrier until its end (lr2021-re
        // raw-iq.md), and there the PA code acts live. The blob then owns the FIFO.
        const uint32_t r = P.prate, count = 32767, bytes = 2 * count;
        const uint8_t mod[7] = {(uint8_t)(r >> 24), (uint8_t)(r >> 16), (uint8_t)(r >> 8), (uint8_t)r, 0, 226, 0};
        const uint8_t pkt[6] = {0, 32, 0, (uint8_t)(bytes >> 8), (uint8_t)bytes, 0}, sync[5] = {0}, fallback = 3;
        const uint8_t c93[7] = {(uint8_t)(count >> 8), (uint8_t)count, (uint8_t)(r >> 24), (uint8_t)(r >> 16), (uint8_t)(r >> 8), (uint8_t)r, 0};
        if (!e) e = put(0x0281, mod, 7);
        if (!e) e = put(0x0282, pkt, 6);
        if (!e) e = put(0x0284, sync, 5);
        if (!e) e = put(0x0202, pa, 3);
        if (!e) e = put(0x0203, power, 2);
        if (!e) e = put(0x0206, &fallback, 1);
        if (!e) e = H->write32(H->context, 0xF3002C, 0x804000);
        if (!e) e = H->write32(H->context, 0xF30034, 0x3FC);
        if (!e) e = put(0x0293, c93, 7);
        const uint8_t all[4] = {0xFF, 0xFF, 0xFF, 0xFF};
        if (!e) e = put(0x011F, NULL, 0);            // ClearTxFifo
        if (!e) e = put(0x0116, all, 4);
        static uint8_t pre[2 * 255];
        for (int i = 0; i < P.pre; i++) { pre[2 * i] = P.pamp; pre[2 * i + 1] = 0; }
        if (!e && P.pre) e = H->write_fifo(H->context, pre, 2 * P.pre);
        const uint32_t ticks = (uint32_t)((count / (double)r + 1.0) * 32000);
        const uint8_t t[3] = {(uint8_t)(ticks >> 16), (uint8_t)(ticks >> 8), (uint8_t)ticks};
        if (!e && P.w800 && !P.w800_at) e = H->write32(H->context, 0xF30800, P.w800);
        if (!e) e = H->read32(H->context, 0xF30800, &R.r800[0]);
        if (!e) e = put(0x020D, t, 3);               // SetTx
        if (!e) esp_rom_delay_us((uint32_t)(2e6 * P.pre / r) + 2000);   // let the prefill play out
        if (!e && P.w800 && P.w800_at) e = H->write32(H->context, 0xF30800, P.w800);
        if (!e) e = H->read32(H->context, 0xF30800, &R.r800[1]);
        if (!e) e = H->read32(H->context, 0xF3003C, &R.r800[2]);
        const uint8_t junk[64] = {0};
        if (!e) e = H->write_fifo(H->context, junk, 64);   // does the running packet eat FIFO data?
        if (!e) esp_rom_delay_us(20000);
        if (!e) e = H->read32(H->context, 0xF3003C, &R.r800[3]);
    }
    uint32_t v = 0;
    if (!e) e = H->read32(H->context, 0xF4031C, &v);
    R.code_full = v & 0xFFF;
    if (!e) e = H->read32(H->context, 0xF40144, &R.base_word);
    return e;
}

static void be32(uint8_t *p, uint32_t v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; }

static void test_task(void *arg)
{
    (void)arg;
    memset(&R, 0, sizeof(R));
    strcpy(R.why, "?");
    void *c = H->context;
    H->lock(c);
    lr2021_iq_profile prof;
    int e = H->snapshot(c, &prof);
    bool fast = false;
    R.stage = 1;
    if (!e) e = H->standby(c);
    if (!e) e = load_blob();
    R.stage = 2;
    const bool rf = P.sig != SIG_PATTERN;
    if (!e) e = rf ? tx_setup() : put(0x0129, NULL, 0);   // carrier, or FS (synthesizer on, no RF)
    gen_reset();
    if (!e) e = irq_route(DIO_IRQ, IRQ_BIT);
    if (!e) { e = H->fast(c, true); fast = !e; }
    // update cost: the loop's own cycles (ovh) on top of the delay; the boundary costs bnd
    const double per = 32e6 / P.rate;
    R.cyc = per > P.ovh + 1 ? (uint32_t)(per - P.ovh + 0.5) : 1;
    R.cycf = R.cyc > P.bnd + 1 ? R.cyc - P.bnd : 1;
    uint8_t cmd[18] = {0x01, 0x2D, 0x02};
    be32(cmd + 3, R.cyc); be32(cmd + 7, R.cycf);
    cmd[11] = P.maxmiss >> 8; cmd[12] = P.maxmiss; cmd[13] = 1; be32(cmd + 14, IRQ_BIT);
    R.stage = 3;
    if (!e) e = busy_low(100000);
    if (!e) e = rx_lr_raw(cmd, sizeof(cmd)) ? LR2021_IQ_IO : 0;
    static uint8_t buf[2 + 4 * CHUNK];
    uint64_t prev = 0;
    R.gap_min = UINT32_MAX;
    R.stage = 4;
    if (!e) esp_rom_delay_us(300);                     // the blob clears the FIFO first
    bool busy = true;                                  // chunk 0 goes out unasked
    const uint32_t last = P.sig == SIG_STOP ? P.chunks - 1 : P.chunks;   // stop: no end record
    for (uint32_t k = 0; !e && k <= last; k++) {
        uint64_t t = esp_timer_get_time();
        if (k > 0) {
            // request = falling edge of BUSY, which the blob drives (no SPI traffic while waiting)
            uint64_t to = t + 1200000;
            for (;;) {
                bool now = board_lr_busy() != 0;
                R.polls++;
                if (!now && busy) { busy = false; break; }
                busy = now;
                if (esp_timer_get_time() > to) { e = LR2021_IQ_TIMEOUT; strcpy(R.why, "no request"); break; }
            }
            if (!e && rf && allowed_fn && !allowed_fn()) { strcpy(R.why, "not allowed"); break; }
            if (e) break;
            t = esp_timer_get_time();
            R.edges++;
        }
        if (k == 1) R.t_first = t;                     // chunk 0 -> request 1 is chunk 0's own arrival
        if (k > 0) {
            uint32_t g = (uint32_t)(t - prev);
            if (k > 1 && g < R.gap_min) R.gap_min = g;   // edge 1 follows edge 0 by the first chunk's arrival
            if (k > 1 && g > R.gap_max) R.gap_max = g;
        }
        prev = t; R.t_last = t;
        buf[0] = 0x00; buf[1] = 0x02;
        for (int i = 0; i < CHUNK; i++) {
            uint32_t rec;
            if (k == P.chunks) rec = 0x80000000u;    // end of transmission
            else { rec = gen_record(k, i); R.sum_sent += rec; }
            buf[2 + 4 * i] = rec; buf[3 + 4 * i] = rec >> 8; buf[4 + 4 * i] = rec >> 16; buf[5 + 4 * i] = rec >> 24;
        }
        if (rx_lr_raw(buf, sizeof(buf))) { e = LR2021_IQ_IO; break; }
        R.stat_fifo = ((uint16_t)buf[0] << 8) | buf[1];
        uint32_t lat = (uint32_t)(esp_timer_get_time() - t);
        if (lat > R.lat_max) R.lat_max = lat;
        R.sent = k + 1;
    }
    R.stage = 5;
    // BUSY is still low from the last request: let the blob reach the end record (one chunk)
    // and SetFs before waiting for BUSY
    esp_rom_delay_us((uint32_t)((P.sig == SIG_STOP ? P.maxmiss + 3 : 2) * 1e6 * CHUNK / P.rate) + 1000);
    int e2 = busy_low(1500000);                        // the blob ends on the end record (or its watchdog)
    if (!e) e = e2;
    uint8_t s[68];
    const uint8_t c3[3] = {0x01, 0x2D, 0x03}, c4[3] = {0x01, 0x2D, 0x04};
    if (!e2 && !call(c3, 3, s, sizeof(s)))
        for (int i = 0; i < 17; i++) R.st[i] = ((uint32_t)s[4 * i] << 24) | ((uint32_t)s[4 * i + 1] << 16) | ((uint32_t)s[4 * i + 2] << 8) | s[4 * i + 3];
    if (!e2 && !call(c4, 3, s, 32))
        for (int i = 0; i < 8; i++) R.probe[i] = ((uint32_t)s[4 * i] << 24) | ((uint32_t)s[4 * i + 1] << 16) | ((uint32_t)s[4 * i + 2] << 8) | s[4 * i + 3];
    if (fast) H->fast(c, false);
    H->standby(c);
    // the reset clears PRAM; the receiver profile comes back
    int r = H->reset(c);
    if (!r) r = H->restore(c, &prof);
    R.error = e ? e : r;
    if (!strcmp(R.why, "?")) strcpy(R.why, e ? "error" : "ok");
    H->unlock(c);
    atomic_store(&running, false);
    vTaskDelete(NULL);
}

// ---- lrssb iq: I/Q samples through the OOK packet engine; the blob restarts the packets -------
static struct {
    uint32_t chunks, bytes, polls, lat_max, gap_max, t_us;
    uint32_t gap[24], hi[24];       // first chunks: request gap; us BUSY was high before the fall
    int rec_err;
    uint32_t recoveries, tail, stalled, last_hi, short_hi, short_max, ended_at;
    uint32_t pauses, pause_ms, end_max_us, res_max_us, vox_fail;   // speech pauses: count, total, blob end / restart time
} Q;

// envelope sawtooth (amp 0.25..1 x pamp, iq_saw Hz), Q = 0: lost or repeated samples shift the saw.
// Every packet restart delays the stream by ~64 us (measured, both rates, no samples lost): the
// generator skips iq_skip samples of signal time at each packet boundary to stay on time.
static uint32_t q_n, q_t;
static uint32_t iq_skip_now(void);
enum { IQS_SAW, IQS_AUDIO, IQS_TWO };
static const char *IQS_NAMES[] = {"saw", "audio", "two"};
static bool (*audio_pop)(int16_t *);
static unsigned (*audio_level)(void);
void lr_ssb_set_audio(bool (*pop)(int16_t *), unsigned (*level)(void)) { audio_pop = pop; audio_level = level; }
#define AUDIO_DEPTH 800                             // samples kept buffered at the start: 100 ms latency

// 8 kHz analytic source -> iq_rate (8000 x L, L 2..8): polyphase windowed-sinc low-pass, 3.6 kHz
#define IP_K 12                                     // taps per phase
static float ip_h[8][IP_K], ip_xi[IP_K], ip_xq[IP_K], tw_a1, tw_a2;
static unsigned ip_L, ip_p, ip_skip;
static struct { uint32_t under, pops, clips, dropped, depth0, adj_drop, adj_ins, dmin, dmax, faded; float peak; } A;
static uint32_t pkt_pos;                            // pairs of the current packet generated so far
static uint32_t q_quiet;                            // consecutive output pairs below iq_qlvl
static atomic_int car_state;                        // lr_ssb_carrier()
static uint32_t s_quiet;                            // consecutive 8 kHz source samples below vox_thr
#define VOX_PRE 160                                 // 20 ms of history played before the speech onset
static int16_t vx_hist[VOX_PRE], vx_pend[VOX_PRE];
static unsigned vx_hw, vx_pn, vx_pr;
static void ip_init(void)
{
    ip_L = P.iq_rate / 8000;
    const unsigned n = IP_K * ip_L;
    const float fc = 3600.0f / P.iq_rate;
    float h[IP_K * 8], sum = 0;
    for (unsigned k = 0; k < n; k++) {
        const float m = k - (n - 1) / 2.0f, x = 6.2831853f * fc * m;
        const float w = 0.42f - 0.5f * cosf(6.2831853f * k / (n - 1)) + 0.08f * cosf(12.566371f * k / (n - 1));
        h[k] = (fabsf(x) < 1e-6f ? 2 * fc : sinf(x) / (3.14159265f * m)) * w;
        sum += h[k];
    }
    for (unsigned k = 0; k < n; k++) ip_h[k % ip_L][k / ip_L] = h[k] * ip_L / sum;
    memset(ip_xi, 0, sizeof(ip_xi)); memset(ip_xq, 0, sizeof(ip_xq));
    ip_p = 0; ip_skip = 0; tw_a1 = tw_a2 = 0;
    memset(&A, 0, sizeof(A)); A.dmin = 0xFFFFFFFF;
    pkt_pos = 0; q_quiet = 0; s_quiet = 0; vx_hw = vx_pn = vx_pr = 0;
    tx_dsp_reset();
    // audio: start with AUDIO_DEPTH samples buffered. A full ring would overflow (the oldest samples
    // dropped: time jumps) and an empty one underrun on the first late PC frame.
    if (P.iq_src == IQS_AUDIO && audio_pop && audio_level) {
        int16_t d;
        while (audio_level() > AUDIO_DEPTH && audio_pop(&d)) A.dropped++;
        for (int i = 0; i < 50 && audio_level() < AUDIO_DEPTH; i++) vTaskDelay(pdMS_TO_TICKS(10));
        A.depth0 = audio_level();
    }
}
static void src8k(float *I, float *Q)
{
    if (P.iq_src == IQS_TWO) {                     // two equal tones, peak envelope 1
        *I = 0.5f * (cosf(tw_a1) + cosf(tw_a2)); *Q = 0.5f * (sinf(tw_a1) + sinf(tw_a2));
        tw_a1 = fmodf(tw_a1 + 6.2831853f * P.f1 / 8000, 6.2831853f);
        tw_a2 = fmodf(tw_a2 + 6.2831853f * P.f2 / 8000, 6.2831853f);
        return;
    }
    int16_t pcm = 0, d;
    // buffer regulation (PC/microphone clock vs the LR2021's): keep AUDIO_DEPTH +-50 ms, correcting by
    // one sample at a time in pauses of the output (inaudible), or anyway close to the ends
    const unsigned dep = audio_level ? audio_level() : AUDIO_DEPTH;
    if (dep < A.dmin) A.dmin = dep;
    if (dep > A.dmax) A.dmax = dep;
    const bool silent = q_quiet > P.iq_rate / 100;
    if (dep > AUDIO_DEPTH + 400 && (silent || dep > 3200) && audio_pop && audio_pop(&d)) A.adj_drop++;
    if (vx_pr < vx_pn) pcm = vx_pend[vx_pr++];      // after a speech pause: the onset and what preceded it
    else if (dep + 400 < AUDIO_DEPTH && (silent || dep < 80)) A.adj_ins++;            // this sample: 0, nothing popped
    else if (audio_pop && audio_pop(&pcm)) A.pops++;
    else A.under++;
    s_quiet = abs(pcm) < P.vox_thr ? s_quiet + 1 : 0;
    tx_dsp_analytic(pcm, I, Q);
}
static void ip_next(float *I, float *Q)
{
    if (ip_p == 0) {
        memmove(ip_xi + 1, ip_xi, (IP_K - 1) * sizeof(float)); memmove(ip_xq + 1, ip_xq, (IP_K - 1) * sizeof(float));
        src8k(ip_xi, ip_xq);
    }
    float i = 0, q = 0;
    for (unsigned k = 0; k < IP_K; k++) { i += ip_h[ip_p][k] * ip_xi[k]; q += ip_h[ip_p][k] * ip_xq[k]; }
    *I = i; *Q = q;
    if (++ip_p == ip_L) ip_p = 0;
}
static void iq_gen_sig(uint8_t *b, size_t pairs)
{
    for (size_t j = 0; j < pairs; j++, q_n++) {
        if (pkt_pos == P.iq_count) { pkt_pos = 0; ip_skip = iq_skip_now(); }
        pkt_pos++;
        float I, Q;
        for (; ip_skip; ip_skip--) ip_next(&I, &Q);   // restart delay: stay on time (see iq_gen)
        ip_next(&I, &Q);
        I *= P.pamp; Q *= P.pamp;
        // fade out before / in after the packet boundary: the restart's carrier phase jump (0 or ~-130 deg,
        // random) then falls at zero amplitude instead of clicking in the middle of a word
        const uint32_t fade = (uint32_t)((uint64_t)P.iq_fade * P.iq_rate / 1000000);
        if (fade) {                                // (also a soft start: the first packet fades in)
            const uint32_t to_end = P.iq_count - pkt_pos + 1, since = pkt_pos - 1;   // pairs to the boundary / after it
            const uint32_t k = to_end <= fade ? to_end - 1 : since < fade ? since : fade;
            if (k < fade) {
                const float g = 0.5f - 0.5f * cosf(3.14159265f * k / fade);
                I *= g; Q *= g;
                if (k == 0) A.faded++;
            }
        }
        float r = sqrtf(I * I + Q * Q);
        if (r > A.peak) A.peak = r;
        q_quiet = r < P.iq_qlvl ? q_quiet + 1 : 0;
        if (r > 63) { I *= 63 / r; Q *= 63 / r; A.clips++; }
        if (P.iq_pd) lrtx_predistort(&I, &Q);
        long qi = lrintf(I), qq = lrintf(Q);
        b[2 * j] = (uint8_t)(int8_t)(qi > 127 ? 127 : qi < -128 ? -128 : qi);
        b[2 * j + 1] = (uint8_t)(int8_t)(qq > 127 ? 127 : qq < -128 ? -128 : qq);
    }
}
static uint32_t iq_skip_now(void) { return P.iq_skip >= 0 ? (uint32_t)P.iq_skip : (uint32_t)lroundf(64e-6f * P.iq_rate); }
static void iq_gen(uint8_t *b, size_t pairs)
{
    if (P.iq_src != IQS_SAW) { iq_gen_sig(b, pairs); return; }
    for (size_t i = 0; i < pairs; i++, q_n++, q_t++) {
        if (q_n && q_n % P.iq_count == 0) q_t += iq_skip_now();
        const uint32_t per = P.iq_rate / (P.iq_saw ? P.iq_saw : 1);
        const float x = (float)(q_t % per) / per;
        b[2 * i] = (uint8_t)(int8_t)lroundf(P.pamp * (0.25f + 0.75f * x));
        b[2 * i + 1] = 0;
    }
}

// Speech pause: the carrier is off (the blob ends when its FIFO runs dry, then standby). The ring
// stays at AUDIO_DEPTH, the oldest samples are consumed here (in real time, through the microphone
// chain) and watched; the first one at or above vox_thr ends the pause with the last VOX_PRE samples
// queued first. Returns 0 for speech, 1 when TX is no longer allowed, or an error.
static bool vox_on(void) { return P.vox && P.iq_src == IQS_AUDIO && audio_pop && audio_level; }
static int vox_pause(void *c, bool *fast)
{
    const uint64_t t0 = esp_timer_get_time();
    int e = 0, shorts = 0;
    static uint8_t z[2 + 512] = {0x00, 0x02};
    // the blob ends ~FIFO (<= 1000 B, 16 ms) + iq_dry loops after the last chunk; wait for that, then
    // check: our frames are answered at once (BUSY high only briefly) by the ROM loop. A running blob
    // would hold BUSY high until the 512 bytes drained below iq_thr (>= 0.5 ms).
    vTaskDelay(pdMS_TO_TICKS(40));
    while (shorts < 3) {
        if (esp_timer_get_time() - t0 > 500000) { Q.vox_fail++; return LR2021_IQ_TIMEOUT; }
        if (busy_low(100000)) continue;
        if (rx_lr_raw(z, sizeof(z))) return LR2021_IQ_IO;
        esp_rom_delay_us(2);
        const uint64_t t = esp_timer_get_time();
        while (board_lr_busy() && esp_timer_get_time() - t < 5000) {}
        if (esp_timer_get_time() - t < 200) shorts++;
        else { shorts = 0; vTaskDelay(pdMS_TO_TICKS(5)); }
    }
    if (*fast) { H->fast(c, false); *fast = false; }
    e = H->standby(c);
    atomic_store(&car_state, 2);
    const uint32_t te = (uint32_t)(esp_timer_get_time() - t0);
    if (te > Q.end_max_us) Q.end_max_us = te;
    Q.pauses++;
    if (e) return e;
    for (;;) {
        if (allowed_fn && !allowed_fn()) { e = 1; break; }
        bool speech = false;
        int16_t d;
        while (!speech && audio_level() > AUDIO_DEPTH && audio_pop(&d)) {
            vx_hist[vx_hw++ % VOX_PRE] = d;
            if (abs(d) >= P.vox_thr) speech = true;
        }
        if (speech) {
            const unsigned n = vx_hw < VOX_PRE ? vx_hw : VOX_PRE;
            for (unsigned i = 0; i < n; i++) vx_pend[i] = vx_hist[(vx_hw - n + i) % VOX_PRE];
            vx_pn = n; vx_pr = 0; vx_hw = 0; s_quiet = 0;
            break;
        }
        vTaskDelay(1);
    }
    Q.pause_ms += (uint32_t)((esp_timer_get_time() - t0) / 1000);
    return e;
}

static void iq_task(void *arg)
{
    (void)arg;
    memset(&R, 0, sizeof(R)); memset(&Q, 0, sizeof(Q));
    strcpy(R.why, "?");
    void *c = H->context;
    H->lock(c);
    lr2021_iq_profile prof;
    int e = H->snapshot(c, &prof);
    bool fast = false;
    R.stage = 1;
    q_n = q_t = 0;
    if (P.iq_src != IQS_SAW) ip_init();
    const uint32_t total = (uint32_t)((uint64_t)P.iq_ms * P.iq_rate / 1000);   // pairs to send
    uint64_t t0 = 0, prev = 0;
    bool recover, pause, loaded = false;
    uint64_t t_res = 0;
setup:
    recover = false; pause = false;
    if (!e) { e = H->standby(c); if (e && Q.recoveries) Q.rec_err = 100 + e; }
    // on a recovery the blob is still installed (it ended cleanly); writing PRAM under its installed
    // hooks makes the chip hang, so it is not loaded again
    if (!e && !loaded) { e = load_blob(); loaded = !e; }
    R.stage = 2;
    const uint32_t hz = lr2021_iq_correct_hz(P.hz, B->freq_ppb), r = P.iq_rate, count = P.iq_count, bytes = 2 * count;
    const uint8_t freq[4] = {(uint8_t)(hz >> 24), (uint8_t)(hz >> 16), (uint8_t)(hz >> 8), (uint8_t)hz};
    const uint8_t type = 0x0A, pa[3] = {P.iq_pa[0], P.iq_pa[1], P.iq_pa[2]}, power[2] = {(uint8_t)(int8_t)P.pwr, P.iq_ramp}, fallback = 3;
    const uint8_t mod[7] = {(uint8_t)(r >> 24), (uint8_t)(r >> 16), (uint8_t)(r >> 8), (uint8_t)r, 0, 226, 0};
    const uint8_t pkt[6] = {0, 32, 0, (uint8_t)(bytes >> 8), (uint8_t)bytes, 0}, sync[5] = {0};
    const uint8_t c93[7] = {(uint8_t)(count >> 8), (uint8_t)count, (uint8_t)(r >> 24), (uint8_t)(r >> 16), (uint8_t)(r >> 8), (uint8_t)r, 0};
    const uint32_t ticks = (uint32_t)((count / (double)r + 1.0) * 32000);
    if (!e && P.iq_rfsw) e = lr2021_iq_board_rfsw(H, B);
    if (!e) e = put(0x0111, NULL, 0);
    if (!e) e = put(0x0207, &type, 1);
    if (!e) e = put(0x0200, freq, 4);
    if (!e) e = put(0x0281, mod, 7);
    if (!e) e = put(0x0282, pkt, 6);
    if (!e) e = put(0x0284, sync, 5);
    if (!e) e = put(0x0202, pa, 3);
    if (!e) e = put(0x0203, power, 2);
    if (!e) e = put(0x0206, &fallback, 1);
    if (!e) e = H->write32(c, 0xF3002C, 0x804000);
    if (!e) e = H->write32(c, 0xF30034, 0x3FC);
    if (!e) e = put(0x0293, c93, 7);
    const uint8_t all[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    if (!e) e = put(0x011F, NULL, 0);
    if (!e) e = put(0x0116, all, 4);
    if (e && Q.recoveries && !Q.rec_err) Q.rec_err = 300 + e;
    static uint8_t buf[2 + 512];
    pkt_pos = 0;                                       // a new first packet starts with the prefill
    static uint8_t pre[1000];
    iq_gen(pre, 500);                                  // prefill 1000 bytes
    if (!e) e = H->write_fifo(c, pre, 1000);
    const uint8_t t[3] = {(uint8_t)(ticks >> 16), (uint8_t)(ticks >> 8), (uint8_t)ticks};
    if (!e) { uint32_t v = 0; e = H->read32(c, 0xF4031C, &v); R.code_full = v & 0xFFF; }
    if (!e) { e = H->fast(c, true); fast = !e; }
    uint8_t cmd[18] = {0x01, 0x2D, 0x06, (uint8_t)(P.iq_thr >> 8), (uint8_t)P.iq_thr,
                       (uint8_t)(P.iq_maxrest >> 8), (uint8_t)P.iq_maxrest};
    be32(cmd + 7, P.iq_dry); cmd[11] = t[0]; cmd[12] = t[1]; cmd[13] = t[2];
    be32(cmd + 14, P.iq_rereq);
    // SetTx, then the blob at once: the 1000 prefilled bytes last only 7.8 ms at 64 kS/s, so
    // nothing else may sit between TX start and the blob taking over the flow control
    uint8_t settx[5] = {0x02, 0x0D, t[0], t[1], t[2]};
    R.stage = 3;
    if (!e) e = busy_low(100000);
    if (!e) e = rx_lr_raw(settx, sizeof(settx)) ? LR2021_IQ_IO : 0;
    if (!e) e = busy_low(5000);
    if (!e) e = rx_lr_raw(cmd, sizeof(cmd)) ? LR2021_IQ_IO : 0;
    if (e && Q.recoveries && !Q.rec_err) Q.rec_err = 400 + e;
    if (!e) {                                          // the command takes BUSY high; the blob drops it later
        uint64_t to = esp_timer_get_time() + 2000;
        while (!board_lr_busy() && esp_timer_get_time() < to) {}
    }
    if (!t0) t0 = esp_timer_get_time();
    atomic_store(&car_state, e ? 0 : 1);
    if (t_res) { const uint32_t d = (uint32_t)(esp_timer_get_time() - t_res); if (d > Q.res_max_us) Q.res_max_us = d; t_res = 0; }
    bool busy = true;
    R.stage = 4;
    while (!e && q_n < total) {
        // request = BUSY low. Every SPI frame (ours included) takes BUSY high in hardware and only
        // the blob lowers it, once per request: so the level is enough and a missed edge (this
        // task preempted for longer than BUSY was high) can't stall the stream.
        uint64_t to = esp_timer_get_time() + 1200000, t_in = esp_timer_get_time();
        (void)busy;
        for (;;) {
            bool now = board_lr_busy() != 0;
            Q.polls++;
            if (!now) { Q.last_hi = (uint32_t)(esp_timer_get_time() - t_in); if (Q.chunks < 24) Q.hi[Q.chunks] = Q.last_hi; break; }
            if (esp_timer_get_time() > to) { e = LR2021_IQ_TIMEOUT; strcpy(R.why, "no request"); break; }
        }
        if (e) break;
        if (allowed_fn && !allowed_fn()) { strcpy(R.why, "not allowed"); break; }
        if (P.iq_stall && !Q.stalled && q_n > (uint64_t)P.iq_stall_at * r / 1000) { Q.stalled = 1; esp_rom_delay_us(P.iq_stall); }
        // BUSY high only briefly after our frame: the ROM main loop answers it, not the blob (it ended)
        if (Q.chunks && Q.last_hi < 200) { if (++Q.short_hi > Q.short_max) Q.short_max = Q.short_hi; if (Q.short_hi == 3 && !Q.ended_at) Q.ended_at = Q.chunks; }
        else Q.short_hi = 0;
        // The blob has ended mid-stream (the FIFO ran dry: a late chunk; it stops the carrier after
        // iq_dry loops): set the transmitter up again and go on (~tens of ms gap instead of silence)
        if (Q.short_hi >= 3) { recover = true; strcpy(R.why, "blob ended"); break; }
        // speech pause (source quiet for vox_ms): stop feeding, the carrier goes off with the dry FIFO
        if (vox_on() && s_quiet > P.vox_ms * 8) { pause = true; break; }
        uint64_t t = esp_timer_get_time();
        if (prev && t - prev > Q.gap_max) Q.gap_max = (uint32_t)(t - prev);
        if (Q.chunks < 24) Q.gap[Q.chunks] = prev ? (uint32_t)(t - prev) : 0;
        prev = t;
        buf[0] = 0x00; buf[1] = 0x02;
        iq_gen(buf + 2, P.iq_chunk / 2);
        if (rx_lr_raw(buf, 2 + P.iq_chunk)) { e = LR2021_IQ_IO; break; }
        esp_rom_delay_us(2);                           // BUSY rises with the frame
        uint32_t lat = (uint32_t)(esp_timer_get_time() - t);
        if (lat > Q.lat_max) Q.lat_max = lat;
        Q.chunks++; Q.bytes += P.iq_chunk;
    }
    if (pause && !e) {
        e = vox_pause(c, &fast);
        if (!e) { Q.short_hi = 0; prev = 0; t_res = esp_timer_get_time(); goto setup; }
        if (e == 1) { e = 0; strcpy(R.why, "not allowed"); }
    }
    if (recover && !e && q_n < total && (!allowed_fn || allowed_fn()) && Q.recoveries < 50) {
        Q.recoveries++;
        if (fast) { H->fast(c, false); fast = false; }
        Q.short_hi = 0; prev = 0; strcpy(R.why, "?");
        goto setup;
    }
    // end quietly: one more chunk faded out, then zeros, then the FIFO runs dry and the blob stops. A dry engine
    // plays the old bytes of the circular FIFO (1020) again until iq_dry is over: they all have to be zeros
    // (with 3 chunks of 256 a 5 ms piece of the last speech followed).
    const int tail = 1 + (1020 + (int)P.iq_chunk - 1) / (int)P.iq_chunk + 1;
    for (int k = 0; !e && k < tail; k++) {
        uint64_t to = esp_timer_get_time() + 100000;
        while (board_lr_busy() && esp_timer_get_time() < to) {}
        if (board_lr_busy()) break;
        memset(buf, 0, sizeof(buf)); buf[1] = 0x02;
        if (!k) {
            const uint32_t n = P.iq_chunk / 2;
            iq_gen(buf + 2, n);
            for (uint32_t j = 0; j < n; j++) {
                const float g = 0.5f + 0.5f * cosf(3.14159265f * (j + 1) / n);
                for (int q = 0; q < 2; q++) buf[2 + 2 * j + q] = (uint8_t)(int8_t)lrintf(g * (int8_t)buf[2 + 2 * j + q]);
            }
        } else if (P.iq_src != IQS_SAW && P.iq_pd) for (uint32_t j = 0; j < P.iq_chunk / 2; j++) {
            float I = 0, Qv = 0; lrtx_predistort(&I, &Qv);
            buf[2 + 2 * j] = (uint8_t)(int8_t)lrintf(I); buf[3 + 2 * j] = (uint8_t)(int8_t)lrintf(Qv);
        }
        if (rx_lr_raw(buf, 2 + P.iq_chunk)) { e = LR2021_IQ_IO; break; }
        esp_rom_delay_us(2);
        Q.tail++;
    }
    Q.t_us = (uint32_t)(esp_timer_get_time() - t0);
    R.stage = 5;
    // the FIFO drains, the blob sees it dry for iq_dry loops and ends with SetFs
    esp_rom_delay_us((uint32_t)(1e6 * 512 / r) + 400000);
    int e2 = busy_low(2000000);
    if (!e) e = e2;
    if (e2) strcpy(R.why, "chip busy at the end");
    uint8_t s[68 * 4];
    const uint8_t c3[3] = {0x01, 0x2D, 0x03};
    int ce = e2 ? e2 : call(c3, 3, s, sizeof(s));
    if (!ce)
        for (int i = 0; i < 68; i++) R.st[i] = ((uint32_t)s[4 * i] << 24) | ((uint32_t)s[4 * i + 1] << 16) | ((uint32_t)s[4 * i + 2] << 8) | s[4 * i + 3];
    else {                                             // blob not answering: read its statistics from RAM
        R.stats_err = ce;
        for (int i = 0; i < 68; i++) { uint32_t v = 0; if (!H->read32(c, 0x807800 + 4 * i, &v)) R.st[i] = v; }
        uint32_t v = 0; if (!H->read32(c, 0xF30900, &v)) R.eng_end = v;
    }
    if (fast) H->fast(c, false);
    H->standby(c);
    int rr = H->reset(c);
    if (!rr) rr = H->restore(c, &prof);
    R.error = e ? e : rr;
    if (!strcmp(R.why, "?")) strcpy(R.why, e ? "error" : "ok");
    H->unlock(c);
    atomic_store(&car_state, 0);
    atomic_store(&running, false);
    vTaskDelete(NULL);
}

bool lr_ssb_active(void) { return atomic_load(&running); }
int lr_ssb_carrier(void) { return atomic_load(&car_state); }
void lr_ssb_set_vox(bool on, uint32_t ms) { P.vox = on; if (ms >= 50 && ms <= 10000) P.vox_ms = ms; }
bool lr_ssb_vox(uint32_t *ms) { if (ms) *ms = P.vox_ms; return P.vox; }

bool lr_ssb_begin(uint32_t hz, int pwr_half_db, bool (*allowed)(void), void (*say)(const char *))
{
    if (atomic_load(&running)) return true;
    if (pwr_half_db < -39) pwr_half_db = -39;          // HF PA SetTxParams range
    if (pwr_half_db > 24) pwr_half_db = 24;
    P.hz = hz; P.pwr = pwr_half_db;
    P.iq_src = IQS_AUDIO; P.iq_pd = 0; P.iq_rate = 32000; P.iq_count = 32000; P.iq_ms = LR_SSB_TOT_S * 1000;
    P.iq_thr = 480; P.iq_chunk = 256; P.iq_fade = 1000; P.iq_dry = 3000; P.iq_maxrest = 1000; P.iq_skip = -1;
    P.iq_rereq = 8000; P.pamp = 48;
    allowed_fn = allowed;
    if (rx_borrow(&H, &B)) { if (say) say("ERR: lrssb: LR2021 not available\r\n"); return false; }
    atomic_store(&running, true);
    if (xTaskCreatePinnedToCore(iq_task, "lrssb", 6144, NULL, configMAX_PRIORITIES - 2, NULL, 1) != pdPASS) {
        atomic_store(&running, false); if (say) say("ERR: lrssb: task\r\n"); return false;
    }
    return true;
}

static void show_iq(void (*say)(const char *))
{
    char s[400];
    for (int i = 0; i < 24 && i < (int)Q.chunks; i += 6) {
        snprintf(s, sizeof(s), "LRSSB iq chunk %d..: gap/high us %lu/%lu %lu/%lu %lu/%lu %lu/%lu %lu/%lu %lu/%lu\r\n", i,
                 (unsigned long)Q.gap[i], (unsigned long)Q.hi[i], (unsigned long)Q.gap[i + 1], (unsigned long)Q.hi[i + 1],
                 (unsigned long)Q.gap[i + 2], (unsigned long)Q.hi[i + 2], (unsigned long)Q.gap[i + 3], (unsigned long)Q.hi[i + 3],
                 (unsigned long)Q.gap[i + 4], (unsigned long)Q.hi[i + 4], (unsigned long)Q.gap[i + 5], (unsigned long)Q.hi[i + 5]);
        say(s);
    }
    static const char *why[] = {"-", "fifo dry (end)", "restart limit", "restart failed", "TX not running"};
    snprintf(s, sizeof(s), "LRSSB iq src=%s f1=%.0f f2=%.0f pd=%u%s | audio pops=%lu under=%lu peak=%.1f clips=%lu start: dropped=%lu depth=%lu | depth %lu..%lu adj -%lu/+%lu\r\n",
             IQS_NAMES[P.iq_src], P.f1, P.f2, P.iq_pd, P.iq_pd && !lrtx_pd_loaded() ? " (no table: identity)" : "",
             (unsigned long)A.pops, (unsigned long)A.under, A.peak, (unsigned long)A.clips, (unsigned long)A.dropped, (unsigned long)A.depth0,
             (unsigned long)(A.dmin == 0xFFFFFFFF ? 0 : A.dmin), (unsigned long)A.dmax, (unsigned long)A.adj_drop, (unsigned long)A.adj_ins);
    say(s);
    snprintf(s, sizeof(s), "LRSSB iq stats_err=%d eng_end=0x%08lX | fade=%lu us qlvl=%.1f faded=%lu tail=%lu | stall %lu us at %lu ms: short-high max %lu, blob gone at chunk %lu, recoveries %lu (err %d)\r\n",
             R.stats_err, (unsigned long)R.eng_end, (unsigned long)P.iq_fade, P.iq_qlvl, (unsigned long)A.faded, (unsigned long)Q.tail,
             (unsigned long)(Q.stalled ? P.iq_stall : 0), (unsigned long)P.iq_stall_at, (unsigned long)Q.short_max, (unsigned long)Q.ended_at, (unsigned long)Q.recoveries, Q.rec_err);
    say(s);
    snprintf(s, sizeof(s), "LRSSB iq pa=%02X %02X %u ramp=%u rfsw=%u\r\n", P.iq_pa[0], P.iq_pa[1], P.iq_pa[2], P.iq_ramp, P.iq_rfsw);
    say(s);
    snprintf(s, sizeof(s), "LRSSB iq vox=%u ms=%lu thr=%d | pauses=%lu (%lu ms off) end_max=%lu us restart_max=%lu us fail=%lu\r\n",
             P.vox, (unsigned long)P.vox_ms, P.vox_thr, (unsigned long)Q.pauses, (unsigned long)Q.pause_ms,
             (unsigned long)Q.end_max_us, (unsigned long)Q.res_max_us, (unsigned long)Q.vox_fail);
    say(s);
    snprintf(s, sizeof(s),
             "LRSSB iq cfg: rate=%lu count=%lu (packet %.3f s) skip=%lu ms=%lu saw=%lu Hz pamp=%u chunk=%lu rereq=%lu thr=%lu dry=%lu maxrest=%lu pwr=%d code=%lu\r\n",
             (unsigned long)P.iq_rate, (unsigned long)P.iq_count, (double)P.iq_count / P.iq_rate, (unsigned long)iq_skip_now(), (unsigned long)P.iq_ms,
             (unsigned long)P.iq_saw, P.pamp, (unsigned long)P.iq_chunk, (unsigned long)P.iq_rereq, (unsigned long)P.iq_thr, (unsigned long)P.iq_dry, (unsigned long)P.iq_maxrest, P.pwr,
             (unsigned long)R.code_full);
    say(s);
    snprintf(s, sizeof(s),
             "LRSSB iq last: running=%d result=%s err=%d stage=%d | host: chunks=%lu bytes=%lu in %.3f s (%.0f B/s) gap_max=%lu us lat_max=%lu us polls=%lu\r\n",
             (int)atomic_load(&running), R.why, R.error, R.stage, (unsigned long)Q.chunks, (unsigned long)Q.bytes, Q.t_us / 1e6,
             Q.t_us ? Q.bytes * 1e6 / Q.t_us : 0.0, (unsigned long)Q.gap_max, (unsigned long)Q.lat_max, (unsigned long)Q.polls);
    say(s);
    snprintf(s, sizeof(s),
             "LRSSB iq chip: restarts=%lu end=%s state=0x%02lX eng=0x%08lX wait_max=%lu start_max=%lu loops=%lu lvl_min=%lu falls=%lu lvl_max=%lu rereqs=%lu\r\n",
             (unsigned long)R.st[17], R.st[18] < 5 ? why[R.st[18]] : "?", (unsigned long)R.st[19], (unsigned long)R.st[24],
             (unsigned long)R.st[20], (unsigned long)R.st[21], (unsigned long)R.st[22], (unsigned long)R.st[23],
             (unsigned long)R.st[29], (unsigned long)R.st[30], (unsigned long)R.st[67]);
    say(s);
    snprintf(s, sizeof(s), "LRSSB iq trace (level at fall / max after): %lu/%lu %lu/%lu %lu/%lu %lu/%lu\r\n",
             (unsigned long)R.st[32], (unsigned long)R.st[33], (unsigned long)R.st[34], (unsigned long)R.st[35],
             (unsigned long)R.st[36], (unsigned long)R.st[37], (unsigned long)R.st[38], (unsigned long)R.st[39]);
    say(s);
    for (int k = 0; k < 4; k++) {
        const uint32_t *w = &R.st[40 + 6 * k];
        snprintf(s, sizeof(s), "LRSSB iq restart %d %s: F30838=%08lX F30800=%08lX F30904=%08lX F30014=%08lX F30010=%08lX F3003C=%lu\r\n",
                 k / 2 + 1, k % 2 ? "after SetTx" : "before    ", (unsigned long)w[0], (unsigned long)w[1], (unsigned long)w[2],
                 (unsigned long)w[3], (unsigned long)w[4], (unsigned long)w[5]);
        say(s);
    }
}

static void show(void (*say)(const char *))
{
    char s[400];
    const double span = R.edges > 2 ? (double)(R.t_last - R.t_first) : 0;
    const double per_chunk = R.sent > 2 ? span / (R.sent - 2) : 0;   // edges 1..sent-1: sent-2 chunk periods
    snprintf(s, sizeof(s),
             "LRSSB cfg: sig=%s rate=%lu chunks=%lu (%.2f s) ovh=%lu bnd=%lu maxmiss=%lu -> cyc=%lu cycf=%lu | hz=%lu pwr=%d f1=%.1f f2=%.1f amp=%.2f pa_lo=%lu sq_ms=%lu adly=%d path=%u prate=%lu pamp=%u pre=%u\r\n",
             SIG_NAMES[P.sig], (unsigned long)P.rate, (unsigned long)P.chunks, (double)P.chunks * CHUNK / P.rate, (unsigned long)P.ovh,
             (unsigned long)P.bnd, (unsigned long)P.maxmiss, (unsigned long)R.cyc, (unsigned long)R.cycf, (unsigned long)P.hz, P.pwr,
             P.f1, P.f2, P.amp, (unsigned long)P.pa_lo, (unsigned long)P.sq_ms, P.adly, P.path, (unsigned long)P.prate, P.pamp, P.pre);
    say(s);
    snprintf(s, sizeof(s), "LRSSB pkt: F30800 before 0x%08lX after 0x%08lX | F3003C 0x%lX -> 64 B written -> 0x%lX after 20 ms\r\n",
             (unsigned long)R.r800[0], (unsigned long)R.r800[1], (unsigned long)R.r800[2], (unsigned long)R.r800[3]);
    say(s);
    snprintf(s, sizeof(s), "LRSSB tx: code_full=%lu base_word=0x%08lX polar clamped=%lu frozen=%lu\r\n",
             (unsigned long)R.code_full, (unsigned long)R.base_word, (unsigned long)R.clamped, (unsigned long)R.frozen);
    say(s);
    const char *why[] = {"-", "end record", "no first chunk", "watchdog"};
    snprintf(s, sizeof(s),
             "LRSSB last: running=%d result=%s err=%d stage=%d sent=%lu edges=%lu | chip: flips=%lu miss=%lu maxrun=%lu upd=%lu "
             "sum=%s exit=%s fifo_lvl=%lu lvlmax=%lu\r\n",
             atomic_load(&running), R.why, R.error, R.stage, (unsigned long)R.sent, (unsigned long)R.edges,
             (unsigned long)R.st[0], (unsigned long)R.st[1], (unsigned long)R.st[2], (unsigned long)R.st[3],
             R.st[4] == R.sum_sent ? "ok" : "BAD", R.st[5] < 4 ? why[R.st[5]] : "?", (unsigned long)R.st[6], (unsigned long)R.st[16]);
    say(s);
    snprintf(s, sizeof(s),
             "LRSSB timing: edge gap min/max %lu/%lu us, mean %.2f us per chunk -> %.1f updates/s, request->sent max %lu us, "
             "fifo status 0x%04X polls %lu | probe 3C=%lu B0=%lu base=0x%lX size=0x%lX 1C=0x%lX irq=0x%lX\r\n",
             (unsigned long)(R.gap_min == UINT32_MAX ? 0 : R.gap_min), (unsigned long)R.gap_max, per_chunk,
             per_chunk > 0 ? CHUNK * 1e6 / per_chunk : 0.0, (unsigned long)R.lat_max, R.stat_fifo, (unsigned long)R.polls,
             (unsigned long)R.probe[0], (unsigned long)R.probe[1], (unsigned long)R.probe[2], (unsigned long)R.probe[3],
             (unsigned long)R.probe[4], (unsigned long)R.probe[5]);
    say(s);
    for (int j = 0; j < R.nseen; j++) {
        snprintf(s, sizeof(s), "LRSSB status seen: 0x%04X x%lu\r\n", R.seen[j], (unsigned long)R.seen_n[j]);
        say(s);
    }
}

// IRQ line check: raise/clear the IRQ bit from the blob and read DIO11 on the P4.
static void irq_check(int dio, uint32_t mask, void (*say)(const char *))
{
    char s[200];
    void *c = H->context;
    H->lock(c);
    lr2021_iq_profile prof;
    int e = H->snapshot(c, &prof);
    if (!e) e = H->standby(c);
    if (!e) e = load_blob();
    if (!e) e = irq_route(dio, mask);
    snprintf(s, sizeof(s), "LRSSB irq: dio=%d mask=0x%08lX setup err=%d gpio=%d\r\n", dio, (unsigned long)mask, e, board_lr_irq());
    say(s);
    static const char *what[] = {"force F2A008", "clear F2A00C", "rom 0x6ADC", "clear F2A00C"};
    static const uint8_t mode[] = {0, 1, 2, 1};
    for (int i = 0; !e && i < 4; i++) {
        uint8_t cmd[8] = {0x01, 0x2D, 0x05, mode[i], (mask >> 24) & 0xFF, (mask >> 16) & 0xFF, (mask >> 8) & 0xFF, mask & 0xFF}, r[8];
        int f = call(cmd, sizeof(cmd), r, 8);
        esp_rom_delay_us(50);
        busy_low(100000);
        uint8_t st[2] = {0, 0};
        rx_lr_raw(st, 2);                               // bare status read: stat1 bit 0 = IRQ pending?
        snprintf(s, sizeof(s), "LRSSB irq: %-13s err=%d status=0x%02X%02X%02X%02X routed=0x%02X%02X%02X%02X gpio=%d stat=%02X %02X\r\n", what[i], f,
                 r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], board_lr_irq(), st[0], st[1]);
        say(s);
    }
    H->standby(c);
    int rr = H->reset(c);
    if (!rr) rr = H->restore(c, &prof);
    H->unlock(c);
    if (rr) { snprintf(s, sizeof(s), "LRSSB irq: restore err=%d\r\n", rr); say(s); }
}

void lr_ssb_command(char **args, int n, void (*say)(const char *), bool (*allowed)(void))
{
    if (n < 2) { show(say); return; }
    const char *sub = args[1];
    if (!strcasecmp(sub, "set") && n >= 4) {
        uint32_t v = (uint32_t)strtoul(args[3], NULL, 10);
        const float fv = strtof(args[3], NULL);
        const int iv = atoi(args[3]);
        const char *k = args[2];
        int sg = -1;
        for (int j = 0; j < 5; j++) if (!strcasecmp(args[3], SIG_NAMES[j])) sg = j;
        if (!strcasecmp(k, "sig") && sg >= 0) P.sig = (uint8_t)sg;
        else if (!strcasecmp(k, "hz") && v >= 2400000000u && v <= 2500000000u) P.hz = v;
        else if (!strcasecmp(k, "pwr") && iv >= -39 && iv <= 24) P.pwr = iv;     // HF PA range, -19.5 .. +12 dBm
        else if (!strcasecmp(k, "f1") && fv >= -20000 && fv <= 20000) P.f1 = fv;
        else if (!strcasecmp(k, "f2") && fv >= -20000 && fv <= 20000) P.f2 = fv;
        else if (!strcasecmp(k, "amp") && fv > 0 && fv <= 1) P.amp = fv;
        else if (!strcasecmp(k, "pa_lo") && v <= 4095) P.pa_lo = v;
        else if (!strcasecmp(k, "sq_ms") && v >= 1 && v <= 5000) P.sq_ms = v;
        else if (!strcasecmp(k, "adly") && iv >= 0 && iv < DLY_MAX) P.adly = iv;
        else if (!strcasecmp(k, "path") && v <= 1) P.path = (uint8_t)v;
        else if (!strcasecmp(k, "prate") && v >= 1200 && v <= 100000) P.prate = v;
        else if (!strcasecmp(k, "pamp") && v >= 1 && v <= 127) P.pamp = (uint8_t)v;
        else if (!strcasecmp(k, "pre") && v <= 255) P.pre = (uint8_t)v;
        else if (!strcasecmp(k, "w800")) P.w800 = (uint32_t)strtoul(args[3], NULL, 0);
        else if (!strcasecmp(k, "w800_at") && v <= 1) P.w800_at = v;
        else if (!strcasecmp(k, "rate") && v >= 2000 && v <= 200000) P.rate = v;
        else if (!strcasecmp(k, "chunks") && v >= 2 && v <= 100000) P.chunks = v;
        else if (!strcasecmp(k, "ovh") && v < 400) P.ovh = v;
        else if (!strcasecmp(k, "bnd") && v < 4000) P.bnd = v;
        else if (!strcasecmp(k, "maxmiss") && v >= 1 && v < 60000) P.maxmiss = v;
        else if (!strcasecmp(k, "iq_rate") && v >= 2400 && v <= 200000) P.iq_rate = v;
        else if (!strcasecmp(k, "iq_count") && v >= 1000 && v <= 32767) P.iq_count = v;
        else if (!strcasecmp(k, "iq_ms") && v >= 100 && v <= MAX_TX_S * 1000) P.iq_ms = v;
        else if (!strcasecmp(k, "iq_saw") && v >= 1 && v <= 5000) P.iq_saw = v;
        else if (!strcasecmp(k, "iq_thr") && v >= 64 && v <= 1000) P.iq_thr = v;
        else if (!strcasecmp(k, "iq_chunk") && (v == 128 || v == 256 || v == 512)) P.iq_chunk = v;
        else if (!strcasecmp(k, "iq_rereq") && v >= 500) P.iq_rereq = v;
        else if (!strcasecmp(k, "iq_src") && n >= 4 && (!strcasecmp(args[3], "saw") || !strcasecmp(args[3], "audio") || !strcasecmp(args[3], "two")))
            P.iq_src = !strcasecmp(args[3], "saw") ? IQS_SAW : !strcasecmp(args[3], "audio") ? IQS_AUDIO : IQS_TWO;
        else if (!strcasecmp(k, "iq_pd") && v <= 1) P.iq_pd = (uint8_t)v;
        else if (!strcasecmp(k, "iq_fade") && v <= 20000) P.iq_fade = v;
        else if (!strcasecmp(k, "iq_stall") && v <= 100000) P.iq_stall = v;
        else if (!strcasecmp(k, "iq_stall_at") && v <= 30000) P.iq_stall_at = v;
        else if (!strcasecmp(k, "iq_qlvl") && fv >= 0 && fv <= 30) P.iq_qlvl = fv;
        else if (!strcasecmp(k, "iq_skip") && iv >= -1 && iv <= 64) P.iq_skip = iv;
        else if (!strcasecmp(k, "iq_dry") && v >= 1000) P.iq_dry = v;
        else if (!strcasecmp(k, "iq_maxrest") && v <= 1000) P.iq_maxrest = v;
        else if (!strcasecmp(k, "vox") && v <= 1) P.vox = (uint8_t)v;
        else if (!strncasecmp(k, "iq_pa", 5) && k[5] >= '0' && k[5] <= '2' && !k[6] && v <= 255) P.iq_pa[k[5] - '0'] = (uint8_t)v;
        else if (!strcasecmp(k, "iq_ramp") && v <= 255) P.iq_ramp = (uint8_t)v;
        else if (!strcasecmp(k, "iq_rfsw") && v <= 1) P.iq_rfsw = (uint8_t)v;
        else if (!strcasecmp(k, "vox_ms") && v >= 50 && v <= 10000) P.vox_ms = v;
        else if (!strcasecmp(k, "vox_thr") && iv >= 1 && iv <= 32767) P.vox_thr = iv;
        else { say("ERR: lrssb set sig pattern|carrier|pasq|two|stop | hz|pwr(-39..24)|f1|f2|amp|pa_lo|sq_ms|adly|rate|chunks|ovh|bnd|maxmiss <v>\r\n"); return; }
        show(say);
        return;
    }
    if (!strcasecmp(sub, "test") || !strcasecmp(sub, "run")) {
        // "test": sig pattern in FS, no RF. "run": the RF signals; TX must be armed (tx 1),
        // the receiver stopped; at most MAX_TX_S seconds.
        if (atomic_load(&running)) { say("ERR: lrssb running\r\n"); return; }
        const bool rf = !strcasecmp(sub, "run");
        if (rf == (P.sig == SIG_PATTERN)) { say(rf ? "ERR: lrssb run needs an RF sig (lrssb set sig ...)\r\n" : "ERR: lrssb test is for sig pattern\r\n"); return; }
        if (rf && (!allowed || !allowed())) { say("ERR: arm TX (tx 1) and stop the receiver first\r\n"); return; }
        if (rf && (double)P.chunks * CHUNK / P.rate > MAX_TX_S) { say("ERR: longer than 30 s\r\n"); return; }
        if (rf && P.path == 1 && (double)P.chunks * CHUNK / P.rate + 0.5 > 32767.0 / P.prate) { say("ERR: longer than the packet (32767 / prate)\r\n"); return; }
        if (P.sig == SIG_TWO && P.rate % LR_POLAR_IN_RATE) { say("ERR: sig two needs a rate that is a multiple of 8000\r\n"); return; }
        allowed_fn = rf ? allowed : NULL;
        int e = rx_borrow(&H, &B);
        if (e) { char s[80]; snprintf(s, sizeof(s), "ERR: LR2021 not available (%d); rx stop first\r\n", e); say(s); return; }
        atomic_store(&running, true);
        if (xTaskCreatePinnedToCore(test_task, "lrssb", 6144, NULL, configMAX_PRIORITIES - 2, NULL, 1) != pdPASS) {
            atomic_store(&running, false); say("ERR: task\r\n"); return;
        }
        say(rf ? "OK lrssb run started (RF); lrssb for the result\r\n" : "OK lrssb test started (no RF, FS); lrssb for the result\r\n");
        return;
    }
    if (!strcasecmp(sub, "iq")) {
        // RF: OOK I/Q packet with envelope saw; the blob streams and restarts the packets. tx 1 first.
        if (n >= 3 && !strcasecmp(args[2], "show")) { show_iq(say); return; }
        if (atomic_load(&running)) { say("ERR: lrssb running\r\n"); return; }
        if (!allowed || !allowed()) { say("ERR: arm TX (tx 1) and stop the receiver first\r\n"); return; }
        // at a packet end the engine hands back up to 256 prefetched bytes to the FIFO: room for them,
        // or those samples are lost (measured: 128 pairs per restart with thr 500 + chunk 512)
        if (P.iq_src != IQS_SAW && (P.iq_rate % 8000 || P.iq_rate < 16000 || P.iq_rate > 64000)) { say("ERR: iq_src audio/two needs iq_rate 16000..64000, a multiple of 8000\r\n"); return; }
        if (P.iq_thr + P.iq_chunk + 256 > 1016) { say("ERR: iq_thr + iq_chunk + 256 must stay within the 1 KB FIFO (1016)\r\n"); return; }
        allowed_fn = allowed;
        int e = rx_borrow(&H, &B);
        if (e) { say("ERR: LR2021 not available; rx stop first\r\n"); return; }
        atomic_store(&running, true);
        if (xTaskCreatePinnedToCore(iq_task, "lrssb", 6144, NULL, configMAX_PRIORITIES - 2, NULL, 1) != pdPASS) {
            atomic_store(&running, false); say("ERR: task\r\n"); return;
        }
        say("OK lrssb iq started (RF); lrssb iq show for the result\r\n");
        return;
    }
    if (!strcasecmp(sub, "irq")) {
        if (atomic_load(&running)) { say("ERR: lrssb running\r\n"); return; }
        int e = rx_borrow(&H, &B);
        if (e) { say("ERR: LR2021 not available; rx stop first\r\n"); return; }
        int dio = n >= 3 ? atoi(args[2]) : DIO_IRQ;
        uint32_t mask = n >= 4 ? (uint32_t)strtoul(args[3], NULL, 0) : IRQ_BIT;
        irq_check(dio, mask, say);
        return;
    }
    if (!strcasecmp(sub, "help")) {
        say("lrssb                     last result\r\n"
            "lrssb set rate|chunks|ovh|bnd|maxmiss <n>\r\n"
            "lrssb test                stream test without RF (PRAM blob in FS, rx stop first)\r\n"
            "lrssb run                 RF: sig carrier|pasq|two|stop, tx 1 first, <= 30 s, <= -9 dBm\r\n"
            "lrssb irq [dio] [mask]    IRQ line check (blob raises/clears, P4 reads DIO11)\r\n");
        return;
    }
    say("ERR: lrssb help\r\n");
}
