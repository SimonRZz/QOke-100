// LR2021 raw I/Q TX experiments: can 0x0293 transmit without gaps?
//
// 0x0293 (ROM 1.24, undocumented; lr2021-sdr docs/tx-discovery.md and
// docs/tx-playback.md, lr2021-re docs/raw-iq.md) plays I8/Q8 pairs from the
// 1 KiB TX FIFO as an OOK "packet" of count(u16) pairs. Its handler (worker
// 0xD1A8) writes 2*count bytes into 0xF30838 (bit 17 set) and keeps count in
// RAM 0x800578; after 32767 pairs at most the chip raises TX_DONE and stops.
//
// "lrtx run" feeds an endless generator (carrier, tone, two-tone) into the FIFO
// and can, per run:
//   poke    WriteRegMem32 <addr> <value>, once before SetTx or every n ms in TX
//   retrig  send 0x0293 again while transmitting, when <n> packet bytes are left
//   restart after TX_DONE, 0x0293 + SetTx again at once and measure the gap
//   chase   every n ms rewrite the low 16 bits of 0xF30838 to (bytes sent + lead):
//           if the packet engine compares a wrapping counter for equality, the
//           end never comes (the ROM does not count; 0x0293 writes the register once)
// It records time, consumed bytes (queued - FIFO level), level, FIFO flags,
// IRQ and up to four watched words. Without TX_DONE and with consumption past
// 2*count at the sample rate, the packet was extended: that is the result
// sought. RF continuity still needs an SDR recording.
//
// "lrtx burst" is the published bounded burst (lr2021_iq_transmit) as a
// baseline; "lrtx mr/mw" read and write chip memory (ROM dump for disassembly).
//
// Research only: low power, TX armed (tx 1), receiver stopped.
#include "lrtx.h"
#include "lr_polar.h"
#include "board.h"
#include "rx.h"

#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lr2021_iq.h"
#include "lr2021_iq_dev.h"
#include "lr2021_iq_tx.h"

#define FIFO 1024u
#define PREFILL 896u
#define REFILL_AT 768u
#define WRITE_MAX 1020u
#define IRQ_TX_DONE (1u << 19)
#define IRQ_TIMEOUT (1u << 21)
#define MAX_RUN_MS 120000u
#define MAX_REC 1200u    // internal RAM (no PSRAM in this build): ~43 KB
#define NPOKE 4
#define NWATCH 4

enum { SIG_CARRIER, SIG_TONE, SIG_TWO, SIG_STEPS, SIG_FSK8, SIG_POLAR, SIG_CW, SIG_FT };
enum { EV_DONE = 1, EV_TIMEOUT = 2, EV_RETRIG = 4, EV_RESTART = 8, EV_POKE = 16, EV_FIFOERR = 32 };

typedef struct { uint32_t addr, val; unsigned every_ms; bool on; } poke_t;
// Value sequence written during a run (Weg B: PA gain / synthesizer word live)
#define SEQ_MAX 32
static struct {
    uint32_t addr, mask, base;
    unsigned every_ms, n, idx;
    int32_t v[SEQ_MAX];
    bool on, rel;
    uint32_t writes;
} seq;
static struct {
    uint32_t hz, rate;
    int pwr;                 // SetTxParams, 0.5 dB units
    unsigned count, ms, log_ms, retrig_left, chase_lead, chase_ms;
    uint8_t pa, sig, amp, simo, fallback;   // fallback: 1 STBY_RC, 2 STBY_XOSC, 3 FS
    uint32_t snap_addr; unsigned snap_words, snap_ms;   // register snapshot during TX
    uint8_t ptype;           // packet type for the setup, default 0x0A (OOK)
    uint8_t txmode;          // 0 SetTx (0x020D); 1..7 SetTxTestMode (0x020E) with this mode byte
    uint8_t restart;         // 0 off, 1 ClearIrq+0x0293+SetTx, 2 SetTx then ClearIrq
    unsigned tight;          // poll without pause when this many packet bytes are left
    float f1, f2;
    unsigned step_ms;        // SIG_STEPS: segment length
    float ang;               // SIG_STEPS: direction of the steps, degrees
    bool pd;                 // predistortion on (tone, two)
    poke_t poke[NPOKE];
    uint32_t watch[NWATCH];
    bool watch_on[NWATCH];
    lr2021_iq_rfsw rfsw[LR2021_IQ_RFSW_MAX];
    uint8_t rfsw_n;
    uint32_t prate;          // SIG_POLAR: updates per second (8000 multiple)
} cfg = {.prate = 16000, .hz = 915000000, .rate = 19200, .pwr = -18, .count = 32767, .ms = 3000,
         .log_ms = 50, .chase_ms = 5, .tight = 2000, .fallback = 1, .pa = LR2021_IQ_PA_AUTO, .sig = SIG_TONE, .amp = 48, .f1 = 1000, .f2 = 2500, .step_ms = 20, .ptype = 0x0A};

typedef struct {
    uint32_t t_us, consumed, irq, gap_us;
    uint16_t level;
    uint8_t flags, ev;
    uint32_t w[NWATCH];
} rec_t;
static rec_t *recs;
#define SNAP_MAX 256
static uint32_t snap[SNAP_MAX];
static unsigned snap_n;
static int snap_err;
static uint32_t last_gap;        // latency of the last restart, us (logged with its record)
static volatile unsigned nrec;

static struct {
    int error, stop_error, recovery_error;
    uint8_t flags;
    unsigned min_level, retrigs, restarts, pokes;
    uint32_t len_reg, chases, done_us, consumed_at_done, consumed, max_gap_us, max_restart_gap_us, elapsed_us, irq;
    bool done;
    uint32_t polar_updates, polar_late, polar_lag_max_us;
    char end[24];
} res;

static atomic_bool active, abort_req;
static bool (*allowed_fn)(void);

// ---- carrier watchdog ------------------------------------------------------------
// The TX loops call wd_kick() every turn once the carrier may be on (after SetTx).
// A timer that does not depend on the TX task checks every 50 ms: when the loop has
// not turned for WD_MS, it holds the LR2021 in reset (NRESET low, plain GPIO, no
// SPI). That ends any carrier, including the endless SetTxTestMode of Weg B. The
// task's own recovery later pulses the reset and restores the receiver profile.
#define WD_MS 300u
static _Atomic uint32_t wd_beat;     // ms of the last loop turn | 1; 0 = not armed
static atomic_uint wd_trips;
static unsigned wd_hang_ms;          // test: the next run stalls this long after 1 s (lrtx wd hang <ms>)
static esp_timer_handle_t wd_timer;
static inline uint32_t wd_now(void) { return (uint32_t)(esp_timer_get_time() / 1000) | 1u; }
static inline void wd_kick(void) { atomic_store(&wd_beat, wd_now()); }
static inline void wd_disarm(void) { atomic_store(&wd_beat, 0); }
static void wd_cb(void *arg)
{
    (void)arg;
    uint32_t b = atomic_load(&wd_beat);
    if (b && wd_now() - b > WD_MS && atomic_compare_exchange_strong(&wd_beat, &b, 0)) {
        board_lr_reset(true);
        atomic_fetch_add(&wd_trips, 1);
    }
}
static bool wd_start(void)
{
    if (wd_timer) return true;
    const esp_timer_create_args_t a = {.callback = wd_cb, .name = "lrtx_wd"};
    if (esp_timer_create(&a, &wd_timer) != ESP_OK) { wd_timer = NULL; return false; }
    if (esp_timer_start_periodic(wd_timer, 50000) != ESP_OK) { esp_timer_delete(wd_timer); wd_timer = NULL; return false; }
    return true;
}
static const lr2021_iq_hal *H;
static const lr2021_iq_board *B;

bool lrtx_active(void) { return atomic_load(&active); }
void lrtx_abort(void) { atomic_store(&abort_req, true); }

// ---- signal ----------------------------------------------------------------
// Complex rotators (float, renormalised per call) instead of cos/sin per sample:
// cheap enough for 125 kS/s next to the FIFO service.
//
// SIG_STEPS measures the AM/AM and AM/PM curve: segments of step_ms alternate
// between a reference (amp) and level k = 0..63, all at angle ang, then repeat:
// ref, 0, ref, 1, ..., ref, 63. The references let the PC remove drift.
//
// Predistortion (lrtx pd ...): wanted radius r (0..63) -> output radius pd_r(r)
// and phase -pd_ph(r), linear between the 64 integer points. Loaded from the PC.
#define PD_N 64
static float pd_r[PD_N], pd_c[PD_N], pd_s[PD_N];   // output radius, cos/sin of the correction
static bool pd_loaded;
static float r1[2] = {1, 0}, r2[2] = {1, 0};
static uint32_t step_n;                            // SIG_STEPS / SIG_FSK8 sample counter
// SIG_FT (Weg A): one FT8/FT4 transmission as one packet. GFSK like WSJT-X /
// ft8_lib: Gaussian frequency pulse over 3 symbols (BT 2 for FT8, 1 for FT4),
// raised-cosine ramp over 1/8 symbol at start and end. Tones are centred:
// baseband (tone - (ntone-1)/2) * spacing, the carrier sits on the tone centre.
#define FT_MAX_SYM 105
#define FT_MAX_SPS 400
static uint8_t ft_tone[FT_MAX_SYM];
static unsigned ft_nsym, ft_sps, ft_ntone;
static float ft_spacing, ft_ph;
static float ft_pulse[3 * FT_MAX_SPS];

static void ft_prepare(float bt)
{
    const float c = 3.14159265f * sqrtf(2.0f / logf(2.0f));
    for (unsigned j = 0; j < 3 * ft_sps; j++) {
        float t = (float)j / ft_sps - 1.5f;
        ft_pulse[j] = 0.5f * (erff(c * bt * (t + 0.5f)) - erff(c * bt * (t - 0.5f)));
    }
    ft_ph = 0;
}

static float ft_sample(uint32_t n, float amp, float *I, float *Q)
{
    const uint32_t total = ft_nsym * ft_sps;
    if (n >= total) { *I = *Q = 0; return 0; }
    int s = (int)(n / ft_sps);
    float f = 0, centre = (ft_ntone - 1) / 2.0f;
    for (int k = s - 1; k <= s + 1; k++) {
        int j = (int)n - (k - 1) * (int)ft_sps;
        if (j < 0 || j >= (int)(3 * ft_sps)) continue;
        int kk = k < 0 ? 0 : k >= (int)ft_nsym ? (int)ft_nsym - 1 : k;   // extend first/last symbol
        f += ((float)ft_tone[kk] - centre) * ft_pulse[j];
    }
    f *= ft_spacing;
    ft_ph += 2.0f * 3.14159265f * f / cfg.rate;
    if (ft_ph > 3.14159265f) ft_ph -= 6.2831853f; else if (ft_ph < -3.14159265f) ft_ph += 6.2831853f;
    float a = amp;
    uint32_t ramp = ft_sps / 8;
    if (n < ramp) a *= 0.5f * (1 - cosf(3.14159265f * n / ramp));
    else if (n >= total - ramp) a *= 0.5f * (1 - cosf(3.14159265f * (total - 1 - n) / ramp));
    *I = a * cosf(ft_ph); *Q = a * sinf(ft_ph);
    return f;
}

// SIG_CW (Weg A): key state from the keyer, envelope with a raised-cosine ramp
static atomic_bool cw_key;
static bool (*cw_gate)(void);                      // main.c: keying allowed (polled per FIFO refill)
static bool (*cw_key_at)(int64_t t);               // main.c: key at the time t
static unsigned cw_zeros;                          // pairs generated since the ramp reached zero
static float cw_env;                               // 0..1 ramp position
#define CW_RAMP_MS 5.0f
#define CW_PREFILL 192u                            // FIFO bytes kept queued for CW (~20 ms at 4800 S/s)
#define CW_REFILL_AT 96u
static float fsk_ph;                               // SIG_FSK8 phase, rad

static void pd_reset(void)
{
    for (int i = 0; i < PD_N; i++) { pd_r[i] = (float)i; pd_c[i] = 1; pd_s[i] = 0; }
    pd_loaded = false;
}

static inline void predistort(float *I, float *Q)
{
    float r = sqrtf(*I * *I + *Q * *Q);
    if (r < 1e-3f) { *I = pd_r[0]; *Q = 0; return; }
    if (r > PD_N - 1) r = PD_N - 1;
    int i = (int)r; if (i >= PD_N - 1) i = PD_N - 2;
    float f = r - i, ro = pd_r[i] + f * (pd_r[i + 1] - pd_r[i]);
    float c = pd_c[i] + f * (pd_c[i + 1] - pd_c[i]), sn = pd_s[i] + f * (pd_s[i + 1] - pd_s[i]);
    float k = ro / r, x = *I * k, y = *Q * k;
    *I = x * c - y * sn; *Q = x * sn + y * c;
}

void lrtx_predistort(float *I, float *Q) { predistort(I, Q); }
bool lrtx_pd_loaded(void) { return pd_loaded; }

// ahead: pairs still in the FIFO before these
static void gen(uint8_t *out, size_t pairs, unsigned ahead)
{
    const float a1 = (float)(2 * M_PI * cfg.f1 / cfg.rate), a2 = (float)(2 * M_PI * cfg.f2 / cfg.rate);
    const float c1 = cosf(a1), s1 = sinf(a1), c2 = cosf(a2), s2 = sinf(a2);
    const float amp = cfg.amp, half = 0.5f * cfg.amp;
    const float ca = cosf(cfg.ang * (float)M_PI / 180), sa = sinf(cfg.ang * (float)M_PI / 180);
    const uint32_t seg = (uint32_t)((uint64_t)cfg.rate * cfg.step_ms / 1000);
    const bool pd = cfg.pd && (cfg.sig == SIG_TONE || cfg.sig == SIG_TWO);
    float x1 = r1[0], y1 = r1[1], x2 = r2[0], y2 = r2[1];
    // every CW sample takes the key at its own time on the air: elements keep their length, whatever the refills do
    const bool cw_on = cfg.sig == SIG_CW && (cw_gate ? cw_gate() : atomic_load(&cw_key));
    const int64_t cw_t0 = cfg.sig == SIG_CW ? esp_timer_get_time() : 0;
    for (size_t i = 0; i < pairs; i++) {
        float I, Q;
        if (cfg.sig == SIG_CARRIER) { I = amp; Q = 0; }
        else if (cfg.sig == SIG_FT) ft_sample(step_n++, amp, &I, &Q);
        else if (cfg.sig == SIG_CW) {
            const float step = 1000.0f / (CW_RAMP_MS * cfg.rate);
            const bool cw_down = cw_on && (!cw_key_at || cw_key_at(cw_t0 + (int64_t)(ahead + i) * 1000000 / cfg.rate));
            cw_env += cw_down ? step : -step;
            if (cw_env < 0) cw_env = 0;
            if (cw_env > 1) cw_env = 1;
            if (cw_env > 0) cw_zeros = 0; else if (cw_zeros < 10000) cw_zeros++;
            I = amp * 0.5f * (1.0f - cosf((float)M_PI * cw_env)); Q = 0;   // raised cosine
        }
        else if (cfg.sig == SIG_TONE) { I = amp * x1; Q = amp * y1; }
        else if (cfg.sig == SIG_TWO) { I = half * (x1 + x2); Q = half * (y1 + y2); }
        else if (cfg.sig == SIG_FSK8) {
            // FT8-like: 8 tones 6.25 Hz apart around f1, 0.16 s symbols, continuous phase
            uint32_t sym_len = cfg.rate * 4 / 25, n = step_n++ / sym_len;
            uint32_t h = n * 2654435761u; h ^= h >> 15;
            float f = cfg.f1 + ((float)(h & 7) - 3.5f) * 6.25f;
            fsk_ph += 2 * (float)M_PI * f / cfg.rate;
            if (fsk_ph > (float)M_PI) fsk_ph -= 2 * (float)M_PI; else if (fsk_ph < -(float)M_PI) fsk_ph += 2 * (float)M_PI;
            I = amp * cosf(fsk_ph); Q = amp * sinf(fsk_ph);
        } else {
            uint32_t k = (step_n++ / seg) % (2 * PD_N);
            float a = (k & 1) ? (float)(k >> 1) : amp;
            I = a * ca; Q = a * sa;
        }
        if (pd) predistort(&I, &Q);
        float t = x1 * c1 - y1 * s1; y1 = x1 * s1 + y1 * c1; x1 = t;
        t = x2 * c2 - y2 * s2; y2 = x2 * s2 + y2 * c2; x2 = t;
        long qi = lrintf(I), qq = lrintf(Q);
        if (qi > 127) qi = 127; else if (qi < -128) qi = -128;
        if (qq > 127) qq = 127; else if (qq < -128) qq = -128;
        out[2 * i] = (uint8_t)(int8_t)qi;
        out[2 * i + 1] = (uint8_t)(int8_t)qq;
    }
    float n1 = 1.0f / sqrtf(x1 * x1 + y1 * y1), n2 = 1.0f / sqrtf(x2 * x2 + y2 * y2);
    r1[0] = x1 * n1; r1[1] = y1 * n1; r2[0] = x2 * n2; r2[1] = y2 * n2;
}

// ---- radio helpers -----------------------------------------------------------
static int put(uint16_t op, const uint8_t *a, size_t n) { return H->write(H->context, op, a, n); }

static int cmd_0293(void)
{
    const uint32_t r = cfg.rate;
    const uint8_t c[7] = {(uint8_t)(cfg.count >> 8), (uint8_t)cfg.count, (uint8_t)(r >> 24), (uint8_t)(r >> 16),
                          (uint8_t)(r >> 8), (uint8_t)r, 0};
    return put(0x0293, c, 7);
}

static bool use_hf(void) { return cfg.pa == LR2021_IQ_PA_AUTO ? cfg.hz >= LR2021_IQ_HF_HZ : cfg.pa == LR2021_IQ_PA_HF; }

// Same sequence as lr2021_iq_tx.c setup(), with our count and board switch table.
static int setup(const lr2021_iq_board *b)
{
    const uint32_t hz = lr2021_iq_correct_hz(cfg.hz, b->freq_ppb), rate = cfg.rate;
    const unsigned bytes = 2 * cfg.count;
    const uint8_t type = cfg.ptype;   // 0x0A OOK (amplitude works), others experimental
    const uint8_t freq[4] = {(uint8_t)(hz >> 24), (uint8_t)(hz >> 16), (uint8_t)(hz >> 8), (uint8_t)hz};
    const uint8_t mod[7] = {(uint8_t)(rate >> 24), (uint8_t)(rate >> 16), (uint8_t)(rate >> 8), (uint8_t)rate, 0, 226, 0};
    const uint8_t pkt[6] = {0, 32, 0, (uint8_t)(bytes >> 8), (uint8_t)bytes, 0};
    const uint8_t sync[5] = {0};
    const bool hf = use_hf();
    const uint8_t pa[3] = {(uint8_t)(hf ? 0x80 : 0x00), (uint8_t)(hf ? 0x67 : 0x12), (uint8_t)(hf ? 28 : 16)};
    const uint8_t power[2] = {(uint8_t)(int8_t)cfg.pwr, 4}, fallback = cfg.fallback, simo = 2;
    int e = lr2021_iq_board_rfsw(H, b);
    if (!e && cfg.simo) e = put(0x0121, &simo, 1);
    if (!e) e = put(0x0111, NULL, 0);
    if (!e) e = put(0x0207, &type, 1);
    if (!e) e = put(0x0200, freq, 4);
    if (!e) e = put(0x0281, mod, 7);
    if (!e) e = put(0x0282, pkt, 6);
    if (!e) e = put(0x0284, sync, 5);
    if (!e) e = put(0x0202, pa, 3);
    if (!e) e = put(0x0203, power, 2);
    if (!e) e = put(0x0206, &fallback, 1);
    uint32_t base = 0, size = 0;
    if (!e) e = H->write32(H->context, 0xF3002C, 0x804000);   // extended TX FIFO
    if (!e) e = H->write32(H->context, 0xF30034, 0x3FC);
    if (!e) e = H->read32(H->context, 0xF3002C, &base);
    if (!e) e = H->read32(H->context, 0xF30034, &size);
    if (!e && ((base != 0x804000 && base != 0x4000) || size != 0x3FC)) e = LR2021_IQ_DATA;
    if (!e) e = cmd_0293();
    return e;
}

static int set_tx(unsigned ms_left)
{
    if (cfg.txmode) return put(0x020E, &cfg.txmode, 1);
    uint64_t ticks = ((uint64_t)ms_left + 1000) * 32;
    if (ticks > 0xFFFFFF) ticks = 0xFFFFFF;
    const uint8_t a[3] = {(uint8_t)(ticks >> 16), (uint8_t)(ticks >> 8), (uint8_t)ticks};
    return put(0x020D, a, 3);
}

static int fill(size_t *queued, unsigned level)
{
    static uint8_t buf[PREFILL];
    const unsigned pre = cfg.sig == SIG_CW ? CW_PREFILL : PREFILL, at = cfg.sig == SIG_CW ? CW_REFILL_AT : REFILL_AT;
    if (level > at) return 0;
    size_t n = (pre - level) & ~1u;
    if (!n) return 0;
    gen(buf, n / 2, level / 2);
    int e = H->write_fifo(H->context, buf, n);
    if (!e) *queued += n;
    return e;
}

static void record(uint32_t t, uint32_t consumed, unsigned level, uint8_t flags, uint32_t irq, uint8_t ev)
{
    if (!recs || nrec >= MAX_REC) return;
    rec_t *r = &recs[nrec];
    r->gap_us = last_gap; r->t_us = t; r->consumed = consumed; r->level = (uint16_t)level; r->flags = flags; r->irq = irq; r->ev = ev;
    for (int i = 0; i < NWATCH; i++) {
        r->w[i] = 0;
        if (cfg.watch_on[i]) H->read32(H->context, cfg.watch[i], &r->w[i]);
    }
    nrec++;
}

// ---- the run -------------------------------------------------------------------
// Weg B: endless carrier (SetTxTestMode), the polar modulator writes the
// synthesizer word 0xF40144 and the PA code 0xF4031C[11:0] live at cfg.prate.
// Source: internal two-tone f1/f2 (analytic, 8 kHz), level amp/63.
static int polar_loop(void *c, uint64_t start, uint64_t end)
{
    uint32_t word0 = 0, pa0 = 0;
    int e = H->read32(c, 0xF40144, &word0);
    if (!e) e = H->read32(c, 0xF4031C, &pa0);
    if (e) return e;
    lr_polar_cfg pc;
    lr_polar_defaults(&pc, cfg.prate, (uint16_t)(pa0 & 0xFFF));
    static lr_polar pol;
    if (!lr_polar_init(&pol, &pc)) return LR2021_IQ_ARGUMENT;
    const float a = 0.5f * cfg.amp / 63.0f;
    const float w1 = 2.0f * 3.14159265f * cfg.f1 / LR_POLAR_IN_RATE, w2 = 2.0f * 3.14159265f * cfg.f2 / LR_POLAR_IN_RATE;
    float p1 = 0, p2 = 0;
    const uint64_t step = 1000000ull / cfg.prate;       // us per update (125, 62, 31 ...)
    uint64_t next = H->now_us(c);
    lr_polar_out o[16];
    unsigned turn = 0;
    while (!e) {
        wd_kick();
        if (H->now_us(c) >= end) break;
        if (wd_hang_ms && H->now_us(c) - start > 1000000) { unsigned h = wd_hang_ms; wd_hang_ms = 0; uint64_t t = H->now_us(c); while (H->now_us(c) - t < 1000ull * h) { } }
        if (atomic_load(&abort_req)) { strcpy(res.end, "abort"); break; }
        if (allowed_fn && (++turn & 255) == 0 && !allowed_fn()) { strcpy(res.end, "not allowed"); break; }
        float I = a * (cosf(p1) + cosf(p2)), Q = a * (sinf(p1) + sinf(p2));
        p1 += w1; p2 += w2;
        if (p1 > 6.2831853f) p1 -= 6.2831853f;
        if (p2 > 6.2831853f) p2 -= 6.2831853f;
        size_t n = lr_polar_push(&pol, I, Q, o, 16);
        for (size_t k = 0; k < n && !e; k++) {
            uint64_t now = H->now_us(c);
            if (now < next) { while (H->now_us(c) < next) { } }
            else if (now - next > step) {
                res.polar_late++;
                if (now - next > res.polar_lag_max_us) res.polar_lag_max_us = (uint32_t)(now - next);
            }
            next += step;
            e = H->write32(c, 0xF40144, word0 + (uint32_t)o[k].freq_units);
            if (!e) e = H->write32(c, 0xF4031C, (pa0 & ~0xFFFu) | o[k].pa_code);
            res.polar_updates++;
        }
    }
    res.elapsed_us = (uint32_t)(H->now_us(c) - start);
    H->write32(c, 0xF4031C, pa0);                           // back to the set power and frequency
    H->write32(c, 0xF40144, word0);
    return e;
}

static void run_task(void *arg)
{
    (void)arg;
    memset(&res, 0, sizeof(res));
    res.min_level = FIFO;
    nrec = 0; last_gap = 0;
    r1[0] = r2[0] = 1; r1[1] = r2[1] = 0; step_n = 0; fsk_ph = 0;
    void *c = H->context;
    lr2021_iq_board board = *B;
    if (cfg.rfsw_n) { memcpy(board.rfsw, cfg.rfsw, sizeof(cfg.rfsw)); board.rfsw_count = cfg.rfsw_n; }
    H->lock(c);
    lr2021_iq_profile p = {0};
    uint32_t marker = 0;
    int e = H->snapshot(c, &p);
    if (!e && (!p.lr2021 || p.fw_major != 1 || p.fw_minor != 24 || !p.configured)) e = LR2021_IQ_STATE;
    if (!e) e = H->read32(c, 0x800FF8, &marker);
    if (!e && marker == 0x600DB002) e = LR2021_IQ_STATE;   // PRAM patch loaded: not the tested path
    bool touched = !e, fast = false;
    if (!e) e = H->standby(c);
    if (!e) e = setup(&board);
    for (int i = 0; !e && i < NPOKE; i++)
        if (cfg.poke[i].on && !cfg.poke[i].every_ms) { e = H->write32(c, cfg.poke[i].addr, cfg.poke[i].val); res.pokes++; }
    if (!e) e = H->read32(c, 0xF30838, &res.len_reg);
    seq.writes = 0; seq.idx = 0;
    if (!e && seq.on) e = H->read32(c, seq.addr, &seq.base);
    if (!e) { e = H->fast(c, true); fast = !e; }
    const uint8_t clear[2] = {0x3F, 0x3F}, all[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    if (!e) e = put(0x011F, NULL, 0);
    if (!e) e = put(0x0116, all, 4);
    if (!e) e = put(0x0114, clear, 2);
    size_t queued = 0;
    if (!e) e = fill(&queued, 0);
    uint64_t start = H->now_us(c), prev = start, next_log = start, next_poke[NPOKE], next_seq = 0;
    for (int i = 0; i < NPOKE; i++) next_poke[i] = start + (uint64_t)cfg.poke[i].every_ms * 1000;
    const unsigned trips0 = atomic_load(&wd_trips);
    if (!e) { start = H->now_us(c); prev = start; wd_kick(); e = set_tx(cfg.ms); }
    const uint64_t end = start + (uint64_t)cfg.ms * 1000;
    const uint32_t packet = 2 * cfg.count;
    uint32_t pkt_base = 0;          // consumed bytes when the current packet (0x0293) began
    bool retrig_sent = false, snapped = false;
    snap_n = 0; snap_err = 0;
    uint64_t next_chase = start;
    uint8_t fl[2] = {0}, lv[2] = {0}, iq[4] = {0};
    strcpy(res.end, "time");
    if (!e && cfg.sig == SIG_POLAR) e = polar_loop(c, start, end);
    while (!e && cfg.sig != SIG_POLAR) {
        wd_kick();
        uint64_t now = H->now_us(c);
        if (wd_hang_ms && now - start > 1000000) { unsigned h = wd_hang_ms; wd_hang_ms = 0; while (H->now_us(c) - now < 1000ull * h) { } }
        if (now >= end) break;
        if (atomic_load(&abort_req)) { strcpy(res.end, "abort"); break; }
        if (allowed_fn && !allowed_fn()) { strcpy(res.end, "not allowed"); break; }
        if (now - prev > res.max_gap_us) res.max_gap_us = (uint32_t)(now - prev);
        prev = now;
        uint8_t ev = 0;
        e = H->read(c, 0x011D, lv, 2);
        unsigned level = ((unsigned)lv[0] << 8) | lv[1];
        if (!e && level > FIFO) e = LR2021_IQ_DATA;
        if (e) break;
        if (level < res.min_level) res.min_level = level;
        uint32_t consumed = (uint32_t)(queued - level);
        e = fill(&queued, level);
        if (!e) e = H->read(c, 0x011B, fl, 2);
        if (!e) e = H->read(c, 0x0117, iq, 4);
        if (e) break;
        const uint64_t t_irq = H->now_us(c);
        uint32_t irq = ((uint32_t)iq[0] << 24) | ((uint32_t)iq[1] << 16) | ((uint32_t)iq[2] << 8) | iq[3];
        res.irq |= irq;
        res.flags |= fl[1];
        if (fl[1] & 0x30) { ev |= EV_FIFOERR; record((uint32_t)(now - start), consumed, level, fl[1], irq, ev); strcpy(res.end, "fifo error"); e = LR2021_IQ_DATA; break; }
        if (seq.on && seq.n && now >= next_seq) {
            int32_t v = seq.v[seq.idx];
            uint32_t val = seq.rel ? (uint32_t)((int32_t)(seq.base & seq.mask) + v) : (uint32_t)v;
            e = H->write32(c, seq.addr, (seq.base & ~seq.mask) | (val & seq.mask));
            seq.idx = (seq.idx + 1) % seq.n;
            seq.writes++;
            next_seq = seq.every_ms ? (next_seq ? next_seq : now) + (uint64_t)seq.every_ms * 1000 : 0;
            if (e) break;
        }
        for (int i = 0; i < NPOKE; i++) {
            if (!cfg.poke[i].on || !cfg.poke[i].every_ms || now < next_poke[i]) continue;
            e = H->write32(c, cfg.poke[i].addr, cfg.poke[i].val);
            next_poke[i] += (uint64_t)cfg.poke[i].every_ms * 1000;
            res.pokes++; ev |= EV_POKE;
        }
        if (e) break;
        if (cfg.snap_words && !snapped && now - start >= (uint64_t)cfg.snap_ms * 1000) {
            snapped = true;
            // unreadable words (command error) are marked EEEEEEEE and counted, the run goes on
            for (unsigned i = 0; i < cfg.snap_words; i++) {
                if (H->read32(c, cfg.snap_addr + 4 * i, &snap[i])) { snap[i] = 0xEEEEEEEEu; snap_err++; }
                snap_n = i + 1;
            }
        }
        if (cfg.chase_lead && now >= next_chase) {
            uint32_t v = (res.len_reg & 0xFFFF0000u) | ((consumed - pkt_base + cfg.chase_lead) & 0xFFFFu);
            e = H->write32(c, 0xF30838, v);
            next_chase = now + (uint64_t)cfg.chase_ms * 1000;
            res.chases++; ev |= EV_POKE;
            if (e) break;
        }
        if (cfg.retrig_left && !retrig_sent && consumed - pkt_base + cfg.retrig_left >= packet) {
            e = cmd_0293();
            retrig_sent = true; res.retrigs++; ev |= EV_RETRIG;
            if (e) break;
        }
        if (irq & IRQ_TIMEOUT) ev |= EV_TIMEOUT;
        if (irq & IRQ_TX_DONE) {
            ev |= EV_DONE;
            if (!res.done) { res.done = true; res.done_us = (uint32_t)(now - start); res.consumed_at_done = consumed; }
            if (!cfg.restart) { record((uint32_t)(now - start), consumed, level, fl[1], irq, ev); strcpy(res.end, "tx_done"); break; }
            // Restart: chip is in fallback standby. New packet, same FIFO contents.
            uint64_t t0 = H->now_us(c);
            if (cfg.restart == 2) {
                e = set_tx((unsigned)((end - t0) / 1000));
                if (!e) e = put(0x0116, all, 4);
            } else {
                e = put(0x0116, all, 4);
                if (!e) e = cmd_0293();
                if (!e) e = set_tx((unsigned)((end - t0) / 1000));
            }
            uint32_t gap = (uint32_t)(H->now_us(c) - t_irq);
            last_gap = gap;
            if (gap > res.max_restart_gap_us) res.max_restart_gap_us = gap;
            res.restarts++; ev |= EV_RESTART;
            pkt_base = consumed; retrig_sent = false;
            if (e) break;
        } else if (irq & IRQ_TIMEOUT) {
            record((uint32_t)(now - start), consumed, level, fl[1], irq, ev); strcpy(res.end, "timeout irq"); break;
        }
        if (ev || now >= next_log) {
            record((uint32_t)(now - start), consumed, level, fl[1], irq, ev);
            while (next_log <= now) next_log += (uint64_t)cfg.log_ms * 1000;
        }
        res.consumed = consumed;
        res.elapsed_us = (uint32_t)(now - start);
        // Every SPI access shakes the synthesizer a little: polled each 360 us, the carrier had FM lines at
        // +-2.7 kHz (-37 dBc each). CW, TUNE and FT touch the chip only when the FIFO wants data (about every
        // 10 ms) and near the end of the packet (20 ms), where the restart must be quick.
        const bool slow = cfg.sig == SIG_CW || cfg.sig == SIG_FT;
        const unsigned tight = slow ? cfg.rate / 25 : cfg.tight;
        if (cfg.rate <= 250000 && consumed - pkt_base + tight < packet) {
            unsigned us = 250;
            if (slow) {
                const unsigned have = (unsigned)(queued - consumed), at = cfg.sig == SIG_CW ? CW_REFILL_AT : REFILL_AT;
                if (have > at) us = (have - at) * 500000u / cfg.rate;
                us = us < 250 ? 250 : us > 10000 ? 10000 : us;
            }
            H->sleep_us(c, us);
        }
    }
    if (e && !strcmp(res.end, "time")) strcpy(res.end, "error");
    res.elapsed_us = (uint32_t)(H->now_us(c) - start);
    if (touched) res.stop_error = H->standby(c);
    wd_disarm();
    if (atomic_load(&wd_trips) != trips0) strcpy(res.end, "watchdog");
    int bus = fast ? H->fast(c, false) : 0;
    if (touched) {
        res.recovery_error = H->reset(c);
        if (!res.recovery_error) res.recovery_error = H->restore(c, &p);
        if (!res.recovery_error) res.recovery_error = bus;
    }
    res.error = e;
    H->unlock(c);
    atomic_store(&active, false);
    vTaskDelete(NULL);
}

// ---- console -------------------------------------------------------------------
static bool num(const char *s, double *v)
{
    char *end;
    *v = strtod(s, &end);
    return end != s && !*end;
}
static bool u32(const char *s, uint32_t *v)
{
    char *end;
    unsigned long x = strtoul(s, &end, 0);
    if (end == s || *end) return false;
    *v = (uint32_t)x;
    return true;
}

static void show(void (*say)(const char *))
{
    char s[384];
    static const char *sig[] = {"carrier", "tone", "two", "steps", "fsk8", "polar", "cw", "ft"};
    snprintf(s, sizeof(s), "LRTX cfg: freq=%lu pa=%s pwr=%d(0.5dB) rate=%lu count=%u (packet %.3f s) ms=%u sig=%s amp=%u f1=%.1f f2=%.1f "
             "ptype=0x%02X txmode=%u pd=%d steps=%ums/%.0fdeg retrig=%u chase=%u/%ums restart=%d fallback=%u simo=%d log=%u rfsw=%u\r\n",
             (unsigned long)cfg.hz, use_hf() ? "HF" : "LF", cfg.pwr, (unsigned long)cfg.rate, cfg.count,
             (double)cfg.count / cfg.rate, cfg.ms, sig[cfg.sig], cfg.amp, cfg.f1, cfg.f2, cfg.ptype, cfg.txmode, cfg.pd, cfg.step_ms, cfg.ang, cfg.retrig_left, cfg.chase_lead, cfg.chase_ms, cfg.restart, cfg.fallback,
             cfg.simo, cfg.log_ms, cfg.rfsw_n);
    say(s);
    for (int i = 0; i < NPOKE; i++) if (cfg.poke[i].on) {
        snprintf(s, sizeof(s), "LRTX poke %d: [0x%06lX]=0x%08lX %s%u\r\n", i, (unsigned long)cfg.poke[i].addr,
                 (unsigned long)cfg.poke[i].val, cfg.poke[i].every_ms ? "every ms " : "before SetTx", cfg.poke[i].every_ms ? cfg.poke[i].every_ms : 0);
        say(s);
    }
    for (int i = 0; i < NWATCH; i++) if (cfg.watch_on[i]) {
        snprintf(s, sizeof(s), "LRTX watch %d: 0x%06lX\r\n", i, (unsigned long)cfg.watch[i]); say(s);
    }
    const double expect = 2.0 * cfg.rate * res.elapsed_us / 1e6;
    snprintf(s, sizeof(s), "LRTX last: active=%d end=%s err=%d stop=%d rec=%d elapsed_ms=%.1f consumed=%lu (%.1f%% of rate x time) "
             "packet=%u len_reg=0x%08lX chases=%lu done=%d done_ms=%.1f consumed_at_done=%lu restarts=%u restart_gap_max_us=%lu retrigs=%u pokes=%u "
             "flags=0x%02X irq=0x%08lX min_level=%u service_gap_max_us=%lu records=%u\r\n",
             lrtx_active(), res.end, res.error, res.stop_error, res.recovery_error, res.elapsed_us / 1000.0,
             (unsigned long)res.consumed, expect > 0 ? 100.0 * res.consumed / expect : 0.0, 2 * cfg.count,
             (unsigned long)res.len_reg, (unsigned long)res.chases, res.done,
             res.done_us / 1000.0, (unsigned long)res.consumed_at_done, res.restarts, (unsigned long)res.max_restart_gap_us,
             res.retrigs, res.pokes, res.flags, (unsigned long)res.irq, res.min_level, (unsigned long)res.max_gap_us, nrec);
    say(s);
    snprintf(s, sizeof(s), "LRTX watchdog: %u ms, trips=%u, armed=%d, test hang=%u ms\r\n", WD_MS,
             atomic_load(&wd_trips), atomic_load(&wd_beat) != 0, wd_hang_ms);
    say(s);
    if (cfg.sig == SIG_POLAR) {
        snprintf(s, sizeof(s), "LRTX polar: rate=%lu updates=%lu (%.0f/s) late=%lu lag_max_us=%lu\r\n",
                 (unsigned long)cfg.prate, (unsigned long)res.polar_updates,
                 res.elapsed_us ? res.polar_updates * 1e6 / res.elapsed_us : 0.0,
                 (unsigned long)res.polar_late, (unsigned long)res.polar_lag_max_us);
        say(s);
    }
    if (seq.on) {
        snprintf(s, sizeof(s), "LRTX seq: addr=0x%06lX mask=0x%08lX base=0x%08lX every_ms=%u n=%u rel=%d writes=%lu (%.0f/s)\r\n",
                 (unsigned long)seq.addr, (unsigned long)seq.mask, (unsigned long)seq.base, seq.every_ms, seq.n, seq.rel,
                 (unsigned long)seq.writes, res.elapsed_us ? seq.writes * 1e6 / res.elapsed_us : 0.0);
        say(s);
    }
    if (!lrtx_active() && res.elapsed_us && !res.done && res.consumed > 2 * cfg.count)
        say("LRTX: NO TX_DONE and more consumed than one packet -> packet extended, check RF with an SDR\r\n");
}

static void help(void (*say)(const char *))
{
    say("lrtx                      config and last result\r\n"
        "lrtx set freq <Hz>|pwr <half-dB>|rate <S/s>|count <1..32767>|ms <total>|sig carrier|tone|two|steps|fsk8|polar\r\n"
        "         prate <updates/s, 8000 multiple> for sig polar (needs txmode 2: carrier, f1/f2 two-tone, amp level)\r\n"
        "         amp <1..63>|f1 <Hz>|f2 <Hz>|pa lf|hf|auto|retrig <bytes left, 0 off>|chase <lead bytes, 0 off>|chase_ms <n>|txmode 0..7 (0 SetTx, else SetTxTestMode)|restart 0|1|2|tight <bytes>|fallback 1|2|3|simo 0|1|log <ms>\r\n"
        "lrtx poke <0..3> <addr> <value> <every ms, 0 = once before SetTx> | lrtx poke <i> off\r\n"
        "lrtx watch <0..3> <addr> | lrtx watch <i> off\r\n"
        "lrtx rfsw <dio 5..11> <modes 0..31> [pull 0..3] | lrtx rfsw clear   (modes: 1 stby 2 rxLF 4 txLF 8 rxHF 16 txHF)\r\n"
        "lrtx pd on|off|reset | lrtx pd <0..63> <out radius> <deg>   predistortion table (tone, two)\r\n"
        "lrtx wd hang <ms>   next run stalls once 1 s after SetTx (carrier watchdog test, trips after 300 ms)\r\n"
        "         set step_ms <ms>|ang <deg> for sig steps (ref,0,ref,1,...,ref,63)\r\n"
        "lrtx run | lrtx stop | lrtx log [first] [count]\r\n"
        "lrtx cw start [Hz] | lrtx cw key 1|0 | lrtx cw stop   (Weg A: keyed CW, 4800 S/s, packet chain)\r\n"
        "lrtx burst                published bounded burst (lr2021_iq_transmit), count pairs of the signal\r\n"
        "lrtx mr <addr> [words]    read chip memory (8 words per line) | lrtx mw <addr> <value>\r\n"
        "Needs: tx 1, receiver stopped. Only for experiments.\r\n");
}

// Reads that stall the LR2021 bus (lr2021-re docs/memory-map.md) are refused.
static bool readable(uint32_t a)
{
    return a < 0x20000 || (a >= 0x101000 && a < 0x102000) || (a >= 0x800000 && a < 0x801000) ||
           (a >= 0x802000 && a < 0x808000) || (a >= 0xF00000 && a < 0xF50000);
}
static bool writable(uint32_t a)
{
    return (a >= 0x800000 && a < 0x801000) || (a >= 0x802000 && a < 0x808000) || (a >= 0xF00000 && a < 0xF50000);
}

static int borrow(void (*say)(const char *))
{
    int e = rx_borrow(&H, &B);
    if (e) {
        char s[96];
        snprintf(s, sizeof(s), "ERR: LR2021 not available (%d); rx stop first\r\n", e);
        say(s);
    }
    return e;
}

static void burst(void (*say)(const char *))
{
    char s[384];
    size_t pairs = cfg.count;
    uint8_t *buf = heap_caps_malloc(2 * pairs, MALLOC_CAP_SPIRAM);
    if (!buf) buf = malloc(2 * pairs);
    if (!buf) { say("ERR: no memory\r\n"); return; }
    r1[0] = r2[0] = 1; r1[1] = r2[1] = 0; step_n = 0; fsk_ph = 0;
    gen(buf, pairs, 0);
    lr2021_iq_board board = *B;
    if (cfg.rfsw_n) { memcpy(board.rfsw, cfg.rfsw, sizeof(cfg.rfsw)); board.rfsw_count = cfg.rfsw_n; }
    lr2021_iq_tx t = {.samples = (const int8_t *)buf, .pairs = pairs, .repeats = 1, .rate_hz = cfg.rate,
                      .frequency_hz = cfg.hz, .power_half_db = cfg.pwr, .pa = cfg.pa,
                      .flags = cfg.simo ? LR2021_IQ_TX_SIMO : 0};
    lr2021_iq_tx_result r;
    atomic_store(&active, true);
    int e = lr2021_iq_transmit(H, &board, &t, &r);
    atomic_store(&active, false);
    free(buf);
    snprintf(s, sizeof(s), "LRTX burst: err=%d stop=%d rec=%d flags=0x%02X irq=0x%08lX final_level=%u min_level=%u refills=%u "
             "queued=%u elapsed_ms=%.1f expected_ms=%.1f service_gap_max_us=%llu untested=0x%02lX\r\n",
             e, r.stop_error, r.recovery_error, r.tx_flags, (unsigned long)r.irq, r.final_level, r.min_level, r.refills,
             (unsigned)r.queued_bytes, r.elapsed_us / 1000.0, 1000.0 * pairs / cfg.rate,
             (unsigned long long)r.max_service_gap_us, (unsigned long)r.untested);
    say(s);
}

// SetTxParams range of the HF PA (above 1.5 GHz): -39..24 half dB
static int hf_pwr(int p) { return p < -39 ? -39 : p > 24 ? 24 : p; }

static bool start_run(void (*say)(const char *), bool (*allowed)(void))
{
    char s[96];
    if (lrtx_active()) { say("ERR: lrtx running; lrtx stop first\r\n"); return false; }
    if (allowed && !allowed()) { say("ERR: arm TX (tx 1), stop the receiver and the carrier first\r\n"); return false; }
    if (borrow(say)) return false;
    if (!recs) recs = heap_caps_calloc(MAX_REC, sizeof(rec_t), MALLOC_CAP_SPIRAM);
    if (!recs) recs = heap_caps_calloc(MAX_REC, sizeof(rec_t), MALLOC_CAP_8BIT);
    if (!recs) { say("ERR: no memory for the log\r\n"); return false; }
    if (!wd_start()) { say("ERR: lrtx watchdog timer\r\n"); return false; }
    allowed_fn = allowed;
    atomic_store(&abort_req, false);
    atomic_store(&active, true);
    // Busy-polling loop like the receiver worker: core 1, whose idle task is not watched.
    if (xTaskCreatePinnedToCore(run_task, "lrtx", 6144, NULL, configMAX_PRIORITIES - 2, NULL, 1) != pdPASS) {
        atomic_store(&active, false); say("ERR: task\r\n"); return false;
    }
    snprintf(s, sizeof(s), "OK lrtx run %u ms (lrtx for status, lrtx stop to end)\r\n", cfg.ms);
    say(s);
    return true;
}

// ---- Weg A: CW through the packet engine -------------------------------------
// One endless run: 4800 S/s, packets of 32767 pairs (6.8 s) chained by SetTx with
// the FS fallback (30-60 us hole, only noticed inside a very long dash). The key
// only shapes the envelope (5 ms raised cosine); key up sends zeros = no RF.
bool lrtx_cw_begin(uint32_t hz, int pwr_half_db, bool (*gate)(void), bool (*key_at)(int64_t t), void (*say)(const char *), bool (*allowed)(void))
{
    if (lrtx_active()) return cfg.sig == SIG_CW;
    cw_gate = gate; cw_key_at = key_at; cw_zeros = CW_PREFILL;
    cfg.hz = hz; cfg.pwr = hf_pwr(pwr_half_db);
    cfg.sig = SIG_CW; cfg.txmode = 0; cfg.rate = 4800; cfg.count = 32767;
    cfg.restart = 2; cfg.fallback = 3; cfg.ms = MAX_RUN_MS; cfg.amp = 56;
    cfg.retrig_left = 0; cfg.chase_lead = 0; seq.on = false;
    atomic_store(&cw_key, false);
    cw_env = 0;
    return start_run(say, allowed);
}

// One FT8/FT4 transmission (tones 0..ntone-1) as one packet, started at once:
// the caller times it to the slot. hz = carrier = dial + f0 + (ntone-1)/2 * spacing.
bool lrtx_ft_begin(uint32_t hz, int pwr_half_db, uint32_t rate, unsigned sps, unsigned ntone, float spacing, float bt,
                   const uint8_t *tones, unsigned nsym, void (*say)(const char *), bool (*allowed)(void))
{
    if (lrtx_active() || nsym > FT_MAX_SYM || sps > FT_MAX_SPS || !nsym || !sps || nsym * sps > 32767) {
        say("ERR: lrft: busy or bad length\r\n"); return false;
    }
    memcpy(ft_tone, tones, nsym);
    ft_nsym = nsym; ft_sps = sps; ft_ntone = ntone; ft_spacing = spacing;
    ft_prepare(bt);
    cfg.hz = hz; cfg.pwr = hf_pwr(pwr_half_db);
    cfg.sig = SIG_FT; cfg.txmode = 0; cfg.rate = rate; cfg.count = nsym * sps;
    cfg.restart = 0; cfg.fallback = 1; cfg.ms = (unsigned)((uint64_t)cfg.count * 1000 / rate) + 1500; cfg.amp = 56;
    cfg.retrig_left = 0; cfg.chase_lead = 0; seq.on = false;
    return start_run(say, allowed);
}

void lrtx_cw_key(bool down) { atomic_store(&cw_key, down); }
bool lrtx_cw_silent(void) { return !atomic_load(&cw_key) && cw_zeros > CW_PREFILL / 2 + 5; }
void lrtx_cw_end(void) { atomic_store(&cw_key, false); lrtx_abort(); }

void lrtx_command(char **args, int n, void (*say)(const char *), bool (*allowed)(void))
{
    static bool init;
    if (!init) { pd_reset(); init = true; }
    char s[384];
    double v;
    uint32_t a, b;
    if (n < 2) { show(say); return; }
    const char *sub = args[1];
    if (!strcasecmp(sub, "help")) { help(say); return; }
    if (!strcasecmp(sub, "stop")) { lrtx_abort(); say("OK lrtx stop\r\n"); return; }
    if (!strcasecmp(sub, "log")) {
        unsigned first = n >= 3 ? (unsigned)strtoul(args[2], NULL, 10) : 0, cnt = n >= 4 ? (unsigned)strtoul(args[3], NULL, 10) : nrec;
        say("LRLOG t_ms consumed level flags irq ev gap_us w0 w1 w2 w3   (ev 1 done 2 timeout 4 retrig 8 restart 16 poke 32 fifoerr)\r\n");
        for (unsigned i = first; i < nrec && i < first + cnt; i++) {
            const rec_t *r = &recs[i];
            snprintf(s, sizeof(s), "LRLOG %.3f %lu %u %02X %08lX %u %lu %08lX %08lX %08lX %08lX\r\n", r->t_us / 1000.0,
                     (unsigned long)r->consumed, r->level, r->flags, (unsigned long)r->irq, r->ev, (unsigned long)r->gap_us, (unsigned long)r->w[0],
                     (unsigned long)r->w[1], (unsigned long)r->w[2], (unsigned long)r->w[3]);
            say(s);
        }
        say("LRLOG end\r\n");
        return;
    }
    if (!strcasecmp(sub, "wd")) {
        // lrtx wd hang <ms>: the next run stalls its loop once, 1 s after SetTx (watchdog test)
        if (n >= 4 && !strcasecmp(args[2], "hang")) {
            wd_hang_ms = (unsigned)strtoul(args[3], NULL, 10);
            if (wd_hang_ms > 5000) wd_hang_ms = 5000;
        }
        show(say);
        return;
    }
    if (!strcasecmp(sub, "cw") && n >= 4 && !strcasecmp(args[2], "key")) {   // works during the run
        lrtx_cw_key(atoi(args[3]) != 0); say("OK lrtx cw key\r\n"); return;
    }
    if (!strcasecmp(sub, "cw") && n >= 3 && !strcasecmp(args[2], "stop")) { lrtx_cw_end(); say("OK lrtx cw stop\r\n"); return; }
    if (lrtx_active()) { say("ERR: lrtx running; lrtx stop first\r\n"); return; }
    if (!strcasecmp(sub, "set") && n >= 4) {
        const char *k = args[2], *x = args[3];
        if (!strcasecmp(k, "freq") && num(x, &v) && v >= LR2021_IQ_MIN_HZ && v <= LR2021_IQ_MAX_HZ) cfg.hz = (uint32_t)v;
        else if (!strcasecmp(k, "pwr") && num(x, &v) && v >= -39 && v <= 44) cfg.pwr = (int)v;
        else if (!strcasecmp(k, "rate") && num(x, &v) && v >= 300 && v <= 1000000) cfg.rate = (uint32_t)v;
        else if (!strcasecmp(k, "count") && num(x, &v) && v >= 1 && v <= 32767) cfg.count = (unsigned)v;
        else if (!strcasecmp(k, "ms") && num(x, &v) && v >= 1 && v <= MAX_RUN_MS) cfg.ms = (unsigned)v;
        else if (!strcasecmp(k, "amp") && num(x, &v) && v >= 1 && v <= 63) cfg.amp = (uint8_t)v;
        else if (!strcasecmp(k, "f1") && num(x, &v)) cfg.f1 = (float)v;
        else if (!strcasecmp(k, "f2") && num(x, &v)) cfg.f2 = (float)v;
        else if (!strcasecmp(k, "retrig") && num(x, &v) && v >= 0 && v <= 65534) cfg.retrig_left = (unsigned)v;
        else if (!strcasecmp(k, "chase") && num(x, &v) && v >= 0 && v <= 65535) cfg.chase_lead = (unsigned)v;
        else if (!strcasecmp(k, "chase_ms") && num(x, &v) && v >= 1 && v <= 1000) cfg.chase_ms = (unsigned)v;
        else if (!strcasecmp(k, "fallback") && num(x, &v) && v >= 1 && v <= 3) cfg.fallback = (uint8_t)v;
        else if (!strcasecmp(k, "ptype") && num(x, &v) && v >= 0 && v <= 15) cfg.ptype = (uint8_t)v;
        else if (!strcasecmp(k, "txmode") && num(x, &v) && v >= 0 && v <= 7) cfg.txmode = (uint8_t)v;
        else if (!strcasecmp(k, "restart") && num(x, &v) && v >= 0 && v <= 2) cfg.restart = (uint8_t)v;
        else if (!strcasecmp(k, "tight") && num(x, &v) && v >= 0 && v <= 65534) cfg.tight = (unsigned)v;
        else if (!strcasecmp(k, "simo") && num(x, &v)) cfg.simo = v != 0;
        else if (!strcasecmp(k, "log") && num(x, &v) && v >= 1 && v <= 10000) cfg.log_ms = (unsigned)v;
        else if (!strcasecmp(k, "sig") && !strcasecmp(x, "carrier")) cfg.sig = SIG_CARRIER;
        else if (!strcasecmp(k, "sig") && !strcasecmp(x, "tone")) cfg.sig = SIG_TONE;
        else if (!strcasecmp(k, "sig") && !strcasecmp(x, "two")) cfg.sig = SIG_TWO;
        else if (!strcasecmp(k, "sig") && !strcasecmp(x, "steps")) cfg.sig = SIG_STEPS;
        else if (!strcasecmp(k, "sig") && !strcasecmp(x, "fsk8")) cfg.sig = SIG_FSK8;
        else if (!strcasecmp(k, "sig") && !strcasecmp(x, "polar")) cfg.sig = SIG_POLAR;
        else if (!strcasecmp(k, "prate") && num(x, &v) && v >= 8000 && v <= 128000 && (uint32_t)v % 8000 == 0) cfg.prate = (uint32_t)v;
        else if (!strcasecmp(k, "step_ms") && num(x, &v) && v >= 1 && v <= 1000) cfg.step_ms = (unsigned)v;
        else if (!strcasecmp(k, "ang") && num(x, &v)) cfg.ang = (float)v;
        else if (!strcasecmp(k, "pa") && !strcasecmp(x, "lf")) cfg.pa = LR2021_IQ_PA_LF;
        else if (!strcasecmp(k, "pa") && !strcasecmp(x, "hf")) cfg.pa = LR2021_IQ_PA_HF;
        else if (!strcasecmp(k, "pa") && !strcasecmp(x, "auto")) cfg.pa = LR2021_IQ_PA_AUTO;
        else { say("ERR: lrtx set: see lrtx help\r\n"); return; }
        if (cfg.pwr < (use_hf() ? -39 : -19) || cfg.pwr > (use_hf() ? 24 : 44)) say("WARN: pwr outside the PA's SetTxParams range\r\n");
        show(say); return;
    }
    if (!strcasecmp(sub, "poke") && n >= 3) {
        int i = atoi(args[2]);
        if (i < 0 || i >= NPOKE) { say("ERR: poke index 0..3\r\n"); return; }
        if (n >= 4 && !strcasecmp(args[3], "off")) { cfg.poke[i].on = false; show(say); return; }
        uint32_t every;
        if (n < 6 || !u32(args[3], &a) || !u32(args[4], &b) || !u32(args[5], &every) || !writable(a)) {
            say("ERR: lrtx poke <i> <addr> <value> <every_ms|0>; addr in RAM 0x800000.. or 0xF00000..0xF4FFFF\r\n"); return;
        }
        cfg.poke[i] = (poke_t){.addr = a, .val = b, .every_ms = every, .on = true};
        show(say); return;
    }
    if ((!strcasecmp(sub, "seq") || !strcasecmp(sub, "seqrel")) && n >= 3) {
        if (!strcasecmp(args[2], "off")) { seq.on = false; say("OK lrtx seq off\r\n"); return; }
        uint32_t every;
        if (n < 6 || !u32(args[2], &a) || !u32(args[3], &b) || !u32(args[4], &every) || !writable(a)) {
            say("ERR: lrtx seq|seqrel <addr> <mask> <every ms, 0 = each loop> <v0> [v1 ...] | lrtx seq off\r\n"); return;
        }
        seq.addr = a; seq.mask = b; seq.every_ms = every; seq.rel = !strcasecmp(sub, "seqrel");
        seq.n = 0;
        for (int i = 5; i < n && seq.n < SEQ_MAX; i++) seq.v[seq.n++] = (int32_t)strtol(args[i], NULL, 0);
        seq.on = true;
        snprintf(s, sizeof(s), "OK lrtx %s 0x%06lX mask 0x%08lX every %lu ms, %u values\r\n", sub, (unsigned long)a, (unsigned long)b, (unsigned long)every, seq.n);
        say(s); return;
    }
    if (!strcasecmp(sub, "watch") && n >= 4) {
        int i = atoi(args[2]);
        if (i < 0 || i >= NWATCH) { say("ERR: watch index 0..3\r\n"); return; }
        if (!strcasecmp(args[3], "off")) { cfg.watch_on[i] = false; show(say); return; }
        if (!u32(args[3], &a) || !readable(a)) { say("ERR: watch address not readable\r\n"); return; }
        cfg.watch[i] = a; cfg.watch_on[i] = true;
        show(say); return;
    }
    if (!strcasecmp(sub, "rfsw") && n >= 3) {
        if (!strcasecmp(args[2], "clear")) { cfg.rfsw_n = 0; show(say); return; }
        uint32_t pull = 0;
        if (n < 4 || !u32(args[2], &a) || !u32(args[3], &b) || a < 5 || a > 11 || b > 31 ||
            (n >= 5 && (!u32(args[4], &pull) || pull > 3)) || cfg.rfsw_n >= LR2021_IQ_RFSW_MAX) {
            say("ERR: lrtx rfsw <dio 5..11> <modes 0..31> [pull 0..3]\r\n"); return;
        }
        cfg.rfsw[cfg.rfsw_n++] = (lr2021_iq_rfsw){.dio = (uint8_t)a, .modes = (uint8_t)b, .pull = (uint8_t)pull};
        show(say); return;
    }
    if (!strcasecmp(sub, "pd") && n >= 3) {
        // lrtx pd on|off|reset | lrtx pd <i 0..63> <out radius> <phase correction deg>
        if (!strcasecmp(args[2], "on")) { cfg.pd = true; }
        else if (!strcasecmp(args[2], "off")) { cfg.pd = false; }
        else if (!strcasecmp(args[2], "reset")) { pd_reset(); cfg.pd = false; }
        else if (n >= 5) {
            int i = atoi(args[2]); double r, ph;
            if (i < 0 || i >= PD_N || !num(args[3], &r) || !num(args[4], &ph) || r < 0 || r > 127) {
                say("ERR: lrtx pd <0..63> <radius 0..127> <deg>\r\n"); return;
            }
            pd_r[i] = (float)r; pd_c[i] = cosf((float)(ph * M_PI / 180)); pd_s[i] = sinf((float)(ph * M_PI / 180));
            pd_loaded = true;
            snprintf(s, sizeof(s), "OK pd %d %.2f %.2f\r\n", i, r, ph); say(s); return;
        } else { say("ERR: lrtx pd on|off|reset|<i> <r> <deg>\r\n"); return; }
        snprintf(s, sizeof(s), "OK pd=%d loaded=%d r[16]=%.2f r[32]=%.2f r[48]=%.2f\r\n", cfg.pd, pd_loaded, pd_r[16], pd_r[32], pd_r[48]);
        say(s); return;
    }
    if (!strcasecmp(sub, "snap") && n >= 3) {
        // lrtx snap <addr> <words> <at_ms> | lrtx snap off | lrtx snap show
        if (!strcasecmp(args[2], "off")) { cfg.snap_words = 0; say("OK snap off\r\n"); return; }
        if (!strcasecmp(args[2], "show")) {
            for (unsigned i = 0; i < snap_n; i += 8) {
                int q = snprintf(s, sizeof(s), "SNAP %06lX:", (unsigned long)(cfg.snap_addr + 4 * i));
                for (unsigned j = i; j < snap_n && j < i + 8; j++) q += snprintf(s + q, sizeof(s) - q, " %08lX", (unsigned long)snap[j]);
                snprintf(s + q, sizeof(s) - q, "\r\n"); say(s);
            }
            snprintf(s, sizeof(s), "SNAP end n=%u err=%d\r\n", snap_n, snap_err); say(s); return;
        }
        uint32_t w, at;
        if (n < 5 || !u32(args[2], &a) || !u32(args[3], &w) || !u32(args[4], &at) || (a & 3) || !w || w > SNAP_MAX) {
            say("ERR: lrtx snap <addr> <words 1..256> <at_ms>\r\n"); return;
        }
        for (uint32_t i = 0; i < w; i++) if (!readable(a + 4 * i)) { say("ERR: snap range not readable\r\n"); return; }
        cfg.snap_addr = a; cfg.snap_words = w; cfg.snap_ms = at;
        snprintf(s, sizeof(s), "OK snap 0x%06lX x%lu at %lu ms\r\n", (unsigned long)a, (unsigned long)w, (unsigned long)at); say(s); return;
    }
    if (!strcasecmp(sub, "mr") && n >= 3) {
        uint32_t words = 1;
        if (!u32(args[2], &a) || (n >= 4 && !u32(args[3], &words)) || !words || words > 32768 || (a & 3)) {
            say("ERR: lrtx mr <addr, word aligned> [words 1..32768]\r\n"); return;
        }
        for (uint32_t i = 0; i < words; i++) if (!readable(a + 4 * i)) { say("ERR: range touches an address that stalls the chip\r\n"); return; }
        if (borrow(say)) return;
        for (uint32_t i = 0; i < words; i += 8) {
            int p = snprintf(s, sizeof(s), "%06lX:", (unsigned long)(a + 4 * i));
            H->lock(H->context);
            for (uint32_t j = i; j < words && j < i + 8; j++) {
                uint32_t w = 0;
                if (H->read32(H->context, a + 4 * j, &w)) { H->unlock(H->context); say("\r\nERR: read failed\r\n"); return; }
                p += snprintf(s + p, sizeof(s) - p, " %08lX", (unsigned long)w);
            }
            H->unlock(H->context);
            snprintf(s + p, sizeof(s) - p, "\r\n");
            say(s);
        }
        return;
    }
    if (!strcasecmp(sub, "mw") && n >= 4) {
        if (!u32(args[2], &a) || !u32(args[3], &b) || (a & 3) || !writable(a)) {
            say("ERR: lrtx mw <addr> <value>; RAM 0x800000.. or 0xF00000..0xF4FFFF\r\n"); return;
        }
        if (borrow(say)) return;
        uint32_t back = 0;
        H->lock(H->context);
        int e = H->write32(H->context, a, b);
        if (!e) e = H->read32(H->context, a, &back);
        H->unlock(H->context);
        snprintf(s, sizeof(s), "LRTX mw [0x%06lX]=0x%08lX err=%d readback=0x%08lX\r\n", (unsigned long)a, (unsigned long)b, e, (unsigned long)back);
        say(s); return;
    }
    if (!strcasecmp(sub, "cw") && n >= 3) {
        // Weg A, CW: lrtx cw start [Hz] | key 1|0 | stop   (bench test of the keyed path)
        if (!strcasecmp(args[2], "start")) {
            uint32_t hz = cfg.hz;
            if (n >= 4 && !(num(args[3], &v) && v >= LR2021_IQ_MIN_HZ && v <= LR2021_IQ_MAX_HZ)) { say("ERR: frequency\r\n"); return; }
            if (n >= 4) hz = (uint32_t)v;
            lrtx_cw_begin(hz, cfg.pwr, NULL, NULL, say, allowed);
            return;
        }
        say("ERR: lrtx cw start [Hz] | key 1|0 | stop\r\n"); return;
    }
    if (!strcasecmp(sub, "run") || !strcasecmp(sub, "burst")) {
        if (cfg.sig == SIG_POLAR && !cfg.txmode) { say("ERR: sig polar needs the endless carrier: lrtx set txmode 2\r\n"); return; }
        if (!strcasecmp(sub, "burst")) {
            if (allowed && !allowed()) { say("ERR: arm TX (tx 1), stop the receiver and the carrier first\r\n"); return; }
            if (cfg.count / cfg.rate > 3) { say("ERR: burst longer than 3 s blocks all commands (tx 0 too); use lrtx run\r\n"); return; }
            if (borrow(say)) return;
            burst(say); return;
        }
        start_run(say, allowed);
        return;
    }
    help(say);
}
