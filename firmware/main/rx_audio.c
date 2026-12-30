// RX audio on the P4, see rx_audio.h.
#include "rx_audio.h"

#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "rx_beacon.h"

#define IQ_RING (64 * 1024)            // ~130 ms at 125 kS/s (PSRAM)
#define AUDIO_RING (16 * 1024)         // 0.5 s at 16 kHz
#define TARGET_FILL 1600               // samples in the audio ring (100 ms)
#define TRIM_PER_SAMPLE 10.0           // ppm per sample of fill error (proportional, ~5 s)
#define TRIM_INT 0.0007                // ppm per sample of fill error per I/Q block (integral, ~30 s)
#define TRIM_MAX 3000.0


// Large stream buffers live in PSRAM (FreeRTOS would put them in internal RAM).
static StreamBufferHandle_t psram_stream(size_t size, size_t trigger)
{
    uint8_t *mem = heap_caps_malloc(size + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    StaticStreamBuffer_t *ctl = heap_caps_malloc(sizeof(StaticStreamBuffer_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!mem || !ctl) { free(mem); free(ctl); return xStreamBufferCreate(size, trigger); }
    return xStreamBufferCreateStatic(size, trigger, mem, ctl);
}

static StreamBufferHandle_t iq_ring, audio_ring;
static rx_dsp *dsp;
static atomic_bool enabled, primed;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

// settings, applied by the DSP task (dirty flag)
static struct {
    bool dirty;
    rx_dsp_mode mode;
    float lo, hi, pitch, agc_target, gain_db;
    int vol;
    bool use_dial, use_dl;
    uint32_t dial_hz;
    double dl_hz;                     // downlink Hz (IF = dl - LNB LO incl. beacon correction)
    bool nb_on, nr_on;
    float nb_thr, nr_level;
    int32_t offset_hz;
} cfg = {true, RX_DSP_USB, 200, 2900, 700, 0.5f, 0, 70, false, false, 0, 0, 0, false, false, 8.0f, 0.5f};

static volatile bool new_session, sess_retune;
#define FADE_OUT_STEP (1.0f / 80)      // 5 ms at 16 kHz
#define FADE_IN_STEP (1.0f / 320)      // 20 ms
#define SETTLE_AFTER_US 350000         // after the new session started
static volatile int64_t mute_until_us;  // 0: not muted; INT64_MAX: retune in progress
static volatile uint32_t retunes_faded;

static volatile uint32_t sess_rate, sess_centre;
static uint32_t rate, centre;
static volatile uint32_t iq_drops, audio_overflows, underruns, blocks;
static volatile double trim_ppm, fill_f, trim_i;
static volatile uint64_t busy_us, run_t0;

static uint32_t bl_seen;

static double offset_of(const typeof(cfg) *c)
{
    if (c->use_dl) return c->dl_hz - rx_beacon_lo() - (double)centre;
    return c->use_dial ? (double)c->dial_hz - (double)centre : (double)c->offset_hz;
}

static void apply_cfg(void)
{
    portENTER_CRITICAL(&lock);
    uint32_t bc = rx_beacon_changes();
    if (cfg.use_dl && bc != bl_seen) cfg.dirty = true;        // beacon lock moved the LO
    bl_seen = bc;
    bool d = cfg.dirty;
    typeof(cfg) c = cfg;
    cfg.dirty = false;
    portEXIT_CRITICAL(&lock);
    if (!d || !dsp) return;
    rx_dsp_config(dsp, c.mode, c.lo, c.hi, c.pitch);
    rx_dsp_set_volume(dsp, c.vol);
    rx_dsp_set_agc_target(dsp, c.agc_target);
    rx_dsp_set_af_gain_db(dsp, c.gain_db);
    rx_dsp_set_nb(dsp, c.nb_on, c.nb_thr);
    rx_dsp_set_nr(dsp, c.nr_on, c.nr_level);
    rx_dsp_set_offset(dsp, offset_of(&c));
}

static void dsp_task(void *arg)
{
    (void)arg;
    static uint8_t iq[1024];
    static int16_t out[3072];         // one band-pass block (2048 at 25 k) gives ~1311 at 16 k
    while (true) {
        size_t n = xStreamBufferReceive(iq_ring, iq, sizeof(iq), pdMS_TO_TICKS(50));
        if (new_session) {
            new_session = false;
            uint32_t r = sess_rate;
            centre = sess_centre;
            if (!dsp || r != rate) {                     // other rate: free first (memory is tight)
                rx_dsp_free(dsp);
                dsp = rx_dsp_new(r, RX_AUDIO_FS);
                rate = dsp ? r : 0;
            } else rx_dsp_restart(dsp);          // clean filters (a retune is muted meanwhile)
            portENTER_CRITICAL(&lock); cfg.dirty = true; portEXIT_CRITICAL(&lock);
            if (!sess_retune) { trim_i = 0; fill_f = TARGET_FILL; }   // drift control starts afresh
            rx_beacon_session(r, centre);
            busy_us = 0; run_t0 = esp_timer_get_time();
        }
        int64_t tnow = esp_timer_get_time();
        static int64_t last_tick;
        if (tnow - last_tick > 1000000) { last_tick = tnow; rx_beacon_tick(); }
        apply_cfg();
        if (n) rx_beacon_feed((const int16_t *)iq, n / 4);
        if (!n || !dsp || !atomic_load(&enabled)) continue;
        // clock drift I/Q (LR2021) vs codec: steer the resampler by the audio ring fill
        double fill = xStreamBufferBytesAvailable(audio_ring) / 2.0;
        fill_f += 0.01 * (fill - fill_f);
        trim_i += (TARGET_FILL - fill_f) * TRIM_INT;
        if (trim_i > TRIM_MAX) trim_i = TRIM_MAX;
        if (trim_i < -TRIM_MAX) trim_i = -TRIM_MAX;
        double t = trim_i + (TARGET_FILL - fill_f) * TRIM_PER_SAMPLE;
        if (t > TRIM_MAX) t = TRIM_MAX;
        if (t < -TRIM_MAX) t = -TRIM_MAX;
        trim_ppm = t;
        rx_dsp_set_trim_ppm(dsp, t);
        int64_t t0 = esp_timer_get_time();
        size_t m = rx_dsp_process(dsp, (const int16_t *)iq, n / 4, out, sizeof(out) / 2);
        busy_us += esp_timer_get_time() - t0;
        blocks++;
        if (m && atomic_load(&enabled)) {
            if (xStreamBufferSpacesAvailable(audio_ring) >= m * 2) xStreamBufferSend(audio_ring, out, m * 2, 0);
            else audio_overflows++;
        }
    }
}

// Benchmark without the stream: one second of a test tone at 125 kS/s.
// Returns the CPU time in microseconds (1e6 = real time), or -1.
int64_t rx_audio_bench(void)
{
    rx_dsp *b = rx_dsp_new(125000, RX_AUDIO_FS);
    if (!b) return -1;
    static int16_t iq[512], out[3072];
    for (int i = 0; i < 256; i++) { iq[2 * i] = (int16_t)(8000 * (i & 1)); iq[2 * i + 1] = 0; }
    int64_t t0 = esp_timer_get_time();
    for (int k = 0; k < 125000 / 256; k++) rx_dsp_process(b, iq, 256, out, 3072);
    int64_t dt = esp_timer_get_time() - t0;
    rx_dsp_free(b);
    return dt;
}

bool rx_audio_init(void)
{
    if (iq_ring) return true;
    // the demodulator needs ~130 kB in one piece: take it at boot, while the heap is free
    dsp = rx_dsp_new(125000, RX_AUDIO_FS);
    if (dsp) rate = 125000;
    iq_ring = psram_stream(IQ_RING, 1024);
    audio_ring = xStreamBufferCreate(AUDIO_RING, 1);
    if (!dsp || !iq_ring || !audio_ring) return false;
    return xTaskCreatePinnedToCore(dsp_task, "rx_dsp", 6144, NULL, 6, NULL, 0) == pdPASS;
}

void rx_audio_enable(bool on)
{
    atomic_store(&enabled, on);
    if (!on && audio_ring) { xStreamBufferReset(audio_ring); atomic_store(&primed, false); }
}
bool rx_audio_enabled(void) { return atomic_load(&enabled); }

void rx_audio_session(uint32_t r, uint32_t c, bool retune)
{
    sess_rate = r; sess_centre = c; sess_retune = retune;
    if (retune) mute_until_us = esp_timer_get_time() + SETTLE_AFTER_US;
    new_session = true;
}

void rx_audio_feed(const uint8_t *iq16, size_t bytes)
{
    if (!iq_ring || (!atomic_load(&enabled) && !rx_beacon_enabled())) return;
    if (xStreamBufferSpacesAvailable(iq_ring) < bytes) { iq_drops++; return; }   // whole pairs only
    xStreamBufferSend(iq_ring, iq16, bytes, 0);
}

// Retune click suppression: fade out within 5 ms when a retune starts, stay
// silent until the new session has settled (filters, LR2021 and P4 AGC, the
// audio already queued), then fade in over 20 ms.

void rx_audio_retune_begin(void)
{
    mute_until_us = INT64_MAX;
    retunes_faded++;
}

static size_t raw_read(int16_t *out, size_t n)
{
    size_t avail = xStreamBufferBytesAvailable(audio_ring) / 2;
    if (!atomic_load(&primed)) {
        if (avail < TARGET_FILL) return 0;
        atomic_store(&primed, true);
    }
    if (avail < n) { underruns++; atomic_store(&primed, false); }
    return xStreamBufferReceive(audio_ring, out, (avail < n ? avail : n) * 2, 0) / 2;
}

size_t rx_audio_read(int16_t *out, size_t n)
{
    static float g = 1.0f;
    if (!audio_ring || !atomic_load(&enabled)) return 0;
    size_t got = raw_read(out, n);
    int64_t mu = mute_until_us;
    bool muted = mu && esp_timer_get_time() < mu;
    if (mu && !muted) mute_until_us = 0;
    if (!muted && g >= 1.0f) return got;
    for (size_t i = 0; i < got; i++) {
        g += muted ? -FADE_OUT_STEP : FADE_IN_STEP;
        if (g < 0) g = 0;
        if (g > 1) g = 1;
        out[i] = (int16_t)(out[i] * g);
    }
    if (!got) g = muted ? 0.0f : g;   // nothing played: stay silent until data comes back
    return got;
}

#define SET(stmt) do { portENTER_CRITICAL(&lock); stmt; cfg.dirty = true; portEXIT_CRITICAL(&lock); } while (0)
void rx_audio_set_mode(rx_dsp_mode m, float lo, float hi) { SET((cfg.mode = m, cfg.lo = lo, cfg.hi = hi)); }
void rx_audio_set_dial(uint32_t hz) { SET((cfg.use_dial = true, cfg.use_dl = false, cfg.dial_hz = hz)); }
void rx_audio_set_offset(int32_t hz) { SET((cfg.use_dial = false, cfg.use_dl = false, cfg.offset_hz = hz)); }
void rx_audio_set_downlink(double hz) { SET((cfg.use_dl = true, cfg.dl_hz = hz)); }
void rx_audio_set_pitch(float hz) { SET(cfg.pitch = hz); }
void rx_audio_set_volume(int vol) { SET(cfg.vol = vol); }
void rx_audio_set_agc(float target, float gain_db) { SET((cfg.agc_target = target, cfg.gain_db = gain_db)); }
void rx_audio_set_nb(bool on, float thr) { SET((cfg.nb_on = on, cfg.nb_thr = thr)); }
void rx_audio_set_nr(bool on, float level) { SET((cfg.nr_on = on, cfg.nr_level = level)); }

void rx_audio_status(char *out, size_t size)
{
    static const char *mn[] = {"usb", "lsb", "cw"};
    portENTER_CRITICAL(&lock);
    typeof(cfg) c = cfg;
    portEXIT_CRITICAL(&lock);
    rx_dsp_stat s = dsp ? rx_dsp_get_stat(dsp) : (rx_dsp_stat){0};
    double el = run_t0 ? (double)(esp_timer_get_time() - run_t0) : 0;
    double off = offset_of(&c);
    snprintf(out, size,
             "AF: on=%d dsp=%d mode=%s lo=%.0f hi=%.0f pitch=%.0f vol=%d agc=%.2f gain=%.1fdB %s=%.0f offset=%+.0fHz centre=%lu "
             "rate=%lu fill=%u trim=%+.1fppm cpu=%.1f%% blocks=%lu iq_drops=%lu ovf=%lu underruns=%lu "
             "agc_level=%.2e taps=%lu delay=%.0fms dropped=%lu nb=%d/%.0f blanked=%lu nr=%d/%.2f\r\n",
             atomic_load(&enabled), dsp != NULL, mn[c.mode], c.lo, c.hi, c.pitch, c.vol, c.agc_target, c.gain_db,
             c.use_dl ? "dl" : c.use_dial ? "dial" : "off",
             c.use_dl ? c.dl_hz : c.use_dial ? (double)c.dial_hz : (double)c.offset_hz, off,
             (unsigned long)centre, (unsigned long)rate,
             audio_ring ? (unsigned)(xStreamBufferBytesAvailable(audio_ring) / 2) : 0u, trim_ppm,
             el > 0 ? 100.0 * busy_us / el : 0.0, (unsigned long)blocks, (unsigned long)iq_drops,
             (unsigned long)audio_overflows, (unsigned long)underruns, s.agc, (unsigned long)s.taps, s.delay_ms,
             (unsigned long)s.dropped, c.nb_on, c.nb_thr, (unsigned long)s.nb_blanked, c.nr_on, c.nr_level);
}

void rx_audio_get(rx_audio_cfg *o)
{
    portENTER_CRITICAL(&lock);
    o->on = atomic_load(&enabled);
    o->mode = cfg.mode; o->lo = cfg.lo; o->hi = cfg.hi; o->pitch = cfg.pitch;
    o->agc_target = cfg.agc_target; o->gain_db = cfg.gain_db; o->vol = cfg.vol;
    o->use_dl = cfg.use_dl; o->dl_hz = cfg.dl_hz;
    o->nb_on = cfg.nb_on; o->nb_thr = cfg.nb_thr; o->nr_on = cfg.nr_on; o->nr_level = cfg.nr_level;
    portEXIT_CRITICAL(&lock);
}

double rx_audio_offset(void)
{
    portENTER_CRITICAL(&lock);
    typeof(cfg) c = cfg;
    portEXIT_CRITICAL(&lock);
    return offset_of(&c);
}
