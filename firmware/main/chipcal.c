// Chip calibration: every SX1280 (and every PA behind it) has its own level steps, its own phase per power setting
// and its own phase transient after a power change. The predistortion in sx_tx.c needs them as tables.
//
//   cal tab                       print the tables in use
//   cal set <table> <i> <v> ...   db ph tr (SX1280: level dB, phase deg, transient deg*us) | padb paph (PA alone)
//   cal par <dyn|sw|afrac> <v>    weights of the corrections
//   cal save | cal reset [pa]     store in NVS | back to the built-in tables (all, or only those of the PA)
//   cal rx <Hz> [gain]|off        LR2021 receives there without a PC stream (works over USB as well)
//   cal cap <pairs>               record that many I/Q pairs into PSRAM; cal cap: progress
//   cal get <pair> <lines>        the recording as base64, 60 pairs per line
//   cal stair|two ...             transmit: main.c (needs tx 1)
#include "chipcal.h"
#include "rx.h"
#include "rx_ctl.h"
#include "sx_tx.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "nvs.h"

#define CAL_MAGIC 0x43414C31u
#define CAP_MAX 1000000u               // pairs (8 s at 125 kS/s, 4 MB PSRAM)
typedef struct {
    uint32_t magic;
    float db[CAL_LEVELS], ph[CAL_LEVELS], tr[CAL_LEVELS], padb[CAL_LEVELS], paph[CAL_LEVELS];
    float dyn, sw, afrac;
} cal_t;
static cal_t factory;
static bool stored;

static void take(cal_t *c)
{
    c->magic = CAL_MAGIC;
    memcpy(c->db, sx_lut_db, sizeof(c->db)); memcpy(c->ph, sx_lut_ph, sizeof(c->ph)); memcpy(c->tr, sx_lut_s, sizeof(c->tr));
    memcpy(c->padb, sx_pa_db, sizeof(c->padb)); memcpy(c->paph, sx_pa_ph, sizeof(c->paph));
    c->dyn = sx_dyn; c->sw = sx_sw; c->afrac = sx_afrac;
}
static void put(const cal_t *c, bool pa_only)
{
    memcpy(sx_pa_db, c->padb, sizeof(c->padb)); memcpy(sx_pa_ph, c->paph, sizeof(c->paph));
    if (pa_only) return;
    memcpy(sx_lut_db, c->db, sizeof(c->db)); memcpy(sx_lut_ph, c->ph, sizeof(c->ph)); memcpy(sx_lut_s, c->tr, sizeof(c->tr));
    sx_dyn = c->dyn; sx_sw = c->sw; sx_afrac = c->afrac;
}
// The level table must rise: the modulator searches it from the bottom.
static bool sane(const cal_t *c)
{
    if (c->magic != CAL_MAGIC) return false;
    for (int i = 0; i < CAL_LEVELS; i++) {
        if (!(fabsf(c->db[i]) < 60 && fabsf(c->ph[i]) < 360 && fabsf(c->tr[i]) < 20000 && fabsf(c->padb[i]) < 20 && fabsf(c->paph[i]) < 180)) return false;
        if (i && (c->db[i] <= c->db[i - 1] || c->db[i] + c->padb[i] <= c->db[i - 1] + c->padb[i - 1])) return false;
    }
    return fabsf(c->dyn) <= 3 && fabsf(c->sw) <= 3 && fabsf(c->afrac) < 1;
}

void chipcal_load(void)
{
    take(&factory);
    nvs_handle_t h; cal_t c; size_t n = sizeof(c);
    if (nvs_open("qo100tx", NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_blob(h, "chipcal", &c, &n) == ESP_OK && n == sizeof(c) && sane(&c)) { put(&c, false); stored = true; }
    nvs_close(h);
}

// ---- two-tone test signal --------------------------------------------------
// The upper tone 2 dB down: with equal tones the envelope touches zero, where the phase would have to jump by half a turn.
static float two_a, two_p1, two_p2;
#define TWO_B 0.794f
void chipcal_two_start(float level) { two_a = level / (1 + TWO_B); two_p1 = two_p2 = 0; }
bool chipcal_two_iq(float *I, float *Q)
{
    *I = two_a * (cosf(two_p1) + TWO_B * cosf(two_p2)); *Q = two_a * (sinf(two_p1) + TWO_B * sinf(two_p2));
    const float w = 6.28318531f / 8000;
    two_p1 += 700 * w; if (two_p1 > 6.28318531f) two_p1 -= 6.28318531f;
    two_p2 += 1900 * w; if (two_p2 > 6.28318531f) two_p2 -= 6.28318531f;
    return true;
}

// ---- recording -------------------------------------------------------------
static uint8_t *cap;                   // stays allocated once used
static volatile uint32_t cap_n, cap_want;      // bytes
void chipcal_feed(const uint8_t *iq, size_t n)
{
    uint32_t have = cap_n, want = cap_want;
    if (have >= want) return;
    if (n > want - have) n = want - have;
    memcpy(cap + have, iq, n);
    cap_n = have + n;
}

static void b64(const uint8_t *p, size_t n, char *o)
{
    static const char T[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for (size_t i = 0; i < n; i += 3) {
        uint32_t v = p[i] << 16 | (i + 1 < n ? p[i + 1] << 8 : 0) | (i + 2 < n ? p[i + 2] : 0);
        *o++ = T[v >> 18]; *o++ = T[v >> 12 & 63]; *o++ = i + 1 < n ? T[v >> 6 & 63] : '='; *o++ = i + 2 < n ? T[v & 63] : '=';
    }
    *o = 0;
}

static float *table(const char *s)
{
    return !strcasecmp(s, "db") ? sx_lut_db : !strcasecmp(s, "ph") ? sx_lut_ph : !strcasecmp(s, "tr") ? sx_lut_s :
           !strcasecmp(s, "padb") ? sx_pa_db : !strcasecmp(s, "paph") ? sx_pa_ph : NULL;
}
static bool number(const char *s, float *v)
{
    char *e; *v = strtof(s, &e);
    return e != s && !*e && isfinite(*v);
}

bool chipcal_command(char **a, int n, void (*say)(const char *), bool busy)
{
    char l[400];
    const char *c = n >= 2 ? a[1] : "tab";
    if (!strcasecmp(c, "tab")) {
        static const char *const names[] = {"db", "ph", "tr", "padb", "paph"};
        for (int t = 0; t < 5; t++) {
            const float *v = table(names[t]);
            int k = snprintf(l, sizeof(l), "CAL: %s", names[t]);
            for (int i = 0; i < CAL_LEVELS; i++) k += snprintf(l + k, sizeof(l) - k, t == 2 ? " %.0f" : " %.2f", v[i]);
            snprintf(l + k, sizeof(l) - k, "\r\n"); say(l);
        }
        snprintf(l, sizeof(l), "CAL: par dyn=%.3f sw=%.3f afrac=%.3f pa=%.2f stored=%d\r\n", sx_dyn, sx_sw, sx_afrac, sx_pa, stored);
        say(l); return true;
    }
    if (!strcasecmp(c, "get") && n >= 4) {
        uint32_t p = strtoul(a[2], NULL, 10), lines = strtoul(a[3], NULL, 10);
        if (lines > 32) return false;
        for (; lines && p * 4 < cap_n; lines--, p += 60) {
            uint32_t m = cap_n - p * 4 < 240 ? cap_n - p * 4 : 240;
            int k = snprintf(l, sizeof(l), "CALQ: %lu ", (unsigned long)p);
            b64(cap + p * 4, m, l + k); strcat(l, "\r\n"); say(l);
        }
        return true;
    }
    if (!strcasecmp(c, "cap")) {
        if (n >= 3) {
            uint32_t want = strtoul(a[2], NULL, 10);
            if (!want || want > CAP_MAX) return false;
            cap_want = 0;
            if (!cap && !(cap = heap_caps_malloc(CAP_MAX * 4, MALLOC_CAP_SPIRAM))) { say("ERR: cal: no memory\r\n"); return true; }
            cap_n = 0; cap_want = want * 4;
        }
        snprintf(l, sizeof(l), "CALC: %lu of %lu pairs rate=%lu\r\n", (unsigned long)(cap_n / 4), (unsigned long)(cap_want / 4), (unsigned long)rx_rate());
        say(l); return true;
    }
    if (busy) { say("ERR: transmitting, not now\r\n"); return true; }
    if (!strcasecmp(c, "rx") && n >= 3) {
        static uint8_t gain0; static bool mine;        // receiver gain before the calibration
        bool off = !strcasecmp(a[2], "off");
        uint32_t hz = strtoul(a[2], NULL, 10); unsigned g = n >= 4 ? (unsigned)atoi(a[3]) : 0;
        if (!off && (hz < 400000000u || g > 13)) return false;
        rx_stop();
        if (!mine) gain0 = (uint8_t)rx_gain();
        mine = !off; rx_ctl_hold(!off); rx_set_gain(off ? gain0 : g);
        if (off) { cap_want = 0; say("OK cal rx off\r\n"); return true; }
        int e = 0;                                     // at 2.4 GHz about a third of the starts fail in the chip's calibration
        for (int i = 0; i < 10; i++) if (!(e = rx_start(hz, 0))) break;
        snprintf(l, sizeof(l), e ? "ERR: cal rx failed (%d)\r\n" : "OK cal rx\r\n", e); say(l); return true;
    }
    if (!strcasecmp(c, "set") && n >= 5) {
        float *t = table(a[2]), v[CAL_LEVELS]; int i0 = atoi(a[3]);
        if (!t || i0 < 0 || i0 + n - 4 > CAL_LEVELS) return false;
        for (int i = 0; i < n - 4; i++) if (!number(a[4 + i], &v[i])) return false;
        cal_t old, now; take(&old);
        memcpy(t + i0, v, (n - 4) * sizeof(float));
        take(&now);
        if (!sane(&now)) { put(&old, false); say("ERR: cal: values out of range, or the level does not rise\r\n"); return true; }
        snprintf(l, sizeof(l), "OK cal set %s %d values\r\n", a[2], n - 4); say(l); return true;
    }
    if (!strcasecmp(c, "par") && n >= 4) {
        float v; if (!number(a[3], &v) || fabsf(v) > 3) return false;
        if (!strcasecmp(a[2], "dyn")) sx_dyn = v; else if (!strcasecmp(a[2], "sw")) sx_sw = v;
        else if (!strcasecmp(a[2], "afrac") && fabsf(v) < 1) sx_afrac = v; else return false;
        snprintf(l, sizeof(l), "OK cal par %s=%.3f\r\n", a[2], v); say(l); return true;
    }
    if (!strcasecmp(c, "save") || !strcasecmp(c, "reset")) {
        bool save = !strcasecmp(c, "save"), pa = !save && n >= 3 && !strcasecmp(a[2], "pa");
        if (!save) put(&factory, pa);
        cal_t now; take(&now);
        nvs_handle_t h; bool ok = nvs_open("qo100tx", NVS_READWRITE, &h) == ESP_OK;
        if (ok) {
            if (save || pa) ok = nvs_set_blob(h, "chipcal", &now, sizeof(now)) == ESP_OK;
            else { esp_err_t e = nvs_erase_key(h, "chipcal"); ok = e == ESP_OK || e == ESP_ERR_NVS_NOT_FOUND; }
            ok = ok && nvs_commit(h) == ESP_OK; nvs_close(h);
        }
        if (ok) stored = save || pa;
        snprintf(l, sizeof(l), ok ? "OK cal %s\r\n" : "ERR: cal %s: NVS write\r\n", c); say(l); return true;
    }
    return false;
}
