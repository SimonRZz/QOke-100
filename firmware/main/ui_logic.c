// See ui_logic.h.
#include "ui_logic.h"
#include "ui_font.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static const int STEPS[] = {10, 100, 1000, 5000, 25000};
#define N_STEPS 5
#define BACK_US 8000000                 // without operation back to the frequency
#define NOTE_US 2500000

void ui_init(ui_ctx *c) { memset(c, 0, sizeof(*c)); c->step = 1; }

bool ui_german;
#define L(en, de) (ui_german ? (de) : (en))
static void note(ui_ctx *c, int64_t now, const char *t)
{
    snprintf(c->note, sizeof(c->note), "%s", t);
    c->note_us = now + NOTE_US;
}

int ui_quad_step(ui_quad *q, bool a, bool b)
{
    static const int8_t T[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};
    uint8_t s = (uint8_t)(a << 1 | b);
    q->acc += T[q->last << 2 | s];
    q->last = s;
    if (s) return 0;                    // counts only at rest (both contacts open)
    int r = q->acc >= 3 ? -1 : q->acc <= -3 ? 1 : 0;
    q->acc = 0;
    return r;
}

void ui_press(ui_ctx *c, int64_t now)
{
    c->item = (ui_item)((c->item + 1) % UI_ITEMS);
    c->used_us = now;
}

void ui_turn(ui_ctx *c, const ui_state *s, int n, int64_t now, ui_cmd cmd)
{
    char l[48];
    if (!n) return;
    c->used_us = now;
    if (s->rf && (c->item == UI_FREQ || c->item == UI_MODE)) { note(c, now, L("on air: locked", "sendet: gesperrt")); return; }
    switch (c->item) {
    case UI_FREQ: {
        const int st = STEPS[c->step];
        // to the next multiple of the step, so that round frequencies come by themselves
        double f = (n > 0 ? floor(s->dl_hz / st + 1e-6) : ceil(s->dl_hz / st - 1e-6)) * st + (double)n * st;
        f = f < UI_DL_MIN ? UI_DL_MIN : f > UI_DL_MAX ? UI_DL_MAX : f;
        snprintf(l, sizeof(l), "af dl %.0f", f); cmd(l);
        if (!s->host) { snprintf(l, sizeof(l), "freq %.0f", fmax(2400000000.0, f - UI_LO)); cmd(l); }   // TX follows
        break;
    }
    case UI_STEP: {
        int k = c->step + n;
        c->step = k < 0 ? 0 : k >= N_STEPS ? N_STEPS - 1 : k;
        break;
    }
    case UI_MODE: {
        int m = ((int)s->mode + (n > 0 ? 1 : 2)) % 3;
        cmd(m == UI_CW ? "af cw 500" : m == UI_LSB ? "af lsb 200 2900" : "af usb 200 2900");
        if (!s->host) cmd(m == UI_CW ? "mode cw" : "mode usb");
        break;
    }
    case UI_VOL: {
        int v = s->vol + 5 * n;
        snprintf(l, sizeof(l), "af vol %d", v < 0 ? 0 : v > 100 ? 100 : v); cmd(l);
        break;
    }
    case UI_NR: cmd(n > 0 ? "af nr on 0.5" : "af nr off"); break;
    case UI_PWR: {
        if (s->host) { note(c, now, L("PC controls the TX", "PC steuert den TX")); return; }
        int p = s->pwr_dbm + n;
        snprintf(l, sizeof(l), "txpwr %d", p < -18 ? -18 : p > 13 ? 13 : p); cmd(l);
        break;
    }
    default: break;
    }
}

void ui_long(ui_ctx *c, const ui_state *s, int64_t now, ui_cmd cmd)
{
    c->used_us = now;
    if (s->armed || s->rf) { cmd("stop"); note(c, now, L("TX off", "TX aus")); return; }   // always allowed
    if (s->host) { note(c, now, L("PC controls the TX", "PC steuert den TX")); return; }
    if (s->blocked) { note(c, now, L("TX blocked", "TX gesperrt")); return; }
    if (!s->gps) { note(c, now, L("no GPS", "kein GPS")); return; }
    if (s->mode == UI_LSB) { note(c, now, L("TX only USB/CW", "TX nur USB/CW")); return; }
    if (s->mode == UI_USB) { cmd("src mic"); cmd("ptt 1"); }   // microphone, keyed by the paddle contacts; src disarms
    cmd("tx 1");
    note(c, now, s->mode == UI_CW ? L("Paddle transmits", "Paddle sendet") : "Paddle = PTT");
}

// ---- drawing ----
static void px(uint8_t fb[UI_PAGES][UI_W], int x, int y, bool on)
{
    if (x < 0 || x >= UI_W || y < 0 || y >= UI_PAGES * 8) return;
    if (on) fb[y / 8][x] |= (uint8_t)(1 << (y % 8)); else fb[y / 8][x] &= (uint8_t)~(1 << (y % 8));
}
static void text(uint8_t fb[UI_PAGES][UI_W], int x, int y, const char *t, bool inv)
{
    for (; *t; t++, x += 6) {
        int g = (unsigned char)*t < 32 || (unsigned char)*t > 126 ? '?' - 32 : *t - 32;
        for (int i = 0; i < 6; i++) for (int j = 0; j < 11; j++)
            if (ui_f6[g][i] >> j & 1) px(fb, x + i, y + j, !inv);
    }
}
static void box(uint8_t fb[UI_PAGES][UI_W], int x0, int y0, int x1, int y1)
{
    for (int y = y0; y < y1; y++) for (int x = x0; x < x1; x++) px(fb, x, y, true);
}

void ui_render(ui_ctx *c, const ui_state *s, int64_t now, uint8_t fb[UI_PAGES][UI_W])
{
    static const char *const M[] = {"USB", "LSB", "CW"};
    char t[32];
    memset(fb, 0, UI_PAGES * UI_W);
    if (c->item != UI_FREQ && now - c->used_us > BACK_US) c->item = UI_FREQ;
    // top: mode, noise reduction, beacon, GPS
    text(fb, 0, 0, M[s->mode], false);
    if (s->nr) text(fb, 24, 0, "NR", false);
    if (s->locked) snprintf(t, sizeof(t), L("Beacon %d", "Bake %d"), s->snr_db); else snprintf(t, sizeof(t), L("Beacon -", "Bake -"));
    text(fb, 42, 0, t, false);
    if (s->gps) text(fb, 109, 0, "GPS", false);
    else { box(fb, 108, 0, 128, 11); text(fb, 109, 0, "GPS", true); }
    // frequency: kHz above 10 GHz with 10 Hz
    snprintf(t, sizeof(t), "%9.2f", (s->dl_hz - 10000000000.0) / 1000);
    int x = 6;
    for (const char *p = t; *p; p++) {
        const int g = *p >= '0' && *p <= '9' ? *p - '0' : *p == '.' ? 10 : *p == '-' ? 12 : 11;
        const int off = *p == '.' ? 3 : 0;
        for (int i = 0; i < 13; i++) for (int j = 0; j < 22; j++) if (ui_fbig[g][i] >> j & 1) px(fb, x + i - off, 14 + j, true);
        x += *p == '.' ? 7 : 13;
    }
    // the item the knob works on
    const int st = STEPS[c->step];
    switch (c->item) {
    case UI_FREQ: snprintf(t, sizeof(t), st >= 1000 ? L("Step %d kHz", "Schritt %d kHz") : L("Step %d Hz", "Schritt %d Hz"), st >= 1000 ? st / 1000 : st); break;
    case UI_STEP: snprintf(t, sizeof(t), st >= 1000 ? L("> Step: %d kHz", "> Schritt: %d kHz") : L("> Step: %d Hz", "> Schritt: %d Hz"), st >= 1000 ? st / 1000 : st); break;
    case UI_MODE: snprintf(t, sizeof(t), L("> Mode: %s", "> Betriebsart: %s"), M[s->mode]); break;
    case UI_VOL: snprintf(t, sizeof(t), L("> Volume: %d %%", "> Lautstaerke: %d %%"), s->vol); break;
    case UI_NR: snprintf(t, sizeof(t), L("> Noise red.: %s", "> Rauschmind.: %s"), s->nr ? L("on", "ein") : L("off", "aus")); break;
    default: snprintf(t, sizeof(t), L("> Power: %+d dBm", "> Leistung: %+d dBm"), s->pwr_dbm); break;
    }
    if (now < c->note_us) snprintf(t, sizeof(t), "%s", c->note);
    text(fb, 0, 39, t, false);
    // bottom: TX, inverted while anything may radiate
    if (s->rf) snprintf(t, sizeof(t), L("ON AIR  %u:%02u", "SENDEN  %u:%02u"), s->tx_s / 60, s->tx_s % 60);
    else if (s->armed) snprintf(t, sizeof(t), L("TX ARMED  %+d dBm", "TX SCHARF  %+d dBm"), s->pwr_dbm);
    else if (s->blocked) snprintf(t, sizeof(t), L("TX BLOCKED", "TX GESPERRT"));
    else snprintf(t, sizeof(t), s->host ? L("TX off (PC)", "TX aus (PC)") : L("TX off", "TX aus"));
    if (s->rf || s->armed) { box(fb, 0, 52, 128, 64); text(fb, 3, 53, t, true); }
    else text(fb, 3, 53, t, false);
}
