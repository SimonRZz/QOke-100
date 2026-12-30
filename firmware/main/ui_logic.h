#pragma once
// Front panel (OLED 128x64, rotary encoder with button): what is shown and what a turn or a press does. Plain C
// without hardware, so that it can be tested on the PC (p4_tx/tests/test_ui.c); hardware side: ui.c.
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UI_W 128
#define UI_PAGES 8
#define UI_DL_MIN 10489500000.0
#define UI_DL_MAX 10490000000.0
#define UI_LO 8089500100.0              // transponder: downlink - uplink, as QO100_LO_HZ in gui.py

typedef enum { UI_USB, UI_LSB, UI_CW } ui_mode;
typedef struct {                        // filled by main.c before each call
    double dl_hz;                       // receive frequency (downlink)
    ui_mode mode;
    int vol, pwr_dbm, snr_db;           // snr: beacon
    bool nr, locked, gps, armed, rf, host, blocked;   // host: a PC controls TX; blocked: no SX1280 or time-out
    unsigned tx_s;                      // seconds of the running transmission
} ui_state;

typedef enum { UI_FREQ, UI_STEP, UI_MODE, UI_VOL, UI_NR, UI_PWR, UI_ITEMS } ui_item;
typedef struct {
    ui_item item;
    int step;                           // index into the step table
    int64_t used_us, note_us;           // last operation; note shown until
    char note[22];
} ui_ctx;

typedef void (*ui_cmd)(const char *line);   // one command line, as typed on the console

extern bool ui_german;                  // language of the display (ui lang en|de)
void ui_init(ui_ctx *c);
void ui_turn(ui_ctx *c, const ui_state *s, int n, int64_t now, ui_cmd cmd);   // detents, right = positive
void ui_press(ui_ctx *c, int64_t now);                                        // next item
void ui_long(ui_ctx *c, const ui_state *s, int64_t now, ui_cmd cmd);          // arm / disarm TX
void ui_render(ui_ctx *c, const ui_state *s, int64_t now, uint8_t fb[UI_PAGES][UI_W]);

// Quadrature decoder: a, b = contacts closed. Returns -1, 0, +1 per detent (4 edges).
typedef struct { uint8_t last; int8_t acc; } ui_quad;
int ui_quad_step(ui_quad *q, bool a, bool b);
