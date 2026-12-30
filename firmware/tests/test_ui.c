// Host test of the front panel logic; prints the screens as PBM when a folder is given:
//   gcc -O2 -Wall -I../main test_ui.c ../main/ui_logic.c -lm -o /tmp/test_ui && /tmp/test_ui [folder]
#include "ui_logic.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static char log_[400];
static void cmd(const char *l) { strcat(log_, l); strcat(log_, ";"); }
#define EXPECT(t) do { if (strcmp(log_, t)) { printf("line %d: got '%s' want '%s'\n", __LINE__, log_, t); return 1; } log_[0] = 0; } while (0)

static void shot(const char *dir, const char *name, ui_ctx *c, const ui_state *s, int64_t now)
{
    uint8_t fb[UI_PAGES][UI_W]; char p[300];
    ui_render(c, s, now, fb);
    if (!dir) return;
    snprintf(p, sizeof(p), "%s/%s.pbm", dir, name);
    FILE *f = fopen(p, "w"); fprintf(f, "P1 128 64\n");
    for (int y = 0; y < 64; y++) { for (int x = 0; x < 128; x++) fprintf(f, "%d ", fb[y / 8][x] >> (y % 8) & 1); fprintf(f, "\n"); }
    fclose(f);
}

int main(int argc, char **argv)
{
    const char *dir = argc > 1 ? argv[1] : NULL;
    ui_ctx c; ui_init(&c);
    ui_state s = {.dl_hz = 10489650040, .mode = UI_USB, .vol = 60, .pwr_dbm = 3, .snr_db = 14, .locked = true, .gps = true};
    // tuning: 100 Hz steps, snaps to the grid, TX follows
    ui_turn(&c, &s, 1, 1, cmd); EXPECT("af dl 10489650100;freq 2400150000;");
    ui_turn(&c, &s, -1, 1, cmd); EXPECT("af dl 10489650000;freq 2400149900;");
    s.dl_hz = UI_DL_MAX; ui_turn(&c, &s, 5, 1, cmd); EXPECT("af dl 10490000000;freq 2400499900;");
    s.dl_hz = UI_DL_MIN; ui_turn(&c, &s, -5, 1, cmd); EXPECT("af dl 10489500000;freq 2400000000;");
    s.dl_hz = 10489650000; shot(dir, "1_frequenz", &c, &s, 2);
    // a PC controls TX: only the receiver
    s.host = true; ui_turn(&c, &s, 1, 1, cmd); EXPECT("af dl 10489650100;"); ui_long(&c, &s, 1, cmd); EXPECT(""); s.host = false;
    c.note_us = 0;
    ui_press(&c, 1); ui_turn(&c, &s, 9, 1, cmd); assert(c.step == 4); ui_turn(&c, &s, -3, 1, cmd); assert(c.step == 1); EXPECT("");
    ui_press(&c, 1); ui_turn(&c, &s, -1, 1, cmd); EXPECT("af cw 500;mode cw;"); shot(dir, "2_betriebsart", &c, &s, 2);
    ui_press(&c, 1); ui_turn(&c, &s, 20, 1, cmd); EXPECT("af vol 100;");
    ui_press(&c, 1); ui_turn(&c, &s, 1, 1, cmd); EXPECT("af nr on 0.5;");
    ui_press(&c, 1); ui_turn(&c, &s, 20, 1, cmd); EXPECT("txpwr 13;"); s.nr = true; shot(dir, "3_leistung", &c, &s, 2);
    // back to the frequency after 8 s
    uint8_t fb[UI_PAGES][UI_W]; ui_render(&c, &s, 9000000, fb); assert(c.item == UI_FREQ);
    // arming
    ui_long(&c, &s, 1, cmd); EXPECT("src mic;ptt 1;tx 1;");
    s.armed = true; shot(dir, "4_scharf", &c, &s, 2); ui_long(&c, &s, 1, cmd); EXPECT("stop;");
    s.rf = true; s.tx_s = 74; c.note_us = 0; shot(dir, "5_sendet", &c, &s, 9);
    ui_turn(&c, &s, 1, 1, cmd); EXPECT(""); s.host = true; ui_long(&c, &s, 1, cmd); EXPECT("stop;"); s.host = s.rf = s.armed = false;
    s.gps = false; ui_long(&c, &s, 1, cmd); EXPECT(""); shot(dir, "6_kein_gps", &c, &s, 2);
    s.gps = true; s.blocked = true; ui_long(&c, &s, 1, cmd); EXPECT(""); s.blocked = false;
    s.mode = UI_LSB; ui_long(&c, &s, 1, cmd); EXPECT("");
    s.mode = UI_CW; ui_long(&c, &s, 1, cmd); EXPECT("tx 1;");
    // encoder: one detent each way, bouncing contact, half a turn and back
    ui_quad q = {0}; int n = 0;
    const int R[] = {2, 3, 1, 0}, L[] = {1, 3, 2, 0}, B[] = {2, 0, 2, 0, 2, 3, 2, 3, 1, 3, 1, 0}, H[] = {2, 3, 2, 0};
    for (int i = 0; i < 4; i++) n += ui_quad_step(&q, R[i] >> 1, R[i] & 1);
    int r = n; assert(r == 1 || r == -1); n = 0;
    for (int i = 0; i < 4; i++) n += ui_quad_step(&q, L[i] >> 1, L[i] & 1);
    assert(n == -r); n = 0;
    for (int i = 0; i < 12; i++) n += ui_quad_step(&q, B[i] >> 1, B[i] & 1);
    assert(n == r); n = 0;
    for (int i = 0; i < 4; i++) n += ui_quad_step(&q, H[i] >> 1, H[i] & 1);
    assert(n == 0);
    printf("OK (A first = %+d)\n", r);
    return 0;
}
