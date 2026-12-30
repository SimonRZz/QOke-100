// Host test of the keyer: gcc -O2 -Wall -I../main test_keyer.c ../main/keyer.c -o /tmp/test_keyer && /tmp/test_keyer
#include "keyer.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static char el[200], tx[200];
static void ev(char k, char v) { char *s = k == 'e' ? el : tx; size_t n = strlen(s); s[n] = v; s[n + 1] = 0; }
#define DIT 60000
typedef struct { int64_t t; int p; } ph;              // from t on: bit 0 dit, bit 1 dah
static int64_t on[200], off[200]; static int n_on;

// runs the paddle plan with irregular calls (0.6..2.4 ms); records the edges
static void play(int mode, const ph *a, int na, int64_t end)
{
    keyer_t k = {.mode = mode, .dit_us = DIT, .dah_us = 3 * DIT, .event = ev};
    el[0] = tx[0] = 0; n_on = 0; bool last = false; int i = 0, p = 0;
    for (int64_t t = 1000000; t < 1000000 + end; t += 600 + rand() % 1800) {
        while (i < na && t >= 1000000 + a[i].t) p = a[i++].p;
        keyer_step(&k, p & 1, p >> 1 & 1, t);
        if (k.key != last) { last = k.key; if (last) on[n_on] = k.edge_us; else off[n_on++] = k.edge_us; }
    }
    assert(!k.key);
}
#define PLAY(m, end, ...) do { const ph a[] = {__VA_ARGS__}; play(m, a, sizeof(a) / sizeof(a[0]), end); } while (0)
#define EXPECT(e) do { if (strcmp(el, e)) { printf("line %d: elements '%s', want '%s'\n", __LINE__, el, e); return 1; } } while (0)
static void rhythm(void)                              // exact elements and spaces inside a run
{
    for (int i = 0; i < n_on; i++) {
        int64_t d = off[i] - on[i]; assert(d == (el[i] == '.' ? DIT : 3 * DIT));
        if (i) assert(on[i] - off[i - 1] == DIT);
    }
}

int main(void)
{
    // held paddle: 20 dots without any drift
    PLAY(KEYER_B, 3000000, {0, 1}, {19 * 2 * DIT + 20000, 0}); assert(strlen(el) == 20); rhythm();
    PLAY(KEYER_A, 3000000, {0, 2}, {500000, 0}); EXPECT("---"); rhythm();
    // squeeze, released in the middle of the third element: B adds one, A does not
    PLAY(KEYER_B, 3000000, {0, 1}, {10000, 3}, {2 * DIT + 4 * DIT + 20000, 0}); EXPECT(".-.-"); rhythm();
    PLAY(KEYER_A, 3000000, {0, 1}, {10000, 3}, {2 * DIT + 4 * DIT + 20000, 0}); EXPECT(".-."); rhythm();
    // dot tapped during a dash is remembered in both modes (N), tapped and released before its end
    PLAY(KEYER_B, 3000000, {0, 2}, {40000, 0}, {80000, 1}, {110000, 0}); EXPECT("-."); rhythm();
    PLAY(KEYER_A, 3000000, {0, 2}, {40000, 0}, {80000, 1}, {110000, 0}); EXPECT("-."); rhythm();
    // one tap = one element, also when it lasts a little longer than the dot
    PLAY(KEYER_B, 3000000, {0, 1}, {DIT + 40000, 0}); EXPECT("."); assert(!strcmp(tx, "E "));
    // straight key, "AN" with clean gaps of 3 dots: two characters, not one
    PLAY(KEYER_STRAIGHT, 3000000, {0, 1}, {DIT, 0}, {2 * DIT, 1}, {5 * DIT, 0}, {8 * DIT, 1}, {11 * DIT, 0}, {12 * DIT, 1}, {13 * DIT, 0});
    if (strcmp(tx, "AN ")) { printf("decoded '%s'\n", tx); return 1; }
    // paddle: "TE E" - 3 dots between T and E, 7 before the last E
    PLAY(KEYER_B, 3000000, {0, 2}, {30000, 0}, {6 * DIT, 1}, {6 * DIT + 30000, 0}, {14 * DIT, 1}, {14 * DIT + 30000, 0});
    if (strcmp(tx, "TE E ")) { printf("decoded '%s'\n", tx); return 1; }
    for (const char *c = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.,?/=+-@"; *c; c++) assert(morse_char(morse_code(*c)) == *c);
    assert(!morse_code('#') && !*morse_code(' '));
    puts("OK");
    return 0;
}
