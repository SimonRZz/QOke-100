#pragma once
// Iambic / straight keyer: paddle contacts in, key with exact edge times out. No hardware, host test: tests/test_keyer.c
#include <stdbool.h>
#include <stdint.h>

enum { KEYER_STRAIGHT, KEYER_A, KEYER_B };
typedef struct {
    // settings, may change at any time
    int mode;
    int64_t dit_us, dah_us;
    void (*event)(char kind, char value);   // 'e' element '.' or '-', 'c' decoded character, 'w' word space
    // output
    bool key;
    int64_t edge_us;                        // when the key changed last: the planned time, not the time of the call
    // state
    enum { KY_IDLE, KY_ELEMENT, KY_SPACE, KY_CHAR, KY_WORD } st;
    int64_t t;                              // planned end of the element or space; start of the gap
    bool want_dit, want_dah, was_dit, prev_dit, prev_dah;
    char sym[8];
    unsigned n;
} keyer_t;

void keyer_reset(keyer_t *k);
void keyer_step(keyer_t *k, bool dit, bool dah, int64_t now);   // about every ms
const char *morse_code(char c);             // "" space, NULL unknown (A-Z a-z 0-9 .,?/=+-@)
char morse_char(const char *code);          // '?' unknown
