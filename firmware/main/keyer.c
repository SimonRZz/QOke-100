// See keyer.h.
#include "keyer.h"

#include <string.h>

static const struct { const char *code; char c; } M[] = {
    {".-", 'A'}, {"-...", 'B'}, {"-.-.", 'C'}, {"-..", 'D'}, {".", 'E'}, {"..-.", 'F'}, {"--.", 'G'}, {"....", 'H'},
    {"..", 'I'}, {".---", 'J'}, {"-.-", 'K'}, {".-..", 'L'}, {"--", 'M'}, {"-.", 'N'}, {"---", 'O'}, {".--.", 'P'},
    {"--.-", 'Q'}, {".-.", 'R'}, {"...", 'S'}, {"-", 'T'}, {"..-", 'U'}, {"...-", 'V'}, {".--", 'W'}, {"-..-", 'X'},
    {"-.--", 'Y'}, {"--..", 'Z'}, {".----", '1'}, {"..---", '2'}, {"...--", '3'}, {"....-", '4'}, {".....", '5'},
    {"-....", '6'}, {"--...", '7'}, {"---..", '8'}, {"----.", '9'}, {"-----", '0'}, {".-.-.-", '.'}, {"--..--", ','},
    {"..--..", '?'}, {"-..-.", '/'}, {"-...-", '='}, {".-.-.", '+'}, {"-....-", '-'}, {".--.-.", '@'}};
#define N_M (sizeof(M) / sizeof(M[0]))

const char *morse_code(char c)
{
    if (c == ' ') return "";
    if (c >= 'a' && c <= 'z') c -= 32;
    for (unsigned i = 0; i < N_M; i++) if (M[i].c == c) return M[i].code;
    return NULL;
}
char morse_char(const char *code)
{
    for (unsigned i = 0; i < N_M; i++) if (!strcmp(M[i].code, code)) return M[i].c;
    return '?';
}

static void ev(keyer_t *k, char kind, char v) { if (k->event) k->event(kind, v); }
static void set(keyer_t *k, bool key, int64_t t) { k->key = key; k->edge_us = t; }
static void element(keyer_t *k, char c)
{
    if (k->n < sizeof(k->sym) - 1) k->sym[k->n++] = c;
    ev(k, 'e', c);
}
static void start(keyer_t *k, bool dit, int64_t t)
{
    k->want_dit = k->want_dah = false;
    k->was_dit = dit;
    k->st = KY_ELEMENT;
    k->t = t + (dit ? k->dit_us : k->dah_us);
    set(k, true, t);
}

void keyer_reset(keyer_t *k)
{
    if (k->key) set(k, false, k->edge_us);
    k->st = KY_IDLE;
    k->want_dit = k->want_dah = k->prev_dit = k->prev_dah = false;
    k->n = 0;
}

// The gap after the last element: character after 2 dots (a clean gap has 3), word after 5 (7).
static void gap(keyer_t *k, int64_t now)
{
    if (k->st == KY_CHAR && now - k->t >= 2 * k->dit_us) {
        k->sym[k->n] = 0;
        if (k->n) ev(k, 'c', morse_char(k->sym));
        k->n = 0;
        k->st = KY_WORD;
    } else if (k->st == KY_WORD && now - k->t >= 5 * k->dit_us) { ev(k, 'w', ' '); k->st = KY_IDLE; }
}

void keyer_step(keyer_t *k, bool dit, bool dah, int64_t now)
{
    const bool e_dit = dit && !k->prev_dit, e_dah = dah && !k->prev_dah;
    k->prev_dit = dit; k->prev_dah = dah;
    if (k->mode == KEYER_STRAIGHT) {
        const bool p = dit || dah;
        k->want_dit = k->want_dah = false;
        if (p && !k->key) { set(k, true, now); k->st = KY_ELEMENT; }
        else if (!p && k->key) {
            element(k, now - k->edge_us < 2 * k->dit_us ? '.' : '-');
            set(k, false, now); k->st = KY_CHAR; k->t = now;
        } else if (!p) gap(k, now);
        return;
    }
    if (e_dit) k->want_dit = true;                      // a tap is remembered in both modes
    if (e_dah) k->want_dah = true;
    switch (k->st) {
    case KY_ELEMENT:
        // mode B: the opposite paddle held at any time during the element adds one more (squeeze)
        if (k->mode == KEYER_B) { if (k->was_dit && dah) k->want_dah = true; if (!k->was_dit && dit) k->want_dit = true; }
        if (now < k->t) break;
        if (now - k->t > 5000) k->t = now;              // held up (flash write): do not catch up, keep the rhythm
        element(k, k->was_dit ? '.' : '-');
        set(k, false, k->t);
        k->t += k->dit_us; k->st = KY_SPACE;
        break;
    case KY_SPACE:
        if (now < k->t) break;
        if (now - k->t > 5000) k->t = now;
        if (dit) k->want_dit = true;                    // still held: repeat
        if (dah) k->want_dah = true;
        if (k->want_dit && k->want_dah) start(k, !k->was_dit, k->t);
        else if (k->want_dit || k->want_dah) start(k, k->want_dit, k->t);
        else { k->t -= k->dit_us; k->st = KY_CHAR; }    // t: end of the last element
        break;
    default:
        gap(k, now);
        if (k->want_dit || k->want_dah) start(k, k->want_dit && !(k->want_dah && k->was_dit), now);
        break;
    }
}
