#pragma once
#include <stdbool.h>
// LR2021 raw I/Q transmit experiments (undocumented 0x0293, ROM 1.24). See lrtx.c.
// allowed() is polled during a run; false ends it (TX disarmed, receiver wanted, ...).
void lrtx_command(char **args, int n, void (*say)(const char *), bool (*allowed)(void));
bool lrtx_active(void);
void lrtx_abort(void);
// predistortion table of "lrtx pd" (radius 0..63 in, I/Q out), for other I/Q sources (lrssb iq)
void lrtx_predistort(float *I, float *Q);
bool lrtx_pd_loaded(void);
#include <stdint.h>
// Weg A, CW: endless keyed carrier through the packet engine (see lrtx.c).
// gate() is polled by the TX task at every FIFO refill (false: key up), key_at(t) gives the key for the time a
// sample goes on the air, up to LRTX_CW_AHEAD_MS after now (esp_timer us). Both NULL: lrtx_cw_key.
// allowed() returning false ends the run (key up for the hang time, TX disarmed ...).
bool lrtx_cw_begin(uint32_t hz, int pwr_half_db, bool (*gate)(void), bool (*key_at)(int64_t t), void (*say)(const char *), bool (*allowed)(void));
void lrtx_cw_key(bool down);
#define LRTX_CW_AHEAD_MS 21
bool lrtx_cw_silent(void);        // key up, and the end of the ramp has left the FIFO
void lrtx_cw_end(void);
// Weg A, FT8/FT4: one transmission as one packet (GFSK), see lrtx.c.
bool lrtx_ft_begin(uint32_t hz, int pwr_half_db, uint32_t rate, unsigned sps, unsigned ntone, float spacing, float bt,
                   const uint8_t *tones, unsigned nsym, void (*say)(const char *), bool (*allowed)(void));
