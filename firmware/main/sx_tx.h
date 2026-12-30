#pragma once
// SX1280 transmitter on its own SPI bus (SPI3): full duplex next to the LR2021 receiver
// on SPI2. See sx_tx.c.
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SX_STEP_HZ (52e6 / 262144.0)   // SetRfFrequency resolution on the 52 MHz from CLK4

// chip tables, one value per power setting -18..+8 dBm (chipcal.c), and the weights of the corrections
extern float sx_lut_db[27], sx_lut_ph[27], sx_lut_s[27], sx_pa_db[27], sx_pa_ph[27];
extern float sx_dyn, sx_sw, sx_afrac, sx_pa, sx_paph;

bool sx_tx_init(void);                 // SPI3 bus + device; the chip stays in reset
void sx_rate_defaults(int rate);       // sets sx_rate and its measured best dyn/afrac/dsplit
void sx_tx_release(void);              // free SPI3 for a wiring test (reboot after)
void sx_tx_reset(bool asserted);       // NRESET; asserted: no RF for sure
bool sx_tx_on(char *out, size_t size); // reset, standby, GFSK: chip check, no RF
bool sx_tx_cw_test(double hz, int dbm, char *out, size_t size);   // plain carrier (sx cw), off: sx_tx_reset(true)

typedef struct {
    double hz;                         // carrier
    int dbm;                           // -18..13
    bool cw;                           // CW/TUNE (key) or SSB (audio)
    bool (*key)(void);                 // CW: polled every ms
    bool (*allowed)(void);             // polled every ms; false ends the run
    bool (*pop)(int16_t *pcm);         // SSB: 8 kHz audio
    unsigned (*level)(void);           // SSB: samples buffered
    float amp_gain, amp_min;           // SSB: analytic amplitude -> drive 0..1 (tx_dsp amp_gain/amp_min_a)
    bool vox; uint32_t vox_ms;         // SSB: carrier off after vox_ms in speech pauses
    void (*say)(const char *);         // start/end/error messages
    const char *(*why)(void);          // optional: state when allowed() turned false
    bool (*iq)(float *I, float *Q);    // SSB: baseband at 8 kHz instead of audio (FT8/FT4), |IQ| 1 = full drive;
                                       // false: finished, ramp down
    int ptest;                         // CW: test pattern of the calibration (1 staircase), 0 none
    void (*live)(double *hz, int *dbm); // optional, every ms: current carrier and power (followed during the run)
} sx_tx_run;

// Starts a run in the SX task (core 0) and returns at once; false: busy or not ready.
bool sx_tx_begin(const sx_tx_run *r);
bool sx_tx_active(void);
void sx_tx_abort(void);                // at once, without a ramp (allowed() -> false ramps down)
unsigned sx_tx_fails(void);            // runs in a row that failed (chip silent, BUSY stuck)
void sx_tx_fails_clear(void);
unsigned sx_tx_underruns(void);        // audio underruns of the last/current run
// counters of the last/current run: timer ticks late, BUSY timeouts, audio underruns
void sx_tx_stats(char *out, size_t size);
