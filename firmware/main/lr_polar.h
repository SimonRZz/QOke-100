// Polar SSB modulator for the LR2021 without its packet engine ("Weg B").
//
// The LR2021 sends an endless carrier in SetTxTestMode; the host steers it live:
//   phase/frequency: synthesizer word 0xF40144 (Hz * 2^20 / 1e6, ~0.95 Hz steps,
//                    retunes at once even during TX, lr2021-re pram-pll.md)
//   amplitude:       PA gain code 0xF4031C [11:0] (SetTxParams table, ~linear in
//                    amplitude; live effect still to be verified on the bench)
// Input: the analytic audio signal (tx_dsp_analytic, 8 kHz). Output per update:
// frequency offset from the carrier in synthesizer units and a PA code.
// Portable C (host test: tests/lr_polar/).
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LR_POLAR_IN_RATE 8000
#define LR_POLAR_PD_POINTS 33          // amplitude 0..1 in 1/32 steps

typedef struct {
    uint32_t rate;          // updates per second, a multiple of 8000 (8k, 16k, 32k ...)
    float max_dev_hz;       // frequency clamp per update (default rate/2)
    float amp_gain;         // analytic amplitude -> 0..1 drive
    float min_amp;          // below this drive the phase is not followed (default 0.01)
    uint16_t code_full;     // PA code at drive 1.0 (e.g. the SetTxParams code of the power)
    bool pd_on;             // use the amplitude predistortion table
    float pd[LR_POLAR_PD_POINTS];   // drive 0..1 -> corrected drive 0..1 (linear by default)
} lr_polar_cfg;

typedef struct {
    int32_t freq_units;     // offset from the carrier, synthesizer units (2^20/1e6 per Hz)
    uint16_t pa_code;       // 0..4095
} lr_polar_out;

typedef struct {
    lr_polar_cfg cfg;
    unsigned up;            // updates per input sample
    float pi, pq;           // previous input (interpolation)
    double phase_target;    // unwrapped target phase, cycles
    double phase_sent;      // phase produced by the frequencies already sent, cycles
    float prev_theta;       // last target angle, cycles (-0.5..0.5)
    double unit_frac;       // carried quantisation error of the frequency word
    uint32_t clamped, frozen;
} lr_polar;

void lr_polar_defaults(lr_polar_cfg *c, uint32_t rate, uint16_t code_full);
bool lr_polar_init(lr_polar *p, const lr_polar_cfg *c);
void lr_polar_reset(lr_polar *p);
// One analytic input sample (8 kHz) -> cfg.rate / 8000 updates in out[].
size_t lr_polar_push(lr_polar *p, float I, float Q, lr_polar_out *out, size_t max);
