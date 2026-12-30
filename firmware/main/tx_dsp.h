#pragma once

#include <stdbool.h>
#include <stdint.h>

#define TX_SAMPLE_RATE 8000
#define TX_MIN_DBM (-18)
#define TX_MAX_DBM 13

typedef struct {
    bool bandpass, eq, comp;
    float bp_lo, bp_hi;
    uint8_t bp_stages;
    float eq_low_hz, eq_low_db, eq_high_hz, eq_high_db;
    float comp_thr, comp_ratio, comp_att, comp_rel, comp_makeup, comp_knee, comp_outlim;
    float amp_gain, amp_min_a;          // SX1280 path: analytic amplitude -> drive (1.1: no clipping)
} tx_dsp_config_t;

void tx_dsp_defaults(tx_dsp_config_t *cfg);
void tx_dsp_configure(const tx_dsp_config_t *cfg);
void tx_dsp_reset(void);
// Front end only (EQ, compressor, band-pass, Hilbert): analytic signal at 8 kHz.
void tx_dsp_analytic(int16_t pcm, float *I, float *Q);
