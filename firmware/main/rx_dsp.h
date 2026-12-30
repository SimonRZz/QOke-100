// SSB/CW demodulator for the LR2021 I/Q stream (portable C, no ESP-IDF).
//
// Port of p4_rx.Demod (PC GUI): mix the dial to 0 Hz, decimate to 25 kS/s,
// complex FFT band-pass (overlap-save, Kaiser window), real part, resample to
// the codec rate, AGC (instant attack, 0.4 s hang, ~10 dB/s decay), tanh limiter.
// USB: band (lo, hi); LSB: (-hi, -lo); CW: the dial is heard as the pitch tone,
// band = pitch +- width/2.
//
// Not thread safe: one task calls process(); setters from other tasks must be
// serialised by the caller (or call them between process() calls).
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { RX_DSP_USB = 0, RX_DSP_LSB = 1, RX_DSP_CW = 2 } rx_dsp_mode;

typedef struct rx_dsp rx_dsp;

// fs_in: I/Q pairs per second (a multiple of 25000, e.g. 125000 or 250000);
// fs_out: audio rate (e.g. 16000). Returns NULL on bad rates or no memory.
rx_dsp *rx_dsp_new(uint32_t fs_in, uint32_t fs_out);
void rx_dsp_free(rx_dsp *d);

// Clears filter states (new stream session); AGC level is kept.
void rx_dsp_restart(rx_dsp *d);

// Mode and filter. SSB: lo/hi audio Hz; CW: lo = width in Hz, hi ignored.
void rx_dsp_set_mode(rx_dsp *d, rx_dsp_mode mode, float lo, float hi);
void rx_dsp_set_pitch(rx_dsp *d, float hz);              // CW tone, default 700
// All of mode, filter and pitch at once; redesigns the band-pass only on a change.
void rx_dsp_config(rx_dsp *d, rx_dsp_mode mode, float lo, float hi, float pitch);
// Dial minus LR2021 centre frequency in Hz (the signal to listen to).
void rx_dsp_set_offset(rx_dsp *d, double hz);
// Audio: AGC target (0..1, default 0.5), gain before the limiter in dB
// (default 0), output volume 0..100 (default 70).
void rx_dsp_set_agc_target(rx_dsp *d, float target);
void rx_dsp_set_af_gain_db(rx_dsp *d, float db);
void rx_dsp_set_volume(rx_dsp *d, int vol);
// Resampler trim in ppm (positive: more output samples). For clock drift
// between the I/Q stream and the codec.
void rx_dsp_set_trim_ppm(rx_dsp *d, double ppm);
// Noise blanker on the I/Q: impulses above thr x median magnitude are zeroed
// (thr 3..20, default 8). Spectral noise reduction on the audio, level 0..1.
void rx_dsp_set_nb(rx_dsp *d, bool on, float thr);
void rx_dsp_set_nr(rx_dsp *d, bool on, float level);

// Processes interleaved IQ16 pairs; writes mono int16 audio at fs_out.
// Returns the number of audio samples written (never more than out_max;
// excess is dropped and counted). Any block size works.
size_t rx_dsp_process(rx_dsp *d, const int16_t *iq, size_t pairs, int16_t *out, size_t out_max);

typedef struct {
    float agc;               // current AGC peak reference
    uint32_t dropped;        // audio samples lost because out_max was too small
    uint32_t taps;           // band-pass length in use
    float delay_ms;          // approximate group delay of the chain
    uint32_t nb_blanked;     // I/Q samples zeroed by the blanker
} rx_dsp_stat;
rx_dsp_stat rx_dsp_get_stat(const rx_dsp *d);

#ifdef __cplusplus
}
#endif
