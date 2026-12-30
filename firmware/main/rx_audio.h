#pragma once
// RX audio on the P4: LR2021 I/Q -> rx_dsp (SSB/CW) -> 16 kHz audio for the codec.
// rx.c feeds the I/Q (rx_audio_feed), main.c's audio task pulls the samples
// (rx_audio_read). The DSP runs in its own task on core 0.
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "rx_dsp.h"

#define RX_AUDIO_FS 16000

bool rx_audio_init(void);                       // rings + task; false if out of memory
void rx_audio_enable(bool on);
bool rx_audio_enabled(void);

// From the LR2021 worker (core 1): must not block.
void rx_audio_session(uint32_t rate, uint32_t centre_hz, bool retune);   // new session (retune: keep the DSP running)
void rx_audio_feed(const uint8_t *iq16, size_t bytes);
void rx_audio_retune_begin(void);              // fade out now; rx_audio_session(.., true) ends it

// From the codec task: fills up to n samples, returns how many were available.
// Holds back until the buffer is primed (no crackle at the start).
size_t rx_audio_read(int16_t *out, size_t n);

// Settings (any task).
void rx_audio_set_mode(rx_dsp_mode mode, float lo, float hi);
void rx_audio_set_dial(uint32_t if_hz);          // absolute LR2021 frequency to listen to
void rx_audio_set_offset(int32_t hz);            // relative to the LR2021 centre
void rx_audio_set_downlink(double hz);           // downlink Hz; follows the beacon-lock LO correction
void rx_audio_set_pitch(float hz);
void rx_audio_set_volume(int vol);               // 0..100
void rx_audio_set_agc(float target, float gain_db);
void rx_audio_set_nb(bool on, float thr);         // noise blanker, threshold x median (3..20)
void rx_audio_set_nr(bool on, float level);       // spectral noise reduction 0..1
void rx_audio_status(char *out, size_t size);
int64_t rx_audio_bench(void);                    // CPU us for 1 s of 125 kS/s (1e6 = real time)

typedef struct {
    bool on, use_dl;
    rx_dsp_mode mode;
    float lo, hi, pitch, agc_target, gain_db;
    int vol;
    double dl_hz;
    bool nb_on, nr_on;
    float nb_thr, nr_level;
} rx_audio_cfg;
void rx_audio_get(rx_audio_cfg *out);
double rx_audio_offset(void);                    // current listening offset from the LR2021 centre
