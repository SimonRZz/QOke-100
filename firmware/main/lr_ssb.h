#pragma once
// SSB through the LR2021 with the polar back end on the chip's CPU (PRAM). See lr_ssb.c.
#include <stdbool.h>
#include <stdint.h>
void lr_ssb_command(char **args, int n, void (*say)(const char *), bool (*allowed)(void));
bool lr_ssb_active(void);
// carrier state of the SSB stream: 0 not running, 1 carrier on, 2 speech pause (carrier off)
int lr_ssb_carrier(void);
// speech pauses: carrier off after ms below the threshold (also used by lrssb iq with iq_src audio)
void lr_ssb_set_vox(bool on, uint32_t ms);
bool lr_ssb_vox(uint32_t *ms);
// Field SSB (no PC needed): audio from the selected source (PC or the board microphone) through the LR2021,
// 32 kS/s, 1 s packets, faded out/in for 1 ms at each restart. Runs until allowed() returns false (PTT up) or
// LR_SSB_TOT_S of speech: in speech pauses (lrssb set vox/vox_ms/vox_thr) the carrier is off and the time stops.
#define LR_SSB_TOT_S 300
bool lr_ssb_begin(uint32_t hz, int pwr_half_db, bool (*allowed)(void), void (*say)(const char *));
// audio source for "lrssb iq" with iq_src audio: pops one 8 kHz PCM sample (PC or microphone)
void lr_ssb_set_audio(bool (*pop)(int16_t *pcm), unsigned (*level)(void));   // level: samples buffered
