#pragma once
// Measuring and storing what differs from one SX1280 (and PA) to the next: level, phase and transient tables of
// the power settings. The LR2021 listens to the SX1280, the PC evaluates (p4_cal.py). See chipcal.c.
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CAL_LEVELS 27                  // power settings -18 .. +8 dBm
#define CAL_HZ 2405000000u             // measuring frequency: outside the QO-100 uplink

void chipcal_load(void);               // stored tables into sx_tx.c (after nvs_flash_init)
// "cal ..." except the transmitting parts; false: not understood
bool chipcal_command(char **a, int n, void (*say)(const char *), bool busy);
bool chipcal_two_iq(float *I, float *Q);       // tones at 700 and 1900 Hz (the upper one 2 dB down), envelope peak = level
void chipcal_two_start(float level);
void chipcal_feed(const uint8_t *iq, size_t n);   // rx.c: received IQ16
