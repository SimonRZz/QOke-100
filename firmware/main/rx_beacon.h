#pragma once
// Beacon lock on the P4: measures the lower QO-100 CW beacon (10489.500 MHz,
// F1A tone pair 400 Hz) in the LR2021 I/Q stream and steers an LNB LO
// correction (port of p4_rx.find_beacon + BeaconLock). The DSP task feeds it.
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RX_BEACON_HZ 10489500000.0
#define RX_BEACON_SHIFT 400.0

void rx_beacon_enable(bool on);          // off: correction is held
bool rx_beacon_enabled(void);
void rx_beacon_set_lo(double lo_hz);     // nominal LNB LO (default 9750 MHz)
void rx_beacon_set_corr(double hz);      // LO correction (LO is this much higher), resets the loop
double rx_beacon_lo(void);               // nominal LO + correction
uint32_t rx_beacon_changes(void);        // counts correction changes (cheap change detection)

// DSP task only:
void rx_beacon_session(uint32_t rate, uint32_t centre_hz);
void rx_beacon_feed(const int16_t *iq, size_t pairs);
void rx_beacon_tick(void);               // once a second: measure and steer

void rx_beacon_status(char *out, size_t size);
void rx_beacon_get(double *lo_nom, double *corr);
bool rx_beacon_quality(int *snr_db);        // locked?
