#pragma once
// Stand-alone receiver: settings of audio (af) and beacon lock (bl) in NVS,
// autostart after power-up and keeping the LR2021 centre around the dial.
#include <stdbool.h>
#include <stddef.h>

void rx_ctl_load(void);            // at boot, after rx_audio_init: apply the saved settings
// Once a second from the main loop. tx_busy: transmitter active (no autostart).
void rx_ctl_poll(bool tx_busy);
void rx_ctl_set_auto(bool on);     // autostart after power-up (saved at once)
bool rx_ctl_auto(void);
void rx_ctl_manual(void);          // a user/GUI rx command: cancels a pending autostart
bool rx_ctl_save(void);            // save now
void rx_ctl_status(char *out, size_t size);
void rx_ctl_hold(bool on);          // chip calibration: receiver out of the hands of rx_ctl
