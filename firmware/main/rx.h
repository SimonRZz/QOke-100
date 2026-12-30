#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "lr2021_iq.h"
#include "lr2021_iq_dev.h"
// LR2021 receiver: I/Q (IQ16, 125000 pairs/s) as UDP to <ip>:7302. See rx.c.
int rx_start(uint32_t hz, uint32_t ip_net_order);
int rx_tune(uint32_t hz);          // retune a running stream (short gap, UDP seq continues)
void rx_stop(void);
bool rx_active(void);
bool rx_streaming(void);
uint32_t rx_rate(void);           // I/Q pairs per second of the current/next session           // I/Q goes to a PC (which then manages the centre)
uint32_t rx_freq(void);           // LR2021 centre frequency of the current/last session
bool rx_pause(void);             // TX wants the bus: end the session, remember freq/ip
int rx_resume(void);             // after TX: restart where it was paused (0 if not paused)
bool rx_paused(void);
bool rx_dead(void);               // should run (rx start, no rx stop) but the session ended
int rx_recover(void);             // start such a receiver again (0 if nothing to do)
unsigned rx_recovers(void);
unsigned rx_recover_row(void);    // recoveries in a row that did not last
bool rx_set_rate(uint32_t pairs_per_s);   // 125000/250000/500000/1000000, while stopped
bool rx_set_spi(int khz);              // LR2021 SPI clock, while stopped
bool rx_set_bus(unsigned max_read, unsigned level_every);   // FIFO read tuning, 0 = default
bool rx_set_gain(unsigned step);
unsigned rx_gain(void);   // 0 = AGC, 1..13
bool rx_set_ppb(int32_t ppb);      // reference error, stored in NVS
bool rx_set_ext_ref(bool on);       // LR2021 reference: crystal (0) or external 32 MHz, TCXO mode (1)
bool rx_ext_ref(void);
bool rx_xtal_fallback(void);       // TCXO mode asked for, no clock seen: chip runs on its crystal
void rx_status(char *out, size_t size);
// LR2021 TX experiments (lrtx.c) borrow the opened chip while the receiver is stopped.
int rx_borrow(const lr2021_iq_hal **hal, const lr2021_iq_board **board);
int rx_lr_raw(uint8_t *b, size_t n);   // one CS frame, no BUSY wait (caller holds the bus lock)
