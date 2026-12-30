#pragma once
#include "driver/spi_master.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/i2c_master.h"

#define P4_CONTROL_BAUD 921600

typedef struct {
    bool clock_ok;
    bool fll_locked;
    bool fll_hold;
    bool ocxo_cold;      // 10 MHz OCXO not yet settled: TX blocked
    bool gps_ready;
    bool gps_lost;
    bool gps_stale;
    bool fix;
    uint8_t satellites;
    uint8_t visible;
    int16_t altitude_m;
    char utc[9];
    char locator[7];
    const char *clock_state;
} board_gps_t;

bool board_init(void);
void board_tx_off(void);               // SX1280 in reset, PA PTT released: first call in app_main
#define PA_PTT_GPIO 23
// PA PTT on GPIO23 (BS170 to the PA PTT pin): true = keyed.
void board_pa_ptt(bool on);
bool board_pa_ptt_get(void);
void board_poll(void);
board_gps_t board_gps(void);
void board_gps_line(char *out, size_t size);
bool board_si_read(uint8_t reg, uint8_t *value);
bool board_si_write(uint8_t reg, uint8_t value);
bool board_si_clk0(bool on);        // 32 MHz on CLK0 for the LR2021 (stored)
bool board_si_clk0_on(void);
bool board_si_clk4(bool on);        // 52 MHz on CLK4 for the SX1280 (stored)
bool board_si_clk4_on(void);
// Core2021-HF (LR2021): reset, GetStatus, GetVersion, GetErrors. No RF.
void board_lr_info(char *out, size_t size);
void board_lr_tcxo_lib(char *out, size_t size, uint32_t ticks, uint8_t calmask, uint8_t tune);
void board_lr_tcxo_test(char *out, size_t size, uint32_t ticks, uint8_t tune);
void board_lr_info_ex(char *out, size_t size, int khz);
void board_lr_pins(char *out, size_t size);
// Wiring test: drive SCK/MOSI/NSS/RESET of both chips to a level (reboot to undo).
void board_pintest_level(int level);
void board_pintest_inputs(char *out, size_t size);
void board_lr_scan(void (*say)(const char *));
void board_xscan(void (*say)(const char *));   // LR2021/SX1280 wiring cross-check (reboot after)
void board_spi_loop(char *out, size_t size);
// LR2021 receive adapter: own SPI device on the shared bus (SPI2), BUSY, RESET.
bool board_lr_add_device(int hz, spi_device_handle_t *out);
int board_lr_busy(void);
int board_lr_irq(void);    // LR2021 DIO11 level
bool board_lr_irq_hook(void (*fn)(void *), void *arg);   // rising edges, ISR context; NULL removes
void board_lr_reset(bool asserted);
i2c_master_bus_handle_t board_i2c_bus(void);
// Holdover after the GPS PPS stops, 0..300 s (stored in NVS).
bool board_gpsdo_set_hold(unsigned seconds);
unsigned board_gpsdo_hold(void);
// Temperature compensation: 0 off, 1 on, 2 forget the learned slopes.
// Si5351C reference: 25 = TCXO at XA, 30 = OCXO 3rd harmonic at CLKIN, 10 = OCXO direct (test only); applies after reboot.
bool board_gpsdo_set_ref(unsigned mhz);
unsigned board_gpsdo_ref(void);          // active reference, MHz (25 = TCXO, 30/10 = OCXO)
unsigned board_gpsdo_ref_cfg(void);      // chosen reference (differs while the fallback runs)
unsigned board_gpsdo_ocxo_ref(void);     // OCXO path for "gpsref ocxo": 20 (doubler), 30 (tank) or 10
bool board_gpsdo_fallback(void);         // TCXO fallback in use (OCXO signal lost)
bool board_gpsdo_fallback_enabled(void);
bool board_gpsdo_set_fallback(bool on);  // stored
unsigned board_gpsdo_ref_epoch(void);
void board_si_rewrite(void);            // set the Si5351 up again at the next check
unsigned board_si_restores(void);       // Si5351 settings lost and written again    // counts reference switches: the LR2021 must restart
bool board_gpsdo_ref_pending(void);      // a gpsref switch waits for board_poll
// GPS discipline on/off (stored). Off: the PLL keeps its last correction; the PPS windows still
// measure the output error against GPS (status), they just don't steer.
bool board_gpsdo_set_enabled(bool on);
bool board_gpsdo_enabled(void);
// Flash writes of the GPSDO (crystal value, slopes) wait while busy() is true (a transmitter
// streaming from code in flash would stall).
void board_flash_guard(bool (*busy)(void));
bool board_flash_ok(void);             // false while transmitting: no flash writes, no clock changes
int64_t board_utc_us(void);           // UTC (us since 1970) from GPS time and PPS, 0 = unknown
