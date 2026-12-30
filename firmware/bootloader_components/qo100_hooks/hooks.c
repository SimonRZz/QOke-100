// Runs at the very start of the second-stage bootloader. The SX1280 keeps its carrier through a reset of the
// ESP32-P4 (SetTxContinuousWave needs no host), and its NRESET (GPIO54) has a pull-up on the NANO: after a
// crash it would transmit until app_main. The LR2021 keeps sending its last FIFO bytes or its carrier just the same
// (measured: 1.5 s). So: NRESET of both low (LR2021: GPIO26), PA PTT (GPIO23) low, before anything else.
#include "esp_rom_gpio.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_sig_map.h"

void bootloader_hooks_include(void) {}

void bootloader_before_init(void)
{
    static const int pins[] = {54, 26, 23};
    for (int i = 0; i < 3; i++) {
        gpio_ll_set_level(&GPIO, pins[i], 0);
        esp_rom_gpio_pad_select_gpio(pins[i]);
        esp_rom_gpio_connect_out_signal(pins[i], SIG_GPIO_OUT_IDX, false, false);
        gpio_ll_output_enable(&GPIO, pins[i]);
    }
}
