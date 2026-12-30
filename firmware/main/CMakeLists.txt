idf_component_register(SRCS "main.c" "tx_dsp.c" "board.c" "net.c" "rx.c" "rx_dsp.c" "rx_audio.c" "rx_beacon.c" "rx_ctl.c" "lrtx.c" "lr_polar.c" "lr_ssb.c" "sysinfo.c" "sx_tx.c" "ui.c" "ui_logic.c" "keyer.c" "chipcal.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio esp_driver_pcnt esp_driver_i2c esp_driver_i2s esp_driver_spi esp_driver_gptimer esp_driver_uart esp_timer nvs_flash esp_eth esp_netif esp_event lwip lr2021_iq hal esp_driver_tsens)

# the demodulator runs every sample: optimise it even in debug builds
set_source_files_properties(rx_dsp.c rx_beacon.c lr_polar.c sx_tx.c tx_dsp.c PROPERTIES COMPILE_OPTIONS "-O2")
