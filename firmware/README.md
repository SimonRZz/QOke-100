# Firmware source

Source of the QOke-100 firmware for the Waveshare ESP32-P4-NANO (chip revision 3.1 or newer), ESP-IDF 5.5.4.
Built from here it gives the released version 0.2; only build time and checksums differ.

**Work in progress:** it runs on one prototype, not everything is implemented, above all for field use without a PC.
Setup and first start: [FIRMWARE.md](../FIRMWARE.md). Put a 50 Ω load on every 2.4 GHz output first.

## Build

```sh
. <esp-idf-v5.5.4>/export.sh
cd firmware
idf.py -DPROJECT_VER=0.2 build
idf.py -p /dev/ttyACM0 flash
```

## What is where

| File | Content |
|---|---|
| `main/main.c` | commands, transmit control, settings |
| `main/board.c` | pins, Si5351C, GPS and clock control, codec |
| `main/net.c` | Ethernet, TCP 7300, search on UDP 7301 |
| `main/rx*.c` | LR2021 receiver, I/Q stream, demodulator, beacon |
| `main/tx_dsp.c` | microphone and PC audio to the SSB signal |
| `main/sx_tx.c` | SX1280 transmitter: CW and SSB with predistortion |
| `main/lr_ssb.c` | LR2021 transmitter: almost continuous I/Q stream |
| `main/lrtx.c`, `main/lr_polar.c` | LR2021 experiments, not needed for normal use |
| `main/chipcal.c` | self calibration of the SX1280 |
| `main/keyer.c`, `main/ui*.c` | keyer; display and rotary knob (not finished) |
| `lr2021_patch/` | the program that runs inside the LR2021 |
| `attiny_doubler/` | 10 to 20 MHz doubler for the OCXO option |
| `components/lr2021_iq/` | I/Q library from lr2021-sdr (MIT) |
| `tests/` | tests for the PC (command in the first lines of each file), `hardware_smoke.py` for the device |

## The program inside the LR2021

`lr2021_patch/ssb.S` is our own code, for **ROM 1.24 only**: it calls functions of the ROM at fixed addresses. It lives in the RAM of
the chip and is gone after a reset. Entry 6 (`pktrun`) does the almost continuous transmission: it asks for the next block over BUSY
and restarts the packet when the old one ends. The assembled result is already in `main/lr_ssb_blob.h`. To build it again:
`sh lr2021_patch/build.sh` (needs `binutils-arc-linux-gnu`).

The ROM of the chip belongs to Semtech and is not included. This project has no connection to Semtech.

## Licence

[CC BY-NC 4.0](../LICENSE), software of others in [NOTICE.txt](../NOTICE.txt). The SSB chain goes back to
[QOkka-DSP](https://github.com/SP8ESA/QOkka-DSP) by SP8ESA. The basics of the LR2021 part come from
[lr2021-sdr](https://github.com/SAMS0N1TE/lr2021-sdr) and [lr2021-re](https://github.com/beala/lr2021-re).
