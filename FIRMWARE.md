# Firmware 0.2 (first public version)

**The firmware runs, but not all functions are implemented yet. This applies above all to field use without a PC:** display and
rotary knob are not finished, so frequency and settings still have to come from a PC.

Binary for the wiring shown in the [README](README.md#wiring). Tested on one prototype only, on a board that was already set up.
A first start on a factory-new board has not been tried yet.

**Needs:** Waveshare ESP32-P4-NANO with chip revision **3.1 or newer** (esptool prints the revision when it connects).
Use it with the [PC program](https://github.com/SimonRZz/QOke-100/tree/main/gui). Text commands also work, over USB-C (921600 baud) or TCP port 7300.

The source of exactly this version is in [firmware/](firmware/README.md).

## Flash

Back up the original flash first if you want to return to it. Download the zip from the
[releases](https://github.com/SimonRZz/QOke-100/releases), unpack it, and in that folder (replace `PORT`):

```sh
pip install "esptool<5"
python -m esptool --chip esp32p4 -p PORT -b 460800 write_flash \
  --flash_mode dio --flash_freq 80m --flash_size 16MB \
  0x2000 bootloader.bin 0x8000 partition-table.bin 0x10000 qo100_p4_tx.bin
```

An update keeps the stored settings. `SHA256SUMS` holds the checksums.

## First start

These commands can be typed into the console window of the PC program. The transmitter is off after every start. Put a **50 Ω load** on every 2.4 GHz output first, and leave the power amplifier off.

| Command | Meaning |
|---|---|
| `version` | shows the firmware version |
| `i2c` | should list 0x18 (audio) and 0x60 (Si5351C) |
| `lrref 1` | 32 MHz clock for the LR2021 on, crystal removed (stored) |
| `clk4 1` | 52 MHz clock for the SX1280 on (stored) |
| `gpsdo` | wait for `fll=lock` |
| `gpsref ocxo` | only with an OCXO; `gpsref tcxo` goes back |
| `txdev sx` / `txdev lr` | full duplex with the SX1280 / half duplex with the LR2021 |
| `help` | all commands |

Do not enable `paptt 1` (switching line for a power amplifier) without checking it on a meter first; it is untested.

**The network port has no password.** Never make the device reachable from the internet.

## Licence

Firmware © 2026 SimonRZz, [CC BY-NC 4.0](LICENSE). It contains software under other licences, see [NOTICE.txt](NOTICE.txt).
No warranty. You are responsible for what you transmit.
