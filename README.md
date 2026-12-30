# QOke-100

**A transceiver for the QO-100 narrowband transponder, built from an ESP32-P4 and two LoRa chips.**
Made mainly for **CW**, also does SSB, and is meant for use in the field. Runs in half or full duplex.

![Main window](docs/img/main.png)

> **State: working prototype, December 2026.** A first [firmware](FIRMWARE.md) (binary and [source](firmware/README.md)) and the [PC program](gui/README.md) are available.
> **They run, but not all functions are implemented yet, especially for field use without a PC.**
> How clean the signal is: [two-tone measurements](measurements/README.md).

Web page: <https://simonrzz.github.io/QOke-100/>

## How it works

| Part | Job |
|---|---|
| **ESP32-P4** (Waveshare ESP32-P4-NANO) | controls everything, makes the transmit signal, sends the received spectrum to the PC |
| **LR2021** (Waveshare Core2021-HF) | receives the LNB signal at 739.5 MHz as raw I/Q samples, and can transmit on 2.4 GHz |
| **SX1280** (20 mW module) | second transmitter on 2.4 GHz, for full duplex |
| **Si5351C** | one clock for both radio chips, from a TCXO or an OCXO, steered by the 1 PPS of a GPS receiver |
| [**PC program**](gui/README.md) (Python) | waterfall, demodulation, logbook, settings |

### Half or full duplex

- **Half duplex:** the LR2021 receives and transmits, the SX1280 can be left out. The receiver pauses while transmitting.
- **Full duplex:** the SX1280 transmits while the LR2021 keeps receiving. You hear your own signal from the satellite.

The path is chosen in the settings, everything else stays the same.

### Always on frequency

- **Clock:** the GPS steers the Si5351C. Its reference is the 25 MHz TCXO on the board or, as an **option, a 10 MHz OCXO**, doubled
  to 20 MHz by an ATtiny. If the OCXO fails, the device changes to the TCXO by itself.
- **Stability:** once locked to GPS, the remaining clock error is about **±0.002 ppm, that is ±5 Hz at 2.4 GHz**, already with the
  TCXO. This is what the device itself measures against GPS. A steady test signal fed into the receiver stayed within 2 Hz for a
  minute. With the TCXO, transmitting is blocked until GPS has locked.
- **Beacon correction:** LNBs drift by kilohertz. The receiver finds the CW beacon on 10489.500 MHz, recognises it by its keying and
  corrects the LNB all the time. The display then shows the true frequency.

### Almost continuous transmission with the LR2021

The LR2021 is made for short packets. It can play raw I/Q samples, but after 65,534 bytes the packet is over, at the rate needed
for SSB after about one second. No register switches this limit off. QOke-100 gets around it:

1. **The samples flow in while it transmits.** The ESP32-P4 refills the small buffer of the chip in blocks, all the time.
2. **A small program of our own runs inside the LR2021.** It asks for the next block in time and starts the next packet the
   moment the old one ends. From outside, over SPI, this would be too slow.
3. **The rest is made up for.** Each restart costs 64 µs. The ESP32-P4 skips exactly this time in the signal, so the timing stays
   right, and fades out and in for a millisecond around the seam, so nothing clicks.

The result is practically uninterrupted SSB from a chip that has no SSB mode. A slow carrier or CW needs a new packet only every
6.8 seconds.

The undocumented I/Q command was found by [lr2021-sdr](https://github.com/SAMS0N1TE/lr2021-sdr) and
[lr2021-re](https://github.com/beala/lr2021-re); without them this would not exist.

## What it can do

- **CW, the main purpose:** iambic keyer in the device, exact timing, soft edges, sidetone at the device, text memories, narrow filters
  down to 50 Hz, zero beat at a click
- **SSB:** microphone at the device or at the PC, automatic level, speech processor
- **Receive:** 125 kHz of the transponder at once (250 kHz with very short wiring), or the whole 500 kHz in steps; noise blanker and
  noise reduction
- **In the field:** paddle, microphone and headphones connect directly to the device, it demodulates by itself. **Display (OLED) and
  rotary knob are still to come**, until then a PC sets the frequency.
- **With a PC over LAN or USB-C:** both can control it and carry the transmit audio. The waterfall needs LAN, USB-C is too slow for it.
- **Works with other programs:** WSJT-X bridge with virtual sound cards, CAT over `rigctl`, ADIF logbook
- **Measures itself:** the LR2021 listens to the SX1280 and corrects its distortion, no measuring gear needed
- **Aiming aid** for the dish, using the level of the beacon
- **FT8/FT4 window:** just for fun. It works, but this radio is built for the key.
- Program in English and German, for Linux; prepared for macOS

## Wiring

![Wiring](docs/img/wiring.png)

[As SVG](docs/img/wiring.svg). Drawn from the notes of the prototype, no guarantee.

**Before wiring: both LoRa modules need the external clock.**

- **SX1280 (52 MHz):** remove the crystal or TCXO of the module and feed the clock into XTA.
- **LR2021 (32 MHz):** remove the crystal of the Core2021 **and the single load capacitor at its XTA pad**. Pads A and D of the
  crystal are ground, B is XTA, C stays open.

## Signal quality

Two tones (700 and 1900 Hz), measured into a dummy load. The unwanted products are given in dB below a tone.

| Transmitter | Worst IMD3 | Worst IMD5 |
|---|---|---|
| SX1280, 8 dBm peak, with predistortion | -41 dB | -42 dB |
| LR2021, +3 dBm | -31 dB | -37 dB |
| LR2021, +12 dBm | -35 dB | not noted |

All results, also the bad ones, and the scripts: [measurements](measurements/README.md).

## Screenshots

Signals and call signs in the pictures are made up.

| FT8/FT4 | Settings |
|---|---|
| ![FT8](docs/img/ft8.png) | ![Settings](docs/img/settings.png) |
| **GPS and reference** | **Chip calibration** |
| ![GPS](docs/img/gps.png) | ![Calibration](docs/img/calibration.png) |

## Known limits

- The device accepts commands from the local network without a password. **Never make it reachable from the internet.**
- Display and rotary knob are not built in yet.
- The switching line for a power amplifier is not tested yet.
- Transmitting needs an amateur radio licence. Nobody should be louder than the beacon.

## Licence and thanks

© 2026 SimonRZz, [CC BY-NC 4.0](LICENSE): use and change it with credit, not commercially.

The idea of SSB with an SX1280 comes from Kacper Kidała, SP8ESA ([QOkka-DSP](https://github.com/SP8ESA/QOkka-DSP)); this project
started as a fork of it. FT8 and FT4 decoding is done by [WSJT-X](https://wsjt.sourceforge.io/). Predecessor with a
Raspberry Pi Pico: [SX1280_QO100_SSB_TX](https://github.com/SimonRZz/SX1280_QO100_SSB_TX).
