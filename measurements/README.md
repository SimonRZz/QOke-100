# Two-tone measurements (IMD)

How clean are the SSB signals of the SX1280 and the LR2021? Measured in December 2026 with 700 and 1900 Hz, upper sideband.

**Setup:** transmitter → 60 dB attenuator → Ham It Down converter (LO 1500 MHz) → RTL-SDR at 2.4 MS/s.
**One prototype, one module of each type.** Other modules will differ, and speech was not measured, only tones.
Negative numbers are good. Two values are the lower and the upper side of the signal.

## SX1280

The chip has no I/Q input. Frequency and power are switched very fast instead (polar modulation), power in 1 dB steps.
Values relative to the stronger tone, peak power 8 dBm unless noted.

| Version | IMD3 | IMD5 | 3 to 8 kHz beside the channel |
|---|---|---|---|
| First version, 8 kHz, amplitude clipped, +12 dBm set | -12 / -25 | -18 / -25 | -14 |
| 8 kHz, not clipped, +12 dBm set | -25 / -20 | -23 / -42 | -19 |
| 16 kHz, not clipped, +12 dBm set | -33 / -20 | -25 / -44 | -25 |
| 16 kHz, first tables | -32 / -33 | -32 / -36 | -23 |
| 16 kHz, better tables | -42 / -40 | -51 / -37 | -25 |
| **32 kHz, sent from the interrupt (in the firmware)** | **-41 / -51** | **-42 / -44** | **-29.5** |
| the same, tones 5 dB lower | -42 / -46 | -40 / -59 | -31 |
| the same, tones 11 dB lower | -47 / -41 | -40 / -41 | -29 |

What helped:

- **No clipping.** The amplitude was set far too high at first.
- **Not above 8 dBm for SSB.** From +9 to +12 dBm the level is not stable when switched fast.
- **Correcting the phase kick.** Every change of power throws the phase off for about 40 µs, up to 117° after a 10 dB step. This is the
  largest single part: without it IMD3 is only -26 dB.
- **32,000 updates per second** with exact timing.

**With the power amplifier** (SG Labs AMP2400 v3, 5 dBm peak drive): IMD3 -28.8 / -33.6 without, worst product -32.6 with its own table.

The tables belong to one module. The firmware can measure them for another one with the LR2021 as the receiver.

## LR2021

The chip plays I/Q samples. Values per tone, with the clock from the Si5351C, 32 kS/s. These runs used packets of 0.3 s, normal
operation uses 1 s.

| Run | Carrier | Other sideband | IMD3 | IMD5 |
|---|---|---|---|---|
| Internal tones, -9 dBm | -55 | -59 / -69 | -20 | -25 |
| Internal tones, +3 dBm | -53 | -64 / -70 | -31 | -37 |
| Internal tones, +12 dBm | -54 | not noted | -35 | not noted |
| From the PC, with equaliser and compressor, +3 dBm | -66 | -62 / -64 | -42 / -27 | -47 / -37 |
| From the PC, without them, +3 dBm | -63 | -62 / -63 | -22 / -32 | -28 / -39 |

**More power is cleaner here.** About -25 dBm of carrier remains even at amplitude zero, whatever power is set. So run the chip high and
put an attenuator behind it.

**Packet restart:** the signal is more than 6 dB down for 1.1 ms (this is mostly our own fade), the phase jumps by 20° or less. Lines at
the distance of the packet rate were -19 to -38 dB with the short packets. The restart itself delays the stream by 64 ± 1 µs.

### Predistortion test

An early test with the own crystal of the module, 2440 MHz, -9 dBm, 19.2 kS/s. This table is not used in normal operation.

| | IMD3 | IMD5 | IMD7 |
|---|---|---|---|
| without | -19.3 / -21.7 | -23.3 / -27.7 | -25.3 / -31.8 |
| first pass | -29.7 / -30.4 | -30.7 / -30.5 | -29.5 / -29.9 |
| second pass | -34.3 / -30.3 | -30.9 / -31.5 | -29.4 / -30.4 |

## Scripts

They need Python with numpy (and pyserial for those that talk to the device) and `rtl_sdr`. The frequencies in them fit the setup above.
**Some of them transmit: only into a dummy load or attenuator.**

| Script | Job |
|---|---|
| `sx1280/tt.py` | one complete two-tone run: send, record, evaluate. Transmits |
| `sx1280/sxrun.py`, `p4cmd.py` | send tones; send commands to the device. `sxrun.py` transmits |
| `sx1280/rtlana.py` | IMD, other sideband, power beside the channel |
| `sx1280/pstair.py`, `ttfit.py` | level and phase of every power step; amplitude and phase curve from two tones |
| `lr2021/pcrun.py` | two tones from the PC through the LR2021. Transmits |
| `lr2021/twotone.py`, `twotone_drift.py` | evaluation, the second one removes the drift of the converter |
| `lr2021/dyncurve.py`, `pd_load.py`, `*.csv` | predistortion test: measure the curve, load the table |
| `simulation/polar_sim.py` | IMD against update rate for ideal polar modulation, without a radio. Run it from the top folder, needs `cc` |
