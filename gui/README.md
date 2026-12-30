# PC program

Waterfall, demodulation, transmit control, logbook, FT8/FT4 and settings for the QOke-100. Python with Tk, English and German.
It needs [firmware 0.2](../FIRMWARE.md) on the device. Like the firmware it is a first version: it runs, but is not finished.

## Linux

```bash
sudo apt install git python3-tk python3-venv python3-dev gcc portaudio19-dev wsjtx     # Debian, Ubuntu, Mint
git clone https://github.com/SimonRZz/QOke-100
cd QOke-100/gui
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
python3 gui.py
```

- WSJT-X is only needed for FT8/FT4.
- **USB:** if the port cannot be opened, add yourself to the group `dialout` (`sudo usermod -aG dialout $USER`) and log in again.

## macOS

Written for macOS, but so far only tested with simulated macOS parts on Linux. Reports are welcome.

```bash
brew install python python-tk portaudio
git clone https://github.com/SimonRZz/QOke-100
cd QOke-100/gui
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
python3 gui.py
```

- **WSJT-X** belongs into *Applications*; its programs are found there.
- **WSJT-X bridge:** needs virtual sound cards: `brew install blackhole-2ch blackhole-16ch`, then restart the Mac.
  In WSJT-X: input *BlackHole 2ch*, output *BlackHole 16ch*.
- **Permissions:** allow the terminal *Microphone* and *Local Network* when macOS asks.

## First steps

1. Connect the device by LAN or USB-C, choose it at the top and connect. The waterfall needs LAN.
2. *Settings*: enter call sign and locator, choose the transmitter (LR2021 or SX1280).
3. Transmit into a 50 Ω load first. The device takes commands from the local network without a password.

Settings and logs are stored in the home folder (`~/.qo100_*`), beacon and calibration logs in `gui/logs`.

Tests: `python3 -m unittest discover -s tests` (needs a display).

## Licence

[CC BY-NC 4.0](../LICENSE). `gui.py` started from the GUI of
[SP8ESA](https://github.com/SP8ESA/SX1280_QO100_SSB_TX) and was changed and extended.
