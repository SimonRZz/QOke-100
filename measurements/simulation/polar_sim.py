"""Simulates the LR2021 polar SSB modulator (firmware/main/lr_polar.c).

Two-tone 700/1900 Hz (USB) -> lr_polar -> reconstructed RF baseband (frequency
held per update = linear phase, PA code as a staircase) -> spectrum: wanted
tones, opposite sideband, IMD3/IMD5, splatter beyond the channel. Repeated for
several update rates; shows what SPI update rate SSB needs.
Run from the repo root: python3 measurements/simulation/polar_sim.py
"""
import os
import subprocess
import sys
import tempfile

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
UNITS_PER_HZ = 1048576 / 1e6
FS_IN = 8000
CODE_FULL = 1000


def build(tmp):
    exe = os.path.join(tmp, "sim")
    subprocess.run(["cc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-I", os.path.join(REPO, "firmware/main"),
                    os.path.join(REPO, "measurements/simulation/sim.c"), os.path.join(REPO, "firmware/main/lr_polar.c"),
                    "-lm", "-o", exe], check=True)
    return exe


def run(exe, iq, rate, min_amp=0.01):
    data = np.empty(2 * len(iq), np.float32)
    data[0::2], data[1::2] = iq.real, iq.imag
    r = subprocess.run([exe, str(rate), str(CODE_FULL), str(min_amp)], input=data.tobytes(),
                       capture_output=True, check=True)
    o = np.frombuffer(r.stdout, np.int32).reshape(-1, 2)
    return o[:, 0].astype(float) / UNITS_PER_HZ, o[:, 1].astype(float) / CODE_FULL, r.stderr.decode().strip()


def rf(freq_hz, amp, rate, over=16):
    """Baseband RF: phase linear within each update, amplitude held."""
    fs = rate * over
    f = np.repeat(freq_hz, over)
    a = np.repeat(amp, over)
    ph = np.cumsum(f) / fs
    return a * np.exp(2j * np.pi * ph), fs


def level(S, f, f0, bw=20):
    m = abs(f - f0) < bw
    return 10 * np.log10(S[m].sum() + 1e-30)


def main():
    secs = 2.0
    t = np.arange(int(FS_IN * secs)) / FS_IN
    iq = (0.5 * np.exp(2j * np.pi * 700 * t) + 0.5 * np.exp(2j * np.pi * 1900 * t)).astype(np.complex64)
    with tempfile.TemporaryDirectory() as tmp:
        exe = build(tmp)
        print("Rate     Opp.sideb. IMD3(-500) IMD3(3100) IMD5(-1700) IMD5(4300)  Splatter>5k  Splatter>20k")
        for rate in (8000, 16000, 32000, 64000):
            fq, am, info = run(exe, iq, rate)
            x, fs = rf(fq, am, rate)
            x = x[len(x) // 4:]                                   # skip start-up
            w = np.blackman(len(x))
            S = np.abs(np.fft.fft(x * w)) ** 2
            f = np.fft.fftfreq(len(x), 1 / fs)
            ref = max(level(S, f, 700), level(S, f, 1900))
            rel = lambda f0: level(S, f, f0) - ref
            tot = 10 * np.log10(S.sum())
            spl5 = 10 * np.log10(S[(f > 5000) | (f < -2500)].sum() + 1e-30) - tot
            spl20 = 10 * np.log10(S[(abs(f) > 20000)].sum() + 1e-30) - tot
            print(f"{rate:6d}   {max(rel(-700), rel(-1900)):8.1f}  {rel(-500):9.1f}  {rel(3100):9.1f}  "
                  f"{rel(-1700):10.1f}  {rel(4300):9.1f}  {spl5:10.1f} dB  {spl20:10.1f} dB   ({info})")


if __name__ == "__main__":
    sys.exit(main())
