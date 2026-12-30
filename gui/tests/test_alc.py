"""Automatic level of the PC microphone."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import p4_alc  # noqa: E402


def speech(seconds, level_db, noise_db=-75, seed=1):
    """Syllables of 180 ms with gaps, a pause of 1 s every 4 s; harmonics of 130 Hz."""
    t = np.arange(int(seconds * 8000)) / 8000
    x = sum(np.sin(2 * np.pi * 130 * k * t + k * k) / k for k in range(1, 20))
    on = ((t % 0.3) < 0.18) & ((t % 4) < 3)
    x = x * np.convolve(on, np.hanning(200) / 100, "same")
    x *= 10 ** (level_db / 20) / np.abs(x).max()
    return x + np.random.default_rng(seed).normal(size=len(t)) * 10 ** (noise_db / 20), on


def run(x, **kw):
    a = p4_alc.SpeechLevel(**kw)
    p = (np.clip(x, -1, 1) * 32767).astype("<i2").tobytes()
    y = np.frombuffer(b"".join(a.process(p[i:i + 320]) for i in range(0, len(p) // 320 * 320, 320)), "<i2") / 32768
    return a, y


class AlcTest(unittest.TestCase):
    def test_same_loudness_for_any_level(self):
        out = []
        for level in (-4, -15, -28, -38):
            x, on = speech(16, level)
            a, y = run(x)
            on = on[-32000 - 64:-64]                                  # last 4 s, delay of the look-ahead
            out.append(10 * np.log10(np.mean(y[-32000:][on] ** 2)))
            self.assertGreater(len(set(y[-32000:])), 1000)
            self.assertLess(np.abs(y).max(), 0.985)
        self.assertLess(max(out) - min(out), 1.5, out)

    def test_envelope_behind_the_equalizer_is_limited(self):
        x, _on = speech(12, -10)
        for eq in (((190.0, -2.0), (1700.0, 13.5)), None):
            a, y = run(x, eq=eq)
            s = y.tolist()
            for f in p4_alc.SpeechLevel(eq).eq:
                s = f.run(s)
            z = np.fft.fft(s)
            z[1:len(z) // 2] *= 2
            z[len(z) // 2 + 1:] = 0
            env = np.abs(np.fft.ifft(z))[800:-800]
            self.assertLess(np.mean(env > 1.06), 0.003)

    def test_noise_is_not_pulled_up(self):
        r = np.random.default_rng(4)
        x = r.normal(size=8000 * 20) * 10 ** (-58 / 20)               # quiet room, nobody speaks
        a, y = run(x)
        self.assertLess(20 * np.log10(np.std(y[-32000:])), -45)

    def test_clipped_input_is_reported(self):
        a, _y = run(np.clip(speech(2, 12)[0], -1, 1))
        self.assertGreater(a.clipped, 0)
        self.assertEqual(run(speech(2, -10)[0])[0].clipped, 0)

    def test_whole_recording_starts_at_the_right_level(self):
        x, on = speech(8, -30)
        y = np.frombuffer(p4_alc.SpeechLevel().whole((x * 32767).astype("<i2").tobytes()), "<i2") / 32768
        first, last = (np.sqrt(np.mean(y[i:i + 8000] ** 2)) for i in (0, 32000))
        self.assertLess(abs(20 * np.log10(first / last)), 1.5)


if __name__ == "__main__":
    unittest.main()
