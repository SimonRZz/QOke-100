"""Automatic level for the PC microphone: brings speech of any loudness to the same level and makes it denser, without
overdriving. Runs in the PC on the 8 kHz audio before it goes to the P4 (microphone and voice memories, not WSJT-X).

1. High-pass at 120 Hz (rumble, breath), slow gain: the loudness of the speech goes to a fixed level. It is only measured
   while somebody speaks; in pauses the gain rests and the background is turned down.
2. Speech processor: the envelope is limited with 6 ms of look-ahead, so the gain moves before a peak arrives and nothing is
   cut off. It looks at the signal as it will be after the equalizer of the P4, which raises the treble a lot.
What the microphone or the sound card has clipped before cannot be repaired: self.clipped tells the display.
"""
import math

import numpy as np

FS = 8000
BLOCK = 160
LOOK = 48                              # samples of look-ahead (6 ms)
HILB = 127                             # taps of the Hilbert filter (odd)


class Biquad:
    def __init__(self, b, a):
        self.c = (b[0] / a[0], b[1] / a[0], b[2] / a[0], a[1] / a[0], a[2] / a[0])
        self.z1 = self.z2 = 0.0

    def run(self, x):
        b0, b1, b2, a1, a2 = self.c
        z1, z2, out = self.z1, self.z2, []
        for v in x:
            y = b0 * v + z1
            z1 = b1 * v - a1 * y + z2
            z2 = b2 * v - a2 * y
            out.append(y)
        self.z1, self.z2 = z1, z2
        return out


def highpass(f):
    w = 2 * math.pi * f / FS
    c, al = math.cos(w), math.sin(w) / math.sqrt(2)
    return Biquad(((1 + c) / 2, -(1 + c), (1 + c) / 2), (1 + al, -2 * c, 1 - al))


def shelf(f, db, high):
    """Shelving filter as shelf_init() in tx_dsp.c."""
    a, w = 10 ** (db / 40), 2 * math.pi * f / FS
    c, aa = math.cos(w), math.sqrt(2) * math.sin(w) * math.sqrt(a)
    s = 1 if high else -1
    return Biquad((a * ((a + 1) + s * (a - 1) * c + aa), -s * 2 * a * ((a - 1) + s * (a + 1) * c), a * ((a + 1) + s * (a - 1) * c - aa)),
                  ((a + 1) - s * (a - 1) * c + aa, s * 2 * ((a - 1) - s * (a + 1) * c), (a + 1) - s * (a - 1) * c - aa))


class SpeechLevel:
    TARGET = -20.0                     # dB: loudness (RMS of the speech blocks) after the slow gain
    G_MIN, G_MAX = -20.0, 36.0         # dB
    PAUSE = -18.0                      # dB: background in pauses
    CEIL = 1.0                         # largest envelope behind the equalizer (1 = full scale)
    DRIVE = 13.0                       # dB into the processor: how dense it gets

    def __init__(self, eq=((190.0, -2.0), (1700.0, 13.5))):
        """eq: ((bass Hz, dB), (treble Hz, dB)) as set in the P4, or None when it is off."""
        self.hp = highpass(120)
        self.set_eq(eq)
        n = np.arange(HILB) - HILB // 2
        h = np.zeros(HILB)
        h[n % 2 != 0] = 2 / (np.pi * n[n % 2 != 0])
        self.h = h * np.hamming(HILB)
        self.side = np.zeros(HILB - 1)
        self.need = np.ones(2 * LOOK)                      # gain wanted by the limiter, newest last
        self.dry = np.zeros(HILB // 2 + LOOK)
        self.win = np.hanning(LOOK + 2)[1:-1]
        self.win /= self.win.sum()
        self.gain, self.gate, self.hold = 12.0, 0.0, 0     # dB, dB, blocks
        self.g_last = 0.0
        self.floor, self.mins, self.cur, self.k = 0.0, [0.0] * 5, 0.0, 0
        self.talking = False
        self.clipped = 0                                   # blocks for which the display shows an overdriven input
        self.reduction = 0.0                               # dB the processor takes away at the moment

    def set_eq(self, eq):
        self.eq_set = eq
        self.eq = [shelf(eq[0][0], eq[0][1], False), shelf(eq[1][0], eq[1][1], True)] if eq else []

    def whole(self, pcm):
        """A complete recording: the first run finds the level, the second one counts."""
        pcm = pcm[:len(pcm) // (2 * BLOCK) * 2 * BLOCK]
        blocks = [pcm[i:i + 2 * BLOCK] for i in range(0, len(pcm), 2 * BLOCK)]
        for b in blocks:
            self.process(b)
        return b"".join([self.process(b) for b in blocks])

    def process(self, pcm):
        x = np.frombuffer(pcm, "<i2").astype(np.float64) / 32768
        self.clipped = 50 if np.count_nonzero(np.abs(x) > 0.985) >= 2 else max(self.clipped - 1, 0)
        x = np.array(self.hp.run(x.tolist()))
        db = 10 * math.log10(float(np.mean(x * x)) + 1e-10)
        self._slow(db)
        g1 = 10 ** ((self.gain + self.gate + self.DRIVE) / 20)
        y = x * np.linspace(self.g_last or g1, g1, len(x))
        self.g_last = g1
        return self._limit(y).tobytes()

    def _slow(self, db):
        """Noise floor = minimum over 5 x 0.6 s; blocks 9 dB above it are speech."""
        self.cur = db if self.k == 0 else min(self.cur, db)
        self.k += 1
        if self.k == 30:
            self.mins = self.mins[1:] + [self.cur]
            self.k = 0
        self.floor = min(self.mins + [self.cur])
        self.talking = db > max(self.floor + 9, -62)
        if self.talking:
            self.hold = 15                                 # 0.3 s: gaps between words
            over = db + self.gain - self.TARGET
            if over > 8:
                self.gain -= over - 8                      # much too loud: at once
            self.gain += 0.12 * max(min(-over, 2.5), -5) if over < 0 else -0.05 * over
            # background noise stays 25 dB below the speech, however quiet that is
            self.gain = min(max(self.gain, self.G_MIN), self.G_MAX, self.TARGET - 25 - self.floor)
        else:
            self.hold = max(self.hold - 1, 0)
        want = 0.0 if self.hold else self.PAUSE
        self.gate += (want - self.gate) * (0.8 if want > self.gate else 0.15)

    def _limit(self, y):
        s = y.tolist()
        for f in self.eq:
            s = f.run(s)
        full = np.concatenate((self.side, s))
        self.side = full[-(HILB - 1):]
        q = np.convolve(full, self.h, mode="valid")
        i = full[HILB // 2:HILB // 2 + len(q)]
        need = np.minimum(1.0, self.CEIL / np.maximum(np.sqrt(i * i + q * q), 1e-9))
        need = np.concatenate((self.need, need))
        # smallest gain within the look-ahead, then a smooth curve through it
        w = np.lib.stride_tricks.sliding_window_view(need, LOOK).min(axis=1)
        self.need = need[-2 * LOOK:]
        g = np.convolve(w, self.win, mode="valid")[-len(y):]
        d = np.concatenate((self.dry, y))
        self.dry = d[-len(self.dry):]
        out = d[:len(y)] * g
        self.reduction = -20 * math.log10(max(float(g.min()), 1e-3))
        return (np.clip(out, -0.98, 0.98) * 32767).astype("<i2")
