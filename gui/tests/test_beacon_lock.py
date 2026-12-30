"""Beacon lock: a keyed F1A tone pair is accepted, a steady carrier is not."""
import os
os.environ.setdefault("QO100_LANG", "de")             # one language for the whole test run
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import p4_rx  # noqa: E402

FS = 125000.0
N = 1024
CENTRE = 739500000.0
DF = FS / N


def rows(keyed, single=False):
    """15 spectra (dB over a flat floor of 0 dB) with the beacon's lower tone at
    bin 600 and the upper tone 400 Hz higher."""
    lo = 600
    hi = lo + int(round(400 / DF))
    out = []
    for r in range(15):
        p = np.ones(N, np.float32)
        if single:                                    # strong carrier, skirt 400 Hz away
            p[lo] = 10 ** 5.4
            p[hi] = 10 ** 1.2
        elif keyed:                                   # F1A: power alternates
            p[lo if r % 3 else hi] = 10 ** 2.2
            p[hi if r % 3 else lo] = 10 ** 0.3
        else:                                         # both tones steady
            p[lo] = p[hi] = 10 ** 2.2
        out.append(10 * np.log10(p))
    return out, CENTRE + (lo - N / 2) * DF


class BeaconLockTests(unittest.TestCase):
    def find(self, r):
        return p4_rx.find_beacon(r, FS, CENTRE, CENTRE - 60000, CENTRE + 60000)

    def test_keyed_pair_is_found_and_keyed(self):
        r, f = rows(keyed=True)
        hit = self.find(r)
        self.assertIsNotNone(hit)
        self.assertAlmostEqual(hit[0], f, delta=DF)
        self.assertTrue(hit[2])

    def test_single_strong_carrier_is_rejected(self):
        r, _ = rows(keyed=False, single=True)
        self.assertIsNone(self.find(r))              # tones 42 dB apart: no pair

    def test_steady_pair_is_not_keyed(self):
        r, _ = rows(keyed=False)
        hit = self.find(r)
        self.assertIsNotNone(hit)
        self.assertFalse(hit[2])

    def test_lock_needs_a_keyed_detection(self):
        bl = p4_rx.BeaconLock()
        for _ in range(8):
            self.assertEqual(bl.update(5000.0, keyed=False), 0.0)
        self.assertFalse(bl.locked)
        step = bl.update(5000.0, keyed=True)
        self.assertTrue(bl.locked)
        self.assertAlmostEqual(step, 5000.0)

    def test_locked_lock_ignores_unkeyed_far_pair(self):
        bl = p4_rx.BeaconLock()
        for _ in range(4):
            bl.update(0.0, keyed=True)
        self.assertTrue(bl.locked)
        for _ in range(10):                          # beacon gap, an SSB pair 800 Hz away
            self.assertLess(abs(bl.update(800.0, keyed=False)), 5.0)
        self.assertAlmostEqual(bl.update(800.0, keyed=True), 800.0)   # the real beacon moved: keyed


if __name__ == "__main__":
    unittest.main()
