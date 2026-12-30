"""Chip calibration: evaluation of synthetic recordings, and the whole run against a simulated P4."""
import os
os.environ.setdefault("QO100_LANG", "de")             # one language for the whole test run
import base64
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import p4_cal  # noqa: E402

L = np.arange(27)
DB = (L - 26) * 1.05 - 0.6 * np.sin(L / 26 * np.pi)
PH = -50 * (1 - L / 26) ** 2.2
TR = 2400 * np.sin(np.pi * np.minimum((L + 6) / 32, 1)) * np.minimum(1, (26 - L) / 6)


def staircase(n, levels=27, db=DB, ph=PH, tr=TR, start=1234, ppm=30, noise=0.4, peak=2500, seed=1):
    """I/Q as the LR2021 delivers it: 5 ms full, 5 ms step, phase jump after each change decaying with 14 us."""
    f = np.arange(n * 8) / (8 * p4_cal.FS) * (1 + ppm * 1e-6) + start / p4_cal.FS
    k = np.floor(f / 0.005).astype(int)
    lv = np.where(k % 2 == 1, (k // 2) % levels, levels - 1)
    prev = np.where(k % 2 == 1, levels - 1, ((k - 1) // 2) % levels)
    since = (f - k * 0.005) * 1e6
    phase = ph[lv] + (tr[lv] - tr[prev]) / 14 * np.exp(-since / 14)
    z = 10 ** (db[lv] / 20) * np.exp(1j * np.radians(phase))
    z = z.reshape(n, 8).mean(axis=1) * np.exp(2j * np.pi * (20100 * np.arange(n) / p4_cal.FS))
    r = np.random.default_rng(seed)
    return z * peak + noise * (r.normal(size=n) + 1j * r.normal(size=n)) * 5


class EvaluationTest(unittest.TestCase):
    def test_tables_come_back(self):
        m = p4_cal.staircase(staircase(236250))
        np.testing.assert_allclose(m["db"], DB - DB[-1], atol=0.15)
        np.testing.assert_allclose(m["ph"], PH, atol=1.5)
        np.testing.assert_allclose(m["tr"][4:], TR[4:], atol=350)

    def test_shorter_range_for_a_pa(self):
        n = 22
        m = p4_cal.staircase(staircase(154000, n, DB[:n] - DB[n - 1], PH[:n] - PH[n - 1], TR[:n] - TR[n - 1]), n)
        np.testing.assert_allclose(m["db"], DB[:n] - DB[n - 1], atol=0.15)

    def test_no_staircase(self):
        r = np.random.default_rng(2)
        t = np.arange(200000)
        for z in (r.normal(size=200000) + 1j * r.normal(size=200000), 1000 * np.exp(1j * t)):
            with self.assertRaises(ValueError):
                p4_cal.staircase(z)

    def test_products(self):
        t = np.arange(1 << 15) / p4_cal.FS
        z = sum(a * np.exp(2j * np.pi * (20098 + f) * t) for f, a in ((700, 1000), (1900, 800), (-500, 10), (3100, 31.6)))
        p = p4_cal.products(z)
        self.assertAlmostEqual(p[-500], -40, delta=0.5)
        self.assertAlmostEqual(p[3100], -30, delta=0.5)
        self.assertLess(p[-1700], -55)


class Fake:
    """P4 with a chip whose steps differ from the built-in tables: the products follow the error of the tables in use."""
    def __init__(self):
        self.t = {"db": DB + 0.5 * np.cos(L) * (L < 26), "ph": PH * 0.6, "tr": TR * 0.5, "padb": L * 0.0, "paph": L * 0.0}
        self.cal, self.log, self.what = None, [], ""

    def send(self, line):
        self.log.append(line)
        w, say = line.split(), self.cal.feed
        if line == "cal tab":
            for k, v in self.t.items():
                say(f"CAL: {k} " + " ".join(f"{x:.2f}" for x in v))
            say("CAL: par dyn=1.000 sw=0.700 afrac=-0.450 pa=0.00 stored=0")
        elif w[:2] == ["cal", "set"]:
            self.t[w[2]] = np.array([float(v) for v in w[4:]])
            say("OK cal set")
        elif w[:2] == ["cal", "rx"]:
            say("OK cal rx")
        elif line == "tx 1":
            say("OK tx=ON")
        elif w[1] in ("stair", "two"):
            self.what = w
            say("OK cal")
        elif w[:2] == ["cal", "cap"]:
            if len(w) > 2:
                self.n = int(w[2])
                if self.what[1] == "stair":
                    self.z = staircase(self.n, peak=2500)
                else:
                    t = np.arange(self.n) / p4_cal.FS
                    e = np.abs(self.t["db"] - (DB - DB[-1])).mean() + np.abs(self.t["ph"] - PH).mean() / 10
                    a = 10 ** ((-42 + 6 * min(e, 3)) / 20)
                    self.z = 2000 * sum(g * np.exp(2j * np.pi * (20098 + f) * t) for f, g in ((700, 1), (1900, .8), (-500, a)))
            say(f"CALC: {self.n} of {self.n} pairs rate=125000")
        elif w[:2] == ["cal", "get"]:
            for p in range(int(w[2]), min(self.n, int(w[2]) + 60 * int(w[3])), 60):
                z = self.z[p:p + 60]
                b = np.column_stack((z.real, z.imag)).round().astype("<i2").tobytes()
                say(f"CALQ: {p} " + base64.b64encode(b).decode())


class RunTest(unittest.TestCase):
    def make(self):
        p4 = Fake()
        c = p4.cal = p4_cal.Calibration(p4.send)
        c.wait = lambda s: (_ for _ in ()).throw(p4_cal.Cancelled()) if c.stop.is_set() else None
        return p4, c

    def setUp(self):
        self.sleep, p4_cal.time.sleep = p4_cal.time.sleep, lambda s: None
        self.addCleanup(lambda: setattr(p4_cal.time, "sleep", self.sleep))

    def test_better_tables_stay(self):
        p4, c = self.make()
        r = c.run()
        self.assertGreater(r["best"], 0)
        np.testing.assert_allclose(p4.t["db"], DB - DB[-1], atol=0.15)
        self.assertNotIn("cal save", p4.log)                    # storing is the user's decision
        self.assertEqual(p4.log[-1], "cal rx off")
        self.assertEqual(p4.log.count("tx 1"), p4.log.count("tx 0"))
        self.assertIn("→", p4_cal.report(r))

    def test_good_tables_are_kept_and_cancel_restores(self):
        p4, c = self.make()
        p4.t.update(db=DB - DB[-1], ph=PH.copy())
        self.assertEqual(c.run()["best"], 0)
        p4, c = self.make()
        old = {k: v.copy() for k, v in p4.t.items()}
        score = c.score
        c.score = lambda *a: (_ for _ in ()).throw(p4_cal.Cancelled()) if p4.t["ph"][0] != old["ph"][0].round(2) else score(*a)
        with self.assertRaises(p4_cal.Cancelled):
            c.run()
        for k in old:
            np.testing.assert_allclose(p4.t[k], old[k], atol=0.51)
        self.assertEqual(p4.log[-1], "cal rx off")


if __name__ == "__main__":
    unittest.main()
