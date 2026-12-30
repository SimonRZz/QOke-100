"""The own signal in the downlink (SX1280 = full duplex): is it heard, and the calibration of
the transmit frequency with a short carrier."""
from i18n import tr
import time
from tkinter import messagebox

import numpy as np

BEACON_HZ = 10489500000.0
NOISE = 1 / np.log(2)                 # mean of a noise bin when the row is normalised to its median


def band_power(rows, fs, centre, f_lo, f_hi):
    """Power above the noise in [f_lo, f_hi] (IF Hz) for each spectrum row (dB over the row's median, one bin = 1).
    None when the band is not completely inside the usable 80 % of the window."""
    n = rows.shape[1]
    if f_lo < centre - 0.4 * fs or f_hi > centre + 0.4 * fs:
        return None
    a, b = (int(round((f - centre) / fs * n + n / 2)) for f in (f_lo, f_hi))
    return (10 ** (rows[:, a:b + 1].astype(np.float32) / 10)).sum(axis=1) - NOISE * (b + 1 - a)


def on_beacon(tx_dl, narrow):
    """Does the transmission touch the CW beacon (tones at 10489.5000 and 10489.5004 MHz) or its guard band of 500 Hz?"""
    lo, hi = (tx_dl - 300, tx_dl + 300) if narrow else (tx_dl, tx_dl + 2900)
    return hi > BEACON_HZ - 700 and lo < BEACON_HZ + 900


def own_level(rows, fs, centre, lo, tx_dl, narrow, ft=None):
    """The own dB above the noise in 2.7 kHz from the last rows, or None if the own
    signal is outside the window. SSB: strongest 10 % of the rows (speech peaks), else the mean.
    ft: (lowest tone, width in Hz) of an FT8/FT4 transmission: only that, the channel is full of other stations."""
    rows = np.asarray(rows)
    f = tx_dl - lo
    own = band_power(rows, fs, centre, *((f + ft[0] - 20, f + ft[0] + ft[1] + 20) if ft else
                                         (f - 300, f + 300) if narrow else (f + 100, f + 2900)))
    if own is None:
        return None
    bins = 2700 / (fs / rows.shape[1])
    noise = NOISE * bins
    # the 90 % point of pure noise lies 1.28 sigma up (sigma of a sum of windowed bins): taken off again
    p = float(np.mean(own) if narrow or ft else np.percentile(own, 90) - 1.28 * NOISE * np.sqrt(1.7 * bins))
    return 10 * np.log10(max(p, 1e-9) / noise)


def find_carrier(rows, before, fs, centre, f_exp, span=3000):
    """Frequency (IF Hz) and level (dB over the noise) of the line that is in rows but was not in before."""
    rows, before = np.asarray(rows, np.float32), np.asarray(before, np.float32)
    n = rows.shape[1]
    p, q = (10 ** (r / 10) for r in (rows, before))
    p, q = p.mean(axis=0), q.mean(axis=0)
    a, b = (int(round((f - centre) / fs * n + n / 2)) for f in (f_exp - span, f_exp + span))
    a, b = max(a, 2), min(b, n - 3)
    if b - a < 10:
        return None
    d = p[a:b] - np.maximum.reduce([np.roll(q, k)[a:b] for k in (-2, -1, 0, 1, 2)])
    i = a + int(np.argmax(d))
    if d.max() < 10 * NOISE:                               # at least 10 dB over the noise
        return None
    x, y, z = np.log(p[i - 1:i + 2])
    den = x - 2 * y + z
    return centre + (i + (0.5 * (x - z) / den if den else 0) - n / 2) * fs / n, float(10 * np.log10(p[i]))


class OwnSignal:
    def __init__(self, app, rx):
        self.app, self.rx = app, rx
        self.text, self.level = "", ""                     # level: "", ok, warn, bad
        self.hold = 0.0
        self.busy = False
        self.ft, self.ft_until = None, 0.0                 # FT8/FT4 on the air: (lowest tone, width in Hz)
        self.base = None                                   # (TX downlink, dB over the noise in the channel) before TX
        self.sxcal = None                                  # SX1280 correction as reported by the P4

    def handle_line(self, line):
        if "sxcal=" in line or line.startswith("SXCAL:"):
            try:
                self.sxcal = int(float(line.split("sxcal=")[-1].split("SXCAL:")[-1].split("Hz")[0]))
            except ValueError:
                pass

    def ft_start(self, f0, ft4):
        """An FT8/FT4 transmission begins now."""
        self.ft, self.ft_until = (f0, 83.0 if ft4 else 50.0), time.monotonic() + (5.5 if ft4 else 13.2)

    def _rows(self, seconds):
        """Rows of the last seconds that share centre and rate."""
        with self.rx.rx.lock:
            hist = list(self.rx.rx.hist[-80:])
            since = self.rx.rx.rows_total - self.rx.rx.rows_mark
        if not hist:
            return None
        c, fs = hist[-1][0], hist[-1][1]
        n = max(1, int(seconds * fs / (self._hop(hist[-1][2].shape[0]))))
        rows = [r for cc, f, r in hist[-min(n, since):] if cc == c and f == fs] if since > 0 else []
        return (np.stack(rows), fs, c) if rows else None

    @staticmethod
    def _hop(n):
        from p4_rx import SPEC_HOP
        return SPEC_HOP

    def update(self):
        """Once a second from the receiver's timer."""
        a, now = self.app, time.monotonic()
        sending = a._rf and a.txdev_var.get() == "sx" and self.rx.active
        if not sending:
            got = self._rows(2.5) if self.rx.active and not a._rf else None
            r = own_level(*got, self.rx._lo_hz(), a.tx_downlink_hz(), False) if got else None
            self.base = (a.tx_downlink_hz(), r) if r is not None else None
            if now - self.hold > 6:
                self.text, self.level = "", ""
            return
        got = self._rows(2.5)
        tx = a.tx_downlink_hz()
        if got is None:
            return
        rows, fs, c = got
        narrow = a.tune_var.get() or a.mode_var.get() == "cw"
        if on_beacon(tx, narrow):
            self.hold = now
            self.text, self.level = tr("Transmit frequency is on the beacon!"), "bad"
            return
        ft = self.ft if now < self.ft_until else None
        r = own_level(rows, fs, c, self.rx._lo_hz(), tx, narrow, ft)
        self.hold = now
        if r is None:
            self.text, self.level = tr("Own signal: outside the receiver window"), ""
        elif not narrow and not ft and self.base and self.base[0] == tx and self.base[1] > -8 and r < self.base[1] + 3:
            self.text, self.level = tr("Own signal: cannot be measured, the channel was busy before"), ""
        elif r < (-22 if ft else -8):                   # dB in 2.7 kHz
            self.text, self.level = tr("Own signal: not heard in the downlink"), "warn"
        else:
            self.text, self.level = tr("Own signal: {0:.0f} dB above the noise").format(r), "ok"

    # ---- calibration ----
    def calibrate(self, parent):
        """Carrier for 3 s on the present TX frequency, its offset in the downlink -> sxcal."""
        a, rx = self.app, self.rx
        fail = lambda t: messagebox.showwarning(tr("Calibrate the transmit frequency"), t, parent=parent)
        if self.busy:
            return
        if not a.worker.is_connected() or a.txdev_var.get() != "sx":
            return fail(tr("Only works with the TX path SX1280 (full duplex)."))
        if not rx.active or tr("locked") not in rx.bl_short.get():
            return fail(tr("The receiver has to run and the beacon lock has to be locked, else there is no reference."))
        if a._rf or a.tx_enabled_var.get():
            return fail(tr("End the running transmission first."))
        got = self._rows(2.0)
        f_exp = a.tx_downlink_hz() - rx._lo_hz()
        if got is None or abs(f_exp - got[2]) > 0.4 * got[1] - 3000:
            return fail(tr("The transmit frequency is outside the receiver window."))
        if not messagebox.askokcancel(tr("Calibrate the transmit frequency"),
                                      tr("Sends a carrier for 3 seconds on {0} kHz (downlink) with {1:+d} dBm.\n\nIs "
                                         "the frequency free?").format(a.dl_khz_var.get(), int(a.txpwr_var.get())), parent=parent):
            return
        self.busy, before = True, got[0]
        a._send_cmd_safe("sxcal")
        a._toggle_tune()

        def measure():
            r = self._rows(1.5)
            if a.tune_var.get():
                a._toggle_tune()
            self.busy = False
            hit = None if r is None or r[2] != got[2] or r[1] != got[1] else find_carrier(r[0], before, r[1], r[2], f_exp)
            if hit is None:
                return fail(tr("The own carrier was not found in the downlink (±3 kHz)."))
            err = hit[0] - f_exp
            if self.sxcal is None:
                return fail(tr("Measured an offset of {0:+.0f} Hz, but the P4 did not report its correction.").format(err))
            new = int(round(self.sxcal - err))
            if messagebox.askyesno(tr("Calibrate the transmit frequency"),
                                   tr("The carrier is {0:+.0f} Hz off the nominal frequency ({1:.0f} dB above the "
                                      "noise).\n\nChange the correction from {2:+d} to {3:+d} Hz?").format(err, hit[1], self.sxcal, new), parent=parent):
                a._send_cmd_safe(f"sxcal {new}")
        a.master.after(3000, measure)
