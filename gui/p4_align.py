"""Pointing aid for dish and LNB: level of the CW beacon as a large number, a trace and a tone.

The level is the carrier-to-noise density C/N0 of both beacon tones (dBHz), measured directly in the received
spectra. It needs no beacon lock and still works about 8 dB below what the lock needs."""
import time
import tkinter as tk
from tkinter import ttk

import numpy as np

from i18n import tr
import theme
from gui_widgets import tip

BEACON_HZ = 10489500000.0
SHIFT = 400.0                         # F1A: second tone
NOISE = 1 / np.log(2)                 # mean of a noise bin when its row is normalised to the median
W = 3                                 # bins to each side of a tone (7.6 Hz each, Blackman window)
SEARCH = 15000.0                      # Hz around the expected frequency
TRACK = 250.0                         # Hz around the last one


def beacon_level(rows, fs, centre, f_exp, span, sigma, both=True):
    """(IF frequency of the lower tone, C/N0 in dBHz) within f_exp +- span, or None below sigma x the noise spread.
    both: ask for power in both tones. Off while tracking: between its messages the beacon rests on one tone for ~10 s."""
    p = (10 ** (np.asarray(rows, np.float32) / 10)).mean(axis=0)
    n = len(p)
    df = fs / n
    i0, i1 = (int(round((f - centre) / df + n / 2)) for f in (f_exp - span, f_exp + span))
    sh = int(round(SHIFT / df))
    i0, i1 = max(i0, W + 1), min(i1, n - sh - W - 2)
    if i1 - i0 < 2:
        return None
    # local noise: the floor is not flat over the window (filter of the LR2021)
    q = p[max(0, i0 - 600):i1 + sh + 600]
    s = np.convolve(p, np.ones(2 * W + 1), "same")
    pair = s[i0:i1 + 1] + s[i0 + sh:i1 + sh + 1]
    # both tones must be there (a single carrier of somebody else is not the beacon)
    lo, hi = s[i0:i1 + 1], s[i0 + sh:i1 + sh + 1]
    b = max(1, len(q) // 400)
    noise = float(np.median(q)) if b < 8 else None
    if noise is None:                                      # wide search: noise in pieces, interpolated
        m = len(q) // b
        med = np.median(q[:m * b].reshape(b, m), axis=1)
        x = np.interp(np.arange(len(q)), (np.arange(b) + 0.5) * m, med)
        off = i0 - max(0, i0 - 600)
        noise = 0.5 * (x[off:off + len(pair)] + x[off + sh:off + sh + len(pair)])
    k = 2 * W + 1
    sig = pair - 2 * k * noise
    indep = max(1.0, len(rows) * 0.6)                      # rows overlap by half
    spread = noise * np.sqrt(2 * k * 1.7 / indep)
    z = sig / spread
    if both:
        z = np.where(np.minimum(lo, hi) - k * noise > 0.12 * sig, z, 0)
    j = int(np.argmax(z))
    if z[j] < sigma:
        return None
    nz = noise if np.isscalar(noise) else noise[j]
    return centre + (i0 + j - n / 2) * df, float(10 * np.log10(sig[j] / nz * df))


class AlignTab:
    ROWS = 24                         # spectra averaged (~1.6 s)
    TONE0 = 800.0                     # Hz at the best level so far; one octave per 6 dB below it
    KEEP = 600                        # points of the trace (~5 min)
    H = 170

    def __init__(self, app, tab):
        self.app, self.tab, self.rx = app, tab, app.p4rx
        self.on = False
        self.f_if = None                                   # tracked IF of the lower tone
        self.lost = 0
        self.best = None
        self.trace = []                                    # (level or None)
        self.beep_until = 0.0
        self.saved = None                                  # sound settings to put back
        self.floor0 = None
        self.n = 0
        self.big, self.sub = tk.StringVar(value="– –"), tk.StringVar(value=tr("off"))
        self.floor_txt = tk.StringVar()
        self.tone, self.vol = tk.BooleanVar(value=True), tk.DoubleVar(value=50)
        tk.Label(tab, textvariable=self.big, font=(theme.MONO, 92, "bold"), bg=theme.BG, fg=theme.ACCENT,
                 width=8).pack(fill="x")
        self.sub_lbl = ttk.Label(tab, textvariable=self.sub, font=(theme.SANS, 16, "bold"), anchor="center")
        self.sub_lbl.pack(fill="x", pady=(0, 8))
        self.cv = tk.Canvas(tab, width=760, height=self.H, bg="black", highlightthickness=0)
        self.cv.pack(fill="both", expand=True)
        r = ttk.Frame(tab)
        r.pack(fill="x", pady=(10, 0))
        self.btn = ttk.Button(r, text="▶ Start", width=10, command=self.toggle)
        self.btn.pack(side="left")
        tip(ttk.Button(r, text=tr("Reset best"), command=self.reset_best),
            tr("Forgets the best level so far, for example after the weather has changed.")).pack(side="left", padx=6)
        c = ttk.Checkbutton(r, text=tr("Tone"), variable=self.tone, command=self._sound)
        c.pack(side="left", padx=(10, 6))
        tip(c, tr("800 Hz = best level so far. Lower = worse (6 dB: half the pitch). Short high beep = new best. No "
                  "tone = no beacon. The receiver is muted meanwhile."))
        ttk.Scale(r, from_=0, to=100, variable=self.vol, length=120, command=lambda _v: self._volume()).pack(side="left")
        ttk.Label(r, textvariable=self.floor_txt, foreground=theme.FG_DIM).pack(side="right")
        ttk.Label(tab, foreground=theme.FG_DIM, wraplength=760, justify="left", text=(
            tr("C/N0 in dBHz, mean over 1.6 s: wait two seconds after every movement. A 40 cm dish should reach "
               "about 40 to 45. First rotate the LNB, then turn the dish sideways, then in elevation, the focus last."))).pack(
            anchor="w", pady=(10, 0))
        win = tab.winfo_toplevel()
        win.bind("<Unmap>", lambda e: self.stop() if e.widget is win else None, add="+")

    # ---- control ----
    def toggle(self):
        self.stop() if self.on else self.start()

    def start(self):
        if self.on or self.rx is None:
            return
        if not self.rx.active:
            self.rx.toggle()
            if not self.rx.active:
                self.sub.set(tr("Receiver not running: ") + (self.rx.status.get() or tr("connect first")))
                return
        self.on = True
        self.f_if = self.best = self.floor0 = None
        self.lost = self.n = 0
        self.trace.clear()
        self.btn.config(text=tr("■ Stop"))
        self.sub.set(tr("searching for the beacon …"))
        self._sound()
        self._tick()

    def stop(self):
        if not self.on:
            return
        self.on = False
        self.btn.config(text="▶ Start")
        self.big.set("– –")
        self.sub.set(tr("off"))
        self._sound()

    def reset_best(self):
        self.best = None
        self.floor0 = None

    # ---- sound: tone instead of the receiver ----
    def _sound(self):
        a, rxa = self.app.audio, self.app.rxaudio
        want = self.on and self.tone.get()
        if want and self.saved is None:
            self.saved = (a.tone_freq, a.volume, rxa.volume if rxa else None)
            if rxa:
                rxa.volume = 0.0
            self._volume()
        elif not want and self.saved is not None:
            a.off()
            a.set_freq(self.saved[0])
            a.set_vol(self.saved[1])
            if rxa and rxa.volume == 0.0:
                rxa.volume = self.saved[2]
            self.saved = None

    def _volume(self):
        if self.saved is not None:
            self.app.audio.set_vol(self.vol.get() / 100)

    def _play(self, level):
        if self.saved is None:
            return
        a = self.app.audio
        if time.monotonic() < self.beep_until:
            return
        if level is None:
            a.off()
            return
        a.set_freq(max(200, self.TONE0 * 2 ** ((level - self.best) / 6)))
        a.on()

    # ---- measurement ----
    def measure(self):
        """C/N0 of the beacon now, or None; keeps track of its frequency."""
        r = self.rx.rx
        with r.lock:
            since = r.rows_total - r.rows_mark
            hist = r.hist[-min(self.ROWS, since):] if since > 0 else []
        if not hist:
            return None, tr("no data from the receiver")
        c, fs = hist[-1][0], hist[-1][1]
        rows = [x for cc, f, x in hist if cc == c and f == fs]
        if len(rows) < 6:
            return None, tr("waiting for data …")
        f = self.f_if if self.f_if is not None else BEACON_HZ - self.rx._lo_hz()
        if not c - 0.4 * fs < f < c + 0.4 * fs - SHIFT:
            return None, tr("Beacon outside the receiver window: tune closer to 10489500 kHz")
        hit = beacon_level(rows, fs, c, f, TRACK if self.lost else 30.0, 3.0, False) if self.f_if is not None else \
            beacon_level(rows, fs, c, f, SEARCH, 6.0)
        if hit is None:
            self.lost += 1
            if self.lost > 10:                             # 5 s: search the whole range again
                self.f_if = None
            return None, tr("beacon lost, searching …") if self.f_if is not None else tr("no beacon found, searching …")
        self.lost, self.f_if = 0, hit[0]
        return hit[1], ""

    def _tick(self):
        if not self.on:
            return
        try:
            self._step()
        finally:
            if self.on:
                self.tab.after(500, self._tick)

    def _step(self):
        level, why = self.measure()
        self.n += 1
        if level is None:
            self.big.set("– –")
            self.sub.set(why)
            self.sub_lbl.config(foreground=theme.ERR)
        else:
            new = self.best is not None and level > self.best + 0.3
            if self.best is None or level > self.best:
                self.best = level
            d = level - self.best
            self.big.set(f"{level:.1f}")
            self.sub.set(tr("best level so far") if d > -0.3 else tr("{0:.1f} dB below the best, {1:.1f}").format(-d, self.best))
            self.sub_lbl.config(foreground=theme.ACCENT if d > -0.5 else theme.WARN if d > -3 else theme.ERR)
            if new and self.saved is not None:
                self.app.audio.set_freq(1600)
                self.app.audio.on()
                self.beep_until = time.monotonic() + 0.25
                self.tab.after(260, lambda: self.on and self._play(level))
        self._play(level)
        self.trace.append(level)
        del self.trace[:-self.KEEP]
        self._draw()
        fl = getattr(self.rx.rx, "level_db", None)
        if fl is not None:
            if self.floor0 is None:
                self.floor0 = fl
            self.floor_txt.set(tr("noise level {0:+.1f} dB since the start").format(fl - self.floor0))

    def _draw(self):
        c = self.cv
        c.delete("all")
        w, h = max(100, c.winfo_width()), max(60, c.winfo_height())
        v = [x for x in self.trace if x is not None]
        if not v:
            return
        lo, hi = min(v) - 2, max(max(v) + 2, min(v) + 8)
        y = lambda x: h - (x - lo) / (hi - lo) * h
        for t in range(int(lo // 5 + 1) * 5, int(hi) + 1, 5):
            c.create_line(0, y(t), w, y(t), fill="#263238")
            c.create_text(4, y(t) - 2, text=f"{t}", anchor="sw", fill=theme.FG_DIM)
        if self.best is not None:
            c.create_line(0, y(self.best), w, y(self.best), fill=theme.ACCENT, dash=(4, 4))
        dx, x0, last = w / self.KEEP, w - len(self.trace) * w / self.KEEP, None
        for i, x in enumerate(self.trace):
            p = None if x is None else (x0 + i * dx, y(x))
            if p and last:
                c.create_line(*last, *p, fill=theme.WARN, width=2)
            last = p
