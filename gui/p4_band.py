"""The whole NB transponder (500 kHz) in one waterfall. The LR2021 delivers at most 250 kHz (200 usable), so the
receiver steps through the band and the pieces are put together; meanwhile nothing can be heard."""
import time
import tkinter as tk
from tkinter import ttk

import numpy as np

from i18n import tr
import theme
from gui_widgets import tip
from p4_rx import BANDPLAN, half_span, pool_rows

F0, F1 = 10489490000.0, 10490010000.0         # downlink range shown


def sweep_centres(fs, lo):
    """LR2021 centres (IF Hz, 2.5 kHz grid) that cover the band with the usable part of the window."""
    w = 2 * half_span(fs)
    n = int(np.ceil((F1 - F0) / w))
    step = (F1 - F0 - w) / (n - 1)
    return [int(round((F0 + w / 2 + k * step - lo) / 2500.0) * 2500) for k in range(n)]


def flatten(row, n=64):
    """Takes the filter shape of the LR2021 out of a mean spectrum (dB): median of n pieces, smoothed."""
    m = len(row) // n
    med = np.median(row[:m * n].reshape(n, m), axis=1)
    med = np.convolve(np.pad(med, 2, "edge"), np.ones(5) / 5, "valid")
    return row - np.interp(np.arange(len(row)), (np.arange(n) + 0.5) * m, med)


class BandTab:
    W, H, TOP, SPEC = 1040, 300, 34, 90
    ROWS = 4                                             # spectra per step
    PAUSES = {"fortlaufend": 0, tr("every 10 s"): 10, tr("every 30 s"): 30, "einmal": None}

    def __init__(self, app, tab):
        self.app, self.tab, self.rx = app, tab, app.p4rx
        self.on = self.sweeping = False
        self.home = None                                 # LR2021 centre before the sweep
        self.pieces, self.k, self.t0 = {}, 0, 0.0
        self.after_id = None
        self.data = np.full((self.H // 2, self.W), np.nan, np.float32)
        self.state = tk.StringVar(value=tr("off"))
        self.every = tk.StringVar(value="fortlaufend")
        self.floor, self.rng = tk.DoubleVar(value=-1), tk.DoubleVar(value=15)
        r = ttk.Frame(tab)
        r.pack(fill="x", pady=(0, 8))
        self.btn = ttk.Button(r, text="▶ Start", width=10, command=self.toggle)
        self.btn.pack(side="left")
        cb = ttk.Combobox(r, textvariable=self.every, values=list(self.PAUSES), state="readonly", width=11)
        cb.pack(side="left", padx=8)
        tip(cb, tr("The receiver is muted during a pass (about 2 s). With pauses in between you can listen."))
        ttk.Label(r, textvariable=self.state).pack(side="left", padx=8)
        for lbl, var, a, b in ((tr("Range"), self.rng, 5, 40), (tr("Floor"), self.floor, -5, 10)):
            ttk.Scale(r, from_=a, to=b, variable=var, length=90, command=lambda _v: self._draw()).pack(side="right")
            ttk.Label(r, text=lbl).pack(side="right", padx=(12, 6))
        c = self.cv = tk.Canvas(tab, width=self.W, height=self.TOP + self.SPEC + self.H, bg="black",
                                highlightthickness=0, cursor="crosshair")
        c.pack()
        self.img = tk.PhotoImage(master=tab, width=self.W, height=self.H)
        c.create_image(0, self.TOP + self.SPEC, image=self.img, anchor="nw")
        x = lambda f: (f - F0) / (F1 - F0) * self.W
        for a, b, name, col in BANDPLAN:
            c.create_rectangle(x(a), 18, x(b), self.TOP - 2, fill=col, outline="")
            if x(b) - x(a) > 7 * len(name):
                c.create_text((x(a) + x(b)) / 2, 25, text=name, fill="white", font=(theme.SANS, 8))
        for k in range(10489500, 10490001, 50):
            c.create_line(x(k * 1e3), 14, x(k * 1e3), 18, fill=theme.FG_DIM)
            c.create_text(min(max(x(k * 1e3), 14), self.W - 16), 7, text=f"{k - 10489000}", fill=theme.FG_DIM,
                          font=(theme.SANS, 8))
        self.trace = c.create_line(0, 0, 1, 1, fill="#9fe")
        self.dial = c.create_line(0, 0, 0, 1, fill="red")
        self.tip_t = c.create_text(0, 0, text="", fill="white", anchor="sw", font=(theme.SANS, 9))
        c.bind("<Motion>", self._hover)
        c.bind("<Leave>", lambda _e: c.itemconfig(self.tip_t, text=""))
        c.bind("<Button-1>", self._click)
        ttk.Label(tab, text=tr("kHz above 10489 MHz. Click: tune the receiver there, the sweep ends."),
                  foreground=theme.FG_DIM).pack(anchor="w", pady=(6, 0))
        win = tab.winfo_toplevel()
        win.bind("<Unmap>", lambda e: self.stop() if e.widget is win else None, add="+")

    # ---- control ----
    def toggle(self):
        self.stop() if self.on else self.start()

    def start(self):
        rx = self.rx
        if self.on:
            return
        if not rx.active:
            rx.toggle()
            if not rx.active:
                self.state.set(tr("Receiver not running: ") + (rx.status.get() or tr("connect first")))
                return
            self.after_id = self.tab.after(1500, self._begin)
        else:
            self.after_id = self.tab.after(10, self._begin)
        self.on = True
        self.btn.config(text=tr("■ Stop"))

    def stop(self, back=True):
        if not self.on:
            return
        self.on = False
        if self.after_id:
            self.tab.after_cancel(self.after_id)
            self.after_id = None
        self.btn.config(text="▶ Start")
        self.state.set(tr("off"))
        self._home(back)

    def _home(self, back=True):
        """Receiver back to where it was listening."""
        if self.sweeping and back and self.rx.active and self.home is not None:
            self.rx._start_fw(self.home)
        self.sweeping = False

    # ---- sweep ----
    def _begin(self):
        rx = self.rx
        if not self.on:
            return
        if not rx.active:
            self.stop(back=False)
            return
        if self.app._rf:                                  # never pull the receiver away while sending
            self.after_id = self.tab.after(1000, self._begin)
            return
        with rx.rx.lock:
            self.home = rx.rx.centre_if
        self.sweeping, self.k, self.pieces = True, 0, {}
        self.cs = sweep_centres(rx.rx.fs, rx._lo_hz())
        self._step()

    def _step(self):
        with self.rx.rx.lock:
            self.mark = self.rx.rx.rows_total
        with self.rx.rx.lock:
            self.rx.rx.centre_if = self.cs[self.k]
        self.rx._send(f"rx tune {self.cs[self.k]}", quiet=True)
        self.t0 = time.monotonic()
        self.state.set(tr("step {0} of {1}").format(self.k + 1, len(self.cs)))
        self.after_id = self.tab.after(150, self._collect)

    def _collect(self):
        if not self.on:
            return
        r = self.rx.rx
        c = self.cs[self.k]
        with r.lock:
            n = r.rows_total - self.mark
            rows = [x for cc, f, x in r.hist[-min(n, 60):] if cc == c and f == r.fs] if n > 0 else []
            fs = r.fs
        if len(rows) < self.ROWS and time.monotonic() - self.t0 < 2.0 and self.rx.active:
            self.after_id = self.tab.after(30, self._collect)
            return
        if rows:
            p = 10 * np.log10(np.mean(10 ** (np.stack(rows).astype(np.float32) / 10), axis=0))
            self.pieces[self.k] = (c, fs, flatten(p))
        self.k += 1
        if self.k < len(self.cs) and self.rx.active:
            self._step()
            return
        self._finish()

    def _finish(self):
        lo = self.rx._lo_hz()
        acc = np.full((len(self.pieces) or 1, self.W), np.nan, np.float32)
        for i, (c, fs, p) in enumerate(self.pieces.values()):
            hs = half_span(fs)
            px = pool_rows(p[None, :], c, fs, F0 - lo, F1 - lo, self.W)[0]
            f = np.linspace(F0, F1, self.W, endpoint=False) - lo
            px[np.abs(f - c) > hs + 1500] = np.nan
            acc[i] = px
        with np.errstate(all="ignore"):
            line = np.where(np.isnan(acc).all(axis=0), np.nan, np.nanmax(np.where(np.isnan(acc), -99, acc), axis=0))
        self.data = np.vstack((line[None, :], self.data[:-1]))
        self._draw()
        pause = self.PAUSES[self.every.get()]
        if pause == 0:
            self.after_id = self.tab.after(10, self._begin_again)
            return
        self._home()
        if pause is None:
            self.stop()
            return
        self.state.set(tr("listening, next pass in {0} s").format(pause))
        self.after_id = self.tab.after(pause * 1000, self._begin)

    def _begin_again(self):
        """Next pass without going home in between."""
        if not self.on:
            return
        home = self.home
        if self.app._rf or not self.rx.active:
            self._home()
            self.after_id = self.tab.after(1000, self._begin)
            return
        self.k, self.pieces = 0, {}
        self.cs = sweep_centres(self.rx.rx.fs, self.rx._lo_hz())
        self.home = home
        self._step()

    # ---- drawing ----
    def _draw(self):
        lo, rng = self.floor.get(), max(1.0, self.rng.get())
        d = np.repeat(self.data, 2, axis=0)[:self.H]
        rgb = self.rx.pal[np.clip(np.nan_to_num((d - lo) / rng) * 255, 0, 255).astype(np.uint8)]
        rgb = np.where(np.isnan(d)[..., None], 0, rgb).astype(np.uint8)
        self.img.configure(data=b"P6 %d %d 255\n" % (self.W, self.H) + rgb.tobytes(), format="PPM")
        y0 = self.TOP + self.SPEC
        y = y0 - 2 - np.clip(np.nan_to_num((self.data[0] - lo) / rng), 0, 1) * (self.SPEC - 6)
        self.cv.coords(self.trace, *np.column_stack((np.arange(self.W), y)).ravel().tolist())
        dl = self.rx._rx_dl()
        if dl:
            x = (dl - F0) / (F1 - F0) * self.W
            self.cv.coords(self.dial, x, self.TOP, x, y0 + self.H)

    def _hover(self, e):
        f = F0 + e.x / self.W * (F1 - F0)
        self.cv.itemconfig(self.tip_t, text=f"{f / 1000:.1f} kHz", anchor="sw" if e.x < self.W - 110 else "se")
        self.cv.coords(self.tip_t, e.x + (8 if e.x < self.W - 110 else -8), max(e.y - 4, 50))

    def _click(self, e):
        f = F0 + e.x / self.W * (F1 - F0)
        self.stop(back=False)
        self.rx.dl_khz.set(f"{f / 1000:.1f}")
        self.rx.retune(follow=True)
        self._draw()
