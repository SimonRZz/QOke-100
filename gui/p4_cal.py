"""Chip calibration: measures what is individual about one SX1280 (and one PA) and stores it in the P4.

Why: SSB, CW and FT8 leave the SX1280 as fast changes of frequency and power. Every chip has its own size of the 1 dB
power steps, its own phase at each step and its own phase jump right after a step. The firmware corrects all three with
tables (sx_tx.c). The built-in tables come from one single chip; with another one the unwanted products are higher.

How: no measuring gear is needed. The LR2021 of the same device receives the SX1280 at 2405 MHz (outside the QO-100
uplink), the P4 records the I/Q samples, this program evaluates them:
  1. staircase: 5 ms at full power, 5 ms at step L, for L = -18 ... +8 dBm. Level and phase of every step relative to full
     power, and the area of the phase jump after each change (degrees x microseconds).
  2. two tones (700 and 1900 Hz) with the old and the new tables: the third and fifth order products decide. The tables
     with the best result are taken, so what the LR2021 hears never gets worse.
Accuracy (26.12.2026, one chip): starting from wrong tables (even 1 dB steps, no phases) -19/-19/-21 dB became -24/-24/-32 dB;
starting from tables measured with an RTL-SDR on this chip the result was equal, between 0 and 3 dB better from run to run. The
LR2021 has spurs of its own at 2.4 GHz: real products below about -30 dB are not seen. Over the air the lowest steps came out up
to 1.5 dB and 9 degrees different from the measurement by cable.
The coupling inside the box is enough. More exact at the lowest steps: SX1280 output through at least 60 dB of attenuation
to the 2.4 GHz connector of the LR2021 (then never transmit with the LR2021!).

With a PA ("with the PA"): the same staircase through PA and a power attenuator; what differs from the chip alone is the
PA's own compression and phase shift.

In the GUI: Settings, Transmitter, Chip calibration. Without it:
    python3 p4_cal.py [--port /dev/ttyACM0 | --host 192.168.1.50] [--pa] [--save] [--keep recording.npy]
    python3 p4_cal.py --evaluate recording.npy
"""
import base64
import json
import os
import queue
import threading
import time

import numpy as np

from i18n import tr

FS = 125000                      # I/Q rate of the LR2021
CAL_HZ = 2405000000              # CAL_HZ of the firmware
OFFSET = 20000                   # the LR2021 receives this far below
SEG = 625                        # samples of a 5 ms segment
LEVELS = 27                      # -18 ... +8 dBm
ORDERS = (-1700, -500, 3100, 4300)           # products of 700 and 1900 Hz: 5th, 3rd, 3rd, 5th order


# ---- evaluation (no device needed) -------------------------------------------
def carrier(z):
    n = 1 << int(np.log2(len(z)))
    p = np.abs(np.fft.fft(z[:n] * np.hanning(n), 4 * n))
    return np.fft.fftfreq(4 * n, 1 / FS)[int(np.argmax(p))]


def signal_db(z):
    """Strongest line over the noise in 30 Hz (dB): is the SX1280 heard at all?"""
    n = 1 << 12
    p = np.mean([np.abs(np.fft.fft(z[i:i + n] * np.hanning(n))) ** 2 for i in range(0, len(z) - n + 1, n)], axis=0)
    f = np.fft.fftfreq(n, 1 / FS)
    near = np.abs(f - OFFSET) < 3000
    return float(10 * np.log10(p[near].max() / np.median(p)))


def staircase(z, levels=LEVELS):
    """{"db", "ph", "tr", "sd"}: level (dB) and phase (deg) of every step relative to full power, area of the phase jump
    (deg*us, 0 at full power) and the scatter of the levels. Raises ValueError when the recording is no staircase."""
    fc = carrier(z)
    z = z * np.exp(-2j * np.pi * fc / FS * np.arange(len(z)))
    a, cyc = np.abs(z), 2 * levels * SEG
    n = len(a) // cyc
    if n < 2:
        raise ValueError(tr("recording too short"))
    ref = np.ones(cyc)
    for i in range(levels):
        ref[(2 * i + 1) * SEG:(2 * i + 2) * SEG] = 10 ** ((i - levels + 1) * 1.1 / 20)
    fold = a[:n * cyc].reshape(n, cyc).mean(axis=0)
    c = np.fft.ifft(np.fft.fft(fold - fold.mean()) * np.conj(np.fft.fft(ref - ref.mean()))).real
    if c.max() / (cyc * fold.std() * ref.std()) < 0.8:
        raise ValueError(tr("the power steps of the SX1280 were not found in the recording"))
    s = int(np.argmax(c))
    # the clocks of P4 and LR2021 differ a little: line through the 50 % points of the large steps
    ks, es = [], []
    for k in range((len(z) - s) // SEG - 1):
        lv = (k // 2) % levels
        if k % 2 and lv < levels - 6:
            i = s + k * SEG
            w = a[i - 40:i + 40]
            hi, lo = w[:25].mean(), w[-25:].mean()
            x = np.where(w < (hi + lo) / 2)[0]
            if len(x) and hi > 1.5 * lo:
                ks.append(k)
                es.append(i - 40 + x[0])
    if len(ks) < 20:
        raise ValueError(tr("the power steps of the SX1280 were not found in the recording"))
    ks, es = np.array(ks), np.array(es)
    q = np.polyfit(ks, es, 1)
    for _i in range(3):
        ok = np.abs(es - np.polyval(q, ks)) < 4
        if ok.sum() < 20:
            raise ValueError(tr("the power steps of the SX1280 were not found in the recording"))
        q = np.polyfit(ks[ok], es[ok], 1)
    edge = lambda k: int(round(np.polyval(q, k)))
    rel, area = [[] for _ in range(levels)], [[] for _ in range(levels)]
    for k in range(1, (len(z) - s) // SEG - 2, 2):
        lv, i, j = (k // 2) % levels, edge(k), edge(k + 1)
        if i - SEG < 0 or j + SEG > len(z):
            continue
        before, after = z[i - SEG + 100:i - 20].mean(), z[j + 100:j + SEG - 20].mean()
        turn = np.angle(after / before)                    # carrier drift between the two full segments
        full = 0.5 * (abs(before) + abs(after)) * np.exp(1j * (np.angle(before) + turn / 2))
        rel[lv].append(z[i + 60:j - 20].mean() / full)

        def jump(e):
            y = z[e:e + 60] * np.exp(-1j * turn / (2 * SEG) * np.arange(60))
            return np.degrees(np.angle(y[:40] / y[40:].mean()).sum()) / FS * 1e6
        area[lv].append((jump(i) - jump(j)) / 2)           # S[step] - S[full], from the way down and the way up
    if min(len(r) for r in rel) < 2:
        raise ValueError(tr("recording too short"))
    db = np.array([20 * np.log10(np.abs(r).mean()) for r in rel])
    ph = np.array([np.degrees(np.angle(np.mean(r))) for r in rel])
    sd = np.array([np.std(20 * np.log10(np.abs(r))) for r in rel])
    raw = np.array([np.mean(x) for x in area])
    db[-1] = ph[-1] = raw[-1] = 0                          # full power is the reference itself
    x, w = np.arange(levels), 10 ** ((np.arange(levels) - levels + 1) / 40)
    w[-1] = 30
    fit = np.polyval(np.polyfit(x, raw, 5, w=w), x)        # weak steps are noisy: smooth curve through the zero at the top
    fit[-1] = 0
    if (np.diff(db) <= 0).any() or not 15 < -db[0] * 26 / (levels - 1) < 45:
        raise ValueError(tr("implausible power steps: {0}").format(" ".join(f"{v:.1f}" for v in db)))
    return {"db": db, "ph": ph, "tr": fit, "raw": raw, "sd": sd}


def products(z):
    """{offset Hz: dB below the stronger tone} of the two-tone signal."""
    n = 1 << int(np.log2(len(z)))
    p = np.abs(np.fft.fft(z[:n] * np.blackman(n))) ** 2
    f = np.fft.fftfreq(n, 1 / FS)
    lv = lambda x: p[np.abs(f - x) < 2.5 * FS / n + 3].sum()
    near = np.abs(f - OFFSET - 1000) < 5000
    k = f[near][int(np.argmax(p[near]))]
    c0 = k - 700 if lv(k + 1200) > lv(k - 1200) else k - 1900
    ref = max(lv(c0 + 700), lv(c0 + 1900))
    return {o: float(10 * np.log10(lv(c0 + o) / ref)) for o in ORDERS}


# ---- measurement -------------------------------------------------------------
class Cancelled(Exception):
    pass


class Calibration:
    """send(line) writes a command to the P4; every line the P4 answers goes to feed()."""

    def __init__(self, send, say=lambda text: None):
        self.send, self.say = send, say
        self.lines = queue.Queue()
        self.stop = threading.Event()
        self.keep = None                                   # file for the staircase recording

    def feed(self, line):
        self.lines.put(line)

    def cmd(self, line, ok, timeout=2.0):
        """Send a command and wait for the answer that begins with ok (a tuple of prefixes is allowed)."""
        while not self.lines.empty():
            self.lines.get_nowait()
        self.send(line)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.stop.is_set():
                raise Cancelled()
            try:
                a = self.lines.get(timeout=0.05)
            except queue.Empty:
                continue
            if a.startswith(ok):
                return a
            if a.startswith("ERR"):
                raise RuntimeError(a.strip())
        raise RuntimeError(tr("no answer to “{0}”").format(line[:40]))

    def wait(self, s):
        if self.stop.wait(s):
            raise Cancelled()

    def tables(self):
        """Tables in use: {"db": [27], ...} and the line with the weights."""
        out = {}
        self.cmd("cal tab", "CAL: db")
        self.send("cal tab")
        end = time.monotonic() + 2
        while len(out) < 6 and time.monotonic() < end:
            try:
                w = self.lines.get(timeout=0.1).split()
            except queue.Empty:
                continue
            if len(w) > 2 and w[0] == "CAL:":
                out[w[1]] = w[2:] if w[1] == "par" else np.array([float(v) for v in w[2:]])
        if len(out) < 6:
            raise RuntimeError(tr("The firmware of the P4 has no calibration, please update it."))
        return out

    def put(self, name, values):
        self.cmd(f"cal set {name} 0 " + " ".join(f"{v:.0f}" if name == "tr" else f"{v:.2f}" for v in values), "OK cal set")

    def record(self, what, pairs, gain):
        """Transmit (cal stair ... / cal two ...) and fetch the I/Q samples meanwhile received."""
        self.cmd(f"cal rx {CAL_HZ - OFFSET} {gain}", "OK cal rx", 8)
        self.cmd("tx 1", "OK tx=ON")
        try:
            self.cmd(f"cal {what} {pairs / FS + 0.6:.1f}", "OK cal")
            self.wait(0.25)
            self.cmd(f"cal cap {pairs}", "CALC:")
            self.wait(pairs / FS + 0.1)
        finally:
            self.send("tx 0")
        time.sleep(0.3)
        have = int(self.cmd("cal cap", "CALC:").split()[1])
        if have < pairs:
            raise RuntimeError(tr("the receiver delivered only {0} of {1} samples").format(have, pairs))
        return self.fetch(pairs)

    def fetch(self, pairs):
        d, pos, bad, told = bytearray(pairs * 4), 0, 0, 0
        while pos < pairs:
            want = range(pos, min(pos + 16 * 60, pairs), 60)
            got = set()
            while not self.lines.empty():
                self.lines.get_nowait()
            self.send(f"cal get {pos} 16")
            end = time.monotonic() + 1.5
            while len(got) < len(want) and time.monotonic() < end:
                if self.stop.is_set():
                    raise Cancelled()
                try:
                    w = self.lines.get(timeout=0.1).split()
                except queue.Empty:
                    continue
                if len(w) == 3 and w[0] == "CALQ:" and int(w[1]) in want:
                    try:
                        b = base64.b64decode(w[2], validate=True)
                    except ValueError:
                        continue
                    if len(b) == min(240, (pairs - int(w[1])) * 4):
                        d[int(w[1]) * 4:int(w[1]) * 4 + len(b)] = b
                        got.add(int(w[1]))
            if len(got) < len(want):
                bad += 1
                if bad > 8:
                    raise RuntimeError(tr("the recording could not be read from the P4"))
                continue
            pos += 16 * 60
            if pos * 100 // pairs >= told + 10:
                told = min(100, pos * 100 // pairs // 10 * 10)
                self.say(tr("reading the recording: {0} %").format(told))
        z = np.frombuffer(bytes(d), "<i2").astype(np.float64)
        return z[0::2] + 1j * z[1::2]

    def find_gain(self, dbm):
        """Receiver gain step with the strongest signal that does not overload."""
        for gain in (13, 11, 9, 7, 5, 3, 1):
            z = self.record(f"stair {dbm}", 6000, gain)
            peak = np.abs(z).max()
            if peak < 12000:
                snr = signal_db(z)
                if snr < 35:
                    raise RuntimeError(tr("The LR2021 hears the SX1280 too weakly ({0:.0f} dB, needed 35): put the cables of both closer "
                                          "together.").format(snr))
                return gain
        raise RuntimeError(tr("The LR2021 is overloaded: more attenuation is needed."))

    def score(self, gain, dbm, with_pa=False):
        """Two tones at full and at low level: worst product of each (dB). With a PA not too low: its RF VOX has to stay on."""
        return [max(products(self.record(f"two {lev} {dbm}", 1 << 15, gain)).values()) for lev in ((1, 0.85, 0.7) if with_pa else (1, 0.7, 0.3))]

    def run(self, with_pa=False, dbm=8):
        """The whole measurement. Leaves the best tables active in the P4 (not stored). -> result dict"""
        old = self.tables()
        try:
            return self._run(old, with_pa, dbm)
        except BaseException:
            self.send("tx 0")
            self.stop.clear()
            for k in ("tr", "db", "ph", "padb", "paph"):
                try:
                    self.put(k, old[k])
                except Exception:
                    pass
            raise
        finally:
            self.send("cal rx off")

    def _run(self, old, with_pa, dbm):
        levels = dbm + 19
        self.say(tr("setting the receiver"))
        gain = self.find_gain(dbm)
        self.say(tr("measuring the power steps"))
        z = self.record(f"stair {dbm}", min(7 * 2 * levels * SEG, 250000), gain)
        if self.keep:
            np.save(self.keep, z)
        m = staircase(z, levels)
        if with_pa:
            pad = lambda v: np.r_[v, np.zeros(LEVELS - levels)]
            top = levels - 1
            new = {"padb": pad(m["db"] - (old["db"][:levels] - old["db"][top])),
                   "paph": pad(m["ph"] - (old["ph"][:levels] - old["ph"][top]))}
            cands = [(tr("measured"), new)]
        else:
            lev = {"db": m["db"], "ph": m["ph"]}
            cands = [(tr("measured"), dict(lev, tr=m["tr"])), (tr("measured, phase jumps as before"), dict(lev, tr=old["tr"]))]
        self.say(tr("two tones with the present tables"))
        res = [(tr("before"), {k: old[k] for k in cands[0][1]}, self.score(gain, dbm, with_pa))]
        for name, t in cands:
            self.say(tr("two tones: {0}").format(name))
            for k in ("tr", "db", "ph", "padb", "paph"):
                if k in t:
                    self.put(k, t[k])
            res.append((name, t, self.score(gain, dbm, with_pa)))
        best = min(range(len(res)), key=lambda i: np.mean(res[i][2]) - (0.5 if i == 0 else 0))    # a real gain only
        for k in ("tr", "db", "ph", "padb", "paph"):
            if k in res[best][1]:
                self.put(k, res[best][1][k])
        return {"pa": with_pa, "dbm": dbm, "gain": gain, "peak": float(np.abs(z).max()), "measured": m, "before": old, "best": best,
                "results": [(n, s) for n, _t, s in res], "tables": res[best][1]}


def report(r):
    """Result as text."""
    m, out = r["measured"], []
    out.append(tr("Unwanted products of two tones, worst one in dB (full / middle / low level):"))
    for i, (n, s) in enumerate(r["results"]):
        out.append(f"  {'→' if i == r['best'] else ' '} {n:34s} " + " / ".join(f"{v:.0f}" for v in s))
    out += ["", tr("Setting   level   error   phase   phase jump   scatter"), "    dBm      dB      dB     deg       deg·µs        dB"]
    for i in range(len(m["db"])):
        d = i - 18
        out.append(f"    {d:+3d}  {m['db'][i]:7.2f} {m['db'][i] - (d - r['dbm']):+7.2f} {m['ph'][i]:7.1f} {m['tr'][i]:12.0f} {m['sd'][i]:9.2f}")
    return "\n".join(out)


def save_report(r, folder):
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, time.strftime("chipcal_%Y%m%d_%H%M%S.json"))
    plain = lambda v: v.tolist() if isinstance(v, np.ndarray) else {k: plain(x) for k, x in v.items()} if isinstance(v, dict) else v
    with open(path, "w") as f:
        json.dump(plain(r), f, indent=1)
    return path


# ---- window --------------------------------------------------------------------
class CalTab:
    def __init__(self, app, tab):
        import tkinter as tk
        from tkinter import ttk
        import theme
        self.app, self.tab = app, tab
        self.thread = self.cal = self.result = None
        self.events = queue.Queue()
        self.resume_rx = False
        ttk.Label(tab, wraplength=760, justify="left", text=tr(
            "Every SX1280 has its own power steps, its own phase at each step and its own phase jump after a change. The transmitter "
            "corrects them with tables, and the built-in ones come from a different chip. Here the LR2021 in the same device listens to "
            "the SX1280, measures the tables and checks with two tones whether they make the signal cleaner. No measuring gear is "
            "needed.")).pack(anchor="w")
        ttk.Label(tab, wraplength=760, justify="left", foreground=theme.FG_DIM, text=tr(
            "The output of the SX1280 needs a 50 Ω load. It transmits in short bursts at +8 dBm on 2405 MHz, outside the QO-100 uplink; the "
            "receiver is off meanwhile. Takes about two minutes. Best with the device warmed up.")).pack(anchor="w", pady=(6, 0))
        r = ttk.Frame(tab)
        r.pack(fill="x", pady=(10, 0))
        self.btn = ttk.Button(r, text=tr("▶ Measure"), style="Accent.TButton", command=self.toggle)
        self.btn.pack(side="left")
        self.pa = tk.BooleanVar(value=False)
        self.pa_ck = ttk.Checkbutton(r, text=tr("with the PA (through a power attenuator of at least 60 dB)"), variable=self.pa)
        self.state = tk.StringVar()
        ttk.Label(r, textvariable=self.state).pack(side="right")
        app.pa_on_var.trace_add("write", lambda *_: self._pa_seen())
        self.text = tk.Text(tab, height=24, width=92, font=(theme.MONO, theme.SIZE), state="disabled", wrap="none")
        self.text.pack(fill="both", expand=True, pady=(10, 0))
        b = ttk.Frame(tab)
        b.pack(fill="x", pady=(10, 0))
        self.save_btn = ttk.Button(b, text=tr("Store in the P4"), command=self.save, state="disabled")
        self.save_btn.pack(side="left")
        ttk.Button(b, text=tr("Back to the built-in tables"), command=self.reset).pack(side="left", padx=(6, 0))
        self._pa_seen()
        self._tick()

    def _pa_seen(self):
        if self.app.pa_on_var.get():
            self.pa_ck.pack(side="left", padx=(16, 0))
        else:
            self.pa.set(False)
            self.pa_ck.pack_forget()

    def running(self):
        return bool(self.thread and self.thread.is_alive())

    def cancel(self):
        if self.running():
            self.cal.stop.set()

    def handle_line(self, line):
        if self.cal is not None:
            self.cal.feed(line)

    def _show(self, text):
        self.text.config(state="normal")
        self.text.delete("1.0", "end")
        self.text.insert("1.0", text)
        self.text.config(state="disabled")

    def toggle(self):
        from tkinter import messagebox
        a = self.app
        if self.running():
            self.cancel()
            return
        if not a.worker.is_connected():
            self.state.set(tr("not connected to the P4"))
        elif a.txdev_var.get() != "sx" or a._sx_missing:
            self.state.set(tr("Needs the TX path SX1280"))
        elif a.tx_enabled_var.get() or a._rf or a._tx_source():
            self.state.set(tr("End the running transmission first"))
        else:
            pa = self.pa.get()
            if a.pa_on_var.get() and not pa:
                self.state.set(tr("Switch the PA off in the settings to measure the chip alone"))
                return
            dbm = max(0, min(8, int(a._pa_num(a.pa_max_var, 3)))) if pa else 8
            if not messagebox.askokcancel(tr("Chip calibration"), tr(
                    "Transmits in short bursts at {0:+d} dBm on 2405 MHz.\n\nIs the output terminated (load or attenuator)?").format(dbm),
                    parent=self.tab.winfo_toplevel()):
                return
            rx = a.p4rx
            self.resume_rx = bool(rx is not None and rx.active)
            if self.resume_rx:
                rx.toggle()
            self.result = None
            self.save_btn.config(state="disabled")
            self._show("")
            self.cal = Calibration(a.worker.send_line, lambda t: self.events.put(("say", t)))
            self.thread = threading.Thread(target=self._work, args=(self.cal, pa, dbm), daemon=True)
            self.thread.start()
            self.btn.config(text=tr("■ Cancel"))

    def _work(self, cal, pa, dbm):
        try:
            self.events.put(("done", cal.run(pa, dbm)))
        except Cancelled:
            self.events.put(("fail", tr("cancelled, nothing changed")))
        except Exception as e:
            self.events.put(("fail", str(e)))

    def _finished(self):
        self.btn.config(text=tr("▶ Measure"))
        self.cal = None
        if self.resume_rx and self.app.worker.is_connected() and not self.app.p4rx.active:
            self.app.p4rx.toggle()

    def _tick(self):
        try:
            while not self.events.empty():
                kind, x = self.events.get_nowait()
                if kind == "say":
                    self.state.set(x)
                    continue
                self._finished()
                if kind == "fail":
                    self.state.set(x)
                    continue
                self.result = x
                self._show(report(x))
                gain = np.mean(x["results"][0][1]) - np.mean(x["results"][x["best"]][1])
                if x["best"]:
                    self.state.set(tr("{0:.0f} dB better. In use now, not stored yet.").format(gain))
                    self.save_btn.config(state="normal")
                else:
                    self.state.set(tr("The present tables are as good: nothing changed."))
        finally:
            self.tab.after(100, self._tick)

    def save(self):
        self.app._send_cmd_safe("cal save")
        self.save_btn.config(state="disabled")
        try:
            p = save_report(self.result, os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs"))
            self.state.set(tr("Stored. Report: {0}").format(os.path.basename(p)))
        except OSError as e:
            self.state.set(tr("Stored in the P4, but no report: {0}").format(e.strerror))

    def reset(self):
        from tkinter import messagebox
        if not self.running() and messagebox.askokcancel(tr("Chip calibration"), tr("Delete the measured tables and use the built-in ones?"),
                                                         parent=self.tab.winfo_toplevel()):
            self.app._send_cmd_safe("cal reset")
            self.state.set(tr("Built-in tables in use"))


# ---- without the GUI ------------------------------------------------------------
def main():
    import argparse
    import socket
    ap = argparse.ArgumentParser(description="Chip calibration of the SX1280 (and PA), see the text at the top of p4_cal.py")
    ap.add_argument("--port", help="serial port of the P4 (default: the only CH343 found)")
    ap.add_argument("--host", help="IP address of the P4 instead of a serial port")
    ap.add_argument("--pa", action="store_true", help="measure the PA behind the SX1280 (through a power attenuator)")
    ap.add_argument("--dbm", type=int, default=8, help="largest drive, 0..8 dBm (default 8)")
    ap.add_argument("--save", action="store_true", help="store the result in the P4")
    ap.add_argument("--keep", metavar="FILE", help="keep the staircase recording (.npy)")
    ap.add_argument("--evaluate", metavar="FILE", help="only evaluate such a recording")
    o = ap.parse_args()
    if o.evaluate:
        m = staircase(np.load(o.evaluate), o.dbm + 19)
        print(report({"measured": m, "dbm": o.dbm, "results": [], "best": 0}))
        return
    if o.host:
        s = socket.create_connection((o.host, 7300), timeout=3)
        s.settimeout(0.1)
        write = s.sendall

        def read():
            try:
                return s.recv(65536)
            except socket.timeout:
                return b""
    else:
        import serial
        import serial.tools.list_ports
        port = o.port or next((p.device for p in serial.tools.list_ports.comports() if (p.vid, p.pid) == (0x1A86, 0x55D3)), None)
        if not port:
            ap.error("no P4 found, give --port or --host")
        s = serial.Serial(port, 921600, timeout=0.05)
        write, read = s.write, lambda: s.read(65536)
    cal = Calibration(lambda l: write((l + "\r\n").encode()), lambda t: t.endswith("%") or print("  " + t, flush=True))
    cal.keep = o.keep

    def reader():
        buf = b""
        while True:
            buf += read()
            while b"\n" in buf:
                l, buf = buf.split(b"\n", 1)
                cal.feed(l.decode("utf-8", "replace").strip())
    threading.Thread(target=reader, daemon=True).start()
    time.sleep(0.3)
    try:
        r = cal.run(o.pa, max(0, min(8, o.dbm)))
    except KeyboardInterrupt:
        print(tr("cancelled, nothing changed"))
        return
    print(report(r))
    if o.save and r["best"]:
        print(cal.cmd("cal save", "OK cal"))
        print(save_report(r, os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")))
    else:
        print("In use until the next restart of the P4 (--save stores it)" if r["best"] else tr("The present tables are as good: nothing changed."))


if __name__ == "__main__":
    main()
