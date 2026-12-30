"""P4 system window: CPU load per core and task, memory, temperatures, counters.

Polls the firmware command "sys" (p4_tx/main/sysinfo.c) every 2 s while
connected and the window is open. Lines: "SYS: k=v ...", "SYST: name:core:cpu%:stack ...",
"SYSC: k=v ...". The loads cover the interval since the previous poll.
Note: core 1 shows ~100 % by design, radio_task (TX sample clock) and the
LR2021 receiver poll there without sleeping; FreeRTOS only books such tasks
at a context switch, so their per-task value can read 0.
"""
import time
import tkinter as tk
from i18n import tr
import theme
from tkinter import ttk

from gui_widgets import info_rows, tip

POLL_MS = 2000
HIST = 300                      # points of history (10 min at 2 s)
RESET_REASONS = {0: "?", 1: tr("power-on"), 2: "extern", 3: "Software", 4: "Panic", 5: "Int-WDT",
                 6: "Task-WDT", 7: "WDT", 8: "Deep-Sleep", 9: "Brownout", 10: "SDIO"}


def _kv(line):
    out = {}
    for p in line.split()[1:]:
        if "=" in p:
            k, v = p.split("=", 1)
            out[k] = v
    return out


def _f(v, default=float("nan")):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


class P4SysTab:
    def __init__(self, app, tab, is_open=lambda: True):
        self.app = app
        self.is_open = is_open        # poll only while the window is shown
        self.tasks = {}
        self.hist = {"cpu0": [], "cpu1": [], "tchip": []}
        self.last = 0.0
        self._rx_polled = 0.0
        self.tab = tab
        top = ttk.Frame(tab)
        top.pack(fill="x")
        top.columnconfigure(1, weight=1)
        self.v = {k: tk.StringVar(value="–") for k in
                  ("up", "reset", "heap", "heap_min", "psram", "tchip", "cpu0", "cpu1",
                   "counters", "rx", "age")}
        left = ttk.LabelFrame(top, text=tr("State"), padding=10)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 10))
        info_rows(left, ((tr("Uptime"), self.v["up"]), (tr("Last restart"), self.v["reset"]),
                         (tr("Free memory"), self.v["heap"]), (tr("Minimum since the start"), self.v["heap_min"]),
                         (tr("PSRAM free"), self.v["psram"]), (tr("Chip temperature"), self.v["tchip"])))
        load = ttk.LabelFrame(top, text=tr("Load"), padding=10)
        load.grid(row=0, column=1, sticky="nsew")
        load.columnconfigure(1, weight=1)
        self.bars = {}
        for r, k in enumerate(("cpu0", "cpu1")):
            ttk.Label(load, text=tr("CPU core {0}").format(r)).grid(row=r, column=0, sticky="w", pady=2)
            b = ttk.Progressbar(load, length=220, maximum=100)
            b.grid(row=r, column=1, sticky="ew", padx=10)
            self.bars[k] = b
            ttk.Label(load, textvariable=self.v[k], width=6, anchor="e").grid(row=r, column=2, sticky="e")
        tip(self.bars["cpu1"], tr("Core 1 runs all the time on purpose (transmit clock, LR2021 polling)."))
        ttk.Label(load, textvariable=self.v["counters"], foreground=theme.FG_DIM, wraplength=440,
                  justify="left").grid(row=2, column=0, columnspan=3, sticky="nw", pady=(8, 0))
        ttk.Label(load, textvariable=self.v["age"], foreground=theme.FG_DIM).grid(row=3, column=0, columnspan=3,
                                                                                  sticky="w", pady=(4, 0))

        self.canvas = tk.Canvas(tab, width=760, height=120, bg="black", highlightthickness=0)
        self.canvas.pack(fill="x", pady=10)

        cols = ("core", "cpu", "stack")
        self.tree = ttk.Treeview(tab, columns=cols, height=7)
        self.tree.heading("#0", text="Task")
        self.tree.heading("core", text=tr("Core"))
        self.tree.heading("cpu", text="CPU %")
        self.tree.heading("stack", text=tr("Stack free (bytes)"))
        self.tree.column("#0", width=160)
        for c, w in zip(cols, (60, 80, 130)):
            self.tree.column(c, width=w, anchor="e")
        self.tree.pack(fill="both", expand=True)
        ttk.Label(tab, textvariable=self.v["rx"], foreground=theme.FG_DIM, wraplength=760,
                  justify="left").pack(anchor="w", pady=(6, 0))
        self._poll()

    # ---- polling and parsing ----
    def _poll(self):
        try:
            w = self.app.worker
            if w.is_connected() and self.is_open():
                w.send_line("sys")
                w.send_line("rx")
                self._rx_polled = time.monotonic()
        except Exception:
            pass
        if self.last:
            self.v["age"].set(tr("last data {0:.0f} s ago").format(time.monotonic() - self.last))
        self.tab.after(POLL_MS, self._poll)

    def handle_line(self, line):
        """Returns True when the line belongs to this window (it is not logged then)."""
        if line.startswith("SYS:"):
            self._sys(_kv(line))
            self.tasks = {}
            return True
        if line.startswith("SYST:"):
            for item in line.split()[1:]:
                p = item.rsplit(":", 3)
                if len(p) == 4:
                    self.tasks[p[0]] = (p[1], _f(p[2]), int(_f(p[3], 0)))
            self._tasks()
            return True
        if line.startswith("SYSC:"):
            kv = _kv(line)
            self.v["counters"].set(
                tr("audio underruns {0} · TX/RX changes {1} (errors {2}) · LR2021 transmitter {3} · TX armed {4} · "
                   "RX {5}").format(kv.get('audio_underruns', '?'), kv.get('txrx_switches', '?'), kv.get('resume_errors', '?'), tr('on') if kv.get('lr_active') == '1' else tr('off'), kv.get('tx', '?'), tr('running') if kv.get('rx_active') == '1' else tr('paused') if kv.get('rx_paused') == '1' else tr('off')))
            return True
        if line.startswith("RX:"):
            kv = _kv(line)
            self.v["rx"].set(tr("LR2021: packets {0}, dropped {1}, sessions {2}, FIFO max {3}/1024, bus gap max {4} "
                                "µs, error {5}, LR error reg. {6}, SPI {7} kHz").format(kv.get('pkts'), kv.get('drops'), kv.get('sessions'), kv.get('fifo_max'), kv.get('gap_us'), kv.get('last_err'), kv.get('lr_errors'), kv.get('spi_khz')))
            return time.monotonic() - self._rx_polled < 1.5   # our own poll: not logged (the receiver still gets it)
        return False

    def _sys(self, kv):
        self.last = time.monotonic()
        up = int(_f(kv.get("up"), 0))
        self.v["up"].set(f"{up // 86400} d {up % 86400 // 3600:02d}:{up % 3600 // 60:02d}:{up % 60:02d}")
        self.v["reset"].set(RESET_REASONS.get(int(_f(kv.get("reset"), 0)), kv.get("reset")))
        self.v["heap"].set(f"{_f(kv.get('heap'), 0) / 1024:.0f} KiB")
        self.v["heap_min"].set(f"{_f(kv.get('heap_min'), 0) / 1024:.0f} KiB")
        ps = _f(kv.get("psram"), 0)
        self.v["psram"].set(f"{ps / 1048576:.1f} MiB" if ps else tr("not active"))
        for k in ("tchip",):
            t = _f(kv.get(k))
            self.v[k].set("–" if t != t else f"{t:.1f} °C")
        for k in ("cpu0", "cpu1"):
            c = _f(kv.get(k))
            self.v[k].set("–" if c != c else f"{c:.0f} %")
            self.bars[k]["value"] = 0 if c != c else c
        for k in self.hist:
            self.hist[k] = (self.hist[k] + [_f(kv.get(k))])[-HIST:]
        self._plot()

    def _tasks(self):
        self.tree.delete(*self.tree.get_children())
        for name, (core, cpu, stack) in sorted(self.tasks.items(), key=lambda t: -t[1][1]):
            tag = ("low",) if stack < 1024 else ()
            self.tree.insert("", "end", text=name, values=("–" if core == "-1" else core, f"{cpu:.1f}", stack),
                             tags=tag)
        self.tree.tag_configure("low", foreground=theme.ERR)

    def _plot(self):
        c = self.canvas
        c.delete("all")
        W = int(c.winfo_width() or 900)
        H = 120

        def line(vals, lo, hi, colour):
            pts = []
            for i, v in enumerate(vals):
                if v != v:
                    continue
                x = W - (len(vals) - 1 - i) * W / HIST
                pts += [x, H - 4 - (min(max(v, lo), hi) - lo) / (hi - lo) * (H - 8)]
            if len(pts) >= 4:
                c.create_line(*pts, fill=colour)

        line(self.hist["cpu0"], 0, 100, "#6f6")
        temps = [t for t in self.hist["tchip"] if t == t]
        lo, hi = (min(temps) - 1, max(temps) + 1) if temps else (0, 50)
        line(self.hist["tchip"], lo, hi, "#fa0")
        c.create_text(4, 4, anchor="nw", fill="#6f6", text=tr("CPU core 0 (0–100 %)"), font=(theme.SANS, 9))
        c.create_text(4, 18, anchor="nw", fill="#fa0", text=f"Chip °C ({lo:.1f}–{hi:.1f})", font=(theme.SANS, 9))
        c.create_text(W - 4, H - 4, anchor="se", fill="gray", text=tr("last 10 min"), font=(theme.SANS, 9))
