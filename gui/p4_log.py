"""Logbook (ADIF) for all modes: a file ~/.qo100_log.adi that other log programs and LoTW/eQSL read as it is."""
import os
import re
import shutil
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from i18n import tr
import theme
from gui_widgets import tip

LOG_PATH = os.path.expanduser("~/.qo100_log.adi")
HEADER = "QO-100 Transceiver\n<ADIF_VER:5>3.1.4 <PROGRAMID:6>QO100P <EOH>\n"
MODES = {"SSB": ("SSB", "USB"), "CW": ("CW", ""), "FT8": ("FT8", ""), "FT4": ("MFSK", "FT4")}
_TAG = re.compile(r"<([A-Za-z0-9_]+)(?::(\d+)(?::[A-Za-z])?)?>")
_GRID = re.compile(r"^[A-R]{2}\d{2}([A-X]{2})?$", re.I)


# ---- ADIF -------------------------------------------------------------------
def ascii_field(v):
    """ADIF lengths count characters of plain ASCII: umlauts are written out, the rest becomes '?'."""
    for a, b in (("ä", "ae"), ("ö", "oe"), ("ü", "ue"), ("Ä", "Ae"), ("Ö", "Oe"), ("Ü", "Ue"), ("ß", "ss")):
        v = v.replace(a, b)
    v = " ".join(str(v).split()).replace("<", "(").replace(">", ")")
    return v.encode("ascii", "replace").decode()


def record(fields):
    out = []
    for k, v in fields.items():
        v = ascii_field(str(v))
        if v:
            out.append(f"<{k.upper()}:{len(v)}>{v}")
    return " ".join(out) + " <EOR>\n"


def parse(text):
    m = re.search(r"<EOH>", text, re.I)
    pos, cur, out = m.end() if m else 0, {}, []
    while True:
        t = _TAG.search(text, pos)
        if not t:
            return out
        name = t.group(1).upper()
        if name == "EOR":
            if cur:
                out.append(cur)
            cur, pos = {}, t.end()
        else:
            n = int(t.group(2) or 0)
            cur[name] = text[t.end():t.end() + n]
            pos = t.end() + n


def qso(call, mode, ul_hz, dl_hz, when=None, sent="", rcvd="", grid="", name="", comment="", me="", my_grid=""):
    """ADIF fields of a QSO over QO-100 (13 cm up, 3 cm down)."""
    t = time.gmtime(when)
    md, sub = MODES[mode]
    return {"CALL": call.upper(), "QSO_DATE": time.strftime("%Y%m%d", t), "TIME_ON": time.strftime("%H%M%S", t),
            "MODE": md, "SUBMODE": sub, "BAND": "13CM", "FREQ": f"{ul_hz / 1e6:.6f}", "BAND_RX": "3CM",
            "FREQ_RX": f"{dl_hz / 1e6:.6f}", "RST_SENT": sent, "RST_RCVD": rcvd,
            "GRIDSQUARE": grid.upper() if _GRID.match(grid or "") else "", "NAME": name, "COMMENT": comment,
            "PROP_MODE": "SAT", "SAT_NAME": "QO-100", "SAT_MODE": "SX",
            "STATION_CALLSIGN": me.upper(), "MY_GRIDSQUARE": my_grid.upper()}


class Log:
    def __init__(self, path=None):
        self.path = path or LOG_PATH

    def read(self):
        try:
            with open(self.path, encoding="ascii", errors="replace") as f:
                return parse(f.read())
        except FileNotFoundError:
            return []

    def add(self, q):
        new = not os.path.exists(self.path)
        with open(self.path, "a", encoding="ascii") as f:
            if new:
                f.write(HEADER)
            f.write(record(q))
            f.flush()
            os.fsync(f.fileno())

    def write_all(self, qsos):
        """Rewrite the file (after a deletion); the old one stays as .bak."""
        if os.path.exists(self.path):
            shutil.copy2(self.path, self.path + ".bak")
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="ascii") as f:
            f.write(HEADER + "".join(record(q) for q in qsos))
        os.replace(tmp, self.path)

    @staticmethod
    def key(q):
        return q.get("CALL", ""), q.get("QSO_DATE", ""), q.get("TIME_ON", "")[:4], q.get("SUBMODE") or q.get("MODE", "")


def old_ft_log(path):
    """QSOs of the text log the FT window has written so far:
    '2026-12-07 13:45 UTC FT8 DX1AA JO40 ME1AA' (locator may be missing)."""
    out = []
    try:
        with open(path) as f:
            lines = f.readlines()
    except OSError:
        return out
    for l in lines:
        w = l.split()
        try:
            t = time.strptime(f"{w[0]} {w[1]}", "%Y-%m-%d %H:%M")
        except (ValueError, IndexError):
            continue
        if len(w) < 6 or w[3] not in MODES:
            continue
        grid = w[5] if len(w) > 6 else ""
        q = qso(w[4], w[3], 0, 0, grid=grid, me=w[-1])
        q.update(QSO_DATE=time.strftime("%Y%m%d", t), TIME_ON=time.strftime("%H%M%S", t), FREQ="", FREQ_RX="")
        out.append(q)
    return out


# ---- window -----------------------------------------------------------------
class LogTab:
    COLS = (("date", tr("Date"), 90), ("utc", "UTC", 55), ("call", tr("Call sign"), 100), ("mode", tr("Mode"), 55),
            ("sent", tr("sent"), 70), ("rcvd", tr("received"), 70), ("grid", "Locator", 70), ("dl", "Downlink kHz", 110),
            ("name", "Name", 100), ("comment", tr("Remark"), 200))

    def __init__(self, app, tab):
        self.app, self.tab, self.log = app, tab, Log()
        v = self.v = {k: tk.StringVar() for k in ("call", "sent", "rcvd", "grid", "name", "comment")}
        self.info = tk.StringVar()
        self.start = None                                  # time of the first letter of the call sign
        f = ttk.LabelFrame(tab, text=tr("New QSO"), padding=10)
        f.pack(fill="x")
        for c, (k, label, w) in enumerate((("call", tr("Call sign"), 12), ("sent", tr("RST sent"), 7), ("rcvd", tr("RST received"), 7),
                                           ("grid", "Locator", 8), ("name", "Name", 14), ("comment", tr("Remark"), 26))):
            ttk.Label(f, text=label, foreground=theme.FG_DIM).grid(row=0, column=c, sticky="w", padx=(0, 8))
            e = ttk.Entry(f, textvariable=v[k], width=w)
            e.grid(row=1, column=c, sticky="ew", padx=(0, 8))
            e.bind("<Return>", lambda _e: self.save())
        f.columnconfigure(5, weight=1)
        v["call"].trace_add("write", lambda *_: self._call_typed())
        tip(ttk.Button(f, text=tr("Log it"), command=self.save),
            tr("Return does it as well. Mode and frequencies come from the radio, the time from the first letter "
               "typed.")).grid(
            row=1, column=6)
        ttk.Label(f, textvariable=self.info).grid(row=2, column=0, columnspan=7, sticky="w", pady=(6, 0))

        tf = ttk.Frame(tab)
        tf.pack(fill="both", expand=True, pady=(10, 0))
        self.tree = ttk.Treeview(tf, columns=[c[0] for c in self.COLS], show="headings", height=14)
        for k, t, w in self.COLS:
            self.tree.heading(k, text=t)
            self.tree.column(k, width=w, stretch=k == "comment")
        sb = ttk.Scrollbar(tf, command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.tree.pack(side="left", fill="both", expand=True)

        b = ttk.Frame(tab)
        b.pack(fill="x", pady=(10, 0))
        self.count = tk.StringVar()
        ttk.Label(b, textvariable=self.count).pack(side="left")
        ttk.Button(b, text=tr("Export ADIF …"), command=self.export).pack(side="right")
        tip(ttk.Button(b, text=tr("Import old FT QSOs"), command=self.import_ft),
            tr("Takes the QSOs from the text log of the FT8/FT4 window. Those already in the logbook are skipped.")).pack(
            side="right", padx=6)
        ttk.Button(b, text=tr("Delete"), command=self.delete).pack(side="right")
        self.refresh()

    def _mode(self):
        return "CW" if self.app.mode_var.get() == "cw" else "SSB"

    def _call_typed(self):
        call = self.v["call"].get().strip().upper()
        if not call:
            self.start = None
            self.info.set("")
            return
        if self.start is None:
            self.start = self.app.utc()
        rst = "599" if self._mode() == "CW" else "59"
        for k in ("sent", "rcvd"):
            if self.v[k].get() in ("", "59", "599"):
                self.v[k].set(rst)
        old = [q for q in self.qsos if q.get("CALL") == call]
        if len(call) >= 3 and old:
            q = old[-1]
            self.info.set(tr("Worked {0}× before, last on {1} in {2}").format(len(old), self._date(q), q.get('SUBMODE') or q.get('MODE'))
                          + (f", {q['NAME']}" if q.get("NAME") else ""))
            if not self.v["name"].get():
                self.v["name"].set(q.get("NAME", ""))
            if not self.v["grid"].get():
                self.v["grid"].set(q.get("GRIDSQUARE", ""))
        else:
            self.info.set("")

    def _me(self):
        return self.app.station()

    def save(self):
        call = self.v["call"].get().strip().upper()
        if not re.fullmatch(r"[A-Z0-9/]{3,}", call) or not re.search(r"\d", call):
            self.info.set(tr("Call sign missing or invalid"))
            return
        me, grid = self._me()
        dl = self.app.tx_downlink_hz()
        q = qso(call, self._mode(), self.app._ul_hz(), dl, self.start, self.v["sent"].get(), self.v["rcvd"].get(),
                self.v["grid"].get().strip(), self.v["name"].get(), self.v["comment"].get(), me, grid)
        if self._add(q):
            for x in self.v.values():
                x.set("")
            self.info.set(tr("{0} logged").format(call))

    def _add(self, q):
        try:
            self.log.add(q)
        except OSError as e:
            self.info.set(tr("NOT logged: {0}").format(e.strerror))
            return False
        self.refresh()
        return True

    def add_ft(self, call, mode, grid, sent, rcvd, me, my_grid, f0):
        """QSO from the FT window."""
        return self._add(qso(call, mode, self.app._ul_hz() + f0, self.app.tx_downlink_hz() + f0, self.app.utc(), sent, rcvd,
                             grid, "", "", me, my_grid))

    @staticmethod
    def _date(q):
        d = q.get("QSO_DATE", "")
        return f"{d[6:8]}.{d[4:6]}.{d[:4]}" if len(d) == 8 else d

    def refresh(self):
        self.qsos = self.log.read()
        self.tree.delete(*self.tree.get_children())
        for i, q in reversed(list(enumerate(self.qsos))):
            t = q.get("TIME_ON", "")
            try:
                dl = f"{float(q.get('FREQ_RX') or 0) * 1000:.1f}" if q.get("FREQ_RX") else ""
            except ValueError:
                dl = ""
            sub = q.get("SUBMODE")
            self.tree.insert("", "end", iid=str(i), values=(
                self._date(q), f"{t[:2]}:{t[2:4]}", q.get("CALL", ""), sub if sub == "FT4" else q.get("MODE", ""),
                q.get("RST_SENT", ""), q.get("RST_RCVD", ""), q.get("GRIDSQUARE", ""), dl, q.get("NAME", ""),
                q.get("COMMENT", "")))
        today = time.strftime("%Y%m%d", time.gmtime())
        self.count.set(tr("{0} QSOs, today {1}, {2} stations").format(len(self.qsos), sum((q.get('QSO_DATE') == today for q in self.qsos)), len({q.get('CALL') for q in self.qsos})))

    def delete(self):
        sel = [int(i) for i in self.tree.selection()]
        if not sel or not messagebox.askokcancel(tr("Delete QSO"), tr("Delete {0} QSO from the log?\nThe previous version is kept "
                                                                    "as .bak.").format(len(sel)), parent=self.tab):
            return
        try:
            self.log.write_all([q for i, q in enumerate(self.qsos) if i not in sel])
        except OSError as e:
            self.info.set(tr("Not deleted: {0}").format(e.strerror))
        self.refresh()

    def import_ft(self):
        from p4_ft import QSO_LOG
        have = {Log.key(q) for q in self.qsos}
        new = [q for q in old_ft_log(QSO_LOG) if Log.key(q) not in have]
        for q in new:
            self.log.add(q)
        self.refresh()
        self.info.set(tr("{0} QSOs imported").format(len(new)))

    def export(self):
        p = filedialog.asksaveasfilename(parent=self.tab, defaultextension=".adi", filetypes=[("ADIF", "*.adi")],
                                         initialfile=time.strftime("qo100_%Y%m%d.adi", time.gmtime()))
        if p:
            try:
                with open(p, "w", encoding="ascii") as f:
                    f.write(HEADER + "".join(record(q) for q in self.qsos))
                self.info.set(tr("{0} QSOs exported").format(len(self.qsos)))
            except OSError as e:
                self.info.set(tr("Export failed: {0}").format(e.strerror))
