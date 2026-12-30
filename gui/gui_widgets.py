"""Shared building blocks of the GUI: stored view settings, tooltips, entries that
only take effect on Return, the TX status strip and the secondary windows."""
import json
import math
import os
import re
import tkinter as tk
from tkinter import ttk

from i18n import tr
import osdep
import theme

CFG_PATH = os.path.expanduser("~/.qo100_rx.json")    # same file as the learnt LNB correction


# ---- stored settings --------------------------------------------------------
def load_cfg(path=None):
    try:
        with open(path or CFG_PATH) as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def update_cfg(path=None, **values):
    """Change single keys and keep all others. Returns False if not writable."""
    path = path or CFG_PATH
    d = load_cfg(path)
    d.update(values)
    tmp = path + ".tmp"
    try:
        with open(tmp, "w") as f:
            json.dump(d, f)
        os.replace(tmp, path)
        return True
    except (OSError, TypeError, ValueError):
        return False


# ---- small widgets ----------------------------------------------------------
class Tooltip:
    """Explanation shown after the pointer rested on a widget for a moment."""
    DELAY = 600

    def __init__(self, widget, text):
        self.widget, self.text = widget, text
        self._id = self.win = None
        widget.bind("<Enter>", self._enter, add="+")
        for ev in ("<Leave>", "<ButtonPress>", "<Unmap>", "<Destroy>"):
            widget.bind(ev, self._hide, add="+")

    def _enter(self, _e):
        self._hide()
        self._id = self.widget.after(self.DELAY, self._show)

    def _show(self):
        self._id = None
        text = self.text() if callable(self.text) else self.text
        if not text:
            return
        w = self.win = tk.Toplevel(self.widget)
        w.overrideredirect(True)
        if osdep.MAC:                                      # without this the tooltip takes the focus on macOS
            try:
                w.tk.call("::tk::unsupported::MacWindowStyle", "style", w._w, "help", "noActivates")
            except tk.TclError:
                pass
        tk.Label(w, text=text, justify="left", wraplength=420, bg=theme.BTN_ACTIVE, fg=theme.FG,
                 padx=10, pady=6, font=(theme.SANS, theme.SIZE - 1)).pack()
        w.update_idletasks()
        x = min(self.widget.winfo_rootx(), w.winfo_screenwidth() - w.winfo_reqwidth() - 8)
        y = self.widget.winfo_rooty() + self.widget.winfo_height() + 6
        if y + w.winfo_reqheight() > w.winfo_screenheight():
            y = self.widget.winfo_rooty() - w.winfo_reqheight() - 6
        w.geometry(f"+{max(x, 0)}+{max(y, 0)}")

    def _hide(self, _e=None):
        if self._id is not None:
            self.widget.after_cancel(self._id)
            self._id = None
        if self.win is not None:
            self.win.destroy()
            self.win = None


def tip(widget, text):
    Tooltip(widget, text)
    return widget


class EditEntry(ttk.Entry):
    """Entry bound to a variable that is only written on Return (or, with
    focus_out=True, on leaving the field). A half-typed value is never used, and
    updates of the variable do not disturb typing. Escape or leaving reverts."""

    def __init__(self, parent, var, command=None, focus_out=False, **kw):
        super().__init__(parent, **kw)
        self.var, self.command = var, command
        self._shown = ""
        self._show()
        self._trace = var.trace_add("write", lambda *_: None if self.dirty() else self._show())
        self.bind("<Return>", lambda _e: self.commit())
        self.bind("<KP_Enter>", lambda _e: self.commit())
        self.bind("<Escape>", lambda _e: self._show(), add="+")      # not "break": Escape also stops CW
        self.bind("<FocusOut>", lambda _e: (self.commit() if focus_out and self.dirty() else self._show()))

    def dirty(self):
        return self.get() != self._shown

    def _show(self):
        self._shown = str(self.var.get())
        state = str(self.cget("state"))
        if state != "normal":
            self.configure(state="normal")
        self.delete(0, "end")
        self.insert(0, self._shown)
        if state != "normal":
            self.configure(state=state)

    def commit(self):
        text = self.get().strip().replace(",", ".")
        self._shown = self.get()             # no longer dirty: the variable may update the text again
        self.var.set(text)
        if self.command:
            self.command()
        self._show()


class LabeledScale(ttk.Frame):
    """Label, slider and value; on_change runs when the knob is released."""

    def __init__(self, parent, label, var, from_, to, resolution, on_change, format_str="{:.1f}",
                 label_width=22, value_width=12):
        super().__init__(parent)
        self.var = var
        self.resolution = resolution
        self.on_change = on_change
        self.format_str = format_str
        self.columnconfigure(1, weight=1)
        ttk.Label(self, text=label, width=label_width, anchor="w").grid(row=0, column=0, sticky="w")
        self.scale = ttk.Scale(self, from_=from_, to=to, orient=tk.HORIZONTAL,
                               variable=var, command=self._on_scale)
        self.scale.grid(row=0, column=1, sticky="ew", padx=8)
        self.value_label = ttk.Label(self, width=value_width, anchor="e")
        self.value_label.grid(row=0, column=2, sticky="e")
        self._update_value_label()
        self.scale.bind("<ButtonRelease-1>", self._on_release)
        # Auto-update label on programmatic .set() (e.g. from !S status push)
        var.trace_add("write", lambda *_: self._update_value_label())

    def _on_scale(self, _val):
        self._update_value_label()

    def _on_release(self, _event):
        v = float(self.var.get())
        v = round(v / self.resolution) * self.resolution
        self.var.set(v)
        self._update_value_label()
        self.on_change(v)

    def _update_value_label(self):
        v = float(self.var.get())
        text = self.format_str(v) if callable(self.format_str) else self.format_str.format(v)
        self.value_label.config(text=text)


class LevelMeter(tk.Canvas):
    """Audio level bar on a dB scale (-60 ... 0 dB) with peak hold; show() is called about ten times a second."""

    def __init__(self, parent, height=16):
        super().__init__(parent, width=200, height=height, highlightthickness=0, bg=theme.FIELD)
        self.h, self.hold, self.age = height, 0.0, 0

    @staticmethod
    def pos(p):
        return min(max(1 + math.log10(max(p, 1e-6)) / 3, 0.0), 1.0)

    def show(self, p):
        x = self.pos(p)
        if x >= self.hold:
            self.hold, self.age = x, 0
        else:
            self.age += 1
            if self.age > 10:
                self.hold = max(x, self.hold - 0.03)
        w = max(self.winfo_width(), 50)
        self.delete("all")
        if x > 0:
            self.create_rectangle(0, 0, int(w * x), self.h, outline="",
                                  fill="#ff5c5c" if p >= 0.99 else "#cc8800" if p > 0.7 else "#2e8b2e")
        if self.hold > 0:
            self.create_line(int(w * self.hold) - 1, 0, int(w * self.hold) - 1, self.h, fill=theme.FG, width=2)


def scale(parent, var, from_, to, fmt, command=None, length=100, width=7):
    """Compact slider with its value behind it. Returns the frame."""
    f = ttk.Frame(parent)
    f.columnconfigure(0, weight=1)
    ttk.Scale(f, from_=from_, to=to, variable=var, length=length,
              command=(lambda _v: command()) if command else None).grid(row=0, column=0, sticky="ew")
    lbl = ttk.Label(f, width=width, anchor="e")
    lbl.grid(row=0, column=1, padx=(6, 0))

    def show(*_):
        lbl.config(text=fmt(float(var.get())))
    var.trace_add("write", show)
    show()
    return f


def line(parent):
    """Thin quiet dividing line."""
    return tk.Frame(parent, height=1, bg=theme.BORDER)


def segments(parent, var, options, command, style="Seg.TRadiobutton"):
    """Row of joined push buttons for a choice; options = ((text, value), ...)."""
    f = ttk.Frame(parent)
    for i, (text, value) in enumerate(options):
        ttk.Radiobutton(f, text=text, value=value, variable=var, command=command,
                        style=style, takefocus=False).pack(side="left", padx=(0 if i == 0 else 2, 0))
    return f


def info_rows(parent, rows, mono=True):
    """Two columns "name: value"; returns the value labels."""
    out = []
    for r, (name, var) in enumerate(rows):
        ttk.Label(parent, text=name, foreground=theme.FG_DIM).grid(row=r, column=0, sticky="w", padx=(0, 16), pady=2)
        lbl = ttk.Label(parent, textvariable=var, anchor="w", font=(theme.MONO if mono else theme.SANS, theme.SIZE))
        lbl.grid(row=r, column=1, sticky="w", pady=2)
        out.append(lbl)
    return out


# ---- TX state, visible in every window --------------------------------------
class TxStrip(ttk.Frame):
    """Transmit state (lamp, carrier, PA, TX release) with a stop button. Every
    window has one, so the state is visible whichever window is in front."""

    def __init__(self, parent, on_stop):
        super().__init__(parent, padding=(8, 6))
        bold = (theme.SANS, theme.SIZE, "bold")

        def chip(width, font=bold):
            l = tk.Label(self, width=width, font=font, bg=theme.BTN, fg=theme.FG_DIM, padx=8, pady=5)
            l.pack(side="left", padx=(0, 6))
            return l
        self.lamp = chip(24, (theme.SANS, theme.SIZE + 1, "bold"))
        self.car = chip(9)
        self.pa = chip(13)
        self.stop = osdep.button(self, text=tr("STOP TX"), font=bold, command=on_stop, takefocus=0,
                              bg="#7f1d1d", fg="white", activebackground="#dc2626", activeforeground="white",
                              padx=12, pady=5)
        self.stop.pack(side="right")
        tip(self.stop, tr("Ends every transmission: PTT, TUNE, CW text, test beacon and FT8/FT4 off, TX disarmed."))
        self.gate = ttk.Label(self, font=bold, anchor="w", width=20)      # fixed: a long text must not widen the window
        tip(self.gate, lambda: self.gate.cget("text"))
        self.gate.pack(side="left", padx=(6, 6), fill="x", expand=True)
        self._last = None

    def show(self, view):
        """view: dict lamp/car/pa = (text, bg, fg), gate = (text, colour)."""
        if view == self._last:
            return
        self._last = dict(view)
        if (view["pa"] is None) == bool(self.pa.winfo_manager()):          # the PA has a lamp only if there is one
            self.pa.pack_forget() if view["pa"] is None else self.pa.pack(side="left", padx=(0, 6), after=self.car)
        for k in ("lamp", "car", "pa"):
            if view[k] is None:
                continue
            t, bg, fg = view[k]
            getattr(self, k).config(text=t, bg=bg, fg=fg)
        self.gate.config(text=view["gate"][0], foreground=view["gate"][1])


# ---- secondary windows ------------------------------------------------------
_GEO = re.compile(r"^(\d+)x(\d+)\+(-?\d+)\+(-?\d+)$")


def fit_geometry(geo, sw, sh):
    """A stored geometry moved and shrunk so that the window is on the screen, or None."""
    m = _GEO.match(geo) if isinstance(geo, str) else None
    if not m:
        return None
    w, h, x, y = (int(v) for v in m.groups())
    if w < 200 or h < 100:
        return None
    w, h = min(w, sw), min(h, sh)
    return f"{w}x{h}+{min(max(x, 0), sw - w)}+{min(max(y, 0), sh - h)}"


class ToolWindow(tk.Toplevel):
    """Secondary window. Built once at start and only hidden when closed, so
    status updates always find their widgets."""

    def __init__(self, app, key, title):
        super().__init__(app.master)
        self.withdraw()
        self.app, self.key = app, key
        self.title(f"QO-100 · {title}")
        app.add_strip(self).pack(fill="x")
        line(self).pack(fill="x")
        self.body = ttk.Frame(self, padding=12)
        self.body.pack(fill="both", expand=True)
        self._placed = False
        self.protocol("WM_DELETE_WINDOW", self.close)

    def is_open(self):
        return self.state() != "withdrawn"

    def open(self):
        if not self._placed:
            self._placed = True
            self.update_idletasks()
            w, h = self.winfo_reqwidth(), self.winfo_reqheight()
            sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
            self.minsize(min(w, sw), min(h, sh))
            geo = fit_geometry(self.app.view_cfg["geometry"].get(self.key), sw, sh)
            if geo:
                self.geometry(geo)
        self.deiconify()
        self.lift()
        self.focus_set()

    def close(self):
        self.store_geometry()
        self.withdraw()

    def store_geometry(self):
        if self.is_open():
            self.app.view_cfg["geometry"][self.key] = self.geometry()
            self.app.save_view()
