"""What differs between Linux and macOS: buttons, mouse wheel, programs, network and sound cards."""
import glob
import os
import re
import shutil
import subprocess
import sys
import threading
import tkinter as tk

try:
    import numpy as np
except ImportError:                    # the GUI starts without it (no receiver)
    np = None

import theme

MAC = sys.platform == "darwin"


# ---- programs -------------------------------------------------------------
_tools = {}


def tool(name):
    """Full path of a WSJT-X program (jt9, ft8code). On macOS they lie inside the application, which is not in the PATH."""
    if name not in _tools:
        path = shutil.which(name)
        if path is None and MAC:
            for base in ("/Applications", os.path.expanduser("~/Applications")):
                hits = glob.glob(f"{base}/[Ww][Ss][Jj][Tt]*.app/Contents/MacOS/{name}")
                if hits:
                    path = sorted(hits)[0]
                    break
        if path is None:
            return name                                    # not kept: it may be installed while the program runs
        _tools[name] = path
    return _tools[name]


# ---- network --------------------------------------------------------------
def broadcasts(text):
    """Broadcast addresses in the output of "ip -o -4 addr show" (Linux) or "ifconfig" (macOS)."""
    return re.findall(r"\b(?:brd|broadcast) (\d+\.\d+\.\d+\.\d+)", text)


def interface_text():
    cmd = ["ifconfig"] if MAC else ["ip", "-o", "-4", "addr", "show"]
    return subprocess.run(cmd, capture_output=True, text=True, timeout=1).stdout


def receive_buffer(sock, size):
    """The largest receive buffer up to size the system grants (macOS refuses too large ones with an error)."""
    import socket
    while size >= 65536:
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, size)
            return size
        except OSError:
            size //= 2
    return 0


# ---- Tk -------------------------------------------------------------------
class LabelButton(tk.Label):
    """Button made of a label: the native macOS button ignores colours, but the transmit state must be seen."""

    def __init__(self, parent, command=None, activebackground=None, activeforeground=None, bg=None, fg=None, **kw):
        self.command, self._bg, self._fg = command, bg or theme.BTN, fg or theme.FG
        self._abg, self._afg, self._over, self._down = activebackground or theme.BTN_ACTIVE, activeforeground or theme.FG, False, False
        super().__init__(parent, bg=self._bg, fg=self._fg, **kw)
        self.bind("<Enter>", lambda _e: self._set(over=True), add="+")
        self.bind("<Leave>", lambda _e: self._set(over=False), add="+")
        self.bind("<ButtonPress-1>", lambda _e: self._set(down=True), add="+")
        self.bind("<ButtonRelease-1>", self._release, add="+")

    def _set(self, over=None, down=None):
        self._over = self._over if over is None else over
        self._down = self._down if down is None else down
        lit = self._over and str(self.cget("state")) != "disabled"
        super().configure(bg=self._abg if lit else self._bg, fg=self._afg if lit else self._fg)

    def _release(self, _e):
        hit = self._down and self._over
        self._set(down=False)
        if hit:
            self.invoke()

    def invoke(self):
        if self.command and str(self.cget("state")) != "disabled":
            return self.command()

    def configure(self, cnf=None, **kw):
        kw = {**(cnf or {}), **kw}
        if not kw:
            return super().configure()
        self.command = kw.pop("command", self.command)
        self._bg = kw.pop("bg", kw.pop("background", self._bg))
        self._fg = kw.pop("fg", kw.pop("foreground", self._fg))
        self._abg = kw.pop("activebackground", self._abg)
        self._afg = kw.pop("activeforeground", self._afg)
        if kw:
            super().configure(**kw)
        self._set()
    config = configure


def button(parent, **kw):
    """Coloured button for states."""
    return LabelButton(parent, **kw) if MAC else tk.Button(parent, **kw)


def notches(ev):
    """Turn of the mouse wheel in notches, up = positive. X11: buttons 4/5. macOS: small numbers, many events per
    gesture (Tk 8), or 120 per notch (Windows, Tk 9)."""
    if ev.num in (4, 5):
        return 1.0 if ev.num == 4 else -1.0
    d = float(getattr(ev, "delta", 0) or 0)
    n = d / 120 if abs(d) >= 30 or not MAC else d / 4
    return min(max(n, -3.0), 3.0)


def quit_with(root, fn):
    """macOS: Cmd+Q and "Quit" in the application menu end the program the same way as its window (disarms TX)."""
    if MAC:
        root.createcommand("::tk::mac::Quit", fn)


# ---- sound cards of the WSJT-X bridge on macOS ------------------------------
# macOS has no virtual sound cards of its own. The free driver BlackHole provides them: one for each direction.
MAC_RX, MAC_TX = "BlackHole 2ch", "BlackHole 16ch"
RATIO = 6                                                  # 48 kHz <-> 8 kHz


def _kernel():
    n = np.arange(97) - 48.0
    h = 2 * 3700 / 48000 * np.sinc(2 * 3700 / 48000 * n) * np.hamming(97)
    return (h / h.sum()).astype(np.float32)


class _Resampler:
    def __init__(self):
        self.h, self.tail = _kernel(), np.zeros(96, np.float32)

    def _filter(self, x):
        x = np.concatenate((self.tail, x))
        self.tail = x[-96:]
        return np.convolve(x, self.h, mode="valid")

    def up(self, a):
        x = np.zeros(len(a) * RATIO, np.float32)
        x[::RATIO] = a * RATIO
        return self._filter(x)

    def down(self, a):
        return self._filter(a)[::RATIO]


class MacCard:
    """One direction of the bridge. Looks like the pacat/parec process on Linux: .stdin.write, .stdout.read, .terminate."""

    def __init__(self, pa, index, output):
        import pyaudio
        self.res, self.lock, self.open_ = _Resampler(), threading.Lock(), True
        self.stdin = self.stdout = self
        kw = {"output_device_index": index} if output else {"input_device_index": index}
        self.stream = pa.open(format=pyaudio.paInt16, channels=2, rate=48000, output=output, input=not output, frames_per_buffer=960, **kw)

    def write(self, data):
        y = np.clip(self.res.up(np.frombuffer(data, "<i2").astype(np.float32)), -32768, 32767).astype("<i2")
        with self.lock:
            if self.open_:
                self.stream.write(np.repeat(y, 2).tobytes(), exception_on_underflow=False)

    def flush(self):
        pass

    def read(self, n):
        with self.lock:
            if not self.open_:
                return b""
            raw = self.stream.read(n // 2 * RATIO, exception_on_overflow=False)
        x = np.frombuffer(raw, "<i2").reshape(-1, 2).astype(np.float32)
        a, b = x[:, 0], x[:, 1]                            # one-channel programs may fill only the left side
        x = a if not b.any() else b if not a.any() else (a + b) / 2
        return np.clip(np.rint(self.res.down(x)), -32768, 32767).astype("<i2").tobytes()

    def terminate(self):
        with self.lock:
            self.open_ = False
            try:
                self.stream.stop_stream()
                self.stream.close()
            except Exception:
                pass


class MacCards:
    """Both BlackHole devices, open for the bridge."""

    def __init__(self):
        import pyaudio
        self.pa = pyaudio.PyAudio()
        self.cards = []
        try:
            dev = [self.pa.get_device_info_by_index(i) for i in range(self.pa.get_device_count())]
            for name, out in ((MAC_RX, True), (MAC_TX, False)):
                key = "maxOutputChannels" if out else "maxInputChannels"
                hit = next((d["index"] for d in dev if d["name"].strip() == name and d[key] >= 2), None)
                if hit is None:
                    raise LookupError(name)
                self.cards.append(MacCard(self.pa, hit, out))
        except Exception:
            self.close()
            raise

    def close(self):
        for c in self.cards:
            c.terminate()
        self.pa.terminate()
