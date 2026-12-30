"""FT8/FT4 window: decode the received audio and transmit through the P4 (SX1280 or LR2021, as chosen by "TX-Weg").

Decoding: the demodulated RX audio (8 kHz, the "DIG" mode of the receiver)
is kept in a ring buffer with PC time stamps; at the end of every UTC slot
(FT8 15 s, FT4 7.5 s) the slot is resampled to 12 kHz and decoded by jt9 from
WSJT-X (jt9 -8 / -5), the same decoder WSJT-X uses.

The transmitter stays on the dial of the receiver; where the own signal lies in the 3 kHz window is chosen with the TX
tone (click into the small waterfall, or "Free spot"). The receiver keeps decoding the whole window.

Transmitting (FT8): ft8code turns the message into 79 tones; the firmware
command "lrft ft8 <f0> <tones>" makes the GFSK signal on the P4 and sends it
through the SX1280 (full duplex) or as one packet through the LR2021. The PC starts it 0.4 s into the slot.
FT4 is encoded here (ft4_tones: FT8 message bits + FT4 scrambling, CRC, LDPC,
4-GFSK framing) and sent with "lrft ft4". FT2 is not supported by WSJT-X 3.1.

Needs: wsjtx (jt9, ft8code), numpy. PC clock in sync (NTP).
"""
import json
import os
import re
import subprocess
import tempfile
import threading
import time
import tkinter as tk
from i18n import tr
import theme
import wave
from tkinter import ttk

import numpy as np

from gui_widgets import EditEntry, segments, tip
from osdep import tool

RATE = 8000
# early: seconds into the slot at which the first decode starts. The signals are over by then, and the answer must be
# known before the next slot begins; a second, deeper pass over the whole slot follows for the list.
MODES = {"FT8": {"period": 15.0, "jt9": "-8", "early": 13.4}, "FT4": {"period": 7.5, "jt9": "-5", "early": 6.1}}
TX_LO, TX_HI = 200, 3500          # Hz above the dial of the receiver: what other stations have in their window
WIDTH = {"FT8": 50, "FT4": 83}   # Hz
TX_LATEST = 1.2                  # s into the slot: a transmission waits so long for a running decode
QO100_FT8_KHZ = 10489540.0
# Dial (USB) per mode in kHz. FT8 10489.540 is the QO-100 entry of WSJT-X; for FT4
# there is no agreed QO-100 frequency: editable in the window, saved per mode.
DEFAULT_QRG = {"FT8": QO100_FT8_KHZ, "FT4": QO100_FT8_KHZ}
CFG_PATH = os.path.expanduser("~/.qo100_ft.json")
QSO_LOG = os.path.expanduser("~/.qo100_ft_qso.log")
# at the end: "?" = doubtful, "a2" = decoded with the help of the known calls
DECODE_RE = re.compile(r"^(\d{4,6})\s+(-?\d+)\s+(-?\d+\.\d)\s+(\d+)\s+\S\s+(.*?)(?:\s+(\?))?(?:\s+a\d+)?\s*$")


# ---- FT4 encoder ------------------------------------------------------------
# FT4 = FT8's 77-bit message XOR the FT4 scrambling vector (rvec, WSJT-X genft4),
# CRC-14 (poly 0x2757 over the 77 bits + 5 zeros) and the same LDPC(174,91) code,
# 87 data symbols with 4-tone Gray code {0,1,3,2}, four 4x4 Costas blocks and a
# ramp symbol at each end = 105 tones. ft8code supplies the 77 message bits.
# The parity map below (77 message bits -> 83 parity bits; CRC folded in, since it
# is linear in the message) was derived from ft8code over GF(2): rank 77 from 90
# messages, 30 further messages reproduced without error. Checked against
# jt9 -5 decoding of synthesized FT4 (07.12.2026).
FT4_RVEC = "01001010010111101000100110110100101100001000101001111001010101011011111000101"
FT4_COSTAS = ((0, 1, 3, 2), (1, 0, 2, 3), (2, 3, 1, 0), (3, 2, 0, 1))
FT4_GRAY = (0, 1, 3, 2)
LDPC_77_TO_83 = (
    "18d47d245e53cac9a6ff1 259a0c6c0a6a3d4715cf2 3800d0523a8fafd960af1 46131f4a078f1ea43b807",
    "1d1db6455193e302cf329 3d071f6ae585c517b0289 62c2af6904930f69a187f 4a921d97023f0d3d03451",
    "3a4f4bef32baccb7fe171 493f53c83db3ffe2385fe 2b24df49d20c9f3c3f0e4 4b12af42b5d60e64abb36",
    "24af15ba0c7eeaf7ef8ff 09a1cfddb72f294812ea6 749cf1e65eebc859ef4fa 325e7420521a915e139af",
    "3e11d68b59aa54009e4d9 05c9eacfef2c6f2f42df2 2eba6b30ea5147461da9b 5450657755c35c76d5fc2",
    "5e451bc93364a7572c384 2ced6fa35e3bb02b28b3b 34e9a55265886f9d1fd74 027a5ca0b9a0f1db595c0",
    "35ffbbd9e1acaa930555d 7e6adf8fe37504d3ed0f9 66c749caf4ce8c11e63dd 6cce17b1dcfd841a8b9be",
    "51c022efbe7155545ad12 3683eae0d12e88eac58d5 363ded563b80bf3d9a1b2 73b4e6175587b416b0d02",
    "43ecd3776dc3acee4001f 3834602bec52cdf39fdde 76176d888a2bae2933ce5 5a9f5307b658e85631af9",
    "344baea3023e28b38c1ba 7c25cc02dd45819d94581 3b7b4cb9dcf64a9174096 383f1c10c808dd083399c",
    "0b8d210be83fcc1f73fde 05c810c3db6f5b3e02e95 01ce3a463b51c2d795650 5884d96f53c3fed26213b",
    "54914be008a45908ace08 68478802e84e9987c2fe9 469cf501598efa1bb395d 72c1263d320a51437a607",
    "13fee5636291b0a62239a 4e9359cc047f51013e97c 334cad130e15a72464b9a 28c2602fd9437faa89776",
    "1b4273725e107eb8d3813 2f850ab1efb5c42b33ae6 7c2e2558814691eed86b5 51a61f70a2dcf45acc7da",
    "43abac8c5ff237368c665 02a08cb8342e6165770e8 57dd287f33948853f1758 1059eced0c6e06f5dcc3f",
    "24055d2a632aa94c78825 1d1bd8275fe11ab51e693 690a50cd6c3c5e1e95ffc 6348fc8e6878741261600",
    "743b08d100f60e8779e62 3e41a7176b5b75244f344 2224de1e8e1de3462aad9 471513c8e4f1cf80301bd",
    "174a7208340e6e8b801d5 7d237fe1e27600c3e49d3 21c42ffab37fe2360f792 24b92a8ae866ec9787568",
    "27bf3ad706e3beb9686d2 63059c2ab708c73511a6d 794e544d34dd8d02c506c 10ddef760196d65b8d500",
    "6fe39d7465d977158c51c",
)
_ldpc = None


def _ldpc_rows():
    global _ldpc
    if _ldpc is None:
        _ldpc = [int(h, 16) for line in LDPC_77_TO_83 for h in line.split()]
    return _ldpc


def _crc14(bits):
    reg = 0
    for b in list(bits) + [0] * 5 + [0] * 14:
        top = (reg >> 13) & 1
        reg = ((reg << 1) & 0x3FFF) | b
        if top:
            reg ^= 0x2757
    return [(reg >> (13 - i)) & 1 for i in range(14)]


def _parity(bits):
    """83 parity bits of a 77-bit message (XOR of the rows of the set bits)."""
    acc = 0
    for b, row in zip(bits, _ldpc_rows()):
        if b:
            acc ^= row
    return [(acc >> (82 - i)) & 1 for i in range(83)]


def ft8code_bits(msg):
    """(77 message bits, 14 CRC, 83 parity) as printed by ft8code, or None."""
    try:
        out = subprocess.run([tool("ft8code"), msg], capture_output=True, text=True, timeout=5).stdout.splitlines()
    except (OSError, subprocess.TimeoutExpired):
        return None
    def after(key):
        for i, l in enumerate(out):
            if l.startswith(key) and i + 1 < len(out):
                return [int(c) for c in out[i + 1].strip()]
        return None
    m, c, p = after("Source-encoded"), after("14-bit CRC"), after("83 Parity")
    return (m, c, p) if m and len(m) == 77 and c and p else None


_ft4_checked = False


def ft4_tones(msg):
    """Message -> 105 FT4 tones (string of 0..3), or None."""
    global _ft4_checked
    b = ft8code_bits(msg)
    if not b:
        return None
    m, c, p = b
    if not _ft4_checked:                       # the constants reproduce ft8code's FT8 codeword
        if _crc14(m) != c or _parity(m) != p:
            return None
        _ft4_checked = True
    x = [mi ^ int(r) for mi, r in zip(m, FT4_RVEC)]
    cw = x + _crc14(x) + _parity(x)
    data = [FT4_GRAY[cw[2 * i] * 2 + cw[2 * i + 1]] for i in range(87)]
    t = [0, *FT4_COSTAS[0], *data[0:29], *FT4_COSTAS[1], *data[29:58], *FT4_COSTAS[2], *data[58:87], *FT4_COSTAS[3], 0]
    return "".join(str(v) for v in t)


def ft8_tones(msg):
    """Message -> 79 channel symbols (ft8code), or None."""
    try:
        out = subprocess.run([tool("ft8code"), msg], capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None
    lines = out.splitlines()
    for i, l in enumerate(lines):
        if "Channel symbols" in l and i + 2 < len(lines):
            t = "".join(lines[i + 2].split())
            return t if len(t) == 79 and t.isdigit() else None
    return None


def resample_8k_12k(x):
    """Band-limited 8 -> 12 kHz (FFT zero padding)."""
    n = len(x)
    m = n * 3 // 2
    X = np.fft.rfft(x)
    Y = np.zeros(m // 2 + 1, complex)
    Y[:len(X)] = X
    return np.fft.irfft(Y, m) * (m / n)


class FtEngine:
    """Ring buffer of RX audio with PC time stamps, slot decoding with jt9."""

    def __init__(self):
        self.buf = np.zeros(RATE * 40, np.int16)
        self.w = 0                     # samples written in total
        self.t_end = None              # PC time of the end of the last sample
        self.lock = threading.Lock()
        self.tmp = tempfile.mkdtemp(prefix="qo100_ft_")
        self.clock = time.time         # UTC; the window sets the GPS time of the P4
        self.latency = 0.2             # audio arrives this much after the RF (pipeline)

    def feed(self, data):
        a = np.frombuffer(data, dtype="<i2")
        now = self.clock()
        with self.lock:
            if self.t_end is None or abs(now - (self.t_end + len(a) / RATE)) > 0.5:
                gap = 0 if self.t_end is None else int((now - len(a) / RATE - self.t_end) * RATE)
                if 0 < gap < 3 * RATE:                 # a pause (TX, retune): fill with silence
                    self._write(np.zeros(gap, np.int16))
                self.t_end = now - len(a) / RATE
            self._write(a)
            self.t_end += len(a) / RATE

    def _write(self, a):
        n = len(self.buf)
        i = self.w % n
        k = min(len(a), n - i)
        self.buf[i:i + k] = a[:k]
        self.buf[:len(a) - k] = a[k:]
        self.w += len(a)

    def slot(self, t0, dur, have=None):
        """Audio of [t0, t0 + dur) (RF time), or None if not (fully) buffered. have: only the first seconds, then silence."""
        if have is not None:
            a = self.slot(t0, have)
            return None if a is None else np.concatenate([a, np.full(int(dur * RATE) - len(a), a.mean(), np.float32)])
        with self.lock:
            if self.t_end is None:
                return None
            end_t = self.t_end - self.latency
            last = self.w - int(round((end_t - (t0 + dur)) * RATE))
            first = last - int(dur * RATE)
            if last > self.w or first < self.w - len(self.buf) + RATE:
                return None
            idx = np.arange(first, last) % len(self.buf)
            return self.buf[idx].astype(np.float32)

    def decode(self, audio, mode, t0, depth=3, known=()):
        """[(dB, DT, Hz, message, doubtful)]. known: jt9 options with the calls of the running QSO; replies to me are then
        decoded about 4 dB further down."""
        tmp = os.path.join(self.tmp, str(depth))
        os.makedirs(tmp, exist_ok=True)
        path = os.path.join(tmp, time.strftime("%y%m%d_%H%M%S.wav", time.gmtime(t0)))
        y = resample_8k_12k(audio - audio.mean())
        peak = np.abs(y).max() or 1.0
        pcm = np.int16(np.clip(y / peak * 16000, -32767, 32767))
        with wave.open(path, "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(12000)
            w.writeframes(pcm.tobytes())
        try:
            r = subprocess.run([tool("jt9"), MODES[mode]["jt9"], "-d", str(depth), *known, "-a", tmp, "-t", tmp, path],
                               capture_output=True, text=True, timeout=12, cwd=tmp)
        except (OSError, subprocess.TimeoutExpired):
            return []
        finally:
            try:
                os.remove(path)
            except OSError:
                pass
        res = []
        for line in r.stdout.splitlines():
            m = DECODE_RE.match(line)
            if m:
                res.append((int(m.group(2)), float(m.group(3)), int(m.group(4)), m.group(5), bool(m.group(6))))
        return res


def compound(call):
    """A call that does not fit the 28 bits of a standard message (SP/OH4MS, special events): it has to go as <hash>,
    ft8code would silently cut the prefix off. /P and /R are part of the standard."""
    return bool(call) and not re.fullmatch(r"(?:[A-Z0-9]?[A-Z]|[A-Z][0-9]|[A-Z])[0-9][A-Z]{1,3}(?:/[PR])?", call)


def free_spot(p, hz_per_bin, width, lo=300, hi=2700, near=1500):
    """Lowest tone (Hz) of the quietest place for a signal of the given width. p: mean power per bin from 0 Hz upwards.
    Among places that are about equally quiet the one closest to near wins."""
    n, g = int(np.ceil((width + 30) / hz_per_bin)), int(round(15 / hz_per_bin))
    p = np.asarray(p, float)
    best = []
    for f in range(lo, hi - width + 1, 10):
        a = int(round(f / hz_per_bin)) - g
        if a >= 0 and a + n <= len(p):
            best.append((float(p[a:a + n].max()), f))
    if not best:
        return near
    floor = min(best)[0]
    return min((abs(f - near), f) for v, f in best if v <= 1.4 * floor)[1]


class FtFall:
    """Small waterfall of the FT window (0 ... 3600 Hz above the dial) with the own transmit tone. Click or drag sets it."""
    TOP, H, SPAN = 16, 74, 3600.0

    def __init__(self, tab, parent):
        self.ft, self.w = tab, 600
        self.c = tk.Canvas(parent, height=self.TOP + self.H, bg="black", highlightthickness=0, cursor="crosshair", takefocus=0)
        self.img = tk.PhotoImage(master=parent)
        self.c.create_image(0, self.TOP, image=self.img, anchor="nw")
        self.dx = self.c.create_rectangle(0, 0, 0, 0, outline="#7fc8ff", state="hidden")
        self.tx = self.c.create_rectangle(0, 0, 0, 0, outline="#ff5c5c", width=2)
        self.tx_txt = self.c.create_text(0, 1, text="TX", fill="#ff5c5c", anchor="nw", font=(theme.SANS, 8, "bold"))
        self.ticks = []
        self.rows, self.seen, self.key = None, 0, None
        self.p = None                                      # mean power per 10 Hz, forgets within about 30 s
        self.c.bind("<Configure>", self._resized)
        for ev in ("<Button-1>", "<B1-Motion>"):
            self.c.bind(ev, lambda e: self.ft.set_tone(e.x / self.w * self.SPAN - WIDTH[self.ft.mode.get()] / 2))

    def _resized(self, ev):
        self.w, self.rows = max(ev.width, 100), None
        for i in self.ticks:
            self.c.delete(i)
        self.ticks = [self.c.create_text(f / self.SPAN * self.w, self.TOP - 2, text=str(f), fill=theme.FG_DIM, anchor="s",
                                         font=(theme.SANS, 8)) for f in range(500, 3501, 500)]
        self.marks()

    def marks(self):
        x = lambda f: f / self.SPAN * self.w
        w, t = WIDTH[self.ft.mode.get()], self.ft.tone_on_air()
        self.c.coords(self.tx, x(t), self.TOP, x(t + w), self.TOP + self.H - 1)
        self.c.coords(self.tx_txt, x(t + w) + 3, self.TOP + 2)
        d = self.ft.dx_hz
        self.c.itemconfig(self.dx, state="hidden" if d is None else "normal")
        if d is not None:
            self.c.coords(self.dx, x(d), self.TOP, x(d + w), self.TOP + self.H - 1)

    def update(self, rx):
        """New rows of the receiver's spectrum (called a few times a second while the window is open)."""
        from p4_rx import pool_row
        dial = rx.rx.dial_if
        if not rx.active or dial is None:
            return
        with rx.rx.lock:
            total = rx.rx.rows_total
            new = list(rx.rx.hist[-min(total - self.seen, self.H, len(rx.rx.hist)):]) if total > self.seen else []
        if self.key is None or abs(self.key - dial) > 20:
            self.rows, self.p = None, None                 # other frequency
            self.key = dial
        self.seen = total
        if not new:
            return
        if self.rows is None:
            self.rows = np.full((self.H, self.w), np.nan, np.float32)
        px = np.array([pool_row(r, c, fs, dial, dial + self.SPAN, self.w) for c, fs, r in new[::-1]])
        self.rows = np.vstack((px, self.rows))[:self.H]
        rgb = rx._colour(self.rows)
        rgb[np.isnan(self.rows)] = 0
        self.img.configure(data=b"P6 %d %d 255\n" % (self.w, self.H) + rgb.tobytes(), format="PPM")
        if self.ft.on_air():                               # the own signal would count as occupied
            return
        for c, fs, r in new:
            v = 10 ** (pool_row(r, c, fs, dial, dial + self.SPAN, 360) / 10)
            if not np.isnan(v).any():
                self.p = v if self.p is None else self.p + 0.01 * (v - self.p)


class FtTab:
    def __init__(self, app, tab, p4rx):
        self.app, self.p4rx = app, p4rx
        self.eng = FtEngine()
        self.eng.clock = app.utc
        self.running = False
        self.last_slot = None
        self.sent_slot = None
        self.tx_count = 0
        cfg = self._load()
        self.tab = tab

        mode = cfg.get("mode", "FT8")
        self.mode = tk.StringVar(value=mode if mode in MODES else "FT8")
        self.qrgs = dict(DEFAULT_QRG)
        self.qrgs.update({k: float(v) for k, v in cfg.get("qrg", {}).items() if k in MODES})
        self.qrg = tk.StringVar(value=f"{self.qrgs[self.mode.get()]:.3f}")
        self.cq_only = tk.BooleanVar(value=cfg.get("cq_only", False))
        self.rows = []                 # all decode rows (values, tags), newest last: CQ filter redraws
        self.call, self.grid = app.call_var, app.grid_var          # entered in the settings (Station)
        self.offset = tk.StringVar(value=f"{float(cfg.get('offset') or 1500):.0f}")
        self.txslot = tk.StringVar(value=cfg.get("txslot", "1."))
        self.latency = tk.StringVar(value=str(cfg.get("latency", 0.2)))
        self.dx_call = tk.StringVar()
        self.dx_grid = tk.StringVar()
        self.tx_enable = tk.BooleanVar(value=False)
        self.tx_enable.trace_add("write", lambda *_: self._enable_changed())
        self.armed = None                                  # since when this window has TX armed
        self.mine = False
        self.release = False                               # disarm once the running transmission is over
        self.tx_until = 0.0
        self.dx_hz = None                                  # where the other station was heard
        self.autoseq = tk.BooleanVar(value=cfg.get("autoseq", True))
        self.status = tk.StringVar(value=tr("off"))
        self.txsel = tk.IntVar(value=6)
        self.msgs = [tk.StringVar() for _ in range(6)]

        top = ttk.Frame(tab)
        top.pack(fill="x")
        self.btn = ttk.Button(top, text=tr("▶ Start decoding"), command=self.toggle)
        self.btn.pack(side="left", padx=(0, 12))
        segments(top, self.mode, tuple((m, m) for m in MODES), self._mode_changed).pack(side="left", padx=(0, 12))
        ttk.Label(top, text=tr("Freq")).pack(side="left")
        qe = ttk.Entry(top, textvariable=self.qrg, width=13)
        qe.pack(side="left", padx=(6, 4))
        qe.bind("<Return>", lambda _e: self._qrg_entered())
        qe.bind("<FocusOut>", lambda _e: self._qrg_entered(go=False))
        ttk.Label(top, text="kHz").pack(side="left", padx=(0, 6))
        tip(ttk.Button(top, text=tr("RX there"), command=self.goto_ft8),
            tr("Tune the receiver to this frequency (DIG, 4 kHz filter).")).pack(side="left", padx=(0, 2))
        tip(ttk.Button(top, text=tr("from RX"), command=self._qrg_from_rx),
            tr("Store the present receive frequency for this mode.")).pack(side="left")
        ttk.Button(top, text=tr("Clear list"), command=self.clear).pack(side="right")
        ttk.Checkbutton(top, text=tr("CQ only"), variable=self.cq_only,
                        command=self._cq_changed).pack(side="right", padx=12)

        self.fall = None
        if p4rx is not None:
            self.fall = FtFall(self, tab)
            self.fall.c.pack(fill="x", pady=(10, 0))
            tip(self.fall.c, tr("The receive window, 0 to 3600 Hz above the dial. Red: your transmit tone, click to move it. Blue: the "
                                "other station. Reception always covers the whole window."))
        mid = ttk.Frame(tab)
        mid.pack(fill="both", expand=True, pady=(10, 0))
        mid.columnconfigure(0, weight=1)
        mid.rowconfigure(0, weight=1)
        lf = ttk.Frame(mid)
        lf.grid(row=0, column=0, sticky="nsew")
        cols = ("utc", "db", "dt", "hz", "msg")
        self.tree = ttk.Treeview(lf, columns=cols, show="headings", height=12)
        for c, t, w in zip(cols, ("UTC", "dB", "DT", "Hz", tr("Message")), (70, 45, 50, 55, 330)):
            self.tree.heading(c, text=t)
            self.tree.column(c, width=w, anchor="w" if c == "msg" else "e", stretch=c == "msg")
        self.tree.tag_configure("me", background="#5a1d1d")
        self.tree.tag_configure("cq", foreground=theme.ACCENT)
        self.tree.tag_configure("tx", foreground=theme.WARN)
        self.tree.tag_configure("sep", foreground=theme.DISABLED)
        self.tree.tag_configure("refused", foreground=theme.ERR)
        self.tree.tag_configure("logged", foreground="#ffffff", background="#166534")
        sb = ttk.Scrollbar(lf, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.tree.pack(side="left", fill="both", expand=True)
        self.tree.bind("<Double-1>", self._pick)
        ttk.Label(mid, textvariable=self.status, foreground=theme.FG_DIM).grid(row=1, column=0, sticky="w",
                                                                               pady=(6, 0))
        qf = ttk.Frame(mid)
        qf.grid(row=2, column=0, sticky="ew", pady=(6, 0))

        right = ttk.Frame(mid, padding=(12, 0, 0, 0))
        right.grid(row=0, column=1, rowspan=3, sticky="ns")
        own = ttk.LabelFrame(right, text=tr("Own station"), padding=8)
        own.pack(fill="x")
        o1 = ttk.Frame(own)
        o1.pack(fill="x")
        self.me_txt = tk.StringVar()
        self.me_lbl = ttk.Label(o1, textvariable=self.me_txt, font=(theme.SANS, theme.SIZE, "bold"))
        self.me_lbl.pack(side="left")
        ttk.Button(o1, text="…", width=3, style="Small.TButton", command=lambda: app.open_settings("station")).pack(side="right")
        o2 = ttk.Frame(own)
        o2.pack(fill="x", pady=(6, 0))
        for lbl, var, w, hint in (
                (tr("TX tone Hz"), self.offset, 7, tr("Where your signal lies in the receive window (Hz above the dial). Only the "
                                                      "transmitter moves, the receiver keeps decoding the whole window.")),
                (tr("Latency s"), self.latency, 5, tr("The audio arrives this much later than the RF."))):
            ttk.Label(o2, text=lbl).pack(side="left", padx=(0, 6))
            e = EditEntry(o2, var, self._tone_entered if var is self.offset else self._save, focus_out=True, width=w)
            e.pack(side="left", padx=(0, 10))
            tip(e, hint)
            if var is self.offset:
                tip(ttk.Button(o2, text=tr("Free spot"), style="Small.TButton", command=self.find_free),
                    tr("Sets the TX tone to the quietest place of the last half minute.")).pack(side="left", padx=(0, 10))

        qso = ttk.LabelFrame(right, text="QSO", padding=8)
        qso.pack(fill="x", pady=(8, 0))
        r1 = ttk.Frame(qso)
        r1.pack(fill="x", pady=(0, 4))
        ttk.Label(r1, text=tr("DX station")).pack(side="left")
        ttk.Entry(r1, textvariable=self.dx_call, width=10).pack(side="left", padx=(6, 4))
        ttk.Entry(r1, textvariable=self.dx_grid, width=6).pack(side="left")
        tip(ttk.Button(r1, text=tr("Texts"), style="Small.TButton", command=self._make_msgs),
            tr("Make the messages again from call sign and locator.")).pack(side="right", padx=(6, 0))
        for i, name in enumerate(("1 Locator", tr("2 Report"), tr("3 R+report"), "4 RR73", "5 73", "6 CQ")):
            f = ttk.Frame(qso)
            f.pack(fill="x", pady=1)
            ttk.Radiobutton(f, text=name, value=i + 1, variable=self.txsel, width=12).pack(side="left")
            ttk.Entry(f, textvariable=self.msgs[i], width=24).pack(side="left", fill="x", expand=True)
        ttk.Checkbutton(qso, text=tr("Advance the messages automatically (auto-seq)"), variable=self.autoseq,
                        command=self._save).pack(anchor="w", pady=(6, 0))

        tx = ttk.LabelFrame(right, text=tr("Transmit"), padding=8)
        tx.pack(fill="x", pady=(8, 0))
        t1 = ttk.Frame(tx)
        t1.pack(fill="x")
        ck = ttk.Checkbutton(t1, text=tr("Transmit"), variable=self.tx_enable, command=self._tx_toggle)
        ck.pack(side="left")
        tip(ck, tr("Transmits in the chosen slot. Arms TX by itself and disarms it afterwards. Stops after 6 "
                   "transmissions without progress."))
        ttk.Button(t1, text=tr("Stop"), command=self.stop_tx).pack(side="right")
        ttk.Combobox(t1, textvariable=self.txslot, values=["1.", "2."], width=3,
                     state="readonly").pack(side="right", padx=(6, 12))
        ttk.Label(t1, text="Slot").pack(side="right", padx=(16, 0))

        self.clock_txt = tk.StringVar()
        cl = ttk.Label(qf, textvariable=self.clock_txt, foreground=theme.FG_DIM)
        cl.pack(side="right")
        tip(cl, tr("The slots follow the GPS of the P4. Without GPS time the PC clock counts, it then has to be "
                   "right within about 0.5 s."))
        self.qso_count = tk.StringVar()
        self.qso_last = tk.StringVar()
        cl = ttk.Label(qf, textvariable=self.qso_count, font=(theme.SANS, theme.SIZE, "bold"))
        cl.pack(side="left")
        tip(cl, tr("QSO log: {0}").format(QSO_LOG))
        self.qso_last_lbl = ttk.Label(qf, textvariable=self.qso_last, foreground=theme.FG_DIM)
        self.qso_last_lbl.pack(side="left", padx=(16, 0))
        self._qso_stats()
        self.station_changed()
        if self.p4rx is not None:
            self.p4rx.dig_period = MODES[self.mode.get()]["period"]
        self.tab.after(100, self._tick)

    # ---- settings ----
    def _load(self):
        try:
            with open(CFG_PATH) as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def _save(self):
        try:
            cfg = {"mode": self.mode.get(), "offset": float(self.offset.get()), "txslot": self.txslot.get(), "latency": float(self.latency.get()),
                   "autoseq": bool(self.autoseq.get()), "cq_only": bool(self.cq_only.get()),
                   "qrg": self.qrgs}
            with open(CFG_PATH, "w") as f:
                json.dump(cfg, f)
            self.eng.latency = cfg["latency"]
        except (OSError, ValueError):
            pass

    def station_changed(self):
        """Call sign or locator changed in the settings."""
        me, grid = self.app.station()
        self.me_txt.set(f"{me}  {grid}" if me else tr("Enter your call sign first (Settings, Station)"))
        self.me_lbl.config(foreground=theme.FG if me else theme.WARN)
        self._make_msgs()

    # ---- transmit tone: only the transmitter moves ----
    def set_tone(self, hz):
        """New TX tone (lowest tone, Hz above the receive dial), kept so that the signal lies inside the window."""
        off = self._tx_offset() if abs(self._tx_offset()) <= TX_HI else 0.0
        hz = min(max(hz, TX_LO), TX_HI - WIDTH[self.mode.get()]) - off
        self.offset.set(f"{min(max(hz, 100), 3500):.0f}")
        self._save()
        if self.fall is not None:
            self.fall.marks()

    def _tone_entered(self):
        try:
            self.set_tone(float(self.offset.get()) + self._tx_offset())
        except ValueError:
            self.offset.set("1500")

    def tone_on_air(self):
        """Where the own signal is heard, Hz above the dial of the receiver."""
        try:
            return float(self.offset.get()) + self._tx_offset()
        except ValueError:
            return 1500.0

    def on_air(self):
        return self.app.utc() < self.tx_until + 1.5

    def find_free(self):
        p = self.fall.p if self.fall is not None else None
        if p is None:
            self.status.set(tr("No spectrum yet: start decoding first"))
            return
        self.set_tone(free_spot(p, self.fall.SPAN / len(p), WIDTH[self.mode.get()]))
        self.status.set(tr("TX tone {0} Hz: the quietest place at the moment").format(self.offset.get()))

    # ---- receive ----
    def toggle(self):
        rxa = getattr(self.app, "rxaudio", None)
        if rxa is None:
            self.status.set(tr("no RX audio available"))
            return
        if not self.running:
            self._ensure_qrg()
            if self.p4rx is not None and not self.p4rx.active:
                self.p4rx.toggle()                       # start the receiver as well
                if not self.p4rx.active:
                    self.status.set(tr("RX not started: ") + (self.p4rx.status.get() or tr("connect to the P4 first")))
                    return
            rxa.taps.append(self.eng.feed)
            self.running = True
            self.btn.config(text=tr("■ Stop decoding"))
            self.status.set(tr("decoding (RX running, DIG)"))
        else:
            if self.eng.feed in rxa.taps:
                rxa.taps.remove(self.eng.feed)
            self.running = False
            self.btn.config(text=tr("▶ Start decoding"))
            self.status.set(tr("off"))

    def goto_ft8(self):
        """RX to the QRG of the selected mode, DIG with the 4 kHz filter (FT signals
        up to ~3.9 kHz audio; the 8 kHz audio stream ends at 4 kHz)."""
        if self.p4rx is None:
            return
        self.p4rx.last_filter["DIG"] = "4 kHz"
        self.p4rx.dig_period = MODES[self.mode.get()]["period"]
        self.p4rx.goto(self.qrgs[self.mode.get()], "DIG")

    def _ensure_qrg(self):
        """Starting the decoder: go to the mode's QRG unless the RX is already in DIG
        within the FT segment around it (keeps a manual fine tuning)."""
        if self.p4rx is None:
            return
        try:
            dl = float(self.p4rx.dl_khz.get())
        except ValueError:
            dl = None
        if self.p4rx.mode.get() == "DIG" and dl is not None and abs(dl - self.qrgs[self.mode.get()]) <= 5.0:
            self.p4rx.dig_period = MODES[self.mode.get()]["period"]
            return
        self.goto_ft8()

    def _mode_changed(self):
        """Mode chosen in the menu: jump to its QRG (like WSJT-X). Afterwards the RX
        can be tuned by hand as usual; the next mode change jumps again."""
        m = self.mode.get()
        self.qrg.set(f"{self.qrgs[m]:.3f}")
        self.last_slot = None
        self._save()
        self.goto_ft8()

    def _qrg_entered(self, go=True):
        try:
            v = float(self.qrg.get().replace(",", "."))
        except ValueError:
            self.qrg.set(f"{self.qrgs[self.mode.get()]:.3f}")
            return
        if not 10489500 <= v <= 10490000:
            self.status.set(tr("frequency outside 10489500–10490000 kHz"))
            self.qrg.set(f"{self.qrgs[self.mode.get()]:.3f}")
            return
        self.qrgs[self.mode.get()] = v
        self._save()
        if go:
            self.goto_ft8()

    def _qrg_from_rx(self):
        """Store the present RX dial as the QRG of this mode."""
        try:
            v = float(self.p4rx.dl_khz.get())
        except (AttributeError, ValueError):
            return
        self.qrg.set(f"{v:.3f}")
        self._qrg_entered(go=False)
        self.status.set(tr("{0}: {1:.3f} kHz stored").format(self.mode.get(), v))

    # ---- decode list (with the CQ-only filter of WSJT-X) ----
    def _visible(self, values, tags):
        if not self.cq_only.get() or "sep" in tags or "refused" in tags:
            return True
        return "cq" in tags or "me" in tags or "tx" in tags or "logged" in tags

    def _add_row(self, values, tags=()):
        self.rows.append((values, tags))
        del self.rows[:-1000]
        if self._visible(values, tags):
            self.tree.insert("", 0, values=values, tags=tags)
            for k in self.tree.get_children()[400:]:
                self.tree.delete(k)

    def _cq_changed(self):
        self._save()
        self.tree.delete(*self.tree.get_children())
        shown = [r for r in self.rows if self._visible(*r)][-400:]
        for values, tags in shown:
            self.tree.insert("", 0, values=values, tags=tags)

    def _known(self):
        """jt9 options: my call, the partner and how far the QSO is."""
        ok = lambda c: re.fullmatch(r"[A-Z0-9/]{3,11}", c)
        me, dx = self.call.get().upper().strip(), self.dx_call.get().upper().strip()
        if not ok(me):
            return ()
        opt, grid = ["-c", me], lambda v: v.get().upper().strip()[:4]
        if len(grid(self.grid)) == 4:
            opt += ["-G", grid(self.grid)]
        sel = self.txsel.get()
        if ok(dx) and dx != me and sel != 6:
            opt += ["-x", dx] + (["-g", grid(self.dx_grid)] if len(grid(self.dx_grid)) == 4 else []) + ["-Q", str(sel)]
        else:
            opt += ["-Q", "0"]
        return tuple(opt)

    def _decode_async(self, t0, mode, known=(), early=False):
        res = None
        try:
            period = MODES[mode]["period"]
            audio = self.eng.slot(t0, period, MODES[mode]["early"] if early else None)
            if audio is not None:
                res = self.eng.decode(audio, mode, t0, 2 if early else 3, known)
        finally:
            self.tab.after(0, lambda: self._decoded(t0, res, early))

    def _decoded(self, t0, res, early):
        if early:
            self.early_busy = None
        if res is not None:
            self._show(t0, res)
        elif not early:
            self.status.set(tr("slot incomplete (audio missing)"))

    early_slot = None                # last slot of the first pass
    early_busy = None                # slot whose first pass is running: the transmission waits for it
    shown = (None, ())               # (slot start, messages) in the list: the second pass adds only what is new

    def _show(self, t0, res):
        utc = time.strftime("%H%M%S", time.gmtime(t0))
        me = self.call.get().upper().strip()
        again = self.shown[0] == t0
        seen = set(self.shown[1]) if again else set()
        res = [r for r in res if r[3] not in seen]
        self.shown = (t0, seen | {r[3] for r in res})
        n = len(self.shown[1])
        if res or not again:
            self._add_row(("—" * 3, "", "", "", f"{utc}  " + (tr("{0} more").format(len(res)) if again else tr("{0} decodes").format(n))), ("sep",))
        for db, dt, hz, msg, doubt in sorted(res, key=lambda r: r[2], reverse=True):
            tags = ("me",) if me and me in msg.split() else ("cq",) if msg.startswith("CQ ") else ()
            self._add_row((utc, db, f"{dt:+.1f}", hz, msg + ("  ?" if doubt else "")), tags)
        self.status.set(tr("{0}: {1} decodes").format(utc, n))
        if self.autoseq.get():
            self._autoseq(res)

    @staticmethod
    def _row_slot(utc, period):
        """Slot parity (0 = 1st/even, 1 = 2nd/odd) of a decode line's UTC hhmmss.

        The time is the slot start; FT4 starts at x.5 s are shown truncated, hence
        the rounding. A day holds an even number of slots in both modes, so the
        parity equals the one of int(time.time() // period) used for sending."""
        sec = int(utc[0:2]) * 3600 + int(utc[2:4]) * 60 + int(utc[4:6])
        return int(round(sec / period)) % 2

    def _pick(self, _ev):
        sel = self.tree.selection()
        if not sel:
            return
        v = self.tree.item(sel[0], "values")
        if len(v) < 5 or not v[3]:
            return
        words = v[4].replace("?", "").split()
        me = self.call.get().upper().strip()
        if v[1] == "TX" or me and me in words[1:3] and words[0] != me:
            self.status.set(tr("This is your own transmission: choose a line of the other station"))
            return
        if words and words[0] == "CQ":
            words = [w for w in words[1:] if not (len(w) <= 3 and w.isalpha() and w != words[-1])]   # "CQ DX ..."
            call = words[0] if words else ""
            grid = words[1] if len(words) > 1 and re.fullmatch(r"[A-R]{2}\d{2}", words[1]) else ""
            nxt = 1
        else:
            call = words[1] if len(words) > 1 and words[0] == me else words[0] if words else ""
            grid = next((w for w in words if re.fullmatch(r"[A-R]{2}\d{2}", w)), "")
            last = words[-1] if words and words[0] == me else ""
            nxt = 5 if last in ("RR73", "RRR", "73") else 4 if re.fullmatch(r"R[+-]\d{2}", last) else \
                3 if re.fullmatch(r"[+-]\d{2}", last) else 2
            grid = "" if grid == "RR73" else grid
        call = call.strip("<>")
        if call == "...":
            old = self.dx_call.get().upper().strip()
            if not compound(old):
                self.status.set(tr("Call sign not transmitted (<...>): please enter it as “DX station”"))
                return
            call, grid = old, self.dx_grid.get()
        self.dx_call.set(call)
        self.dx_grid.set(grid)
        self._heard(v[3])
        self._make_msgs(snr=int(v[1]))
        self.txsel.set(nxt)
        # answer in the other slot than the one the picked line was received in
        self.txslot.set("2." if self._row_slot(v[0], MODES[self.mode.get()]["period"]) == 0 else "1.")
        self.tx_count = 0

    # ---- Auto-Seq (like WSJT-X): pick the next message from the answer to me ----
    def _autoseq(self, res):
        me = self.call.get().upper().strip()
        if not me:
            return
        dx = self.dx_call.get().upper().strip()
        cur = self.txsel.get()
        for db, _dt, hz, msg, doubt in res:
            w = msg.upper().split()
            if len(w) < 2 or w[0].strip("<>") != me:
                continue
            frm = w[1].strip("<>")
            if frm == "..." and compound(dx) and cur != 6:   # jt9 does not know the hash of my partner's long call
                frm = dx
            last = w[2] if len(w) > 2 else ""
            if doubt and (dx != frm or last in ("RR73", "RRR", "73")):
                continue                                     # no QSO begins or ends on a guess
            # calling CQ (Tx6): the first station that answers becomes the QSO partner
            if dx != frm:
                if cur != 6 or last == "RR73" or not (re.fullmatch(r"[A-R]{2}\d{2}", last) or re.fullmatch(r"[+-]\d{2}", last)):
                    continue
                self.dx_call.set(frm)
                self.dx_grid.set(last if re.fullmatch(r"[A-R]{2}\d{2}", last) else "")
                dx = frm
            self._heard(hz)
            nxt = None
            m = re.fullmatch(r"R?([+-]\d{2})", last)
            if m:
                self.rep_rcvd = m.group(1)
            if last in ("RR73", "RRR"):                     # before the locator test: RR73 is a valid locator!
                nxt = 5                                      # they confirmed: 73
            elif last == "73":
                self.tx_enable.set(False)                    # QSO complete
                self.status.set(tr("QSO with {0} complete (73 received)").format(dx))
                self._log_qso(dx)
                return
            elif re.fullmatch(r"[A-R]{2}\d{2}", last):
                self.dx_grid.set(last)
                nxt = 2                                      # they sent their locator: my report
            elif re.fullmatch(r"[+-]\d{2}", last):
                nxt = 3                                      # their report: R + my report
            elif re.fullmatch(r"R[+-]\d{2}", last):
                nxt = 4                                      # R + report: RR73
            if nxt is not None:
                self._make_msgs(snr=db)
                if nxt != cur:
                    self.txsel.set(nxt)
                    self.tx_count = 0
                    self.status.set(f"Auto-Seq: {dx} -> Tx{nxt}")
                return

    def _heard(self, hz):
        """Mark the other station in the waterfall."""
        try:
            self.dx_hz = float(hz)
        except (TypeError, ValueError):
            self.dx_hz = None
        if self.fall is not None:
            self.fall.marks()

    pend = None                      # (message number, partner, time) of a transmission not yet confirmed
    logged_qso = None                # (partner, mode, time) of the last logged QSO

    def _log_qso(self, dx):
        now, last = time.monotonic(), self.logged_qso
        if not dx or last and last[:2] == (dx, self.mode.get()) and now - last[2] < 1800:
            return                                           # their 73 repeated: logged already
        self.logged_qso = (dx, self.mode.get(), now)
        book = getattr(self.app, "p4log", None)
        if book is not None:
            try:
                f0 = float(self.offset.get())
            except ValueError:
                f0 = 1500.0
            book.add_ft(dx, self.mode.get(), self.dx_grid.get().strip(), self.rep_sent, self.rep_rcvd,
                        self.call.get().strip(), self.grid.get().strip(), f0)
        utc = time.strftime('%Y-%m-%d %H:%M', time.gmtime(self.app.utc()))
        try:
            with open(QSO_LOG, "a") as f:
                f.write(f"{utc} UTC {self.mode.get()} {dx} {self.dx_grid.get()} {self.call.get()}\n")
        except OSError as e:
            self.status.set(tr("QSO NOT logged: {0}").format(e))
            self.qso_last.set(tr("⚠ QSO with {0} not logged ({1})").format(dx, e.strerror))
            self.qso_last_lbl.config(foreground=theme.ERR)
            return
        # confirmation: a marked row in the list, the counter and a highlighted "last QSO" line
        self._add_row((utc[11:].replace(":", "") + "00", "", "", "",
                       tr("✔ QSO logged: {0} {1} ({2})").format(dx, self.dx_grid.get(), self.mode.get())), ("logged",))
        self.status.set(tr("QSO with {0} logged").format(dx))
        self._qso_stats()
        self.qso_last_lbl.config(foreground=theme.ACCENT)
        self.tab.after(30000, lambda: self.qso_last_lbl.config(foreground=theme.FG_DIM))

    def _qso_stats(self):
        """Counter (today / total) and the last QSO from the log file."""
        try:
            with open(QSO_LOG) as f:
                lines = [l.split() for l in f if l.strip()]
        except OSError:
            lines = []
        today = time.strftime("%Y-%m-%d", time.gmtime(self.app.utc()))
        n_today = sum(1 for l in lines if l and l[0] == today)
        self.qso_count.set(tr("QSOs: {0} today · {1} total").format(n_today, len(lines)))
        if lines and len(lines[-1]) >= 5:
            l = lines[-1]
            grid = l[5] if len(l) > 5 and re.fullmatch(r"[A-R]{2}\d{2}", l[5]) else ""
            self.qso_last.set(tr("Last QSO: {0} {1} · {2} {3} UTC · {4}").format(l[4], grid, l[0], l[1], l[3]))
        else:
            self.qso_last.set(tr("Last QSO: –"))

    def clear(self):
        """Empty the decode list (like "Erase" in WSJT-X); the QSO log is kept."""
        self.rows.clear()
        self.tree.delete(*self.tree.get_children())

    rep_sent = rep_rcvd = ""         # reports of the running QSO, for the log

    def _make_msgs(self, snr=None):
        me, grid = self.call.get().upper().strip(), self.grid.get().upper().strip()[:4]
        dx = self.dx_call.get().upper().strip()
        rep = f"{snr:+03d}" if snr is not None else "-10"
        self.rep_sent = rep
        dx = f"<{dx}>" if compound(dx) else dx
        texts = [f"{dx} {me} {grid}", f"{dx} {me} {rep}", f"{dx} {me} R{rep}", f"{dx} {me} RR73",
                 f"{dx} {me} 73", f"CQ {me} {grid}"]
        for var, t in zip(self.msgs, texts):
            var.set(t.strip())

    # ---- transmit ----
    def _tx_toggle(self):
        """The check box: without a call sign or a transmitter that answers nothing is armed."""
        self.tx_count = 0
        if not self.tx_enable.get():
            return
        if not self.app.station()[0]:
            self.tx_enable.set(False)
            self.status.set(tr("Enter your call sign first (Settings, Station)"))
        elif not self.app.worker.is_connected():
            self.tx_enable.set(False)
            self.status.set(tr("not connected to the P4"))
        elif not self.app._tx_ready():
            self.tx_enable.set(False)

    def _enable_changed(self):
        """Transmitting on arms TX, off disarms it again (after the transmission that is still running)."""
        app = self.app
        if self.tx_enable.get():
            self.release = False
            if app.worker.is_connected() and app.station()[0] and not app._sx_missing:
                if self.armed is None:
                    self.mine = not app.tx_enabled_var.get()        # armed by hand before: stays armed afterwards
                if not app.tx_enabled_var.get():
                    app._set_tx_armed(True)
                self.armed = time.monotonic()
        elif self.armed is not None:
            self.release = True

    def _arming(self):
        """Every tick: disarm when it is over; stop when TX was switched off elsewhere."""
        app = self.app
        if self.release and app.utc() > self.tx_until and not app._rf:
            self.release, self.armed = False, None
            if self.mine and app.tx_enabled_var.get() and app.worker.is_connected():
                app._disarm_if_idle()
        elif self.tx_enable.get() and self.armed is not None and time.monotonic() - self.armed > 3 and not app.tx_enabled_var.get():
            self.armed = None
            self.tx_enable.set(False)
            self.status.set(tr("Stopped: TX was disarmed"))

    def stop_tx(self):
        """End at once, also a transmission that is on the air."""
        self.tx_enable.set(False)
        was, self.release, self.armed, self.tx_until = self.armed is not None, False, None, 0.0
        try:
            if self.app.worker.is_connected():
                if was and self.app.tx_enabled_var.get():
                    self.app._set_tx_armed(False)
                self.app.worker.send_line("lrtx stop")
        except Exception:
            pass

    def _send_now(self):
        msg = self.msgs[self.txsel.get() - 1].get().strip()
        mode = self.mode.get()
        tones = ft4_tones(msg) if mode == "FT4" else ft8_tones(msg)
        if not tones:
            self.status.set(tr("{0}: text cannot be encoded: {1}").format(mode, msg))
            self.tx_enable.set(False)
            return
        try:
            f0 = float(self.offset.get())
        except ValueError:
            f0 = 1500.0
        if not self.app.worker.is_connected():
            self.status.set(tr("not connected to the P4"))
            self.tx_enable.set(False)
            return
        if not self.app.station()[0]:
            self.tx_enable.set(False)
            self._refused(tr("Enter your call sign first (Settings, Station)"))
            return
        off = self._tx_offset()                              # a TX offset in the main window shifts the tone
        if not TX_LO <= off + f0 <= TX_HI:                   # nobody would find the signal in their window
            self.tx_enable.set(False)
            self._refused(tr("the signal would lie {0:+.0f} Hz from the receive dial, outside the window: press “TX = RX” in the "
                             "main window").format(off + f0))
            return
        cmd = "ft4" if mode == "FT4" else "ft8"
        self.app.worker.send_line(f"lrft {cmd} {f0:.1f} {tones}")
        self.app._log(f"lrft {cmd} {f0:.1f} ({msg})", "send")
        if self.p4rx is not None:
            self.p4rx.own.ft_start(f0, cmd == "ft4")
        self.tx_until = self.app.utc() + (5.2 if cmd == "ft4" else 13.0)
        self.pend = (self.txsel.get(), self.dx_call.get().upper().strip(), time.monotonic())   # counts once the P4 confirms
        utc = time.strftime("%H%M%S", time.gmtime(self.app.utc()))
        self._add_row((utc, "TX", "", int(off + f0), msg), ("tx",))
        self.tx_count += 1
        if self.tx_count >= 6:
            self.tx_enable.set(False)
            self.status.set(tr("stopped automatically after 6 transmissions"))

    def _tx_offset(self):
        """TX dial minus RX dial in Hz; 0 without a receiver."""
        try:
            return self.app.tx_downlink_hz() - float(self.p4rx.dl_khz.get()) * 1000
        except (AttributeError, ValueError):
            return 0.0

    def _refused(self, why):
        self.status.set(tr("NOT sent: ") + why)
        self._add_row((time.strftime("%H%M%S", time.gmtime(self.app.utc())), "", "", "", tr("✘ NOT sent: ") + why), ("refused",))

    def handle_line(self, line):
        """Answer of the P4 to 'lrft': only a confirmed 73 ends and logs the QSO."""
        if self.pend is None or not line.startswith(("OK lrft", "ERR")):
            return
        sel, dx, t = self.pend
        self.pend = None
        if time.monotonic() - t > 3:
            return
        if line.startswith("ERR"):
            self.tx_until = 0.0
            self.tx_enable.set(False)
            self._refused(tr("no GPS reception") if "GPS gate" in line else line[4:].strip(" :\r\n"))
        elif sel == 5:                                       # 73 is sent once
            self.tx_enable.set(False)
            self.status.set(tr("73 sent, QSO with {0} finished").format(dx))
            self._log_qso(dx)

    def _tick(self):
        try:
            self._tick_work()
        except Exception as e:                               # e.g. link lost while sending: keep the decoder alive
            self.tx_enable.set(False)
            self.status.set(tr("Error: {0}").format(e))
        finally:
            self.tab.after(100, self._tick)

    ticks = 0

    def _tick_work(self):
        mode = self.mode.get()
        period = MODES[mode]["period"]
        t, off = self.app.utc(), self.app.utc_off
        self.clock_txt.set(tr("Time: PC clock") if off is None else tr("Time: GPS (PC is {0:.2f} s {1})").format(abs(off), tr('behind') if off > 0 else tr('ahead')))
        self._arming()
        self.ticks = (self.ticks + 1) % 3
        if self.ticks == 0 and self.fall is not None and self.fall.c.winfo_viewable():
            self.fall.update(self.p4rx)
            self.fall.marks()
        slot = int(t // period)
        into = t - slot * period
        mine = (slot % 2 == 0) == (self.txslot.get() == "1.")
        # first pass before the slot ends, so that the answer goes out in the very next one (not in my own TX slots)
        if self.running and into > MODES[mode]["early"] + self.eng.latency + 0.05 and self.early_slot != slot:
            self.early_slot = slot
            if not (mine and self.tx_enable.get()):
                self.early_busy = slot
                threading.Thread(target=self._decode_async, args=(slot * period, mode, self._known(), True), daemon=True).start()
        # second pass once the slot is complete (plus latency margin)
        if self.running and into > 0.5 + self.eng.latency and self.last_slot != slot - 1:
            self.last_slot = slot - 1
            threading.Thread(target=self._decode_async, args=((slot - 1) * period, mode, self._known()), daemon=True).start()
        # transmit 0.4 s into my slot, later if the first pass is still running
        waiting = self.early_busy == slot - 1 and into < TX_LATEST - 0.2
        if self.tx_enable.get() and mine and 0.4 <= into < TX_LATEST and not waiting and self.sent_slot != slot:
            self.sent_slot = slot
            self._send_now()
