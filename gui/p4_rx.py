"""QO-100 receiver panel (main window) for the P4 with the Core2021-HF (LR2021).

The P4 streams the LNB IF as I/Q (IQ16, 125000 pairs/s) over UDP to port 7302
(p4_tx/main/rx.c). Here: receive, waterfall with zoom and panning, SSB/CW
demodulation with adjustable filters to 8 kHz audio for RxAudioPlayer. numpy only.

Frequencies: the user works in downlink kHz (10489.xxx MHz). IF = downlink -
LNB LO (Bullseye: 9750 MHz + measured correction). The LR2021 is tuned to a
centre; the dial may be up to +-50 kHz away from it, otherwise it is retuned.
"""
import json
import os
import socket
import struct
import threading
import time
import warnings
import tkinter as tk
from i18n import tr
import osdep
import theme
from tkinter import ttk

from gui_widgets import EditEntry, scale, segments, tip, update_cfg

import numpy as np

try:
    from PIL import Image, ImageTk       # optional: hands pictures to Tk about eight times faster
except ImportError:
    Image = ImageTk = None

UDP_PORT = 7302
HDR = struct.Struct("<4sIQIIHH4x")
FS = 125000                  # default; the stream header carries the real rate (125k or 250k)
FS1 = 25000                  # demodulator / narrow-zoom rate
AUDIO_FS = 8000
SPEC_N = 16384               # waterfall FFT: 7.6 Hz bins at 125 kS/s, 131 ms window
SPEC_HOP = SPEC_N // 2       # 50 % overlap: ~15 rows/s
WF_W = 1024                  # waterfall size in pixels at start; it follows the window
WF_H = 220
HIST_ROWS = 600              # spectra kept (~40 s); a higher waterfall draws each row twice
SPEC_PX = 60                 # spectrum trace height
def half_span(fs):
    return 0.4 * fs          # usable part around the LR2021 centre (filter roll-off at the edges)

# Filter presets: name -> (low, high) audio Hz for SSB, (width, 0) for CW.
SSB_FILTERS = {tr("1.8 kHz"): (400, 2200), tr("2.4 kHz"): (300, 2700), tr("2.7 kHz"): (200, 2900),
               tr("3.0 kHz"): (100, 3100)}
DIG_FILTERS = {tr("3.0 kHz"): (100, 3000), tr("2.8 kHz"): (200, 3000), "4 kHz": (50, 3900)}
CW_FILTERS = {"50 Hz": (50, 0), "100 Hz": (100, 0), "250 Hz": (250, 0), "500 Hz": (500, 0),
              "1 kHz": (1000, 0)}


def lowpass(ntaps, cutoff, fs, window=None):
    n = np.arange(ntaps) - (ntaps - 1) / 2
    w = np.blackman(ntaps) if window is None else window
    h = np.sinc(2 * cutoff / fs * n) * w
    return (h / h.sum()).astype(np.float32)


class FftFilter:
    """Complex band-pass [lo, hi] Hz at 25 kS/s, overlap-save, 2049 Kaiser taps
    (transition about 50 Hz, delay 41 ms + 82 ms block)."""
    M = 2049
    N = 4096

    def __init__(self):
        self.L = self.N - self.M + 1
        self.buf = np.zeros(self.M - 1, np.complex64)
        self.inq = np.zeros(0, np.complex64)
        self.set_band(200, 2900)

    def set_band(self, lo, hi):
        lo, hi = float(min(lo, hi)), float(max(lo, hi))
        half = max((hi - lo) / 2, 10.0)
        centre = (lo + hi) / 2
        h = lowpass(self.M, half, FS1, np.kaiser(self.M, 8.0)).astype(np.complex128)
        n = np.arange(self.M)
        h = h * np.exp(2j * np.pi * centre / FS1 * n)
        self.H = np.fft.fft(h, self.N).astype(np.complex64)
        self.band = (lo, hi)

    def process(self, x):
        self.inq = np.concatenate((self.inq, x))
        out = []
        while len(self.inq) >= self.L:
            seg = np.concatenate((self.buf, self.inq[:self.L]))
            y = np.fft.ifft(np.fft.fft(seg) * self.H)[self.M - 1:]
            out.append(y.astype(np.complex64))
            self.buf = seg[-(self.M - 1):]
            self.inq = self.inq[self.L:]
        return np.concatenate(out) if out else np.zeros(0, np.complex64)


def _lsa_table():
    """exp(E1(v)/2) of the log-spectral amplitude gain, over log2(v) = -14 ... 4 in steps of 1/8."""
    out = []
    for i in range(145):
        v = 2.0 ** (i / 8 - 14)
        if v < 1:                                          # series
            e, t = -0.5772156649 - np.log(v), -1.0
            for k in range(1, 30):
                t *= -v / k
                e += t / k
        else:                                              # continued fraction
            f = 0.0
            for k in range(60, 0, -1):
                f = k / (1 + k / (v + f))
            e = np.exp(-v) / (v + f)
        out.append(np.exp(e / 2))
    return np.array(out, np.float32)


class SpectralNR:
    """Noise reduction on 8 kHz audio for weak speech: 256-point STFT (sqrt-Hann, 75 % overlap), unbiased MMSE
    estimate of the noise with the speech presence probability (Gerkmann/Hendriks 2012), log-spectral amplitude
    gain (Ephraim/Malah 1985) with a decision-directed prior SNR. Unlike the over-subtraction used before it keeps
    speech that only just rises above the noise: at 0..6 dB SNR it is better understood than without NR (ESTOI,
    tests/rx_dsp/nr_speech.py). level 0..1: noise 8 ... 20 dB down. Delay 32 ms.
    Same algorithm as nr_push in p4_tx/main/rx_dsp.c."""
    N = 256
    H = 64
    INIT = 8                   # frames averaged for the first noise estimate
    XI_H1 = 10 ** 1.5          # SNR assumed for "speech present" (15 dB)
    XI_MIN = 10 ** -1.7
    DD = 0.97                  # weight of the previous frame in the prior SNR
    AL = 0.894                 # smoothing of the noise per frame (8 ms), 0.8 per 16 ms

    def __init__(self):
        self.win = np.sqrt(0.5 - 0.5 * np.cos(2 * np.pi * np.arange(self.N) / self.N)).astype(np.float32)
        self.scale = self.H / (self.N / 2)                 # sum of the shifted squared windows
        self.lsa = _lsa_table()
        self.level = 0.5
        self.reset()

    def reset(self):
        self.inq = np.zeros(self.N - self.H, np.float32)
        self.ola = np.zeros(self.N, np.float32)
        self.noise, self.n_init = None, 0

    def _gain(self, P):
        if self.noise is None or self.n_init < self.INIT:
            if P.sum() < len(P) * 1e-10:                   # silence (start, retune gap) tells nothing
                return 0.0
            if self.noise is None:
                self.noise, self.prev, self.pbar = np.zeros_like(P), np.zeros_like(P), np.full_like(P, 0.5)
            self.n_init += 1
            self.noise += (P - self.noise) / self.n_init
        k = self.XI_H1 / (1 + self.XI_H1)
        p = 1 / (1 + (1 + self.XI_H1) * np.exp(-np.minimum(P / self.noise * k, 80)))
        self.pbar = 0.9 * self.pbar + 0.1 * p
        p = np.where(self.pbar > 0.99, np.minimum(p, 0.99), p)            # never stuck after a jump of the level
        self.noise = np.maximum(self.AL * self.noise + (1 - self.AL) * (p * self.noise + (1 - p) * P), 1e-12)
        g = np.minimum(P / self.noise, 1e3)
        xi = np.maximum(self.DD * self.prev / self.noise + (1 - self.DD) * np.maximum(g - 1, 0), self.XI_MIN)
        xi = 0.5 * xi + 0.25 * (np.r_[xi[0], xi[:-1]] + np.r_[xi[1:], xi[-1]])
        w = xi / (1 + xi)
        i = np.clip((np.log2(np.maximum(w * g, 1e-9)) + 14) * 8 + 0.5, 0, 144).astype(np.int32)
        G = np.minimum(w * self.lsa[i], 1)
        self.prev = G * G * P
        return np.maximum(G, 10 ** (-(8 + 12 * self.level) / 20))

    def process(self, a):
        self.inq = np.concatenate((self.inq, a))
        out = []
        while len(self.inq) >= self.N:
            X = np.fft.rfft(self.inq[:self.N] * self.win)
            self.inq = self.inq[self.H:]
            G = self._gain(X.real ** 2 + X.imag ** 2 + 1e-12)
            self.ola += (np.fft.irfft(X * G, self.N) * self.win * self.scale).astype(np.float32)
            out.append(self.ola[:self.H].copy())
            self.ola = np.concatenate((self.ola[self.H:], np.zeros(self.H, np.float32)))
        return np.concatenate(out) if out else np.zeros(0, np.float32)


class CwNR(SpectralNR):
    """Noise reduction for CW: finds the tones in the passband (presence over ~1 s) and follows their keying; the
    rest and the pauses go 8 ... 20 dB down. The speech variant takes weak keying for noise and costs readability; this
    one keeps it (tests/rx_dsp/cw.py). What helps weak CW is the narrow filter. Same as nr_cw_gain in rx_dsp.c."""
    N = 512

    def _gain(self, P):
        if self.noise is None or self.n_init < self.INIT:
            if P.sum() < len(P) * 1e-10:
                return 0.0
            if self.noise is None:
                self.noise, self.pbar, self.long = np.zeros_like(P), np.full_like(P, 0.5), np.ones_like(P)
            self.n_init += 1
            self.noise += (P - self.noise) / self.n_init
        k = self.XI_H1 / (1 + self.XI_H1)
        p = 1 / (1 + (1 + self.XI_H1) * np.exp(-np.minimum(P / self.noise * k, 80)))
        self.pbar = 0.9 * self.pbar + 0.1 * p
        p = np.where(self.pbar > 0.99, np.minimum(p, 0.99), p)
        self.noise = np.maximum(self.AL * self.noise + (1 - self.AL) * (p * self.noise + (1 - p) * P), 1e-12)

        def lobe(x):                                       # main lobe of a tone: three bins
            return x + 0.5 * (np.r_[0, x[:-1]] + np.r_[x[1:], 0])
        r = lobe(P) / lobe(self.noise)
        self.long = 0.992 * self.long + 0.008 * np.minimum(r, 30)          # 1 s; noise alone: 1
        m = np.clip((self.long - 1.35) / 1.5, 0, 1)
        m = np.maximum(m, np.maximum(np.r_[m[1:], 0], np.r_[0, m[:-1]]))
        f = 10 ** (-(8 + 12 * self.level) / 20)
        return f + (1 - f) * m / (1 + np.exp(-1.2 * (np.minimum(r, 60) - 2)))


class Demod:
    """Mix (dial - shift) to 0 Hz, decimate 125k -> 25k, band-pass, real part,
    AGC, resample to 8 kHz. USB: band (lo, hi); LSB: (-hi, -lo); CW: the dial is
    mixed to +pitch and the band is pitch +- width/2."""

    def __init__(self, fs=FS):
        self.set_fs(fs)
        self.filt = FftFilter()
        self.nr = self.nr_ssb = SpectralNR()
        self.nr_cw = CwNR()
        self.nr_on = False
        self.agc_target = 0.5
        self.af_gain = 1.0
        self.digital = False        # DIG: linear audio for FT8 etc. (slow gain, no limiter, no NR)
        self.dig_target = 0.1       # DIG: RMS -20 dBFS, headroom for many signals
        self.reset()

    def set_fs(self, fs):
        self.fs = fs
        self.dec1 = int(fs // FS1)
        self.h1 = lowpass(63 * self.dec1 // 5 * 2 + 1 if self.dec1 > 5 else 63, 9000, fs)
        self.reset()

    def reset(self):
        self.restart()
        self.agc = 1e-4
        self.hang = 0
        self.fade = 0
        self.dig_rms = 0.0

    def restart(self, fade_s=0.0):
        """New stream session: clear the filter states. With fade_s the AGC keeps
        its level and the audio fades in (after a TX pause), no noise burst."""
        self.ph = 0.0
        self.z1 = np.zeros(len(self.h1) - 1, np.complex64)
        self.d1 = 0
        self.rs_pos = 0.0
        self.rs_tail = np.zeros(1, np.float32)
        self.fade_len = max(1, int(fade_s * AUDIO_FS))
        self.fade = self.fade_len if fade_s else 0

    def set_cw(self, cw):
        """Noise reduction for keyed tones instead of speech."""
        n = self.nr_cw if cw else self.nr_ssb
        if n is not self.nr:
            n.reset()
            n.level, self.nr = self.nr.level, n

    def _digital_out(self, res):
        """Linear audio for the decoders: gain follows the RMS with ~3 s, only a
        sudden overload (>4x) pulls it down at once; no limiter, hard clip only."""
        out = np.empty_like(res)
        for i in range(0, len(res), 64):
            blk = res[i:i + 64]
            r = float(np.sqrt(np.mean(blk * blk))) + 1e-9
            if self.dig_rms <= 0:
                self.dig_rms = r
            elif r > 4 * self.dig_rms:
                self.dig_rms = r / 2
            else:
                self.dig_rms += (r - self.dig_rms) * 0.0027      # 8 ms blocks, tau ~3 s
            out[i:i + 64] = blk * (self.dig_target / self.dig_rms)
        if self.fade > 0:
            k = min(len(out), self.fade)
            done = self.fade_len - self.fade
            out[:k] *= (np.arange(done, done + k, dtype=np.float32) / self.fade_len) ** 2
            self.fade -= k
        return np.clip(out * 32767, -32767, 32767).astype("<i2").tobytes()

    def process(self, x, offset_hz, offset_end=None):
        """offset_end: glide linearly from offset_hz to offset_end over this block
        (phase continuous): beacon-lock corrections without frequency steps."""
        n = len(x)
        if offset_end is None or offset_end == offset_hz:
            t = self.ph + np.arange(n) * (-offset_hz / self.fs)
            self.ph = (t[-1] + (-offset_hz / self.fs)) % 1.0
        else:
            f = offset_hz + (offset_end - offset_hz) * (np.arange(n) + 1) / n
            t = self.ph + np.concatenate(([0.0], np.cumsum(-f[:-1] / self.fs)))
            self.ph = (t[-1] - f[-1] / self.fs) % 1.0
        x = x * np.exp(2j * np.pi * t).astype(np.complex64)
        y = np.convolve(np.concatenate((self.z1, x)), self.h1, mode="valid")
        self.z1 = np.concatenate((self.z1, x))[-(len(self.h1) - 1):]
        y = y[(-self.d1) % self.dec1::self.dec1]
        self.d1 = (self.d1 + n) % self.dec1
        a = self.filt.process(y).real.astype(np.float32)
        if not len(a):
            return b""
        # 25000 -> 8000 (linear interpolation on the band-limited signal)
        buf = np.concatenate((self.rs_tail, a))
        step = FS1 / AUDIO_FS
        pos = np.arange(self.rs_pos, len(buf) - 1, step)
        res = np.interp(pos, np.arange(len(buf)), buf).astype(np.float32)
        self.rs_pos = (pos[-1] + step - (len(buf) - 1)) if len(pos) else self.rs_pos - (len(buf) - 1)
        self.rs_tail = buf[-1:]
        if self.nr_on and not self.digital:
            res = self.nr.process(res)
        if not len(res):
            return b""
        if self.digital:
            return self._digital_out(res)
        # AGC on 8 ms blocks: instant attack, 0.4 s hang, then ~10 dB/s decay
        out = np.empty_like(res)
        for i in range(0, len(res), 64):
            blk = res[i:i + 64]
            pk = float(np.max(np.abs(blk)))
            if pk > self.agc:
                self.agc, self.hang = pk, 50
            elif self.hang > 0:
                self.hang -= 1
            else:
                self.agc = max(self.agc * 0.985, 1e-7)
            out[i:i + 64] = blk * (self.agc_target / self.agc)
        out = np.tanh(out * self.af_gain) * 0.95       # soft limiter instead of hard clipping
        if self.fade > 0:                              # fade in after a TX pause
            k = min(len(out), self.fade)
            done = self.fade_len - self.fade
            out[:k] *= (np.arange(done, done + k, dtype=np.float32) / self.fade_len) ** 2
            self.fade -= k
        return np.clip(out * 32767, -32767, 32767).astype("<i2").tobytes()


class P4Receiver:
    """UDP thread: packets -> demod -> audio sink, plus a spectrum history.

    The history holds the last HIST_ROWS spectra of the whole stream at SPEC_N
    points (7.6 Hz bins), each with the LR2021 centre it was taken at. The
    display cuts any span out of it, so zooming and panning redraw at once."""

    def __init__(self, audio_sink):
        self.audio_sink = audio_sink
        self.fs = FS
        self.demod = Demod(FS)
        self.lock = threading.Lock()
        self.centre_if = 739550000
        self.dial_if = 739500000
        self.dial_cur = float(self.dial_if)   # what the demodulator uses; glides to dial_if
        self.glide = False                    # True: the next dial change comes from the beacon lock
        self.glide_rate = 20.0                # Hz/s
        self.mode = "USB"
        self.pitch = 700
        self.nb_on = False
        self.nb_thr = 8.0                 # blank where |x| > thr x running median magnitude
        self.nb_ref = 0.0
        self.nb_blanked = 0
        self.level_db = -40.0             # received power, dB re full scale
        self.running = False
        self.thread = None
        self.sock = None
        self.packets = 0
        self.lost = 0
        self.last_seq = None
        self.last_rx = 0.0
        self.rows_total = 0               # spectrum rows ever made
        self.rows_mark = 0                # rows_total at the last stream (re)start
        self.resumes = 0
        self.rate_pairs = 0.0
        self.hist = []                    # [(centre_if, fs, float16 row normalised to its median)]
        self.new_rows = 0
        self.win = np.blackman(SPEC_N).astype(np.float32)
        self._sbuf = np.zeros(0, np.complex64)

    def start(self):
        if self.running:
            return
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        osdep.receive_buffer(self.sock, 4 << 20)
        try:
            self.sock.bind(("", UDP_PORT))
        except OSError:
            self.sock.close()
            self.sock = None
            raise
        self.sock.settimeout(0.5)
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False
        if self.thread:
            self.thread.join(timeout=1.5)
        if self.sock:
            self.sock.close()
        self.thread = self.sock = None

    def set_band(self, mode, lo, hi):
        """Audio filter. SSB: lo/hi in Hz; CW: lo = width, hi ignored."""
        self.demod.set_cw(mode == "CW")
        if mode == "CW":
            p = self.pitch
            self.demod.filt.set_band(p - lo / 2, p + lo / 2)
        elif mode == "LSB":
            self.demod.filt.set_band(-hi, -lo)
        elif mode == "DIG":
            self.demod.filt.set_band(lo, hi)
        else:
            self.demod.filt.set_band(lo, hi)

    def _loop(self):
        t_rate, n_rate = time.monotonic(), 0
        batch = []
        batch_freq = None
        while self.running:
            try:
                pkt, _ = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            if len(pkt) < HDR.size:
                continue                       # "LRHI" warm-up datagram
            magic, seq, _fp, rate, freq, flags, n = HDR.unpack_from(pkt)
            if magic != b"LRIQ":
                continue
            if flags & 1:
                self.rows_mark = self.rows_total             # older rows predate a TX pause
                if self.last_rx and time.monotonic() - self.last_rx < 30:
                    self.demod.restart(fade_s=0.25)   # resumed after TX (or a gap): soft
                    self.resumes += 1
                else:
                    self.demod.reset()
                self.last_seq = None
            if self.last_seq is not None and seq != self.last_seq + 1:
                self.lost += (seq - self.last_seq - 1) & 0xFFFFFFFF
            self.last_seq = seq
            self.packets += 1
            self.last_rx = time.monotonic()
            if rate and rate != self.fs and rate % FS1 == 0:
                self.fs = rate
                self.demod.set_fs(rate)
                self._sbuf = np.zeros(0, np.complex64)
                batch = []
            if freq and freq != batch_freq and batch:
                self._process(b"".join(batch), batch_freq)   # never mix two centres in one block
                batch = []
            batch_freq = freq or batch_freq
            batch.append(pkt[HDR.size:HDR.size + n])
            n_rate += n // 4
            if len(batch) >= 8:
                self._process(b"".join(batch), batch_freq)
                batch = []
            now = time.monotonic()
            if now - t_rate >= 1.0:
                self.rate_pairs = n_rate / (now - t_rate)
                t_rate, n_rate = now, 0

    def _process(self, raw, centre):
        iq = np.frombuffer(raw, dtype="<i2").astype(np.float32).reshape(-1, 2)
        x = ((iq[:, 0] + 1j * iq[:, 1]) / 32768.0).astype(np.complex64)
        self.level_db = 0.9 * self.level_db + np.log10(float(np.mean(x.real ** 2 + x.imag ** 2)) + 1e-12)   # 10 lg, smoothed
        if self.nb_on and self.mode != "DIG":
            x = self._blank(x)
        with self.lock:
            if centre:
                self.centre_if = centre
            centre, dial, mode = self.centre_if, self.dial_if, self.mode
            d0 = self.dial_cur
            diff = dial - d0
            if not self.glide or abs(diff) > 500:
                d1 = d0 = float(dial)                        # tuning: jump
            else:                                            # beacon lock: glide, no steps
                lim = self.glide_rate * len(x) / self.fs
                d1 = d0 + max(-lim, min(lim, diff))
            self.dial_cur = d1
            if d1 == dial:
                self.glide = False
        off = d0 - centre
        if abs(off) <= half_span(self.fs) + 10000:
            p = self.pitch if mode == "CW" else 0              # CW: the dial is heard as the pitch tone
            audio = self.demod.process(x, off - p, d1 - centre - p)
            if self.audio_sink and audio:
                self.audio_sink(audio)
        self._spectrum(x, centre)

    def _blank(self, x):
        """Noise blanker on the 125 kS/s I/Q: zero short impulses (+-3 samples)."""
        m = np.abs(x)
        med = float(np.median(m))
        self.nb_ref = med if not self.nb_ref else 0.9 * self.nb_ref + 0.1 * med
        hit = m > self.nb_thr * self.nb_ref
        if not hit.any():
            return x
        hit = np.convolve(hit.astype(np.int8), np.ones(7, np.int8), mode="same") > 0
        self.nb_blanked += int(hit.sum())
        x = x.copy()
        x[hit] = 0
        return x

    def _spectrum(self, x, centre):
        self._sbuf = np.concatenate((self._sbuf, x))
        while len(self._sbuf) >= SPEC_N:
            blk = self._sbuf[:SPEC_N]
            self._sbuf = self._sbuf[SPEC_HOP:]
            blk = blk - blk.mean()                         # LR2021 DC spike
            p = np.abs(np.fft.fftshift(np.fft.fft(blk * self.win))) ** 2
            row = 10 * np.log10(p + 1e-20)
            row -= np.median(row)
            with self.lock:
                self.hist.append((centre, self.fs, row.astype(np.float16)))
                self.rows_total += 1
                del self.hist[:-HIST_ROWS]
                self.new_rows += 1

    def snapshot(self):
        with self.lock:
            n, self.new_rows = self.new_rows, 0
            return list(self.hist), n


def _palette():
    pts = [(0, (0, 0, 40)), (0.35, (0, 60, 160)), (0.6, (0, 200, 200)), (0.8, (240, 230, 0)), (1, (255, 255, 255))]
    out = np.zeros((256, 3), np.uint8)
    for i in range(256):
        v = i / 255
        for (a, ca), (b, cb) in zip(pts, pts[1:]):
            if v <= b:
                f = (v - a) / (b - a)
                out[i] = [int(ca[k] + f * (cb[k] - ca[k])) for k in range(3)]
                break
    return out


def strongest_tone(rows, fs, centre, f, span):
    """IF frequency of the strongest line within f +- span in the mean of the rows, or None below 8 dB over the noise."""
    p = np.mean(10 ** (np.asarray(rows, np.float32) / 10), axis=0)
    n = len(p)
    a, b = (int(round((x - centre) / fs * n + n / 2)) for x in (f - span, f + span))
    a, b = max(a, 1), min(b, n - 2)
    if b - a < 3:
        return None
    i = a + int(np.argmax(p[a:b + 1]))
    if p[i] < 6.3 * np.median(p[max(0, a - 300):b + 300]):
        return None
    x, y, z = np.log(p[i - 1:i + 2])
    d = x - 2 * y + z
    return centre + (i + (0.5 * (x - z) / d if d else 0) - n / 2) * fs / n


def pool_row(row, centre, fs, f_lo, f_hi, width):
    """Pixel values (dB) for the span [f_lo, f_hi) out of one spectrum row:
    maximum over the bins of each pixel (narrow carriers stay visible when
    zoomed out), the nearest bin when zoomed in. NaN outside the row."""
    n = len(row)
    binw = fs / n
    edges = (np.linspace(f_lo, f_hi, width + 1) - centre) / binw + n / 2 + 0.5   # bin k covers [k-0.5, k+0.5)
    lo = np.floor(edges[:-1]).astype(np.int64)
    hi = np.maximum(np.floor(edges[1:]).astype(np.int64), lo + 1)
    out = np.full(width, np.nan, np.float32)
    ok = (lo >= 0) & (hi <= n)
    if not ok.any():
        return out
    starts = lo[ok]
    end = int(hi[ok][-1])
    # reduceat takes the maximum from each start up to the next one; a closing
    # index keeps the last pixel from running to the end of the row. Equal
    # starts (zoomed in, several pixels per bin) give the bin itself.
    idx = np.append(starts, end) if end < n else starts
    out[ok] = np.maximum.reduceat(row.astype(np.float32), idx)[:len(starts)]
    return out


def pool_rows(rows, centre, fs, f_lo, f_hi, width):
    """pool_row for a 2-D block of rows that share centre and fs."""
    n = rows.shape[1]
    binw = fs / n
    edges = (np.linspace(f_lo, f_hi, width + 1) - centre) / binw + n / 2 + 0.5
    lo = np.floor(edges[:-1]).astype(np.int64)
    hi = np.maximum(np.floor(edges[1:]).astype(np.int64), lo + 1)
    out = np.full((rows.shape[0], width), np.nan, np.float32)
    ok = (lo >= 0) & (hi <= n)
    if not ok.any():
        return out
    starts = lo[ok]
    end = int(hi[ok][-1])
    idx = np.append(starts, end) if end < n else starts
    out[:, ok] = np.maximum.reduceat(rows, idx, axis=1)[:, :len(starts)]
    return out


class SpecStore:
    """The spectra of the waterfall, prepared for quick drawing of any section: newest row first, in 1/100 dB (int16), and the
    same again with 2, 4, 8 ... bins combined to their maximum. A pixel then needs three look-ups, however wide the span is."""
    LEVELS, SPARE, NONE = 6, 120, -32768

    def __init__(self):
        self.lv, self.pos, self.n, self.meta, self.last = None, 0, 0, [], None

    def sync(self, hist):
        """Take over what is new in the history list; returns the number of new rows (None: everything is new)."""
        if not hist:
            self.n, self.meta, self.last = 0, [], None
            return None
        new = 0
        while new < len(hist) and hist[-1 - new][2] is not self.last:
            new += 1
        size = hist[-1][2].shape[0]
        fresh = self.lv is None or self.lv[0].shape[1] != size or self.last is None or new == len(hist)
        if fresh:
            if self.lv is None or self.lv[0].shape[1] != size:
                self.lv = [np.empty((HIST_ROWS + self.SPARE, size >> k), np.int16) for k in range(self.LEVELS)]
            self.pos, self.n, self.meta, new = HIST_ROWS + self.SPARE, 0, [], len(hist)
        for i in range(0, new, 100):                       # in blocks: float16 is slow, and the first call brings hundreds
            part = hist[len(hist) - new + i:len(hist) - new + i + 100]
            k = len(part)
            if self.pos < k:                               # room at the front is used up: move the rows to the end
                keep = min(self.n, HIST_ROWS - k)
                end = HIST_ROWS + self.SPARE
                for a in self.lv:
                    a[end - keep:end] = a[self.pos:self.pos + keep].copy()
                self.pos, self.n = end - keep, keep
            self.pos -= k
            self.n = min(self.n + k, HIST_ROWS)
            v = np.stack([p[2] for p in reversed(part)]).astype(np.float32)
            v = np.clip(np.nan_to_num(v * 100, nan=self.NONE + 1), self.NONE + 1, 32767).astype(np.int16)
            for a in self.lv:
                a[self.pos:self.pos + k] = v
                v = np.maximum(v[:, 0::2], v[:, 1::2])
            self.meta = [(c, f) for c, f, _r in reversed(part)] + self.meta
        del self.meta[self.n:]
        self.last = hist[-1][2]
        return None if fresh else new

    def pool(self, f_lo, f_hi, width, rows, quick=False):
        """(rows, width) int16 for the span [f_lo, f_hi), newest first: maximum over the bins of a pixel, NONE outside.
        quick: only the bins at both ends of a pixel (while zooming)."""
        rows = min(rows, self.n)
        out = np.full((rows, width), self.NONE, np.int16)
        i = 0
        while i < rows:                                    # blocks received with the same centre and rate
            c, fs = self.meta[i]
            j = i + 1
            while j < rows and self.meta[j] == (c, fs):
                j += 1
            n = self.lv[0].shape[1]
            binw = fs / n
            e = (np.linspace(f_lo, f_hi, width + 1) - c) / binw + n / 2 + 0.5      # bin k covers [k-0.5, k+0.5)
            lo = np.floor(e[:-1]).astype(np.int64)
            hi = np.maximum(np.floor(e[1:]).astype(np.int64), lo + 1) - 1
            ok = np.flatnonzero((lo >= 0) & (hi < n))
            if len(ok):
                k = min(max(int(np.log2(max((f_hi - f_lo) / width / binw, 1))), 0), self.LEVELS - 1)
                src = self.lv[k][self.pos + i:self.pos + j]
                a, b = lo[ok] >> k, hi[ok] >> k
                x = np.take(src, a, axis=1, mode="clip")            # clip: quicker, nothing is out of range
                if (b > a).any():
                    np.maximum(x, np.take(src, b, axis=1, mode="clip"), out=x)
                if not quick and (b > a + 1).any():
                    np.maximum(x, np.take(src, (a + b) >> 1, axis=1, mode="clip"), out=x)
                out[i:j, ok[0]:ok[-1] + 1] = x             # the visible pixels are contiguous
            i = j
        return out


# ---- beacon lock ------------------------------------------------------------
# The lower NB beacon is CW in F1A: two tones 400 Hz apart, the lower (space)
# tone on 10489.500000 MHz (AMSAT-DL band plan; D. Estevez measurement). The
# method follows DJ0ABR's QO-100 WebSDR (average the spectrum, accept the beacon
# only as a tone pair 400 Hz apart, confirm several times, hysteresis) and
# R2AUK's gqrx AFC script (correct the LNB LO, dead band, limit on jumps).
# Own code: those projects are GPL, this one is not.
# QO-100 NB transponder downlink bandplan (AMSAT-DL, extension of 23.12.2020):
# (start Hz, end Hz, label, colour)
BANDPLAN = (
    (10489500000, 10489505000, tr("Beacon"), "#9c7a12"),
    (10489505000, 10489540000, "CW", "#1f6f8b"),
    (10489540000, 10489580000, "Digi ≤500 Hz", "#5b3a8e"),
    (10489580000, 10489650000, tr("Digi ≤2.7 kHz"), "#7a3e9d"),
    (10489650000, 10489745000, "SSB", "#2e7d32"),
    (10489745000, 10489755000, tr("PSK beacon"), "#9c7a12"),
    (10489755000, 10489850000, "SSB", "#2e7d32"),
    (10489850000, 10489857500, tr("Broadcasts"), "#a85d00"),
    (10489857500, 10489865000, tr("Emergency"), "#b71c1c"),
    (10489865000, 10489990000, "Mixed / Contest", "#455a64"),
    (10489990000, 10489997000, tr("MM beacon"), "#9c7a12"),
    (10489997000, 10490000000, tr("Beacon"), "#9c7a12"),
)
BEACON_HZ = 10489500000.0
RX_CFG = os.path.expanduser("~/.qo100_rx.json")
# states of the beacon lock in the P4 (older firmware reports them in German)
BL_STATES = {"off": tr("off"), "search": tr("searching"), "sweep": tr("searching widely"), "gap": tr("locked, short gap"),
             "outside": tr("beacon outside the window"), "locked": tr("locked"), "confirming": tr("confirming"),
             "unkeyed": tr("steady carrier, no beacon keying – not taken")}
BL_STATES.update({de: BL_STATES[en] for de, en in (("aus", "off"), ("suche", "search"), ("grobsuche", "sweep"), ("luecke", "gap"),
                                                 ("ausserhalb", "outside"), ("eingerastet", "locked"), ("bestaetige", "confirming"),
                                                 ("ungetastet", "unkeyed"))})


def _load_corr():
    try:
        with open(RX_CFG) as f:
            return float(json.load(f)["lnb_corr_hz"])
    except (OSError, ValueError, KeyError, TypeError):
        return 1500.0
BEACON_SHIFT = 400.0


def find_beacon(rows, fs, centre, f_lo, f_hi, thr_db=8.0):
    """Lower beacon tone (IF Hz) in the averaged spectrum of rows (dB, fftshifted,
    SPEC_N points around centre), searched between IF f_lo and f_hi.
    Both tones within 12 dB of each other (a strong single carrier only has its
    skirt 400 Hz away). Returns (f_if, snr_db, keyed) or None; keyed: the power
    moved between the two tones across the rows (F1A keying), as a steady
    carrier (test generator, spur) never does."""
    lin = 10 ** (np.asarray(rows, np.float32) / 10)
    p = np.mean(lin, axis=0)
    n = len(p)
    df = fs / n
    db = 10 * np.log10(p / np.median(p))
    i0 = max(1, int((f_lo - centre) / df + n / 2))
    i1 = min(n - 2, int((f_hi - centre) / df + n / 2))
    if i1 - i0 < 3:
        return None
    seg = db[i0:i1 + 1]
    pk = np.flatnonzero((seg[1:-1] > thr_db) & (seg[1:-1] >= seg[:-2]) & (seg[1:-1] >= seg[2:])) + i0 + 1
    if len(pk) == 0:
        return None
    sh = BEACON_SHIFT / df
    tol = max(2, int(round(20 / df)))
    best = None
    for i in pk:
        j = int(round(i + sh))
        if j + tol >= n:
            continue
        k = j - tol + int(np.argmax(db[j - tol:j + tol + 1]))
        if db[k] < thr_db or abs(db[i] - db[k]) > 12.0:
            continue
        score = db[i] + db[k]
        if best is None or score > best[0]:
            best = (score, i, k)
    if best is None:
        return None
    i, k = best[1], best[2]
    a_lo = lin[:, i - 1:i + 2].sum(axis=1)
    a_hi = lin[:, k - 1:k + 2].sum(axis=1)
    q = a_lo / (a_lo + a_hi + 1e-30)
    keyed = len(q) >= 4 and float(q.max() - q.min()) > 0.4
    a, b, c = db[i - 1], db[i], db[i + 1]                 # parabolic peak interpolation
    den = a - 2 * b + c
    frac = 0.5 * (a - c) / den if den else 0.0
    return centre + (i + frac - n / 2) * df, float(b), keyed


class BeaconLog:
    """One CSV line per minute: uncorrected beacon offset (mean/min/max), level,
    lock share, source, LNB correction and temperatures. logs/beacon_<date>.csv"""
    HEAD = "time,source,offset_hz,min_hz,max_hz,level_db,lock_pct,lnb_corr_hz,t_xtal,t_chip\n"

    def __init__(self, folder):
        self.folder = folder
        self.minute = None
        self.vals, self.levels, self.tries = [], [], 0
        self.src = ""

    def add(self, src, offset, level):
        m = time.strftime("%Y-%m-%d %H:%M")
        if self.minute and m != self.minute:
            self.flush()
        self.minute = m
        self.tries += 1
        if offset is not None:
            self.vals.append(offset)
            self.levels.append(level)
            self.src = src

    def flush(self, corr=0.0, t_xtal=float("nan"), t_chip=float("nan")):
        if not self.minute or not self.tries:
            return
        os.makedirs(self.folder, exist_ok=True)
        path = os.path.join(self.folder, f"beacon_{self.minute[:10]}.csv")
        new = not os.path.exists(path)
        v = np.array(self.vals) if self.vals else None
        with open(path, "a") as f:
            if new:
                f.write(self.HEAD)
            if v is None:
                f.write(f"{self.minute},{self.src},,,,,0,{corr:.1f},{t_xtal:.2f},{t_chip:.1f}\n")
            else:
                f.write(f"{self.minute},{self.src},{v.mean():.1f},{v.min():.1f},{v.max():.1f},"
                        f"{np.mean(self.levels):.1f},{100 * len(v) / self.tries:.0f},{corr:.1f},"
                        f"{t_xtal:.2f},{t_chip:.1f}\n")
        self.vals, self.levels, self.tries = [], [], 0


class BeaconLock:
    """Turns beacon measurements into a smoothed LNB LO correction (Hz)."""
    CONFIRM = 4          # consistent detections before the first correction
    DEADBAND = 1.0       # Hz: smaller errors are left alone (FT8 tones are 6.25 Hz apart)
    SLEW = 2.0           # Hz per update once locked (LNB drift is ~1 Hz/min): no audible jumps
    FAST = 40.0          # Hz: beyond this (warm-up after power-on) follow faster
    MAX_JUMP = 50.0      # Hz: larger errors after lock must be confirmed (keyed) like a new lock;
                         # with 1500 the lock followed SSB stations in beacon gaps (kHz away)

    def __init__(self):
        self.reset()

    def reset(self):
        self.locked = False
        self.rate = 0.0
        self.miss = 0
        self.cand = []
        self.last_err = None
        self.snr = None
        self.keyed_seen = False

    def update(self, err, keyed=True):
        """err: measured beacon downlink - true beacon (Hz), or None.
        keyed: the tone pair showed the beacon's F1A keying; a new lock (or a
        large jump) needs at least one keyed detection, so a steady carrier is
        never taken for the beacon. Returns the correction step (Hz), or 0."""
        if err is None:
            self.cand = []
            self.keyed_seen = False
            if self.locked and self.miss < 15:             # beacon gap: coast on the learnt drift
                self.miss += 1
                return self.rate
            return 0.0
        self.miss = 0
        self.last_err = err
        if self.locked and abs(err) <= self.MAX_JUMP:
            self.cand = []
            # second-order loop: the rate term learns a steady drift (warm-up of
            # the LR2021 crystal ~5 Hz/s, LNB ~1 Hz/min), so it follows without lag
            self.rate = float(np.clip(self.rate + 0.1 * err, -20, 20))
            if abs(err) < self.DEADBAND and abs(self.rate) < 0.5:
                return 0.0
            lim = self.SLEW + abs(self.rate)
            if abs(err) > self.FAST:
                lim = max(lim, 0.5 * abs(err))
            return float(np.clip(self.rate + 0.3 * err, -lim, lim))   # glide, never jump
        self.cand = [e for e in self.cand if abs(e - err) < 30]
        if not self.cand:
            self.keyed_seen = False
        self.cand.append(err)
        self.keyed_seen = self.keyed_seen or keyed
        if len(self.cand) >= self.CONFIRM and self.keyed_seen:
            self.locked = True
            step = float(np.median(self.cand))
            self.cand = []
            return step
        return 0.0


class P4RxTab:
    """Receiver panel. app: QO100ControlApp (worker, rxaudio, _log); parent: frame
    of the main window. build_tx_link() and build_settings() put the TX coupling and
    the rarely used settings elsewhere; they work on the same variables."""

    BEACONS = ((tr("CW beacon 10489.500"), 10489500.0, "CW"), (tr("PSK beacon 10489.750"), 10489750.0, "USB"))
    MIN_SPAN = 600.0
    TOP = 12                     # overview strip height
    SCALE = 16                   # frequency labels
    BANDS = 14                   # bandplan strip
    Y_SPEC = TOP + SCALE + BANDS # spectrum trace
    Y_WF = Y_SPEC + SPEC_PX      # waterfall

    def __init__(self, app, parent):
        self.app = app
        self.rx = P4Receiver(app.rxaudio.feed if app.rxaudio else None)
        self.pal = _palette()
        self.p4_ip = None
        self.active = False
        self.vc = None           # view centre (IF Hz); None = follow the LR2021 centre
        self.vspan = float(FS)
        self.W, self.wf_h, self.row_px = WF_W, WF_H, 1      # waterfall size, set by _resized
        self._drag = None
        self._dirty = True
        self.store = SpecStore()
        self._pooled_lo = 0
        self._pooled = self._pooled_key = None               # pixels (1/100 dB) of the section shown
        self._lut = self._lut_key = None
        self._ov_key = None
        self._goal = None                                  # view the display glides to, see _glide
        self._frame_id, self._frame_t = None, 0.0
        self._last_auto_tune = 0.0
        self._tx_sent = 0.0           # rate limit for freq commands while dragging the TX marker
        self._tx_pending = None

        self.dl_khz = tk.StringVar(value="10489500.0")
        self.lo_khz = tk.StringVar(value="9750000.0")
        self.lnb_corr_hz = tk.StringVar(value=f"{_load_corr():.1f}")   # last learnt (Bullseye: ~1.5-3.5 kHz)
        self.mode = tk.StringVar(value="CW")
        self.gain = tk.StringVar(value="0 (AGC)")
        self.status = tk.StringVar(value=tr("stopped"))
        self.detail = tk.StringVar(value="")         # counters and frequencies (optional panel)
        self.fw_status = tk.StringVar(value="")
        self.bl_status = tk.StringVar(value="")
        self.bl_short = tk.StringVar(value="")       # status bar
        self.wf_min = tk.DoubleVar(value=-5.0)
        self.wf_range = tk.DoubleVar(value=30.0)
        self.af_db = tk.DoubleVar(value=6.0)
        self.filt_name = tk.StringVar()
        self.f_lo = tk.StringVar()
        self.f_hi = tk.StringVar()
        self.pitch = tk.StringVar(value="700")
        self.last_filter = {"USB": tr("2.7 kHz"), "LSB": tr("2.7 kHz"), "CW": "250 Hz", "DIG": tr("3.0 kHz")}
        self.bl_var = tk.BooleanVar(value=True)
        self.rate_var = tk.StringVar(value="125 kHz")
        self.vol = tk.DoubleVar(value=app.rxaudio.volume if app.rxaudio else 0.5)
        # demodulation on the P4 itself (firmware "af"): heard on the P4 speaker/headphones
        self.p4af = tk.BooleanVar(value=False)
        self.p4vol = tk.IntVar(value=70)
        self._p4af_sent = {}
        self._p4af_t = 0.0
        self.tx_mode = tk.StringVar(value="coupled")
        self.tx_off = tk.StringVar(value="0")
        self.hang_ms = tk.StringVar(value="400")
        self.tx_info = tk.StringVar(value="")
        self.nb_var = tk.BooleanVar(value=False)
        self.nb_thr = tk.DoubleVar(value=8.0)
        self.nr_var = tk.BooleanVar(value=False)
        self.nr_lvl = tk.DoubleVar(value=0.5)
        self.nb_info = tk.StringVar(value="")
        # off: panning stays inside the LR2021 window, no retune and the dial never moves
        self.follow_var = tk.BooleanVar(value=True)

        self.tab = parent
        self._build(parent)
        self.bl = BeaconLock()
        from p4_own import OwnSignal
        self.own = OwnSignal(app, self)              # own signal in the downlink (full duplex)
        self.dig_period = None                 # FT slot length (s) set by the FT window
        self.blog = BeaconLog(os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs"))
        self._bl_n = 0
        self._apply_mode()
        self._apply_af()
        self._tick()

    # ---- layout ----
    def _build(self, tab):
        tab.columnconfigure(0, weight=1)
        tab.rowconfigure(2, weight=1)

        # frequency, mode, start
        top = ttk.Frame(tab)
        top.grid(row=0, column=0, sticky="ew")
        self.freq_box = ttk.Frame(top)
        self.freq_box.pack(side="left")
        e = EditEntry(self.freq_box, self.dl_khz, lambda: self.retune(follow=True), width=11,
                      font=(theme.MONO, 22, "bold"), style="RX.TEntry")
        e.pack(side="left")
        tip(e, tr("Receive frequency (downlink) in kHz, Return takes it over."))
        ttk.Label(self.freq_box, text="kHz").pack(side="left", padx=(4, 10))
        steps = ttk.Frame(top)
        steps.pack(side="left")
        for i, (lbl, d) in enumerate((("−1k", -1), ("−100", -0.1), ("−10", -0.01),
                                      ("+10", 0.01), ("+100", 0.1), ("+1k", 1))):
            ttk.Button(steps, text=lbl, style="Step.TButton",
                       command=lambda d=d: self.step(d)).pack(side="left", padx=(0, 2))
        self.btn = ttk.Button(top, text=tr("▶ Receive"), command=self.toggle, width=10)
        tip(self.btn, tr("Start or stop the receiver of the P4."))
        self.btn.pack(side="right")
        segments(top, self.mode, tuple((m, m) for m in ("USB", "LSB", "CW", "DIG")),
                 self._apply_mode).pack(side="right", padx=10)

        # filter, noise, volume
        row = ttk.Frame(tab)
        row.grid(row=1, column=0, sticky="ew", pady=(8, 8))
        ttk.Label(row, text="Filter").pack(side="left")
        self.fcombo = ttk.Combobox(row, textvariable=self.filt_name, width=8, state="readonly")
        self.fcombo.pack(side="left", padx=(6, 8))
        self.fcombo.bind("<<ComboboxSelected>>", lambda _e: self._preset())
        apply = lambda: self._apply_filter(custom=True)
        self.lo_lbl = ttk.Label(row, text=tr("from"))
        self.lo_lbl.pack(side="left")
        self.lo_entry = EditEntry(row, self.f_lo, apply, focus_out=True, width=5)
        self.lo_entry.pack(side="left", padx=(4, 4))
        self.hi_lbl = ttk.Label(row, text=tr("to"))
        self.hi_entry = EditEntry(row, self.f_hi, apply, focus_out=True, width=5)
        self.pitch_lbl = ttk.Label(row, text=tr("Tone"))
        self.pitch_entry = EditEntry(row, self.pitch, apply, focus_out=True, width=5)
        self.filt_unit = ttk.Label(row, text="Hz")
        self.filt_unit.pack(side="left")
        self.zero_btn = ttk.Button(row, text=tr("Zero beat"), style="Small.TButton", command=self.zero_beat)
        tip(self.zero_btn, tr("Tunes to the strongest signal nearby (±500 Hz) so that it lies exactly in the middle "
                              "of the filter. After that the narrow filters can be used: 50 instead of 250 Hz gains "
                              "about 3.5 dB on weak signals."))
        tip(self.lo_entry, tr("Custom filter in Hz, taken over with Return or on leaving the field. CW: filter width."))
        tip(self.pitch_entry, tr("Pitch at which a CW signal on the dial frequency is heard."))

        vol = ttk.Frame(row)
        vol.pack(side="right")
        pct = lambda v: f"{v:.0f} %"
        if self.app.rxaudio:
            ttk.Label(vol, text=tr("Volume")).grid(row=0, column=0, sticky="w", padx=(0, 6))
            scale(vol, self.vol, 0, 1, lambda v: f"{100 * v:.0f} %", self._apply_vol, 70, 5).grid(row=0, column=1)
        self._p4vol_w = (ttk.Label(vol, text=tr("P4 output")),
                         scale(vol, self.p4vol, 0, 100, pct, length=70, width=5))
        self._p4vol_w[0].grid(row=1, column=0, sticky="w", padx=(0, 6))
        self._p4vol_w[1].grid(row=1, column=1)
        self.p4af.trace_add("write", lambda *_: self._show_p4vol())
        self._show_p4vol()

        dsp = ttk.Frame(row)
        dsp.pack(side="right", padx=(6, 12))
        nb = ttk.Checkbutton(dsp, text="NB", variable=self.nb_var, command=self._apply_dsp)
        nb.pack(side="left")
        tip(nb, lambda: tr("Noise blanker: cuts out short pulses. The slider sets the threshold; further right "
                           "blanks more. ") + self.nb_info.get())
        ttk.Scale(dsp, from_=20, to=3, variable=self.nb_thr, length=60,
                  command=lambda _v: self._apply_dsp()).pack(side="left", padx=(4, 12))
        nr = ttk.Checkbutton(dsp, text="NR", variable=self.nr_var, command=self._apply_dsp)
        nr.pack(side="left")
        tip(nr, tr("Noise reduction, the slider sets its strength. No effect in DIG."))
        ttk.Scale(dsp, from_=0, to=1, variable=self.nr_lvl, length=60,
                  command=lambda _v: self._apply_dsp()).pack(side="left", padx=(4, 0))

        # overview strip, scale, spectrum trace, waterfall: fills the free space
        H = self.Y_WF + self.wf_h
        self.canvas = tk.Canvas(tab, width=600, height=self.Y_WF + 100, bg="black", highlightthickness=0,
                                takefocus=1, cursor="crosshair")
        self.canvas.grid(row=2, column=0, sticky="nsew")
        self.ov_img = tk.PhotoImage(master=tab)
        self.ov_item = self.canvas.create_image(0, 0, image=self.ov_img, anchor="nw")
        self.ov_box = self.canvas.create_rectangle(0, 0, 0, self.TOP - 1, outline="white")
        self.ov_dial = self.canvas.create_line(0, 0, 0, self.TOP, fill="red")
        self.img = tk.PhotoImage(master=tab)
        self.img_item = self.canvas.create_image(0, self.Y_WF, image=self.img, anchor="nw")
        self.trace = self.canvas.create_line(0, self.Y_WF, self.W, self.Y_WF, fill="#9fe", width=1)
        self.band = self.canvas.create_rectangle(0, self.Y_SPEC, 0, H, outline="#ff8080", dash=(3, 3))
        self.marker = self.canvas.create_line(0, self.Y_SPEC, 0, H, fill="red")
        self.tx_marker = self.canvas.create_line(0, self.Y_SPEC, 0, H, fill="#ffcc00", dash=(6, 3), width=2)
        self.tx_label = self.canvas.create_text(0, self.Y_SPEC + 2, text="TX", fill="#ffcc00", anchor="nw",
                                                font=(theme.SANS, 9, "bold"))
        self.ov_tx = self.canvas.create_line(0, 0, 0, self.TOP, fill="#ffcc00")
        self.scale_items = []
        self.title_bg = self.canvas.create_rectangle(0, 0, 0, 0, fill="black", outline="")
        self.scale_title = self.canvas.create_text(self.W - 4, self.Y_SPEC + 8, text="", fill=theme.FG_DIM,
                                                   anchor="e", font=(theme.SANS, 9))
        c = self.canvas
        c.bind("<Configure>", self._resized)
        c.bind("<ButtonPress-1>", self._press)
        c.bind("<Control-ButtonPress-1>", self._ctrl_press)
        c.bind("<B1-Motion>", self._motion)
        c.bind("<ButtonRelease-1>", self._release)
        c.bind("<Double-Button-1>", self._double)
        c.bind("<Button-3>", lambda _e: self.to_dial())
        c.bind("<Button-2>", lambda _e: self.to_dial())
        c.bind("<Button-4>", lambda e: self._wheel(e, -1))
        c.bind("<Button-5>", lambda e: self._wheel(e, 1))
        c.bind("<Shift-Button-4>", lambda e: self._pan(-0.1))
        c.bind("<Shift-Button-5>", lambda e: self._pan(0.1))
        c.bind("<MouseWheel>", lambda e: self._wheel(e, -osdep.notches(e)))
        c.bind("<Shift-MouseWheel>", lambda e: self._pan(-0.1 * osdep.notches(e)))
        if osdep.MAC:                          # Ctrl+click is the right mouse button there
            c.bind("<Command-ButtonPress-1>", self._ctrl_press)
        c.bind("<Left>", lambda _e: self._pan(-0.1))
        c.bind("<Right>", lambda _e: self._pan(0.1))
        c.bind("<plus>", lambda _e: self._zoom_at(self.W / 2, 0.8))
        c.bind("<KP_Add>", lambda _e: self._zoom_at(self.W / 2, 0.8))
        c.bind("<minus>", lambda _e: self._zoom_at(self.W / 2, 1.25))
        c.bind("<KP_Subtract>", lambda _e: self._zoom_at(self.W / 2, 1.25))
        c.bind("<Home>", lambda _e: self.full_view())

        # optional panels (menu "Ansicht")
        self.wf_panel = row3 = ttk.Frame(tab)
        for lbl, cmd in ((tr("All"), self.full_view), ("30 kHz", lambda: self.zoom_dial(30000)),
                         ("8 kHz", lambda: self.zoom_dial(8000)), ("2 kHz", lambda: self.zoom_dial(2000)),
                         (tr("⌖ to the dial"), self.to_dial)):
            ttk.Button(row3, text=lbl, style="Small.TButton", command=cmd).pack(side="left", padx=(0, 2))
        for lbl, var, a, b in ((tr("Range"), self.wf_range, 10, 60), (tr("Floor"), self.wf_min, -20, 20)):
            scale(row3, var, a, b, lambda v: f"{v:.0f} dB", self._touch, 90, 6).pack(side="right")
            ttk.Label(row3, text=lbl).pack(side="right", padx=(12, 6))
        self.detail_panel = d = ttk.Frame(tab)
        for v in (self.detail, self.bl_status, self.fw_status):
            ttk.Label(d, textvariable=v, foreground=theme.FG_DIM, font=(theme.SANS, theme.SIZE - 1)).pack(anchor="w")

    def show_panel(self, name, on):
        w, r = {"wf": (self.wf_panel, 3), "detail": (self.detail_panel, 4)}[name]
        if on:
            w.grid(row=r, column=0, sticky="ew", pady=(8, 0))
        else:
            w.grid_remove()

    def build_tx_link(self, f):
        """TX frequency: coupled to the RX with an offset, or split (TX panel)."""
        f.columnconfigure(3, weight=1)
        segments(f, self.tx_mode, ((tr("follows RX"), "coupled"), ("Split", "split")),
                 self._tx_mode_changed).grid(row=0, column=0, columnspan=2, sticky="w")
        ttk.Label(f, text=tr("Offset")).grid(row=0, column=2, sticky="e", padx=(12, 6))
        oe = EditEntry(f, self.tx_off, self._tx_offset_entered, width=7)
        oe.grid(row=0, column=3, sticky="ew")
        ttk.Label(f, text="Hz").grid(row=0, column=4, padx=(4, 0))
        tip(oe, tr("Distance TX − RX in Hz. Entering a value couples the transmitter to the receiver."))
        b = ttk.Frame(f)
        b.grid(row=1, column=0, columnspan=5, sticky="ew", pady=(6, 0))
        for i, (t, cmd, hint) in enumerate((
                ("TX = RX", self.tx_to_rx, tr("Set the transmitter to the receive frequency.")),
                ("RX → TX", self.rx_to_tx, tr("Set the receiver to the transmit frequency.")),
                (tr("⇄ Swap"), self.swap_tx_rx, tr("Swap transmit and receive frequency (switches to split).")))):
            b.columnconfigure(i, weight=1, uniform="b")
            w = ttk.Button(b, text=t, style="Small.TButton", command=cmd)
            w.grid(row=0, column=i, sticky="ew", padx=(0 if i == 0 else 2, 0))
            tip(w, hint)
        ttk.Label(f, textvariable=self.tx_info, foreground=theme.FG_DIM).grid(row=2, column=0, columnspan=5,
                                                                             sticky="w", pady=(4, 0))

    def build_settings(self, f):
        """Rarely used receiver settings (settings window)."""
        f.columnconfigure(2, weight=1)

        def row(r, label, widget, hint=None):
            ttk.Label(f, text=label).grid(row=r, column=0, sticky="w", padx=(0, 16), pady=5)
            widget.grid(row=r, column=1, sticky="w", pady=5)
            if hint:
                tip(widget, hint)
        lo_changed = lambda: (self._p4bl_push(), self.retune(follow=False))
        row(0, tr("LNB LO (kHz)"), EditEntry(f, self.lo_khz, lo_changed, width=12))
        row(1, tr("LNB correction (Hz)"), EditEntry(f, self.lnb_corr_hz, lo_changed, width=12),
            tr("Follows and is stored automatically while the beacon lock runs."))
        bl = ttk.Frame(f)
        ttk.Checkbutton(bl, text=tr("follow the LNB drift on the CW beacon"), variable=self.bl_var,
                        command=self._bl_toggle).pack(side="left")
        ttk.Button(bl, text=tr("Log …"), style="Small.TButton",
                   command=self.show_beacon_log).pack(side="left", padx=(12, 0))
        row(2, tr("Beacon lock"), bl)
        rcb = ttk.Combobox(f, textvariable=self.rate_var, width=10, state="readonly", values=["125 kHz", "250 kHz"])
        rcb.bind("<<ComboboxSelected>>", lambda _e: self._rate_changed())
        row(3, tr("Receiver bandwidth"), rcb, hint=tr("A change restarts the running receiver."))
        cb = ttk.Combobox(f, textvariable=self.gain, width=10, state="readonly",
                          values=["0 (AGC)"] + [str(i) for i in range(1, 14)])
        cb.bind("<<ComboboxSelected>>", lambda _e: self._send_gain())
        row(4, tr("LR2021 gain"), cb)
        row(5, tr("AF gain"), scale(f, self.af_db, -10, 20, lambda v: f"{v:+.0f} dB", self._apply_af, 180),
            hint=tr("Level before the limiter, for the PC and the P4."))
        row(6, tr("Audio at the P4"), ttk.Checkbutton(f, text=tr("play the receiver at the P4 as well"), variable=self.p4af,
                                              command=self._p4af_toggle),
            hint=tr("The P4 demodulates by itself. Its volume slider appears in the main window."))

    def build_hang(self, f):
        """TX -> RX hold time (settings window, transmitter page)."""
        e = EditEntry(f, self.hang_ms, self._send_hang, width=7)
        tip(e, tr("For so long the receiver stays paused after transmitting (LR2021, half duplex)."))
        return e

    def _show_p4vol(self):
        for w in self._p4vol_w:
            w.grid() if self.p4af.get() else w.grid_remove()

    def _apply_vol(self):
        if self.app.rxaudio:
            self.app.rxaudio.volume = float(self.vol.get())

    def _resized(self, ev):
        w, h = max(ev.width, 200), min(max(ev.height - self.Y_WF, 20), 2 * HIST_ROWS)
        if (w, h) != (self.W, self.wf_h):
            self.W, self.wf_h, self.row_px = w, h, 1 if h <= HIST_ROWS else 2
            self._pooled = None
            self.canvas.coords(self.scale_title, w - 4, self.Y_SPEC + 8)
            self._kick()

    def wheel_step(self, up):
        """Wheel tuning over the frequency display (menu "Mausrad-Abstimmung"): 50 Hz, CW 10 Hz (narrow filters)."""
        d = 0.01 if self.mode.get() == "CW" else 0.05
        self.step(d if up else -d)

    # ---- frequency bookkeeping ----
    def _lo_hz(self):
        try:
            return float(self.lo_khz.get()) * 1000 + float(self.lnb_corr_hz.get() or 0)
        except ValueError:
            return 9750000000.0

    def _dial_from_entry(self):
        return int(round(float(self.dl_khz.get()) * 1000 - self._lo_hz()))

    def _lr(self):
        with self.rx.lock:
            return self.rx.centre_if, self.rx.dial_if, self.rx.fs

    def _view(self):
        """(centre IF, span) of the display."""
        lr, _d, fs = self._lr()
        if self.vc is None:
            return lr, min(self.vspan, fs)
        return self.vc, self.vspan

    def _touch(self):
        self._kick()

    def _set_view(self, vc, span):
        """Clamp to the LR2021 window; drag the receiver along when the view runs
        past its edge, as long as the dial stays inside the new window."""
        lr, dial, fs = self._lr()
        span = float(min(max(span, self.MIN_SPAN), fs))
        lo_lim, hi_lim = lr - fs / 2 + span / 2, lr + fs / 2 - span / 2
        if self.active and self.follow_var.get() and (vc < lo_lim - 1 or vc > hi_lim + 1):
            # the receiver follows the view as far as wanted; the dial is pushed along
            # by the window edge when it would fall out (no manual retuning)
            hs = half_span(fs) - 5000
            cand = int(round(vc / 2500.0) * 2500)
            if abs(cand - lr) >= 12500 and time.monotonic() - self._last_auto_tune > 0.3:
                self._last_auto_tune = time.monotonic()
                if abs(dial - cand) > hs:
                    self._set_dial_quiet(min(max(dial, cand - hs), cand + hs))
                self._start_fw(cand)
                lr = cand
                lo_lim, hi_lim = lr - fs / 2 + span / 2, lr + fs / 2 - span / 2
        self.vc = float(min(max(vc, lo_lim), hi_lim))
        self.vspan = span
        self._kick()

    # ---- smooth movement ----
    GLIDE = 0.05                 # s: the view covers 63 % of the remaining way in this time

    def _kick(self):
        """Draw soon, not only with the next tick; many calls before that make one picture."""
        self._dirty = True
        if self._frame_id is None:
            self._frame_id = self.canvas.after(1, self._frame)

    def _frame(self):
        self._frame_id = None
        t0 = time.monotonic()
        try:
            if self._goal is not None:
                self._glide_step(t0)
            if self._dirty:
                self._dirty = False
                self._render(self.rx.snapshot()[0])
        except Exception as e:                             # never let the display die, the tick shows the next picture
            self._goal = None
            self.app._log(f"[RX P4] {type(e).__name__}: {e}", "error")
        if self._goal is not None and self._frame_id is None:
            self._frame_id = self.canvas.after(max(3, int(16 - 1000 * (time.monotonic() - t0))), self._frame)

    def _glide(self, vc=None, span=None, at=None):
        """Move the view smoothly: to the centre vc (IF Hz) and/or the span. at = (frequency, pixel): zoom around the pointer."""
        cvc, cspan = self._view()
        g = self._goal or {}
        fs = self._lr()[2]
        self._goal = {"vc": vc if vc is not None else g.get("vc", cvc),
                      "span": min(max(span if span is not None else g.get("span", cspan), self.MIN_SPAN), fs), "at": at}
        self._frame_t = time.monotonic() - 0.02
        self._kick()

    def _glide_step(self, now):
        g, (vc, span) = self._goal, self._view()
        q = 1 - np.exp(-min(now - self._frame_t, 0.1) / self.GLIDE)
        self._frame_t = now
        s = span * (g["span"] / span) ** q
        if abs(np.log(g["span"] / s)) < 0.003:
            s = g["span"]
        if g["at"]:
            c = g["at"][0] - (g["at"][1] - self.W / 2) * s / self.W
        else:
            c = vc + (g["vc"] - vc) * q
            if abs(g["vc"] - c) < 0.4 * s / self.W:
                c = g["vc"]
        self._set_view(c, s)
        there = s == g["span"] and (g["at"] or c == g["vc"])
        stuck = abs(self.vc - vc) < 0.01 * s / self.W and abs(self.vspan - span) < 1e-4 * span      # at the edge of the window
        if there or stuck:
            self._goal = None
            if g.get("full"):
                self.vc = None

    def _shift_goal(self, d):
        if self._goal is not None:
            self._goal["vc"] += d
            if self._goal["at"]:
                self._goal["at"] = (self._goal["at"][0] + d, self._goal["at"][1])

    def _set_dial_quiet(self, d):
        """Move the dial (IF Hz) without touching the view (used while panning)."""
        d = int(round(d))
        self.dl_khz.set(f"{(d + self._lo_hz()) / 1000:.2f}")
        with self.rx.lock:
            self.rx.dial_if = d
            self.rx.glide = False
        self._tx_follow()

    def _px2f(self, x):
        vc, span = self._view()
        return vc + (x - self.W / 2) * span / self.W

    def _f2px(self, f):
        vc, span = self._view()
        return (f - vc) * self.W / span + self.W / 2

    # ---- navigation ----
    def _zoom_at(self, x, factor):
        g = self._goal
        span = g["span"] if g else self._view()[1]         # quick turns of the wheel add up
        self._glide(span=span * factor, at=(self._px2f(x), x))

    def _wheel(self, ev, direction):
        self._user_t = time.monotonic()
        if ev.y < self.TOP:                    # on the overview strip: pan
            self._pan(0.1 * direction)
        else:
            self._zoom_at(ev.x, 1.25 ** direction)
        return "break"

    def _pan(self, frac):
        vc, span = self._view()
        g = self._goal
        if g and not g["at"]:
            vc, span = g["vc"], g["span"]
        lr, _d, fs = self._lr()
        reach = fs if self.active and self.follow_var.get() else fs / 2           # do not pile up way beyond the edge
        self._glide(vc=min(max(vc + frac * span, lr - reach), lr + reach), span=span)
        return "break"

    def _press(self, ev):
        self.canvas.focus_set()
        self._goal = None                      # the hand stops a running movement
        tx_if = self._tx_if()
        if ev.y >= self.Y_SPEC and tx_if is not None and abs(ev.x - self._f2px(tx_if)) <= 4:
            self._drag = "tx"                  # grab the TX marker
            return
        vc, span = self._view()
        self._drag = (ev.x, vc, ev.y < self.TOP, False)
        if ev.y < self.TOP:
            self._overview_jump(ev.x)

    def _ctrl_press(self, ev):
        """Ctrl+click: put the TX there (and drag it on)."""
        if ev.y < self.Y_SPEC:
            return "break"
        self.canvas.focus_set()
        self._drag = "tx"
        self._set_tx_if(self._px2f(ev.x))
        return "break"

    def _motion(self, ev):
        if not self._drag:
            return
        if self._drag == "tx":
            self._set_tx_if(self._px2f(ev.x))
            return
        x0, vc0, on_ov, moved = self._drag
        if on_ov:
            self._overview_jump(ev.x)
            return
        if abs(ev.x - x0) > 3 or moved:
            self._drag = (x0, vc0, on_ov, True)
            _vc, span = self._view()
            self._set_view(vc0 - (ev.x - x0) * span / self.W, span)

    def _release(self, ev):
        d, self._drag = self._drag, None
        if d == "tx":
            self._set_tx_if(self._px2f(ev.x), final=True)
            return
        if d and not d[2] and not d[3]:        # a click, not a drag: tune there
            self._tune_to_if(self._px2f(ev.x))

    def _double(self, ev):
        if ev.y < self.TOP:
            return
        f = self._px2f(ev.x)
        self._tune_to_if(f)
        self._glide(f, 4000)

    def _overview_jump(self, x):
        lr, _d, fs = self._lr()
        _vc, span = self._view()
        self._set_view(lr + (x - self.W / 2) * fs / self.W, span)

    def full_view(self):
        lr, _d, fs = self._lr()
        self._glide(lr, float(fs))
        self._goal["full"] = True              # then follow the centre of the receiver

    def zoom_dial(self, span):
        _lr, dial, _fs = self._lr()
        self._glide(dial, span)

    def to_dial(self):
        _lr, dial, _fs = self._lr()
        self._glide(vc=dial)

    def _tune_to_if(self, f_if):
        self.dl_khz.set(f"{(f_if + self._lo_hz()) / 1000:.2f}")
        self.retune(follow=False)

    # ---- mode / filter / dsp ----
    def _presets(self, m):
        return CW_FILTERS if m == "CW" else DIG_FILTERS if m == "DIG" else SSB_FILTERS

    def _apply_mode(self):
        m = self.mode.get()
        with self.rx.lock:
            self.rx.mode = m
        self.rx.demod.digital = m == "DIG"
        # the TX follows the receiver in frequency: then in the mode as well (CW heard = CW sent)
        tx = "cw" if m == "CW" else "usb"
        if self.tx_mode.get() == "coupled" and self.app.worker.is_connected() and not self.app._rf \
                and self.app.mode_var.get() != tx:
            self.app.mode_var.set(tx)
            self.app._on_mode_change()
        presets = self._presets(m)
        self.fcombo.config(values=list(presets) + [tr("custom")])
        name = self.last_filter.get(m, list(presets)[0])
        self.filt_name.set(name)
        if name != tr("custom"):
            self._preset()
        else:
            self._apply_filter(custom=True)

    def _preset(self):
        m = self.mode.get()
        presets = self._presets(m)
        name = self.filt_name.get()
        if name in presets:
            a, b = presets[name]
            self.f_lo.set(str(a))
            self.f_hi.set(str(b) if m != "CW" else "")
        self._apply_filter(custom=False)

    def _apply_filter(self, custom):
        m = self.mode.get()
        try:
            lo = float(self.f_lo.get())
            hi = float(self.f_hi.get()) if m != "CW" else 0.0
            pitch = float(self.pitch.get())
        except ValueError:
            return
        if m == "CW":
            lo = min(max(lo, 20), 3000)
            self._filter_fields(True)
        else:
            lo, hi = max(0, min(lo, hi)), min(max(lo, hi), 4000)
            self._filter_fields(False)
        if custom:
            self.filt_name.set(tr("custom"))
        self.last_filter[m] = self.filt_name.get()
        self.rx.pitch = max(200, min(pitch, 1500))
        self.rx.set_band(m, lo, hi)
        self._dirty = True

    def _filter_fields(self, cw):
        self.lo_lbl.config(text=tr("Width") if cw else tr("from"))
        if cw:
            self.zero_btn.pack(side="left", padx=(10, 0), after=self.filt_unit)
        else:
            self.zero_btn.pack_forget()
        show, hide = (self.pitch_lbl, self.pitch_entry), (self.hi_lbl, self.hi_entry)
        if not cw:
            show, hide = hide, show
        for w in hide:
            w.pack_forget()
        show[0].pack(side="left", padx=(0, 4), before=self.filt_unit)
        show[1].pack(side="left", padx=(0, 4), before=self.filt_unit)

    def _apply_dsp(self):
        self.rx.nb_on = self.nb_var.get()
        self.rx.nb_thr = float(self.nb_thr.get())
        self.rx.demod.nr.level = float(self.nr_lvl.get())
        self.rx.demod.nr_on = self.nr_var.get()

    def _apply_af(self):
        self.rx.demod.af_gain = 10 ** (self.af_db.get() / 20)

    def _band_if(self):
        """Pass band in IF Hz relative to the dial."""
        lo, hi = self.rx.demod.filt.band
        if self.mode.get() == "CW":
            p = self.rx.pitch
            return lo - p, hi - p
        return lo, hi

    def zero_beat(self):
        """Dial onto the strongest carrier within +-500 Hz (mean over the last 2.5 s: keyed signals too)."""
        with self.rx.lock:
            hist = self.rx.hist[-38:]
            dial = self.rx.dial_if
        f = None if not hist else strongest_tone(
            [r for c, fs, r in hist if (c, fs) == hist[-1][:2]], hist[-1][1], hist[-1][0], dial, 500.0)
        if f is None:
            self.status.set(tr("no signal nearby"))
            return False
        self.dl_khz.set(f"{(f + self._lo_hz()) / 1000:.3f}")
        self.retune(follow=False)
        return True

    def step(self, dk):
        self.dl_khz.set(f"{float(self.dl_khz.get()) + dk:.2f}")
        self.retune(follow=False)

    def s_meter(self):
        """Signal in the audio filter against the noise, as dB over S9 for CAT: noise floor = S1 (-48), 6 dB per S unit."""
        with self.rx.lock:
            hist = self.rx.hist[-4:]
        try:
            lo, hi = float(self.f_lo.get()), float(self.f_hi.get())
        except ValueError:
            return -54
        if not hist:
            return -54
        c, fs, _r = hist[-1]
        rows = [r for cc, f, r in hist if cc == c and f == fs]
        d = self.rx.dial_if - c
        a, b = {"CW": (-lo / 2, lo / 2), "LSB": (-hi, -lo)}.get(self.mode.get(), (lo, hi))
        n = len(rows[0])
        i, j = (int(round((d + x) / fs * n + n / 2)) for x in (a, b))
        if i < 0 or j >= n or j - i < 1:
            return -54
        p = np.mean([(10 ** (r[i:j + 1].astype(np.float32) / 10)).mean() for r in rows]) * np.log(2)
        return int(round(-48 + 10 * np.log10(max(p, 0.25))))

    def goto(self, f_khz, mode):
        self.dl_khz.set(f"{f_khz:.1f}")
        self.mode.set(mode)
        self._apply_mode()
        self.retune(follow=True)

    # ---- TX frequency (split / offset) ----
    def _rx_dl(self):
        try:
            return float(self.dl_khz.get()) * 1000
        except ValueError:
            return None

    def _tx_dl(self):
        f = getattr(self.app, "tx_downlink_hz", None)
        return f() if f else None

    def _tx_if(self):
        t = self._tx_dl()
        return None if t is None else t - self._lo_hz()

    def _push_tx(self, dl_hz, final=True):
        """Set the transmitter (by downlink Hz). While dragging at most every 150 ms."""
        f = getattr(self.app, "set_tx_downlink_hz", None)
        if not f:
            return
        now = time.monotonic()
        send = final or now - self._tx_sent > 0.15
        f(dl_hz, send=send)
        if send:
            self._tx_sent = now
        self._dirty_overlay()

    def _set_tx_if(self, f_if, final=False):
        dl = round(f_if + self._lo_hz())
        rx = self._rx_dl()
        if self.tx_mode.get() == "coupled" and rx is not None:
            self.tx_off.set(f"{dl - rx:.0f}")
        self._push_tx(dl, final)

    def _tx_follow(self):
        """Coupled mode: TX = RX + offset (called on every RX retune)."""
        if self.tx_mode.get() != "coupled":
            return
        rx = self._rx_dl()
        try:
            off = float(self.tx_off.get() or 0)
        except ValueError:
            return
        if rx is not None and self._tx_dl() is not None and abs(self._tx_dl() - (rx + off)) >= 1:
            self._push_tx(rx + off)

    def tx_entered(self):
        """The TX frequency was set in the TX panel: like dragging the marker, the
        coupling keeps it as the new offset (else the next retune would undo it)."""
        rx, tx = self._rx_dl(), self._tx_dl()
        if self.tx_mode.get() == "coupled" and rx is not None and tx is not None:
            self.tx_off.set(f"{tx - rx:.0f}")
        self._dirty_overlay()

    def _tx_offset_entered(self):
        self.tx_mode.set("coupled")
        self._tx_follow()

    def _tx_mode_changed(self):
        if self.tx_mode.get() == "coupled":
            rx, tx = self._rx_dl(), self._tx_dl()
            if rx is not None and tx is not None:
                self.tx_off.set(f"{tx - rx:.0f}")     # keep where TX is, as an offset
        self._dirty_overlay()

    def tx_to_rx(self):
        self.tx_off.set("0")
        rx = self._rx_dl()
        if rx is not None:
            self._push_tx(rx)

    def rx_to_tx(self):
        tx = self._tx_dl()
        if tx is None:
            return
        if self.tx_mode.get() == "coupled":
            self.tx_off.set("0")
        self.dl_khz.set(f"{tx / 1000:.3f}")
        self.retune(follow=False)

    def swap_tx_rx(self):
        rx, tx = self._rx_dl(), self._tx_dl()
        if rx is None or tx is None:
            return
        self.tx_mode.set("split")                 # a swap only makes sense split
        self.dl_khz.set(f"{tx / 1000:.3f}")
        self.retune(follow=False)
        self._push_tx(rx)

    def _send_hang(self):
        try:
            ms = int(float(self.hang_ms.get()))
        except ValueError:
            return
        ms = max(0, min(ms, 5000))
        self.hang_ms.set(str(ms))
        self._send(f"txhang {ms}")

    def _dirty_overlay(self):
        self._draw_overlay()

    def retune(self, follow, glide=False):
        """Take the dial from the entry. The view stays where it is unless the dial
        leaves it (or follow=True), then it is centred on the dial."""
        try:
            d = self._dial_from_entry()
        except ValueError:
            self.dl_khz.set(f"{(self._lr()[1] + self._lo_hz()) / 1000:.2f}")   # back to the tuned one
            return
        with self.rx.lock:
            self.rx.dial_if = d
            self.rx.glide = glide
            lr, fs = self.rx.centre_if, self.rx.fs
        band = getattr(self.app, "p4band", None)
        if band is not None and band.sweeping:             # the band overview steps the receiver: hands off
            return
        if self.active and abs(d - lr) > half_span(fs):
            self._start_fw(self._centre_for(d))
        vc, span = self._view()
        if follow or abs(d - vc) > span / 2 * 0.95:
            self._goal = None
            self._set_view(d, span)
        self._kick()
        self._tx_follow()

    def _centre_for(self, d):
        """LR2021 centre for dial d (IF Hz): on a 25 kHz grid + 12.5 kHz (dial off DC).
        With the beacon lock on, prefer a centre that also keeps the CW beacon search
        window in the usable span: at the FT8 QRG (10489.540) the nearest centre
        (10489.5625) would put the beacon (10489.500) outside, the lock then never
        corrects."""
        base = int(round(d / 25000.0) * 25000) + 12500
        if not self.bl_var.get():
            return base
        hs = half_span(self.rx.fs)
        b_if = BEACON_HZ - self._lo_hz()
        for k in (0, -1, 1, -2, 2):
            c = base + k * 25000
            dial_ok = 5000 <= abs(d - c) <= hs - 5000                  # audio off DC, inside the span
            beacon_ok = c - hs <= b_if - 10000 and b_if + 10000 + BEACON_SHIFT <= c + hs
            if dial_ok and beacon_ok:
                return c
        return base

    # ---- P4 commands ----
    def _pc_ip(self):
        link = getattr(self.app.worker, "ser", None)
        if link is not None and type(link).__name__ == "TcpLink":
            return None                                    # firmware sends to the TCP client
        target = self.p4_ip or "192.168.1.1"
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.connect((target, 9))
            return s.getsockname()[0]
        finally:
            s.close()

    def _send(self, line, quiet=False):
        try:
            if self.app.worker.is_connected():
                self.app.worker.send_line(line)
                if not quiet:
                    self.app._log(line, "send")
                return True
        except Exception as e:
            self.app._log(f"[RX P4] {e}", "error")
        self.status.set(tr("not connected to the P4"))
        return False

    def _start_fw(self, centre):
        with self.rx.lock:
            self.rx.centre_if = centre
        if self.active:
            self._send(f"rx tune {centre}")           # running stream: ~50 ms gap, no restart
        else:
            ip = self._pc_ip()
            self._send("rx stop")
            self._send(f"rx start {centre}" + (f" {ip}" if ip else ""))
        self._dirty = True

    # ---- beacon lock on the P4 (firmware bl) ----
    def _p4bl_push(self):
        """Hand the nominal LO and the current correction to the P4 lock."""
        try:
            lo_nom = float(self.lo_khz.get()) * 1000
            corr = float(self.lnb_corr_hz.get() or 0)
        except ValueError:
            return
        self._send(f"bl lo {lo_nom:.0f}")
        self._send(f"bl corr {corr:.1f}")

    def _p4bl_line(self, line):
        """BL: status from the P4 (once a second): adopt its LO correction."""
        kv = dict(t.split("=", 1) for t in line[3:].split() if "=" in t)
        try:
            corr = float(kv["corr"].rstrip("Hz"))
            err = float(kv["err"].rstrip("Hz"))
            rate = float(kv["rate"].rstrip("Hz/s"))
            snr = float(kv["snr"].rstrip("dB"))
        except (KeyError, ValueError):
            return
        self._p4bl_t = time.monotonic()
        raw = kv.get("state", "")
        st = BL_STATES.get(raw, raw)
        try:
            old = float(self.lnb_corr_hz.get() or 0)
        except ValueError:
            old = None
        # adopt only real moves (>= 2 Hz, invisible in the waterfall) and never while
        # the user drags or scrolls: each adoption shifts the view and redraws everything
        busy = self._drag is not None or time.monotonic() - getattr(self, "_user_t", 0.0) < 1.0
        dig = self._dig()
        need = 0.5 if dig else 2.0              # FT: follow the LNB closely (tones 6.25 Hz apart)
        if old is None or (abs(corr - old) >= need and not busy):
            self.lnb_corr_hz.set(f"{corr:.1f}")
            if old is not None and self.vc is not None:
                self.vc += corr - old           # keep the view still in downlink terms
                self._shift_goal(corr - old)
            # glide, so the LNB wander is taken out smoothly, also inside an FT slot
            # (measured 15.12.: +15-22 % FT8 decodes); only a large catch-up jumps
            self.retune(follow=False, glide=old is None or abs(corr - old) < 50)
        self._store_corr()
        have = raw in ("locked", "confirming", "eingerastet", "bestaetige")
        self.blog.add("CW", err + corr if have else None, snr if have else 0)
        self.bl_short.set(tr("Beacon lock {0} {1:+.1f} Hz").format(st, err))
        self.bl_status.set(tr("Beacon lock (P4) {0}: error {1:+.1f} Hz, drift {2:+.2f} Hz/s, beacon {3:.0f} dB, LNB "
                              "correction {4:+.1f} Hz{5}").format(st, err, rate, snr, corr, self._dig_note(dig)))

    # ---- audio on the P4 (firmware af) ----
    def _p4af_toggle(self):
        self._p4af_sent = {}
        self._send("af on" if self.p4af.get() else "af off")
        if self.p4af.get():
            self._p4af_sync()

    def _p4af_sync(self):
        """Send mode, filter, pitch, dial and volume to the P4 when they changed."""
        if not self.p4af.get():
            return
        m = self.mode.get()
        try:
            lo = float(self.f_lo.get())
            hi = float(self.f_hi.get()) if m != "CW" else 0.0
        except ValueError:
            return
        if m == "CW":
            mode_cmd = f"af cw {min(max(lo, 20), 3000):.0f}"
        else:
            lo, hi = max(0, min(lo, hi)), min(max(lo, hi), 4000)
            mode_cmd = f"af {'lsb' if m == 'LSB' else 'usb'} {lo:.0f} {hi:.0f}"
        try:
            dl = float(self.dl_khz.get()) * 1000    # downlink: the P4 applies its own LO correction
        except ValueError:
            return
        want = {"pitch": f"af pitch {self.rx.pitch:.0f}", "mode": mode_cmd,
                "vol": f"af vol {int(self.p4vol.get())}", "dial": f"af dl {dl:.0f}",
                "gain": f"af agc 0.5 {self.af_db.get():.0f}",
                "nb": f"af nb {'on' if self.nb_var.get() else 'off'} {self.nb_thr.get():.0f}",
                "nr": f"af nr {'on' if self.nr_var.get() else 'off'} {self.nr_lvl.get():.1f}"}
        now = time.monotonic()
        for k, cmd in want.items():
            if self._p4af_sent.get(k) == cmd:
                continue
            if k == "dial" and now - self._p4af_t < 0.15 and "dial" in self._p4af_sent:
                continue                        # beacon-lock glides: at most ~7 updates/s
            if self._send(cmd, quiet=True):          # several per second while tuning: not logged
                self._p4af_sent[k] = cmd
                if k == "dial":
                    self._p4af_t = now

    def _rate(self):
        return 250000 if self.rate_var.get().startswith("250") else 125000

    def _rate_changed(self):
        """New I/Q rate: the stream has to be restarted (rx rate only works while stopped)."""
        if self.active:
            self.shutdown()
            self.toggle()

    def _send_gain(self):
        self._send(f"rx gain {self.gain.get().split()[0]}")

    def toggle(self):
        if not self.active:
            if not self.app.worker.is_connected():
                self.status.set(tr("connect to the P4 first"))
                return
            try:
                d = self._dial_from_entry()
                self.rx.start()
            except (ValueError, OSError) as e:
                self.rx.stop()
                self.status.set(tr("invalid frequency") if isinstance(e, ValueError) else tr("UDP port in use: {0}").format(e.strerror))
                return
            self.bl.reset()
            with self.rx.lock:
                self.rx.dial_if = d
                self.rx.mode = self.mode.get()
            self._send(f"rx gain {self.gain.get().split()[0]}")
            self._send_hang()
            self._send("rx stop")
            self._send(f"rx rate {self._rate()}")
            # 250 kS/s need 16 MHz; at 125 kS/s 8 MHz are enough, and long wires to the LR2021 did not stand more
            self._send("rx spi 16000" if self._rate() > 125000 else "rx spi 8000")
            self._start_fw(self._centre_for(d))
            self._p4bl_push()
            self._send("bl on" if self.bl_var.get() else "bl off")
            if self.p4af.get():
                self._p4af_toggle()               # the P4 may have rebooted: send everything again
            if self.app.rxaudio:
                # the band filter delivers 82 ms blocks and rx tune pauses ~50 ms: keep a margin
                self.app.rxaudio.prime_s = 0.08
                self.app.rxaudio.start()
            self.active = True
            self.btn.config(text=tr("■ Stop"))
            self._goal, self.vc, self.vspan = None, None, float(self.rx.fs)
            self._kick()
        else:
            self.shutdown()

    def shutdown(self):
        """Stop streaming on the P4 and locally (also called by Disconnect)."""
        if self.active:
            try:
                if self.app.worker.is_connected():
                    self.app.worker.send_line("rx stop")
            except Exception:
                pass
        self.rx.stop()
        if self.app.rxaudio:
            self.app.rxaudio.prime_s = 0.04
        self.active = False
        self.btn.config(text=tr("▶ Receive"))
        self.status.set(tr("stopped"))
        self.detail.set("")
        self.bl_short.set("")

    # ---- lines from the P4 ----
    def handle_line(self, line):
        if line.startswith("RX:"):
            self.fw_status.set(line.strip())
        elif line.startswith("BL:"):
            self._p4bl_line(line)
        elif line.startswith("WARN: no network"):
            # I/Q comes over Ethernet only; the P4 starts the stream itself once it has an IP
            self.status.set(tr("P4 without network – no I/Q stream (check the LAN cable)"))
        elif line.startswith("NET ") and " ip=" in line:
            ip = line.split(" ip=")[1].split()[0]
            if ip != "0.0.0.0":
                self.p4_ip = ip

    # ---- drawing ----
    def _colour(self, v):
        lo, rng = self.wf_min.get(), max(self.wf_range.get(), 1)
        idx = np.nan_to_num((v - lo) / rng * 255, nan=0.0)
        return self.pal[np.clip(idx, 0, 255).astype(np.uint8)]

    def _palette_lut(self):
        """Colour (R, G, B, 0) for every int16 value of the store, for the present floor and range."""
        key = (self.wf_min.get(), self.wf_range.get())
        if self._lut is None or self._lut_key != key:
            v = np.arange(65536, dtype=np.uint16).view(np.int16)
            c = np.zeros((65536, 4), np.uint8)
            c[:, :3] = self._colour(v / 100.0)
            c[v == SpecStore.NONE] = 0
            self._lut, self._lut_key = c.view(np.uint32).ravel(), key
        return self._lut

    def _picture(self, item, old, px):
        """Show pixels (1/100 dB) in the canvas image item; returns the picture object to keep."""
        rgbx = self._palette_lut()[px.view(np.uint16)]
        h, w = rgbx.shape
        if ImageTk is None:
            old.configure(data=b"P6 %d %d 255\n" % (w, h) + rgbx.view(np.uint8).reshape(h, w, 4)[:, :, :3].tobytes(), format="PPM")
            return old
        im = Image.frombuffer("RGB", (w, h), rgbx.tobytes(), "raw", "RGBX", 0, 1)
        if isinstance(old, ImageTk.PhotoImage) and (old.width(), old.height()) == (w, h):
            old.paste(im)
            return old
        new = ImageTk.PhotoImage(im, master=self.canvas)
        self.canvas.itemconfigure(item, image=new)
        return new

    def _render(self, hist, new=None):
        """Draw waterfall, trace and scales. Only what has changed is worked out again (new is not needed any more)."""
        n_rows = -(-self.wf_h // self.row_px)
        vc, span = self._view()
        px = span / self.W
        k_lo = int(np.floor((vc - span / 2) / px + 0.5))   # whole pixels: narrow signals do not flicker while moving
        f_lo = k_lo * px
        zooming = self._goal is not None and self._goal["span"] != span
        added = self.store.sync(hist)
        key, W = (px, self.W, n_rows, zooming), self.W
        old, d = self._pooled, k_lo - self._pooled_lo
        if added is not None and old is not None and self._pooled_key == key and added < n_rows and abs(d) < W:
            rows = old
            if d:                                          # moved sideways: only the columns that came into view are new
                rows = np.empty_like(old)
                k = abs(d)
                if d > 0:
                    rows[:, :W - k] = old[:, k:]
                    a = W - k
                else:
                    rows[:, k:] = old[:, :W - k]
                    a = 0
                rows[:, a:a + k] = self.store.pool(f_lo + a * px, f_lo + (a + k) * px, k, added + len(old))[added:]
            if added:
                rows = np.vstack((self.store.pool(f_lo, f_lo + span, W, added), rows))[:n_rows]
        else:
            rows = self.store.pool(f_lo, f_lo + span, W, n_rows, zooming)
        self._pooled, self._pooled_key, self._pooled_lo = rows, key, k_lo
        if len(rows) < n_rows:
            rows = np.vstack((rows, np.full((n_rows - len(rows), self.W), SpecStore.NONE, np.int16)))
        big = np.repeat(rows, self.row_px, axis=0)[:self.wf_h] if self.row_px > 1 else rows
        self.img = self._picture(self.img_item, self.img, big)
        # spectrum trace: mean of the newest rows (power), same colour scale
        if hist:
            m = rows[:min(6, len(hist))].astype(np.float32)
            m[m == SpecStore.NONE] = np.nan
            with np.errstate(all="ignore"), warnings.catch_warnings():
                warnings.simplefilter("ignore", RuntimeWarning)
                trc = 10 * np.log10(np.nanmean(10 ** (m / 1000), axis=0))
            lo, rng = self.wf_min.get(), max(self.wf_range.get(), 1)
            y = self.Y_WF - 1 - np.clip(np.nan_to_num((trc - lo) / rng, nan=0.0), 0, 1) * (SPEC_PX - 2)
            xs = np.arange(self.W)
            self.canvas.coords(self.trace, *np.column_stack((xs, y)).ravel().tolist())
            # overview strip: the newest row over the whole stream, does not depend on the view
            ok = (id(hist[-1][2]), self.W, self._lut_key)
            if ok != self._ov_key:
                self._ov_key = ok
                centre, fs, _row = hist[-1]
                ov = self.store.pool(centre - fs / 2, centre + fs / 2, self.W, 1)
                self.ov_img = self._picture(self.ov_item, self.ov_img, np.repeat(ov, self.TOP, axis=0))
        self._draw_overlay()

    def _draw_overlay(self):
        for i in self.scale_items:
            self.canvas.delete(i)
        self.scale_items = []
        vc, span = self._view()
        lr, dial, fs = self._lr()
        lo = self._lo_hz()
        # ticks: at least ~90 px apart
        for step in (10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000):
            if step * self.W / span >= 90:
                break
        dec = 0 if step >= 1000 else 1 if step >= 100 else 2
        f0 = vc + lo - span / 2
        k = int(np.ceil(f0 / step))
        while k * step <= f0 + span:
            x = (k * step - f0) * self.W / span
            y0 = self.TOP + self.SCALE
            self.scale_items.append(self.canvas.create_line(x, y0 - 4, x, y0, fill="white"))
            self.scale_items.append(self.canvas.create_text(
                x, self.TOP + 7, text=f"{(k * step / 1000) % 1000:.{dec}f}", fill="white",
                font=(theme.SANS, 9)))
            k += 1
        # bandplan strip (downlink, follows zoom/pan and the LNB correction)
        yb0, yb1 = self.TOP + self.SCALE, self.Y_SPEC - 1
        for a, b, name, col in BANDPLAN:
            x0, x1 = (a - f0) * self.W / span, (b - f0) * self.W / span
            if x1 < 0 or x0 > self.W:
                continue
            x0, x1 = max(x0, 0), min(x1, self.W)
            self.scale_items.append(self.canvas.create_rectangle(x0, yb0, x1, yb1, fill=col, outline="#0a0f0c"))
            w = x1 - x0
            label = name if w > 7 * len(name) else name.split()[0] if w > 7 * len(name.split()[0]) else ""
            if label:
                self.scale_items.append(self.canvas.create_text((x0 + x1) / 2, (yb0 + yb1) / 2, text=label,
                                                                fill="white", font=(theme.SANS, 9, "bold")))
        self.canvas.itemconfigure(self.scale_title, text=tr("kHz above {0} MHz · span {1:.3g} kHz").format(int((vc + lo) // 1000000.0), span / 1000))
        x0, y0, x1, y1 = self.canvas.bbox(self.scale_title)
        self.canvas.coords(self.title_bg, x0 - 4, y0, x1 + 4, y1)
        self.canvas.tag_raise(self.title_bg)
        self.canvas.tag_raise(self.scale_title)
        H = self.Y_WF + self.wf_h
        x = self._f2px(dial)
        self.canvas.coords(self.marker, x, self.Y_SPEC, x, H)
        b0, b1 = self._band_if()
        self.canvas.coords(self.band, x + b0 * self.W / span, self.Y_SPEC, x + b1 * self.W / span, H)
        # visible window and dial on the overview strip
        ox = lambda f: (f - lr) * self.W / fs + self.W / 2
        self.canvas.coords(self.ov_box, ox(vc - span / 2), 0, max(ox(vc + span / 2), ox(vc - span / 2) + 2),
                           self.TOP - 1)
        self.canvas.coords(self.ov_dial, ox(dial), 0, ox(dial), self.TOP)
        tx_if = self._tx_if()
        if tx_if is None:
            for i in (self.tx_marker, self.tx_label, self.ov_tx):
                self.canvas.coords(i, -10, -10, -10, -10) if i != self.tx_label else self.canvas.coords(i, -50, -50)
        else:
            tx = self._f2px(tx_if)
            self.canvas.coords(self.tx_marker, tx, self.Y_SPEC, tx, H)
            self.canvas.coords(self.tx_label, tx + 3, self.Y_SPEC + 2)
            self.canvas.coords(self.ov_tx, ox(tx_if), 0, ox(tx_if), self.TOP)

    # ---- beacon lock ----
    def _bl_toggle(self):
        self.bl.reset()
        if self.active:
            self._send("bl on" if self.bl_var.get() else "bl off")
        if self.bl_var.get():
            self.bl_short.set(tr("Beacon lock on"))
            self.bl_status.set("")
        else:
            self.bl_short.set(tr("Beacon lock off"))
            self.bl_status.set(tr("Beacon lock off – the correction stays at its last value"))

    def _dig(self):
        """FT operation (DIG with an FT slot length set by the FT tab)."""
        return bool(self.dig_period) and self.mode.get() == "DIG"

    @staticmethod
    def _dig_note(dig):
        return tr(" · FT operation: follows smoothly all the time") if dig else ""

    def _apply_corr_step(self, step, glide=True):
        try:
            corr = float(self.lnb_corr_hz.get() or 0)
        except ValueError:
            corr = 0.0
        self.lnb_corr_hz.set(f"{corr - step:.1f}")
        if self.vc is not None:
            self.vc += step                     # keep the view still in downlink terms
            self._shift_goal(step)
        self.retune(follow=False, glide=glide)  # normally glide, no audible step

    def _store_corr(self):
        """Keep the learnt LNB correction for the next start (at most every 30 s)."""
        now = time.monotonic()
        v = self.lnb_corr_hz.get()
        if v != getattr(self, "_corr_saved", None) and now - getattr(self, "_corr_saved_t", 0.0) > 30:
            try:
                corr = float(v)
            except ValueError:
                return
            if update_cfg(RX_CFG, lnb_corr_hz=corr):
                self._corr_saved, self._corr_saved_t = v, now

    def _log_flush(self):
        self._store_corr()
        sysd = getattr(self.app, "p4sys", None)
        tx = float("nan")          # crystal sensor removed; the column stays for older log files
        tc = sysd.hist["tchip"][-1] if sysd and sysd.hist["tchip"] else float("nan")
        try:
            corr = float(self.lnb_corr_hz.get() or 0)
        except ValueError:
            corr = 0.0
        if self.blog.minute and self.blog.minute != time.strftime("%Y-%m-%d %H:%M"):
            self.blog.flush(corr, tx, tc)

    def _beacon_step(self, hist):
        """Once a second: measure the lower CW beacon (F1A tone pair) and glide the
        LNB LO correction; outside the window the correction is held.
        (The upper beacon at 10489.750 is now a multi-level PSK data beacon: no
        carrier line by squaring, and its centroid scatters by ~200 Hz at this
        dish size, so it is not used.)"""
        if not hist:
            return
        self._log_flush()
        centre, fs = hist[-1][0], hist[-1][1]
        lo = self._lo_hz()
        lo_nom = lo - self._corr()
        w = 3000 if self.bl.locked else 10000             # wide search until locked
        f_exp = BEACON_HZ - lo
        lo_if, hi_if = f_exp - w, f_exp + w + BEACON_SHIFT
        if lo_if < centre - half_span(fs) or hi_if > centre + half_span(fs):
            self.bl.cand = []
            self.bl_short.set(tr("Beacon lock: beacon outside the window"))
            self.bl_status.set(tr("Beacon lock: CW beacon outside the receiver window – correction held ({0} Hz, "
                                  "drift {1:+.1f} Hz/s)").format(self.lnb_corr_hz.get(), self.bl.rate))
            return
        since = self.rx.rows_total - self.rx.rows_mark
        rows = [r for c, f, r in hist[-min(30, since):] if c == centre and f == fs] if since > 0 else []
        if len(rows) < 8:
            return
        hit = find_beacon(rows, fs, centre, lo_if, hi_if)
        err = None if hit is None else hit[0] + lo - BEACON_HZ
        self.blog.add("CW", None if hit is None else hit[0] + lo_nom - BEACON_HZ, 0 if hit is None else hit[1])
        step = self.bl.update(err, hit is not None and hit[2])
        dig = self._dig()
        if step:
            self._apply_corr_step(step, glide=abs(step) < 50)
        if hit is None:
            self.bl_short.set(tr("Beacon lock searching"))
            self.bl_status.set(tr("Beacon lock: searching the CW beacon 10489.500 (tone pair 400 Hz) …"))
        else:
            st = (tr("locked") if self.bl.locked else
                  tr("steady carrier, no beacon keying – not taken")
                  if len(self.bl.cand) >= BeaconLock.CONFIRM and not self.bl.keyed_seen
                  else tr("confirming {0}/{1}").format(len(self.bl.cand), BeaconLock.CONFIRM))
            self.bl_short.set(tr("Beacon lock {0} {1:+.1f} Hz").format(st, err))
            self.bl_status.set(tr("Beacon lock {0}: error {1:+.1f} Hz, drift {2:+.1f} Hz/s, beacon {3:.0f} dB, LNB "
                                  "correction {4} Hz{5}").format(st, err, self.bl.rate, hit[1], self.lnb_corr_hz.get(), self._dig_note(dig)))

    def show_beacon_log(self):
        """Window with today's beacon log: offset and temperatures per minute."""
        import csv, glob
        files = sorted(glob.glob(os.path.join(self.blog.folder, "beacon_*.csv")))
        win = tk.Toplevel(self.tab)
        win.title(tr("QO-100 · Beacon log"))
        self.app.add_strip(win).pack(fill="x")
        if not files:
            ttk.Label(win, text=tr("No log yet (written once a minute while the beacon lock runs)."),
                      padding=20).pack()
            return
        rows = []
        for fn in files[-2:]:
            with open(fn) as f:
                rows += [r for r in csv.DictReader(f)]
        rows = rows[-1440:]
        W, H = 1000, 420
        c = tk.Canvas(win, width=W, height=H, bg="#111", highlightthickness=0)
        c.pack(fill="both", expand=True)
        ttk.Label(win, text=tr("{0} minutes from {1}").format(len(rows), ', '.join((os.path.basename(f) for f in files[-2:]))),
                  foreground=theme.FG_DIM).pack(anchor="w")
        if len(rows) < 2:
            return

        def num(r, k):
            try:
                return float(r[k])
            except (ValueError, KeyError, TypeError):
                return float("nan")

        panels = ((tr("Beacon without correction, Hz (min/max grey)"), "offset_hz", "#fc4", 20, 230),
                  ("Lock %", "lock_pct", "#6c6", 250, 310),
                  ("Chip °C", "t_chip", "#fa0", 330, 410))
        n = len(rows)
        X = lambda i: 50 + i * (W - 60) / (n - 1)
        for title, key, col, y0, y1 in panels:
            keys = [key] + (["min_hz", "max_hz"] if key == "offset_hz" else [])
            vals = [num(r, k) for r in rows for k in keys]
            vals = [v for v in vals if v == v]
            if not vals:
                continue
            lo_v, hi_v = min(vals), max(vals)
            if hi_v - lo_v < 1e-6:
                lo_v, hi_v = lo_v - 1, hi_v + 1
            Y = lambda v: y1 - (v - lo_v) / (hi_v - lo_v) * (y1 - y0)
            c.create_text(52, y0 - 2, anchor="sw", text=title, fill="gray", font=(theme.SANS, 9))
            c.create_text(46, y0, anchor="ne", text=f"{hi_v:.1f}", fill="gray", font=(theme.SANS, 9))
            c.create_text(46, y1, anchor="se", text=f"{lo_v:.1f}", fill="gray", font=(theme.SANS, 9))
            if key == "offset_hz":
                for i, r in enumerate(rows):
                    a, b = num(r, "min_hz"), num(r, "max_hz")
                    if a == a and b == b:
                        c.create_line(X(i), Y(a), X(i), Y(b), fill="#555")
            series = [(key, col)]
            for k, colr in series:
                pts = []
                for i, r in enumerate(rows):
                    v = num(r, k)
                    if v == v:
                        pts += [X(i), Y(v)]
                    elif len(pts) >= 4:
                        c.create_line(*pts, fill=colr); pts = []
                    else:
                        pts = []
                if len(pts) >= 4:
                    c.create_line(*pts, fill=colr)
        for i in range(0, n, max(1, n // 8)):
            c.create_text(X(i), H - 2, anchor="s", text=rows[i]["time"][11:], fill="gray",
                          font=(theme.SANS, 9))

    _tick_err = ""

    def _tick(self):
        try:
            self._tick_work()
        except Exception as e:                # one bad value must not freeze the waterfall for good
            if str(e) != self._tick_err:
                self._tick_err = str(e)
                self.app._log(f"[RX P4] {type(e).__name__}: {e}", "error")
        finally:
            self.tab.after(100, self._tick)

    def _corr(self):
        """LNB correction field, 0 while it holds no number."""
        try:
            return float(self.lnb_corr_hz.get() or 0)
        except ValueError:
            return 0.0

    def _tick_work(self):
        hist, new = self.rx.snapshot()
        tx, rx = self._tx_dl(), self._rx_dl()
        if tx is not None and rx is not None:
            self.tx_info.set(tr("TX is on the receive frequency") if abs(tx - rx) < 1 else tr("TX is {0:+.0f} Hz off the receive frequency").format(tx - rx)
                             if abs(tx - rx) < 10000 else tr("TX is {0:+.1f} kHz off the receive frequency").format((tx - rx) / 1000))
            if self._drag is None and self._bl_n % 5 == 0:
                self._draw_overlay()           # the TX may also change elsewhere
        self._bl_n += 1
        if self._bl_n % 5 == 0:
            self.own.update()
        if self.active and self.p4af.get():
            self._p4af_sync()
        p4bl = time.monotonic() - getattr(self, "_p4bl_t", 0.0) < 3.0
        if self.active and self.bl_var.get() and not p4bl and self._bl_n % 10 == 0:
            self._beacon_step(hist)
        if self._dirty:
            self._dirty = False
            self._render(hist)                 # view or colours changed: everything
        elif new:
            self._render(hist, new)            # only the new rows
        if self.active:
            age = time.monotonic() - self.rx.last_rx if self.rx.last_rx else None
            st = tr("no data") if age is None or age > 1.5 else tr("{0:.1f} kpairs/s").format(self.rx.rate_pairs / 1000)
            ptt = getattr(self.app, "ptt_on_var", None)
            if (age is None or age > 0.3) and (self.app._rf or ptt is not None and ptt.get()):
                st = tr("ON AIR – receiver paused")
            lr, _d, _fs = self._lr()
            self.status.set(st + (tr(" · {0} packets lost").format(self.rx.lost) if self.rx.lost else ""))
            self.detail.set(tr("Receiver: {0}, packets {1}, lost {2}, LR centre {3:.4f} MHz, dial {4} kHz {5}, "
                               "filter {6}").format(st, self.rx.packets, self.rx.lost, (lr + self._lo_hz()) / 1000000.0, self.dl_khz.get(), self.mode.get(), self.filt_name.get()))
            if self.rx.nb_on:
                self.nb_info.set(tr("blanked: {0:.2f} %").format(self.rx.nb_blanked / max(self.rx.packets * 256, 1) * 100))
