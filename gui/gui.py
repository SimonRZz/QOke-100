#!/usr/bin/env python3
"""
QO-100 transceiver GUI (ESP32-P4 + LR2021 / SX1280)

Main window: receiver with waterfall (p4_rx.py) and TX panel. Everything needed less often
sits in secondary windows (menu "Windows"), built at start and only hidden when closed.

Started from the GUI of SP8ESA (https://github.com/SP8ESA/SX1280_QO100_SSB_TX), CC BY-NC 4.0; changed and extended by SimonRZz
Installation: see README.md
"""

import collections
import json
import math
import os
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import threading
import time
import queue
import socket
import re
import ctypes
import ctypes.util
import sys
from dataclasses import dataclass
from typing import Optional

from i18n import tr
import theme
import i18n
import osdep
from gui_widgets import (EditEntry, LabeledScale, LevelMeter, ToolWindow, TxStrip, fit_geometry, info_rows, line, load_cfg,
                         scale, segments, tip, update_cfg)

try:
    import serial
    import serial.tools.list_ports
    HAS_SERIAL = True
except ImportError:
    serial = None
    HAS_SERIAL = False

try:
    import numpy as np
    HAS_NUMPY = True
except ImportError:
    HAS_NUMPY = False

if HAS_NUMPY:
    from p4_alc import SpeechLevel

try:
    import pyaudio
    HAS_AUDIO = HAS_NUMPY
except ImportError:
    HAS_AUDIO = False


# suppress the ALSA error messages
def _suppress_alsa_errors():
    try:
        lib = ctypes.util.find_library('asound')
        if not lib:
            return
        asound = ctypes.cdll.LoadLibrary(lib)
        _CB_TYPE = ctypes.CFUNCTYPE(
            None,
            ctypes.c_char_p,
            ctypes.c_int,
            ctypes.c_char_p,
            ctypes.c_int,
            ctypes.c_char_p,
        )
        sys.modules[__name__]._alsa_error_cb = _CB_TYPE(lambda *a: None)
        asound.snd_lib_error_set_handler(sys.modules[__name__]._alsa_error_cb)
    except Exception:
        pass

_suppress_alsa_errors()


MORSE_TABLE = {
    '.-':'A',    '-...':'B',  '-.-.':'C',  '-..':'D',
    '.':'E',     '..-.':'F',  '--.':'G',   '....':'H',
    '..':'I',    '.---':'J',  '-.-':'K',   '.-..':'L',
    '--':'M',    '-.':'N',    '---':'O',   '.--.':'P',
    '--.-':'Q',  '.-.':'R',   '...':'S',   '-':'T',
    '..-':'U',   '...-':'V',  '.--':'W',   '-..-':'X',
    '-.--':'Y',  '--..':'Z',
    '.----':'1', '..---':'2', '...--':'3', '....-':'4',
    '.....':'5', '-....':'6', '--...':'7', '---..':'8',
    '----.':'9', '-----':'0',
    '.-.-.-':'.', '--..--':',', '..--..':'?', '.----.': "'",
    '-..-.':'/',  '---...':':',  '-.--.':'(',  '-.--.-':')',
    '.-...':'&',  '-...-':'=',   '.-.-.':'+',  '-....-':'-',
    '.-..-.':'"', '.--.-.':'@',
}

# Inverse table: char → morse code string (for text-to-CW sending)
MORSE_CODE = {v: k for k, v in MORSE_TABLE.items()}
MORSE_CODE[' '] = ' '  # word space

READABLE_PINS = ['CTS', 'DSR', 'RI', 'CD']

QO100_LO_HZ = 8_089_500_100  # Measured QO-100 transponder LO offset, nominal 8089.5 MHz


@dataclass
class TxConfig:
    freq_hz: float = 2_400_400_000.0
    ppm: float = 0.0
    tx_power_dbm: int = 3          # 2 mW: SG Labs PA v3 (RF VOX from 1 mW)
    tx_enabled: bool = True
    enable_bp: bool = True
    enable_eq: bool = True
    enable_comp: bool = True
    bp_lo_hz: float = 50.0
    bp_hi_hz: float = 2700.0
    bp_stages: int = 7
    eq_low_hz: float = 190.0
    eq_low_db: float = -2.0
    eq_high_hz: float = 1700.0
    eq_high_db: float = 13.5
    comp_thr_db: float = -2.5
    comp_ratio: float = 6.1
    comp_attack_ms: float = 41.1
    comp_release_ms: float = 1595.0
    comp_makeup_db: float = 0.0
    comp_knee_db: float = 16.5
    comp_out_limit: float = 0.940
    amp_gain: float = 1.1
    amp_min_a: float = 0.000002


P4_TCP_PORT = 7300
P4_DISCOVERY_PORT = 7301


class TcpLink:
    """The ESP32-P4 over Ethernet. Same byte stream as the CH343 UART, so it
    offers the few pyserial methods SerialWorker uses."""

    def __init__(self, host, port=P4_TCP_PORT, timeout=0.1):
        self.sock = socket.create_connection((host, port), timeout=3.0)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        # a silently dead link (P4 off, cable, EMI) errors out after ~8 s -> auto reconnect
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        for opt, val in (("TCP_KEEPALIVE" if osdep.MAC else "TCP_KEEPIDLE", 5), ("TCP_KEEPINTVL", 1), ("TCP_KEEPCNT", 3)):
            if hasattr(socket, opt):
                self.sock.setsockopt(socket.IPPROTO_TCP, getattr(socket, opt), val)
        self.sock.settimeout(timeout)
        self.is_open = True

    def read(self, n):
        try:
            data = self.sock.recv(n)
        except socket.timeout:
            return b""
        if not data:
            self.is_open = False
            raise ConnectionError("network connection closed by P4")
        return data

    def write(self, data):
        self.sock.sendall(data)
        return len(data)

    def flush(self):
        pass

    def close(self):
        self.is_open = False
        try: self.sock.shutdown(socket.SHUT_RDWR)
        except OSError: pass
        self.sock.close()


def parse_tcp_target(text):
    """'tcp://host:port', 'host:port' or 'host' -> (host, port), else None."""
    t = text.strip()
    if t.startswith("tcp://"):
        t = t[6:]
    if not t or " " in t or "/" in t:
        return None
    host, sep, port = t.rpartition(":")
    if not sep:
        host, port = t, str(P4_TCP_PORT)
    if not host or not port.isdigit():
        return None
    return host, int(port)


def _broadcast_addresses():
    """255.255.255.255 leaves only via the default route (often WLAN), so
    also address each interface's own subnet broadcast, e.g. a direct cable."""
    out = ["255.255.255.255"]
    try:
        out += osdep.broadcasts(osdep.interface_text())
    except Exception:
        pass
    return list(dict.fromkeys(out))


def discover_p4_network(timeout=0.4):
    """Broadcast 'QO100?' and collect P4 replies: [(url, label), ...]."""
    found = {}
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        s.settimeout(0.05)
        for target in _broadcast_addresses():
            try: s.sendto(b"QO100?", (target, P4_DISCOVERY_PORT))
            except OSError: pass
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                data, addr = s.recvfrom(256)
            except socket.timeout:
                continue
            kv = dict(p.split("=", 1) for p in data.decode(errors="replace").split() if "=" in p)
            port = int(kv.get("port", P4_TCP_PORT))
            busy = tr(" – in use") if kv.get("client") == "1" else ""
            found[addr[0]] = (f"tcp://{addr[0]}:{port}",
                              tr("ESP32-P4 network {0}:{1}{2}").format(addr[0], port, busy))
        s.close()
    except OSError:
        pass
    return list(found.values())


class SerialWorker:
    time_sink = None                  # called in the reader thread with "TIME:" lines

    def __init__(self, rx_queue: queue.Queue):
        self.rx_queue = rx_queue
        self.ser = None
        self.thread = None
        self.stop_evt = threading.Event()
        self.lock = threading.Lock()
        # Called from the reader thread with the raw int16-LE bytes of each
        # audio frame ('rx stream'). Must be quick and thread-safe.
        self.audio_sink = None

    def is_connected(self):
        port, reader = self.ser, self.thread
        return (port is not None and port.is_open
                and reader is not None and reader.is_alive())

    def connect(self, port, baud=115200):
        tcp = parse_tcp_target(port) if port.startswith("tcp://") else None
        if not tcp and not HAS_SERIAL:
            raise RuntimeError("pyserial not installed")
        with self.lock:
            if self.is_connected():
                return
            if tcp:
                self.ser = TcpLink(*tcp)
            else:
                self.ser = serial.Serial(port=port, baudrate=baud, timeout=0.1, write_timeout=0.5)
            # Each reader owns its port and stop event. Reconnecting must not
            # revive an old reader by clearing the event it was waiting on.
            self.stop_evt = threading.Event()
            self.thread = threading.Thread(target=self._rx_loop,
                                           args=(self.ser, self.stop_evt), daemon=True)
            self.thread.start()

    def disconnect(self):
        with self.lock:
            self.stop_evt.set()
            s = self.ser
            self.ser = None
            self.thread = None
        if s:
            try: s.close()
            except: pass

    def send_line(self, line):
        line = line.strip()
        if not line:
            return
        data = (line + "\r\n").encode("utf-8", errors="replace")
        with self.lock:
            if not self.is_connected():
                raise RuntimeError("Not connected")
            self.ser.write(data)
            self.ser.flush()

    def send_audio_frame(self, pcm):
        """Send 8 kHz mono PCM16LE to the ESP32-P4 over its CH343 UART."""
        if len(pcm) % 2 or not 0 < len(pcm) // 2 <= 255:
            raise ValueError("Audio frame must contain 1..255 mono samples")
        frame = b"\xff\xa6" + bytes((len(pcm) // 2,)) + pcm
        with self.lock:
            if not self.is_connected():
                raise RuntimeError("Not connected")
            self.ser.write(frame)

    def _split_frames(self, raw, text):
        # Binary audio frames FF A5 <n> <n x int16 LE> sit between text lines.
        # 0xFF never occurs in UTF-8, so the first FF starts a frame.
        while True:
            i = raw.find(b"\xff")
            if i < 0:
                text.extend(raw); raw.clear(); return
            if i:
                text.extend(raw[:i]); del raw[:i]
            if len(raw) < 3:
                return
            if raw[1] != 0xA5:
                del raw[0]; continue
            need = 3 + 2 * raw[2]
            if len(raw) < need:
                return
            data = bytes(raw[3:need]); del raw[:need]
            sink = self.audio_sink
            if sink is not None:
                try: sink(data)
                except Exception: pass

    def _rx_loop(self, port, stop_evt):
        buf = bytearray()
        raw = bytearray()
        try:
            while not stop_evt.is_set():
                chunk = port.read(4096)
                with self.lock:
                    if self.ser is not port or self.stop_evt is not stop_evt:
                        break
                if chunk:
                    raw.extend(chunk)
                    self._split_frames(raw, buf)
                    while b"\n" in buf:
                        line, _, rest = buf.partition(b"\n")
                        buf = bytearray(rest)
                        txt = line.decode("utf-8", errors="replace").rstrip("\r")
                        if txt.startswith("TIME:"):
                            if self.time_sink is not None:
                                self.time_sink(txt, time.time())
                            continue
                        with self.lock:
                            if self.ser is not port or self.stop_evt is not stop_evt:
                                return
                            self.rx_queue.put(txt)
                else:
                    time.sleep(0.01)
        except Exception as e:
            with self.lock:
                # A late error from an old reader must not disconnect a newer
                # port or mark its connection as failed.
                if self.ser is port and self.stop_evt is stop_evt:
                    self.ser = None
                    self.thread = None
                    stop_evt.set()
                    self.rx_queue.put(f"[SERIAL ERROR] {e}")
        finally:
            with self.lock:
                if self.ser is port and self.stop_evt is stop_evt:
                    self.ser = None
                    self.thread = None
                    stop_evt.set()
            try:
                port.close()
            except Exception:
                pass


class AudioEngine:
    def __init__(self):
        self.sample_rate = 44100
        self.tone_freq   = 700
        self.volume      = 0.5
        self._playing    = False
        self._lock       = threading.Lock()
        self._running    = False
        self._thread     = None
        self.pa          = None
        self.available   = False

        if not HAS_AUDIO:
            return
        try:
            self.pa = pyaudio.PyAudio()
            self._running = True
            self.available = True
            self._thread = threading.Thread(target=self._watchdog, daemon=True)
            self._thread.start()
        except Exception as e:
            print(f"Audio init: {e}")

    _CHUNK    = 256          # samples per buffer (≈5.8 ms @ 44100 Hz)
    _RAMP_MS  = 8            # attack/release ramp length in milliseconds

    def _open_stream(self):
        try:
            return self.pa.open(
                format=pyaudio.paInt16, channels=1,
                rate=self.sample_rate, output=True,
                frames_per_buffer=self._CHUNK)
        except Exception:
            # pa selbst neu initialisieren
            try: self.pa.terminate()
            except: pass
            try:
                self.pa = pyaudio.PyAudio()
                return self.pa.open(
                    format=pyaudio.paInt16, channels=1,
                    rate=self.sample_rate, output=True,
                    frames_per_buffer=self._CHUNK)
            except Exception:
                return None

    def _watchdog(self):
        while self._running:
            stream = self._open_stream()
            if stream is None:
                time.sleep(2.0)
                continue
            self._stream_loop(stream)
            if self._running:
                time.sleep(0.5)

    def _stream_loop(self, stream):
        chunk        = self._CHUNK
        ramp_samples = max(1, int(self.sample_rate * self._RAMP_MS / 1000))
        max_step     = chunk / ramp_samples   # max volume change per chunk
        current_vol  = 0.0
        phase        = 0
        try:
            while self._running:
                with self._lock:
                    target = self.volume if self._playing else 0.0
                    freq   = self.tone_freq
                # Linear ramp: spread the volume change evenly across the chunk
                # so there are no amplitude steps at chunk boundaries → no clicks.
                delta   = max(min(target - current_vol, max_step), -max_step)
                env     = np.linspace(current_vol, current_vol + delta,
                                      chunk, endpoint=False, dtype=np.float32)
                current_vol += delta
                t = (np.arange(chunk, dtype=np.float32) + phase) / self.sample_rate
                s = (np.sin(2 * np.pi * freq * t) * env * 32767).astype(np.int16)
                phase = (phase + chunk) % self.sample_rate
                try:
                    stream.write(s.tobytes(), exception_on_underflow=False)
                except Exception:
                    return
        except Exception:
            return
        finally:
            try: stream.stop_stream()
            except: pass
            try: stream.close()
            except: pass

    def on(self):
        with self._lock: self._playing = True

    def off(self):
        with self._lock: self._playing = False

    def set_freq(self, f):
        with self._lock: self.tone_freq = max(200, min(2000, int(f)))

    def set_vol(self, v):
        with self._lock: self.volume = max(0.0, min(1.0, float(v)))

    def close(self):
        self._running = False
        self._playing = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        if self.pa:
            try: self.pa.terminate()
            except: pass


class SerialAudioCapture:
    """Capture a chosen PC input and forward PCM frames to the P4 UART."""

    def __init__(self, worker, events):
        self.worker = worker
        self.events = events
        self.thread = None
        self.stop_evt = threading.Event()
        self.pa = None
        self.peak = 0.0                      # largest sample (0..1) since the display took it, see take_peak
        self.heard = 0.0                     # when there was last anything but digital silence
        self.auto = False                    # automatic level (p4_alc), set by the GUI together with
        self.eq = None                       # the equalizer of the P4
        self.alc = None

    def take_peak(self):
        p, self.peak = self.peak, 0.0
        return p

    def _measure(self, pcm):
        a = np.frombuffer(pcm, dtype="<i2")
        p = float(np.abs(a.astype(np.int32)).max()) / 32768 if len(a) else 0.0
        self.peak = max(self.peak, p)
        if p > 0.0005:                       # -66 dBFS: any open microphone has more noise than that
            self.heard = time.monotonic()

    def devices(self):
        if not HAS_AUDIO:
            return []
        pa = pyaudio.PyAudio()
        try:
            return [(i, pa.get_device_info_by_index(i)["name"])
                    for i in range(pa.get_device_count())
                    if pa.get_device_info_by_index(i)["maxInputChannels"] > 0]
        finally:
            pa.terminate()

    def start(self, device_index):
        if not HAS_AUDIO:
            raise RuntimeError("pyserial, pyaudio and numpy are required")
        if self.thread and self.thread.is_alive():
            return
        self.stop_evt = threading.Event()
        self.thread = threading.Thread(target=self._run, args=(device_index,), daemon=True)
        self.thread.start()

    def _run(self, device_index):
        stream = None
        try:
            self.pa = pyaudio.PyAudio()
            device = self.pa.get_device_info_by_index(device_index)
            source_rate = 8000
            try:
                stream = self.pa.open(format=pyaudio.paInt16, channels=1, rate=8000,
                                      input=True, input_device_index=device_index,
                                      frames_per_buffer=160)
            except Exception:
                source_rate = int(device["defaultSampleRate"])
                stream = self.pa.open(format=pyaudio.paInt16, channels=1,
                                      rate=source_rate, input=True,
                                      input_device_index=device_index,
                                      frames_per_buffer=round(source_rate / 50))
            source_frames = round(source_rate / 50)
            self.peak, self.heard = 0.0, time.monotonic()
            if source_rate != 8000:
                taps = 63
                cutoff = 3600 / source_rate
                n = np.arange(taps, dtype=np.float64) - (taps - 1) / 2
                kernel = 2 * cutoff * np.sinc(2 * cutoff * n) * np.hamming(taps)
                kernel /= kernel.sum()
                tail = np.zeros(taps - 1, dtype=np.float64)
            self.events.put(f"[AUDIO] PCM input active ({source_rate} → 8000 Hz)")
            while not self.stop_evt.is_set():
                pcm = stream.read(source_frames, exception_on_overflow=False)
                if source_rate != 8000:
                    samples = np.frombuffer(pcm, dtype="<i2").astype(np.float64)
                    filtered = np.convolve(np.concatenate((tail, samples)), kernel,
                                           mode="valid")
                    tail = np.concatenate((tail, samples))[-(taps - 1):]
                    positions = np.arange(160) * (len(samples) / 160)
                    down = np.interp(positions, np.arange(len(filtered)), filtered)
                    pcm = np.clip(np.rint(down), -32768, 32767).astype("<i2").tobytes()
                self._measure(pcm)
                if self.auto:
                    if self.alc is None:
                        self.alc = SpeechLevel(self.eq)
                    elif self.alc.eq_set != self.eq:
                        self.alc.set_eq(self.eq)
                    pcm = self.alc.process(pcm)
                else:
                    self.alc = None
                self.worker.send_audio_frame(pcm)
        except Exception as exc:
            if not self.stop_evt.is_set():
                self.events.put(f"[AUDIO ERROR] {exc}")
        finally:
            if stream:
                try: stream.stop_stream(); stream.close()
                except Exception: pass
            if self.pa:
                self.pa.terminate()
                self.pa = None
            self.events.put("[AUDIO] PCM input stopped")

    def stop(self):
        self.stop_evt.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)


# FTx test beacon. Tones for "CQ DE DL1OOO" from ft8_lib (FT8 checked against
# WSJT-X ft8code). FT2 uses the FT4 frame with half the symbol length.
def ftx_tones(mode, msg):
    """Channel symbols of a message (FT2 = the FT4 symbols at twice the speed), or None: ft8code of WSJT-X is needed."""
    from p4_ft import ft4_tones, ft8_tones
    return ft8_tones(msg) if mode == "FT8" else ft4_tones(msg)


# mode: (samples/symbol at 8 kHz, GFSK BT, T/R period s, full-symbol ramp)
FTX_MODES = {"FT8": (1280, 2.0, 15.0, False),
             "FT4": (384, 1.0, 7.5, True),
             "FT2": (192, 1.0, 3.75, True)}


def ftx_wave(mode, symbols, f0=1500.0, fs=8000, amp=0.4):
    """Continuous-phase GFSK waveform as in WSJT-X gen_ft8wave/gen_ft4wave."""
    from math import erf, pi, sqrt, log
    nsps, bt, _, full_ramp = FTX_MODES[mode]
    tones = np.array([int(c) for c in symbols], dtype=np.float64)
    n = len(tones)
    k = pi * sqrt(2 / log(2))
    tt = np.arange(3 * nsps) / nsps - 1.5
    pulse = np.array([(erf(k * bt * (t + 0.5)) - erf(k * bt * (t - 0.5))) / 2 for t in tt])
    dphi_peak = 2 * pi / nsps                      # h = 1
    dphi = np.full((n + 2) * nsps, 2 * pi * f0 / fs)
    for i, t in enumerate(tones):
        dphi[i * nsps:(i + 3) * nsps] += dphi_peak * t * pulse
    dphi[:2 * nsps] += dphi_peak * tones[0] * pulse[nsps:]
    dphi[n * nsps:] += dphi_peak * tones[-1] * pulse[:2 * nsps]
    phi = np.concatenate(([0.0], np.cumsum(dphi[nsps:nsps + n * nsps])[:-1]))
    w = np.sin(phi)
    nr = nsps if full_ramp else nsps // 8
    env = (1 - np.cos(np.pi * np.arange(nr) / nr)) / 2
    w[:nr] *= env
    w[-nr:] *= env[::-1]
    return np.clip(np.rint(w * amp * 32767), -32768, 32767).astype("<i2")


class FtxBeacon:
    """Sends the FTx waveform as 8 kHz PC audio in every UTC T/R period."""
    LEAD = 0.12          # seconds the audio runs ahead of the P4 (its ring holds 0.5 s)

    def __init__(self, worker, events):
        self.worker, self.events = worker, events
        self.clock = time.time
        self.thread, self.stop_evt = None, threading.Event()
        self.state = ""

    def running(self):
        return bool(self.thread and self.thread.is_alive())

    def start(self, mode, msg, symbols, f0, every_other):
        self.stop()
        self.msg = msg
        self.stop_evt = threading.Event()
        wave = ftx_wave(mode, symbols, f0)
        self.thread = threading.Thread(target=self._run, args=(mode, wave, every_other), daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_evt.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)
        self.state = ""

    def _run(self, mode, wave, every_other):
        period = FTX_MODES[mode][2]
        start_off = 0.5          # TX starts 0.5 s into the period (DT = 0)
        sent = 0
        self.events.put(f"[FTX] {mode} '{self.msg}' {len(wave) / 8000:.2f} s every "
                        f"{period * (2 if every_other else 1):g} s")
        try:
            while not self.stop_evt.is_set():
                now = self.clock()
                slot = int(now // period) + 1
                if every_other and slot % 2:
                    slot += 1
                t0 = slot * period + start_off
                self.state = f"{mode}: next {time.strftime('%H:%M:%S', time.gmtime(t0))}.{int(t0 % 1 * 10)} UTC"
                while self.clock() < t0 - self.LEAD:
                    if self.stop_evt.wait(min(0.05, t0 - self.LEAD - self.clock() + 0.001)):
                        return
                self.state = f"{mode}: TX  (#{sent + 1})"
                for i in range(0, len(wave), 160):
                    due = t0 + i / 8000 - self.LEAD
                    d = due - self.clock()
                    if d > 0 and self.stop_evt.wait(d):
                        return
                    self.worker.send_audio_frame(wave[i:i + 160].tobytes())
                sent += 1
                # make sure the next period is not chosen before this one is over
                end = t0 + len(wave) / 8000
                if self.stop_evt.wait(max(0.0, end - self.clock())):
                    return
        except Exception as exc:
            self.events.put(f"[FTX ERROR] {exc}")
        finally:
            self.state = ""
            self.events.put(f"[FTX] stopped after {sent} transmissions")


class KeyReader:
    def __init__(self, port, baud, dit_pin, dah_pin, active_low):
        self.port       = port
        self.baud       = baud
        self.dit_pin    = dit_pin.upper()
        self.dah_pin    = dah_pin.upper() if dah_pin else None
        self.active_low = active_low
        self.ser        = None

    def connect(self):
        try:
            self.ser = serial.Serial(
                self.port, self.baud,
                timeout=0, dsrdtr=False, rtscts=False)
            self.ser.dtr = True
            self.ser.rts = True
            return True, ""
        except Exception as e:
            self.ser = None
            return False, str(e)

    def _pin(self, name):
        if not self.ser or name not in READABLE_PINS:
            return False
        try:
            raw = {'CTS': self.ser.cts, 'DSR': self.ser.dsr,
                   'RI':  self.ser.ri,  'CD':  self.ser.cd}[name]
            return (not raw) if self.active_low else raw
        except:
            return False

    def read(self):
        return self._pin(self.dit_pin), \
               (self._pin(self.dah_pin) if self.dah_pin else False)

    def disconnect(self):
        if self.ser:
            try: self.ser.close()
            except: pass
            self.ser = None


class Keyer:
    """Keyer for a paddle at the PC; same logic as p4_tx/main/keyer.c (host test there). tick() may be called
    irregularly: elements follow a schedule, and the callbacks get the planned time of the edge in ms (monotonic)."""
    STRAIGHT, IAMBIC_A, IAMBIC_B = 0, 1, 2
    CLOSE_MS, OPEN_MS = 3.0, 6.0            # contact bounce: steady for this long

    def __init__(self):
        self.mode, self.wpm, self.weight = self.IAMBIC_A, 18, 3.0
        self.cb_key_on = self.cb_key_off = self.cb_char = self.cb_word_sp = None
        self._lock = threading.Lock()
        self._update_timing()
        self._clear()

    def _clear(self):
        self._state, self._t, self._t_on, self._key = 'IDLE', 0.0, 0.0, False
        self._sym_buf = ''
        self._want = [False, False]         # dit, dah
        self._was_dit = False
        self._stable, self._since = [False, False], [None, None]

    def _update_timing(self):
        self.dit_ms = 1200.0 / self.wpm
        self.dah_ms = self.dit_ms * self.weight

    def set_wpm(self, w):
        self.wpm = max(5, min(60, int(w)))
        self._update_timing()

    def set_weight(self, w):
        self.weight = max(2.0, min(5.0, float(w)))
        self._update_timing()

    def set_mode(self, m):
        self.mode = m

    def _set(self, on, t):
        self._key = on
        if on:
            self._t_on = t
        cb = self.cb_key_on if on else self.cb_key_off
        if cb:
            cb(t)

    def _start(self, dit, t):
        self._want = [False, False]
        self._was_dit, self._state = dit, 'ELEMENT'
        self._t = t + (self.dit_ms if dit else self.dah_ms)
        self._set(True, t)

    def _gap(self, now):
        """After the last element: character after 2 dots (clean gap: 3), word after 5 (7)."""
        if self._state == 'CHAR' and now - self._t >= 2 * self.dit_ms:
            ch, self._sym_buf, self._state = MORSE_TABLE.get(self._sym_buf, '?'), '', 'WORD'
            if self.cb_char:
                self.cb_char(ch)
        elif self._state == 'WORD' and now - self._t >= 5 * self.dit_ms:
            self._state = 'IDLE'
            if self.cb_word_sp:
                self.cb_word_sp()

    def tick(self, dit_in, dah_in, now=None):
        with self._lock:
            now = time.monotonic() * 1000.0 if now is None else now
            for i, raw in enumerate((bool(dit_in), bool(dah_in))):
                if raw == self._stable[i]:
                    self._since[i] = None
                elif self._since[i] is None:
                    self._since[i] = now
                elif now - self._since[i] >= (self.CLOSE_MS if raw else self.OPEN_MS):
                    self._stable[i], self._since[i] = raw, None
                    if raw:
                        self._want[i] = True             # a tap is remembered in both modes
            dit, dah = self._stable
            if self.mode == self.STRAIGHT:
                self._want = [False, False]
                if dit and not self._key:
                    self._state = 'ELEMENT'
                    self._set(True, now)
                elif not dit and self._key:
                    self._sym_buf += '.' if now - self._t_on < 2 * self.dit_ms else '-'
                    self._set(False, now)
                    self._state, self._t = 'CHAR', now
                elif not dit:
                    self._gap(now)
                return self._key
            if self._state == 'ELEMENT':
                if self.mode == self.IAMBIC_B:           # squeeze: the opposite paddle held during the element
                    if self._was_dit and dah:
                        self._want[1] = True
                    if not self._was_dit and dit:
                        self._want[0] = True
                if now >= self._t:
                    if now - self._t > 60:               # PC stalled: go on from here instead of catching up
                        self._t = now
                    self._sym_buf += '.' if self._was_dit else '-'
                    self._set(False, self._t)
                    self._t += self.dit_ms
                    self._state = 'SPACE'
            elif self._state == 'SPACE':
                if now >= self._t:
                    if now - self._t > 60:
                        self._t = now
                    a, b = self._want[0] or dit, self._want[1] or dah
                    if a or b:
                        self._start(not self._was_dit if a and b else a, self._t)
                    else:
                        self._t -= self.dit_ms
                        self._state = 'CHAR'
            else:
                self._gap(now)
                a, b = self._want
                if a or b:
                    self._start(a and not (b and self._was_dit), now)
            return self._key

    def get_sym_buf(self):
        return self._sym_buf

    def reset(self):
        with self._lock:
            was = self._key
            self._clear()
            if was and self.cb_key_off:
                self.cb_key_off(time.monotonic() * 1000.0)


class RxAudioPlayer:
    """Receive audio (P4 demodulator in the GUI or audio frames), 8 kHz int16.

    Plays it on the PC (upsampled to 48 kHz), keeps the last second for the
    spectrum and level display, and can record a WAV. The 8000 Hz source and
    the sound card's 48000 Hz are two clocks, so the queue is kept between
    40 and 300 ms by dropping or repeating, which is inaudible for this use.
    """
    FS = 8000
    OUT_FS = 48000

    def __init__(self):
        self.lock = threading.Lock()
        self.q = bytearray()           # pending int16 at 8 kHz
        self.hist = np.zeros(self.FS, dtype=np.float32)
        self.samples_total = 0
        self.gain = 1.0                # linear PC-side gain
        self.volume = 0.5
        self.play = True
        self.wav = None
        self.pa = None
        self.stream = None
        self.running = False
        self.thread = None
        self.underruns = 0
        self.prime_s = 0.04            # queue before (re)starting; the P4 receiver sets more
        self.limiting_db = 0.0         # how far the playback limiter pulls down
        self._last = 0.0
        self._restart = True           # next block fades in
        self._jumped = False           # queue was cut back, the data jumps
        self.taps = []                 # callables fed with every block (WSJT-X bridge)

    def feed(self, data: bytes):
        for tap in list(self.taps):
            try: tap(data)
            except Exception: pass
        a = np.frombuffer(data, dtype="<i2")
        with self.lock:
            self.samples_total += len(a)
            f = a.astype(np.float32) / 32768.0
            self.hist = np.concatenate((self.hist[len(f):], f))
            if self.play:
                self.q.extend(data)
                if len(self.q) > 2 * int((0.26 + self.prime_s) * self.FS):   # far behind
                    del self.q[:len(self.q) - 2 * int((0.06 + self.prime_s) * self.FS)]
                    self._jumped = True
            if self.wav is not None:
                try: self.wav.writeframes(data)
                except Exception: pass

    def snapshot(self):
        with self.lock:
            return self.hist.copy(), self.samples_total

    def start(self):
        if not HAS_AUDIO or self.running:
            return   # without pyaudio: spectrum, level and recording still work
        try:
            if self.pa is None:
                self.pa = pyaudio.PyAudio()
            self.stream = self.pa.open(format=pyaudio.paInt16, channels=1,
                                       rate=self.OUT_FS, output=True,
                                       frames_per_buffer=960)
        except Exception as e:
            print(f"RX audio: {e}")
            self.stream = None
            return
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False
        if self.thread:
            self.thread.join(timeout=1.0)
        self.thread = None
        if self.stream:
            try: self.stream.stop_stream(); self.stream.close()
            except Exception: pass
        self.stream = None

    LIM_CEIL = 0.89 * 32767            # limiter target, about -1 dBFS
    LIM_RELEASE = 10 ** (0.3 / 20)     # recovery per 20 ms block: 15 dB/s

    def _loop(self):
        # Playback only - recording and the spectrum use the raw samples. Three
        # things here used to make clicks of their own: hard clipping above full
        # scale, 20 ms of zeros on an underrun, and a jump when the queue was cut
        # back. Now a peak limiter keeps the level below full scale, an underrun
        # fades out from the last sample, and every restart or jump fades in.
        n_in = 160                         # 20 ms at 8 kHz -> 960 at 48 kHz
        n_out = n_in * 6
        x_src = np.arange(n_in + 1, dtype=np.float32)
        x_dst = (np.arange(n_out, dtype=np.float32) + 1.0) / 6.0
        ramp = np.linspace(0.0, 1.0, n_out, dtype=np.float32)
        fade = 240                         # 5 ms at 48 kHz
        primed = False
        lim = 1.0                          # current limiter gain
        g_prev = None
        tail = 0.0                         # last output sample, for fades
        while self.running:
            blk = None
            prime = 2 * int(self.prime_s * self.FS)   # bytes to wait for before (re)starting
            with self.lock:
                have = len(self.q)
                if have >= 2 * n_in and (primed or have >= prime):
                    blk = np.frombuffer(bytes(self.q[:2 * n_in]), dtype="<i2").astype(np.float32)
                    del self.q[:2 * n_in]
                    primed = True
                else:
                    primed = False
                jumped, self._jumped = self._jumped, False
                g = self.gain * self.volume
            if g_prev is None:
                g_prev = g
            if blk is None:
                self.underruns += 1
                out = np.zeros(n_out, dtype=np.float32)
                out[:fade] = tail * np.linspace(1.0, 0.0, fade, dtype=np.float32)
                tail = 0.0
                self._restart = True
            else:
                if self._restart or jumped:
                    self._last = float(blk[0])   # no step from stale data
                src = np.concatenate(([self._last], blk))
                y = np.interp(x_dst, x_src, src)
                self._last = float(blk[-1])
                # slider changes as a ramp, not a step
                y *= g_prev + (g - g_prev) * ramp
                g_prev = g
                # peak limiter: down at once (ramped over the block), up slowly
                pk = float(np.max(np.abs(y))) + 1e-9
                want = min(1.0, self.LIM_CEIL / pk)
                new = want if want < lim else min(want, lim * self.LIM_RELEASE)
                y *= lim + (new - lim) * ramp
                lim = new
                self.limiting_db = -20.0 * np.log10(lim)
                if self._restart or jumped:
                    w = np.linspace(0.0, 1.0, fade, dtype=np.float32)
                    y[:fade] = y[:fade] * w + tail * (1.0 - w)
                    self._restart = False
                # soft knee as the last safety net instead of a hard cut
                y = 32767.0 * np.tanh(y / 32767.0)
                tail = float(y[-1])
                out = y
            out = out.astype(np.int16)
            try:
                self.stream.write(out.tobytes(), exception_on_underflow=False)
            except Exception:
                time.sleep(0.02)

    def record_start(self, path):
        import wave
        w = wave.open(path, "wb")
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(self.FS)
        with self.lock:
            self.wav = w

    def record_stop(self):
        with self.lock:
            w, self.wav = self.wav, None
        if w:
            try: w.close()
            except Exception: pass

    def close(self):
        self.record_stop()
        self.stop()
        if self.pa:
            try: self.pa.terminate()
            except Exception: pass
        self.pa = None


def list_serial_ports():
    if not HAS_SERIAL:
        return []
    ports = []
    for p in serial.tools.list_ports.comports():
        if p.vid == 0x1A86 and p.pid == 0x55D3:
            ports.insert(0, (p.device, f"ESP32-P4 {p.device} ({p.description})"))
        elif "SX1280" in p.description or "cafe:4073" in str(p.hwid).lower():
            ports.insert(0, (p.device, f"{p.device} ({p.description})"))
        else:
            ports.append((p.device, f"{p.device} ({p.description})"))
    return ports


class Debouncer:
    def __init__(self, tk_root, delay_ms, fn):
        self.root = tk_root
        self.delay_ms = delay_ms
        self.fn = fn
        self._after_id = None
        self._last_args = None
        self._last_kwargs = None

    def call(self, *args, **kwargs):
        self._last_args = args
        self._last_kwargs = kwargs
        if self._after_id is not None:
            try: self.root.after_cancel(self._after_id)
            except: pass
        self._after_id = self.root.after(self.delay_ms, self._fire)

    def _fire(self):
        self._after_id = None
        if self._last_args is not None:
            self.fn(*self._last_args, **(self._last_kwargs or {}))


def load_station():
    """(call sign, locator) from the settings file; once from the file of the FT window, where they used to be."""
    s = load_cfg().get("station")
    if not isinstance(s, dict):
        import p4_ft
        s = load_cfg(p4_ft.CFG_PATH)
        if s.get("call"):                                  # at once: the FT window does not write it any more
            update_cfg(station={"call": str(s["call"]), "grid": str(s.get("grid") or "")})
    return str(s.get("call") or ""), str(s.get("grid") or "")


class QO100ControlApp(ttk.Frame):
    FREQ_MIN_HZ = 2_400_000_000
    FREQ_MAX_HZ = 2_400_500_000
    NO_PORTS = tr("(no device found)")

    def __init__(self, master):
        # Tk opens an input context for every single widget; with some hundred of them
        # ibus-daemon runs at 100 % for a long time and the GUI hangs at start. Only
        # dead keys and compose sequences need this, umlauts work without it.
        master.tk.call("tk", "useinputmethods", "-displayof", master, 0)
        super().__init__(master)
        self.master = master
        self.config  = TxConfig()
        self.rx_queue = queue.Queue()
        self.worker  = SerialWorker(self.rx_queue)
        self.serial_audio = SerialAudioCapture(self.worker, self.rx_queue)
        self.ftx = FtxBeacon(self.worker, self.rx_queue)
        self.is_p4 = False
        self.debounced_send = Debouncer(master, 150, self._send_cmd_safe)

        self._status_updating = False  # guard against feedback loops during !S sync
        self._heartbeat_id   = None    # after() id for periodic status requests
        self._link_port      = None    # last port opened by Connect: target of the auto reconnect
        self._reconnect_id   = None    # after() id of the next reconnect attempt
        self._reconnect_n    = 0
        self._resume_rx      = False   # the P4 receiver was running when the link broke
        self._log_buf        = []      # (timestamp, tag, msg) — source of truth for the console
        self._cmd_history    = []
        self._cmd_hist_idx   = None

        self.audio       = AudioEngine()
        self.rxaudio     = RxAudioPlayer() if HAS_NUMPY else None
        if self.rxaudio is not None:
            self.worker.audio_sink = self.rxaudio.feed
        self.keyer       = Keyer()
        self.key_reader  = None
        self._cw_running      = False
        self._cw_thread       = None
        self._cw_text, self._cw_text_arm, self._cw_text_t = "", False, 0.0   # text the P4 is sending
        # FIX B: shared key state written only by _cw_loop (background thread),
        # read only by _cw_gui_update (GUI thread) – eliminates serial port race.
        self._cw_key_state = (False, False)
        self._cw_tx_active        = False  # True while firmware is in CW keyer mode

        # Keyer callbacks: sidetone + firmware keying (key 1 / key 0)
        # "kt" carries the planned time of the edge: the P4 plays it back with that rhythm, whatever delays the way
        def _on_key_on(t):
            self.audio.on()
            if self._cw_tx_active:
                try: self.worker.send_line(f"kt {t:.2f} 1")
                except Exception: pass
        def _on_key_off(t):
            self.audio.off()
            if self._cw_tx_active:
                for _ in range(3):                     # the key must not stay down
                    try:
                        self.worker.send_line(f"kt {t:.2f} 0")
                        break
                    except Exception:
                        time.sleep(0.01)
        self.keyer.cb_key_on  = _on_key_on
        self.keyer.cb_key_off = _on_key_off

        # transmit state as reported by the firmware, for the status strips
        self._rf      = False      # !S rf=: a transmitter is running
        self._car     = 0          # !V car=: 0 stream off, 1 carrier, 2 speech pause
        self._car_t   = 0.0
        self._pa_keyed = None      # !S paptt=: PTT line, None = unknown
        self._sx_missing = False   # !S sxmiss=: the chosen SX1280 does not answer, the P4 blocks TX
        self._tot, self._txlock = 0, False      # !S tot=: seconds of the running request, lock= after the time-out
        self._pa_bad_t = None      # since when PTT line and RF contradict each other
        self._freq_t = 0.0         # last frequency change made here
        self.on_quit  = master.destroy          # replaced by main()

        self.utc_off, self._time_sent, self._time_smp = None, None, []      # GPS time minus PC clock
        self.worker.time_sink = self._time_sink
        self.ftx.clock = self.utc
        self._create_variables()
        self._load_view()
        self._build_ui()
        self._update_freq_display()

        master.bind_all("<Escape>", self._cw_on_esc)

        self._tick_state()
        self._ask_time()
        if self.view_cfg.get("cat") and self.p4digi is not None:
            self.cat_var.set(self.p4digi.set_cat(True) is None)
        self._poll_rx()
        self._cw_gui_update()
        self.pack(fill="both", expand=True)

    def _create_variables(self):
        self.port_var    = tk.StringVar()
        # own station: the one place for call sign and locator (settings file, key "station")
        me = load_station()
        self.call_var = tk.StringVar(value=me[0])
        self.grid_var = tk.StringVar(value=me[1])
        self.lang_var = tk.StringVar(value=i18n.LANG)
        self.restart  = False                          # main() starts the program again
        self.status_var  = tk.StringVar(value=tr("Not connected"))
        self.mode_var    = tk.StringVar(value="usb")
        self.tune_var    = tk.BooleanVar(value=False)
        self.freq_mhz_var  = tk.DoubleVar(value=self.config.freq_hz / 1_000_000)
        self.freq_khz_var  = tk.StringVar(value=f"{self.config.freq_hz / 1000:.1f}")
        _dl0 = self.config.freq_hz + QO100_LO_HZ
        self.dl_khz_var    = tk.StringVar(value=f"{_dl0 / 1000:.1f}")
        self.ppm_var      = tk.DoubleVar(value=0.0)
        self.txpwr_var    = tk.IntVar(value=self.config.tx_power_dbm)
        self.txdev_var    = tk.StringVar(value="lr")    # firmware txdev (stored on the P4)
        self.paptt_var    = tk.StringVar(value="vox")   # PA keying: its RF VOX or PTT on GPIO23 (stored on the P4)
        self.paptt_state_txt = tk.StringVar(value="")
        # power amplifier behind the transmitter. Stored on the P4: whether there is one, the drive limit, its tables in
        # the predistortion. Stored here (settings file, key "pa"): name, gain and VOX threshold, only for the display.
        pa = load_cfg().get("pa")
        pa = pa if isinstance(pa, dict) else {}
        num = lambda k, d: float(pa[k]) if isinstance(pa.get(k), (int, float)) else d
        self.pa_on_var    = tk.BooleanVar(value=False)
        self.pa_max_var   = tk.StringVar(value="3")
        self.pa_lin_var   = tk.BooleanVar(value=True)
        self.pa_name_var  = tk.StringVar(value=str(pa.get("name") or "SG Labs PA2400 V3"))
        self.pa_gain_var  = tk.StringVar(value=f"{num('gain', 30):g}")
        self.pa_vox_var   = tk.StringVar(value=f"{num('vox', 1):g}")
        self.pa_hint_var  = tk.StringVar(value="")
        self.tx_enabled_var          = tk.BooleanVar(value=False)
        self.ptt_on_var              = tk.BooleanVar(value=False)
        self.scroll_tune_enabled_var = tk.BooleanVar(value=False)
        self.en_bp_var    = tk.BooleanVar(value=self.config.enable_bp)
        self.en_eq_var    = tk.BooleanVar(value=self.config.enable_eq)
        self.en_comp_var  = tk.BooleanVar(value=self.config.enable_comp)
        self.bp_lo_var    = tk.DoubleVar(value=self.config.bp_lo_hz)
        self.bp_hi_var    = tk.DoubleVar(value=self.config.bp_hi_hz)
        self.bp_stages_var = tk.IntVar(value=self.config.bp_stages)
        self.eq_low_hz_var  = tk.DoubleVar(value=self.config.eq_low_hz)
        self.eq_low_db_var  = tk.DoubleVar(value=self.config.eq_low_db)
        self.eq_high_hz_var = tk.DoubleVar(value=self.config.eq_high_hz)
        self.eq_high_db_var = tk.DoubleVar(value=self.config.eq_high_db)
        self.comp_thr_var    = tk.DoubleVar(value=self.config.comp_thr_db)
        self.comp_ratio_var  = tk.DoubleVar(value=self.config.comp_ratio)
        self.comp_att_var    = tk.DoubleVar(value=self.config.comp_attack_ms)
        self.comp_rel_var    = tk.DoubleVar(value=self.config.comp_release_ms)
        self.comp_makeup_var = tk.DoubleVar(value=self.config.comp_makeup_db)
        self.comp_knee_var   = tk.DoubleVar(value=self.config.comp_knee_db)
        self.comp_outlim_var = tk.DoubleVar(value=self.config.comp_out_limit)
        self.amp_gain_var    = tk.DoubleVar(value=self.config.amp_gain)
        self.amp_min_a_var   = tk.StringVar(value=f"{self.config.amp_min_a:.9f}")
        self.cw_port_var        = tk.StringVar()
        self.cw_baud_var        = tk.StringVar(value='9600')
        self.cw_mode_var        = tk.StringVar(value='Iambic B')
        self.cw_dit_var         = tk.StringVar(value='CTS')
        self.cw_dah_var         = tk.StringVar(value='CD')
        self.cw_active_low_var  = tk.BooleanVar(value=False)
        self.cw_wpm_var         = tk.DoubleVar(value=18)
        self.cw_tone_var        = tk.DoubleVar(value=700)
        self.cw_vol_var         = tk.DoubleVar(value=70)
        self.cw_conn_status_var = tk.StringVar(value=tr("Adapter disconnected"))
        self.cw_text_var        = tk.StringVar(value='CQ CQ TEST')
        self.cw_weight_var      = tk.DoubleVar(value=3.0)
        self.cat_var            = tk.BooleanVar(value=False)   # rigctl server without the WSJT-X bridge
        self.cw_nr_var          = tk.IntVar(value=1)       # serial number for {NR}
        # GPSDO state
        self.gpsdo_sig_var  = tk.StringVar(value="--")
        self.gpsdo_fix_var  = tk.StringVar(value="--")
        self.gpsdo_sats_var = tk.StringVar(value="--")
        self.gpsdo_vis_var  = tk.StringVar(value="--")
        self.gpsdo_clk1_var = tk.StringVar(value="--")
        self.gpsdo_utc_var  = tk.StringVar(value="--:--:--")
        self.gpsdo_loc_var  = tk.StringVar(value="------")
        self.gpsdo_alt_var  = tk.StringVar(value="--")
        # Software GPSDO (P4): frequency-loop state from the GPSDO line
        self.fll_state_var  = tk.StringVar(value="--")
        self.fll_err_var    = tk.StringVar(value="--")
        self.fll_max_var    = tk.StringVar(value="--")
        self.fll_xtal_var   = tk.StringVar(value="--")
        self.fll_drift_var  = tk.StringVar(value="--")
        self.fll_avg_var    = tk.StringVar(value="--")
        self.fll_hold_var   = tk.IntVar(value=60)
        self.fll_log_var    = tk.BooleanVar(value=False)
        self.fll_disc_var   = tk.BooleanVar(value=True)    # GPS discipline on (firmware: gpsdo on|off)
        self.fll_disc_txt   = tk.StringVar(value="--")
        self.ref_sel_var    = tk.StringVar(value="")       # chosen reference: "TCXO" / "OCXO" (gpsref)
        self.ref_fb_var     = tk.BooleanVar(value=True)    # TCXO fallback (gpsfb on|off)
        self.ref_state_txt  = tk.StringVar(value="--")
        self.fll_diag_var   = tk.StringVar(value="")       # small counters line (corrections, rejects, jitter)
        self._fll_hist      = collections.deque()   # (time, err_ppm) of the last 10 min

        self.fw_version_var = tk.StringVar(value="")
        self.cfg_dirty_var  = tk.StringVar(value="")
        self.txgate_var     = tk.StringVar(value="")
        self.gps_gate_var   = tk.BooleanVar(value=True)
        self._gps_ready     = None   # None = unknown, else bool from !S gps=
        self._gps_gate      = None   # None = unknown, else bool from !S gate=
        self._gps_lost      = False  # from GPSDO lost= — had a fix, lost it
        self._fll_hold_synced = False

        # On-device keyer (firmware), synced from !S kwpm= / kmode=
        self.dev_kmode_var  = tk.StringVar(value="Iambic B")
        self.dev_kwpm_var   = tk.IntVar(value=18)
        self.dev_kratio_var = tk.DoubleVar(value=3.0)
        self.dev_key_var    = tk.StringVar(value=tr("Paddle [       ]   key up"))
        self.dev_sym_var    = tk.StringVar(value="")   # elements of the character being keyed
        self._dev_sym       = ""
        self.dev_sthz_var   = tk.IntVar(value=700)     # sidetone Hz (firmware, GP12)
        self.dev_stvol_var  = tk.IntVar(value=30)      # sidetone volume %
        self.dev_sttest_var = tk.BooleanVar(value=False)

        # Audio source (firmware): "pc" = PCM over the link, "mic" = ES8311 on the P4
        self.audio_src_var  = tk.StringVar(value="pc")
        self.mic_gain_var   = tk.DoubleVar(value=10.0)
        self.mic_gate_var   = tk.DoubleVar(value=0.02)
        self.ptt_req_var    = tk.BooleanVar(value=True)
        self.vox_var        = tk.BooleanVar(value=True)    # SSB carrier off in speech pauses (firmware vox)
        self.vox_ms_var     = tk.IntVar(value=800)
        self.ptt_state_var  = tk.StringVar(value="")
        self.pc_input_var = tk.StringVar(value="")
        self.pc_audio_state_var = tk.StringVar(value=tr("off"))
        self.alc_var = tk.BooleanVar(value=load_cfg().get("alc") is not False)     # automatic level of the PC microphone

    # ---- own station ----
    def station(self):
        """(call sign, locator) as entered in the settings; empty when missing."""
        return self.call_var.get().upper().strip(), self.grid_var.get().strip()

    def _store_station(self):
        call, grid = self.station()
        if grid:
            grid = grid[:4].upper() + grid[4:].lower()
        self.call_var.set(call)
        self.grid_var.set(grid)
        update_cfg(station={"call": call, "grid": grid})
        if self.p4ft is not None:
            self.p4ft.station_changed()

    # ---- layout: main window, secondary windows, menu ----
    APP_TITLE = "QO-100 Transceiver"
    # key: (title, menu text, shortcut); order of the menu "Windows"
    WINDOWS = {
        "ft":       ("FT8/FT4", "FT8/FT4 …", "F2"),
        "digi":     (tr("WSJT-X bridge"), tr("WSJT-X bridge …"), "F3"),
        "cw":       ("CW", tr("CW: texts and keyer …"), "F4"),
        "gps":      (tr("GPS and reference"), tr("GPS and reference …"), "F5"),
        "settings": (tr("Settings"), tr("Settings …"), "F6"),
        "test":     (tr("Test signals"), tr("Test signals …"), "F7"),
        "sys":      (tr("P4 system"), tr("P4 system …"), "F8"),
        "console":  (tr("Console"), tr("Console …"), "F9"),
        "log":      (tr("Logbook"), tr("Logbook …"), "F11"),
        "voice":    (tr("Voice memories"), tr("Voice memories …"), "F12"),
        "cal":      (tr("Chip calibration"), tr("Chip calibration …"), "Shift-F6"),
        "band":     (tr("Whole transponder"), tr("Whole transponder …"), "Shift-F2"),
        "align":    (tr("Point the antenna"), tr("Point the antenna …"), "Shift-F5"),
    }
    # panels of the main window: key: (menu text, shown at first start)
    PANELS = {
        "slider": (tr("Tuning slider"), True),
        "audio":  (tr("TX audio"), True),
        "wf":     (tr("Waterfall controls"), True),
        "detail": (tr("Receiver details"), False),
    }

    def _load_view(self):
        """Panels and window positions from the settings file (key "gui")."""
        g = load_cfg().get("gui")
        g = g if isinstance(g, dict) else {}
        d = lambda k: dict(g[k]) if isinstance(g.get(k), dict) else {}
        self.view_cfg = {"panels": d("panels"), "geometry": d("geometry")}
        texts = lambda k: [str(t) for t in g[k]] if isinstance(g.get(k), list) else None
        self.view_cfg["cat"] = bool(g.get("cat"))
        for k in ("cw_mem", "voice"):
            if texts(k):
                self.view_cfg[k] = texts(k)
        mem = (self.view_cfg.get("cw_mem") or []) + list(self.CW_MEM)[len(self.view_cfg.get("cw_mem") or []):]
        self.cw_mem_vars = [tk.StringVar(value=t) for t in mem[:len(self.CW_MEM)]]
        self.panel_vars = {k: tk.BooleanVar(value=bool(self.view_cfg["panels"].get(k, default)))
                           for k, (_t, default) in self.PANELS.items()}

    def save_view(self):
        self.view_cfg["panels"] = {k: bool(v.get()) for k, v in self.panel_vars.items()}
        update_cfg(gui=self.view_cfg)

    def store_geometry(self):
        """Position of the main window and of all open windows (called on exit)."""
        self.view_cfg["geometry"]["main"] = self.master.geometry()
        for w in self.windows.values():
            w.store_geometry()
        self.save_view()

    def _build_ui(self):
        m = self.master
        m.title(self.APP_TITLE)
        sw, sh = m.winfo_screenwidth(), m.winfo_screenheight()
        m.geometry(fit_geometry(self.view_cfg["geometry"].get("main"), sw, sh)
                   or f"{min(1320, sw - 20)}x{min(800, sh - 80)}")
        m.minsize(min(1260, sw), min(620, sh))
        self.columnconfigure(0, weight=1)
        self.rowconfigure(3, weight=1)

        self.strips = []
        self.add_strip(self).grid(row=0, column=0, sticky="ew")
        self._build_connection_bar()
        line(self).grid(row=2, column=0, sticky="ew")

        self.windows = {k: ToolWindow(self, k, t[0]) for k, t in self.WINDOWS.items()}
        self._build_console(self.windows["console"].body)
        self._build_test(self.windows["test"].body)
        self._build_cw(self.windows["cw"].body)
        self._build_gpsdo(self.windows["gps"].body)

        area = ttk.Frame(self, padding=(8, 8, 8, 6))
        area.grid(row=3, column=0, sticky="nsew")
        area.columnconfigure(0, weight=1)
        area.rowconfigure(0, weight=1)
        rx_area = ttk.Frame(area)
        rx_area.grid(row=0, column=0, sticky="nsew", padx=(0, 10))
        tx_area = ttk.LabelFrame(area, text=tr("Transmit"), padding=(10, 6, 10, 8))
        tx_area.grid(row=0, column=1, sticky="ns")
        self._build_tx_panel(tx_area)

        self.p4rx = self.p4digi = self.p4ft = self.p4sys = self.p4log = self.p4voice = self.p4align = self.p4band = None
        missing = tr("numpy is missing")
        if HAS_NUMPY:
            try:
                from p4_rx import P4RxTab
                self.p4rx = P4RxTab(self, rx_area)
            except Exception as e:
                missing = str(e)
                print(f"RX P4: {e}")
        if self.p4rx is None:
            ttk.Label(rx_area, text=tr("Receiver not available: {0}").format(missing), foreground=theme.WARN).pack(pady=40)
        else:
            self.p4rx.build_tx_link(self.tx_link_frame)
            self._bind_wheel(self.p4rx.freq_box, self.p4rx.wheel_step)
            try:
                from p4_digi import DigiTab
                self.p4digi = DigiTab(self, self.windows["digi"].body, self.p4rx)
            except Exception as e:
                print(f"WSJT-X: {e}")
            try:
                from p4_ft import FtTab
                self.p4ft = FtTab(self, self.windows["ft"].body, self.p4rx)
            except Exception as e:
                print(f"FT8/FT4: {e}")
        for key, obj in (("digi", self.p4digi), ("ft", self.p4ft)):
            if obj is None:
                ttk.Label(self.windows[key].body, text=tr("Not available (no receiver, or an error at the start)."),
                          foreground=theme.WARN).pack(padx=40, pady=40)
        try:
            from p4_sys import P4SysTab
            self.p4sys = P4SysTab(self, self.windows["sys"].body, self.windows["sys"].is_open)
        except Exception as e:
            print(f"P4 system: {e}")
        try:
            from p4_log import LogTab
            self.p4log = LogTab(self, self.windows["log"].body)
            self.cw_dx_entry.config(textvariable=self.p4log.v["call"])
        except Exception as e:
            print(tr("Logbook: {0}").format(e))
        if self.p4rx is not None:
            try:
                from p4_align import AlignTab
                self.p4align = AlignTab(self, self.windows["align"].body)
                from p4_band import BandTab
                self.p4band = BandTab(self, self.windows["band"].body)
            except Exception as e:
                print(tr("Pointing aid: {0}").format(e))
        try:
            from p4_voice import VoiceTab
            self.p4voice = VoiceTab(self, self.windows["voice"].body)
        except Exception as e:
            print(tr("Voice memories: {0}").format(e))
        self.p4cal = None
        try:
            from p4_cal import CalTab
            self.p4cal = CalTab(self, self.windows["cal"].body)
        except Exception as e:
            print(f"Chip calibration: {e}")
        self._build_settings(self.windows["settings"].body)
        self._show_pa()
        self._build_status_bar()
        self._build_menu()
        for k in self.PANELS:
            self._show_panel(k)
        self._set_p4_tabs(False)

    def add_strip(self, parent):
        """TX state strip for a window; every window gets one."""
        strip = TxStrip(parent, self.stop_all_tx)
        self.strips.append(strip)
        return strip

    def open_window(self, key):
        self.windows[key].open()

    def _bind_wheel(self, box, fn):
        """Wheel tuning over a frequency display, only while the menu entry is on."""
        def handler(event):
            if not self.scroll_tune_enabled_var.get():
                return None
            fn(osdep.notches(event) > 0)
            return "break"
        for w in (box, *box.winfo_children()):
            for ev in ("<Button-4>", "<Button-5>", "<MouseWheel>"):
                w.bind(ev, handler)

    def _show_panel(self, key):
        on = self.panel_vars[key].get()
        if key == "audio":
            self._show_mode_box()
        elif key == "slider":
            self.slider_frame.grid() if on else self.slider_frame.grid_remove()
        elif self.p4rx is not None:
            self.p4rx.show_panel(key, on)

    def _toggle_panel(self, key):
        self._show_panel(key)
        self.save_view()

    # ---- menu ----
    def _build_menu(self):
        bar = tk.Menu(self.master, tearoff=0)
        self.menus = {}

        def menu(title, post=None):
            m = tk.Menu(bar, tearoff=0, postcommand=post)
            bar.add_cascade(label=title, menu=m)
            self.menus[title] = m
            return m
        cmd = lambda c: (lambda: self._send_cmd_safe(c))

        m = menu(tr("Device"), self._menu_device)
        m.add_command(label=tr("Connect"), command=self._connect)
        m.add_command(label=tr("Disconnect"), command=self._disconnect)
        m.add_command(label=tr("Search ports again"), command=self._refresh_ports)
        m.add_separator()
        m.add_command(label=tr("Read the configuration from the P4"), command=cmd("get"))
        m.add_command(label=tr("Send all settings"), command=self._send_all)
        m.add_command(label=tr("Save to flash"), command=cmd("save"))
        m.add_separator()
        m.add_checkbutton(label=tr("CAT server for logging programs (rigctl, port 4532)"), variable=self.cat_var,
                          command=self._toggle_cat)
        m.add_command(label=tr("Settings …"), accelerator=self.WINDOWS["settings"][2],
                      command=lambda: self.open_window("settings"))
        m.add_separator()
        m.add_command(label=tr("Quit"), command=lambda: self.on_quit())

        rx = self.p4rx
        if rx is not None:
            m = menu(tr("Receive"), self._menu_rx)
            m.add_command(label=tr("Start receiving"), command=rx.toggle)
            m.add_separator()
            m.add_checkbutton(label=tr("Noise blanker (NB)"), variable=rx.nb_var, command=rx._apply_dsp)
            m.add_checkbutton(label=tr("Noise reduction (NR)"), variable=rx.nr_var, command=rx._apply_dsp)
            m.add_checkbutton(label=tr("Beacon lock"), variable=rx.bl_var, command=rx._bl_toggle)
            m.add_checkbutton(label=tr("Audio at the P4"), variable=rx.p4af, command=rx._p4af_toggle)
            m.add_separator()
            m.add_checkbutton(label=tr("Receiver window follows the waterfall"), variable=rx.follow_var)
            m.add_checkbutton(label=tr("Mouse wheel tunes over the frequencies (50 Hz)"),
                              variable=self.scroll_tune_enabled_var)
            m.add_separator()
            for name, f, md in rx.BEACONS:
                m.add_command(label=name, command=lambda f=f, md=md: rx.goto(f, md))
            m.add_command(label=tr("Beacon log …"), command=rx.show_beacon_log)
            m.add_command(label=tr("Whole transponder …"), command=lambda: self.open_window("band"))
            m.add_command(label=tr("Point the antenna …"), command=lambda: self.open_window("align"))

        m = menu(tr("Transmit"))
        m.add_checkbutton(label=tr("Band-pass"), variable=self.en_bp_var,
                          command=lambda: self._send_enable("bp", self.en_bp_var.get()))
        m.add_checkbutton(label="Equalizer", variable=self.en_eq_var,
                          command=lambda: self._send_enable("eq", self.en_eq_var.get()))
        m.add_checkbutton(label=tr("Compressor"), variable=self.en_comp_var,
                          command=lambda: self._send_enable("comp", self.en_comp_var.get()))
        m.add_command(label=tr("Adjust the sound …"), command=lambda: self.open_settings("dsp"))
        m.add_separator()
        m.add_checkbutton(label=tr("Carrier off in speech pauses (VOX)"), variable=self.vox_var, command=self._on_vox)
        m.add_checkbutton(label=tr("Microphone only with the PTT key"), variable=self.ptt_req_var, command=self._on_ptt_req)
        m.add_checkbutton(label=tr("TX lock without GPS"), variable=self.gps_gate_var, command=self._on_gps_gate_toggle)
        m.add_separator()
        m.add_command(label=tr("TX path and PA …"), command=lambda: self.open_settings("tx"))
        m.add_command(label=tr("Test signals …"), accelerator=self.WINDOWS["test"][2],
                      command=lambda: self.open_window("test"))
        m.add_separator()
        m.add_command(label=tr("STOP TX"), command=self.stop_all_tx)

        m = menu(tr("View"))
        for k, (text, _d) in self.PANELS.items():
            m.add_checkbutton(label=text, variable=self.panel_vars[k], command=lambda k=k: self._toggle_panel(k))

        m = menu(tr("Windows"))
        for k, (_t, text, key) in self.WINDOWS.items():
            m.add_command(label=text, accelerator=key, command=lambda k=k: self.open_window(k))
            self.master.bind_all(f"<{key}>", lambda _e, k=k: self.open_window(k))

        m = menu(tr("Help"))
        m.add_command(label=tr("How to use …"), command=self._show_help)
        m.add_command(label=tr("About …"), command=self._show_about)
        self.master.config(menu=bar)

    def _menu_device(self):
        m = self.menus[tr("Device")]
        linked = self._link_port is not None
        m.entryconfig(0, state="disabled" if linked else "normal")
        m.entryconfig(1, state="normal" if linked else "disabled")

    def _menu_rx(self):
        self.menus[tr("Receive")].entryconfig(0, label=tr("Stop receiving") if self.p4rx.active else tr("Start receiving"))

    def _show_help(self):
        messagebox.showinfo(tr("How to use"), (
            tr("Waterfall\nClick: tune\nDouble click: tune and zoom in\nMouse wheel or +/−: zoom\nDrag, Shift+wheel or "
               "←/→: move\nRight click: to the dial frequency\nHome: whole width\nCtrl+click or dragging the TX marker: "
               "set the transmit frequency\nOverview strip at the top: click or drag the section\n\nFrequencies: enter "
               "in kHz, Return takes over, Escape discards\n\nEscape: cancel CW text, voice memory and PC keyer\nSTOP "
               "TX: end every transmission at once\nF2 to F12: open windows")), parent=self.master)

    def _show_about(self):
        messagebox.showinfo(tr("About"), tr("QO-100 Transceiver (ESP32-P4, LR2021, SX1280)\n\nFirmware: {0}").format(self.fw_version_var.get() or tr('not connected')), parent=self.master)

    # ---- main window: connection, status bar ----
    def _build_connection_bar(self):
        f = self.conn_bar = ttk.Frame(self, padding=(8, 0, 8, 8))
        f.grid(row=1, column=0, sticky="ew")
        f.columnconfigure(1, weight=1)
        ttk.Label(f, text=tr("Device")).grid(row=0, column=0, padx=(0, 8))
        ports = list_serial_ports() + discover_p4_network()
        self.port_map = {label: dev for dev, label in ports}
        labels = list(self.port_map.keys()) or [self.NO_PORTS]
        self.port_var.set(labels[0])
        # Editable: a P4 on the network can also be entered as IP or host:port.
        self.port_combo = ttk.Combobox(f, textvariable=self.port_var, values=labels, width=45)
        self.port_combo.grid(row=0, column=1, sticky="ew")
        tip(self.port_combo, tr("Choose a serial port or enter the IP address of the P4 (e.g. 192.168.1.50)."))
        ttk.Button(f, text=tr("Search again"), command=self._refresh_ports).grid(row=0, column=2, padx=(6, 0))
        ttk.Button(f, text=tr("Connect"), style="Accent.TButton",
                   command=self._connect).grid(row=0, column=3, padx=(6, 0))

    def _update_connection_bar(self):
        """Only needed without a link; during automatic reconnects it stays hidden (menu: Trennen)."""
        self.conn_bar.grid() if self._link_port is None else self.conn_bar.grid_remove()

    def _build_status_bar(self):
        f = ttk.Frame(self, style="Bar.TFrame", padding=(10, 4))
        f.grid(row=4, column=0, sticky="ew")
        self.conn_dot = ttk.Label(f, text="●", style="Bar.TLabel")
        self.conn_dot.pack(side="left")
        lbl = ttk.Label(f, textvariable=self.status_var, style="Bar.TLabel")
        lbl.pack(side="left", padx=(4, 0))
        tip(lbl, self.fw_version_var.get)
        self.bar_rx_var = tk.StringVar()
        ttk.Label(f, textvariable=self.bar_rx_var, style="Bar.TLabel").pack(side="left", padx=(24, 0))
        ttk.Label(f, textvariable=self.cfg_dirty_var, style="Bar.TLabel",
                  foreground=theme.WARN).pack(side="right")
        self.bar_active_var = tk.StringVar()
        ttk.Label(f, textvariable=self.bar_active_var, style="Bar.TLabel",
                  foreground=theme.INFO).pack(side="right", padx=(0, 24))

    # ---- main window: TX panel ----
    @staticmethod
    def _state_button(parent, command, size=0):
        """Button that shows a state by text and colour. No keyboard focus: the
        space bar must never key the transmitter."""
        return osdep.button(parent, command=command, font=(theme.SANS, theme.SIZE + size, "bold"), takefocus=0,
                         bd=0, padx=8, pady=8, bg=theme.BTN, fg=theme.FG)

    def _build_tx_panel(self, p):
        p.columnconfigure(0, weight=1, minsize=340)
        ff = self.tx_freq_box = ttk.Frame(p)
        ff.grid(row=0, column=0, sticky="ew")
        ff.columnconfigure(1, weight=1)
        for r, (name, var, cmd, hint) in enumerate((
                ("Downlink", self.dl_khz_var, self._send_dl_from_entry, tr("Your own signal is heard there.")),
                ("Uplink", self.freq_khz_var, self._send_freq_from_entry, tr("Transmit frequency in the 13 cm band.")))):
            ttk.Label(ff, text=name).grid(row=r, column=0, sticky="w", padx=(0, 10))
            e = EditEntry(ff, var, cmd, width=12, font=(theme.MONO, 16, "bold"), style="TX.TEntry")
            e.grid(row=r, column=1, sticky="ew", pady=1)
            tip(e, hint + tr(" Return takes it over."))
            ttk.Label(ff, text="kHz").grid(row=r, column=2, padx=(6, 0))
        self._bind_wheel(ff, self._freq_step)
        self.slider_frame = ttk.Frame(p)
        self.slider_frame.grid(row=1, column=0, sticky="ew", pady=(4, 0))
        ttk.Scale(self.slider_frame, from_=self.FREQ_MIN_HZ / 1e6, to=self.FREQ_MAX_HZ / 1e6,
                  variable=self.freq_mhz_var, command=self._on_freq_slider).pack(fill="x")
        self.tx_link_frame = ttk.Frame(p)
        self.tx_link_frame.grid(row=2, column=0, sticky="ew", pady=(6, 0))

        kf = ttk.Frame(p)
        kf.grid(row=3, column=0, sticky="ew", pady=(12, 0))
        for c in (0, 1):
            kf.columnconfigure(c, weight=1, uniform="k")
        # PTT arms TX and keys it (firmware 'key 1' doubles as PTT for the microphone
        # in SSB and as key-down in CW). Off un-keys and disarms.
        self.ptt_button = self._state_button(kf, self._toggle_ptt, 3)
        self.ptt_button.grid(row=0, column=0, columnspan=2, sticky="ew")
        self.tx_button = self._state_button(kf, self._toggle_tx)
        self.tx_button.grid(row=1, column=0, sticky="ew", pady=(4, 0), padx=(0, 2))
        tip(self.tx_button, tr("Armed: the P4 may transmit (paddle, CW text). PTT, TUNE and FT8/FT4 arm by "
                               "themselves."))
        self.tune_button = self._state_button(kf, self._toggle_tune)
        self.tune_button.grid(row=1, column=1, sticky="ew", pady=(4, 0), padx=(2, 0))
        tip(self.tune_button, tr("Continuous carrier for tuning."))
        self._update_ptt_button()
        self._update_tx_button()
        self._update_tune_button()

        mf = ttk.Frame(p)
        mf.grid(row=4, column=0, sticky="ew", pady=(10, 0))
        ttk.Label(mf, text=tr("TX mode"), width=11).pack(side="left")
        segments(mf, self.mode_var, (("SSB (USB)", "usb"), ("CW", "cw")), self._on_mode_change).pack(side="left")
        pw = ttk.Frame(p)
        pw.grid(row=5, column=0, sticky="ew", pady=(8, 0))
        self.pwr_scale = LabeledScale(pw, tr("Power"), self.txpwr_var, -18, 13, 1, lambda v: self._send_cmd_safe(f"txpwr {int(v)}"),
                                      self._pwr_text, label_width=10, value_width=16)
        self.pwr_scale.pack(fill="x")
        self.pa_hint_lbl = ttk.Label(pw, textvariable=self.pa_hint_var, foreground=theme.WARN, wraplength=340)
        for v in (self.pa_on_var, self.pa_max_var, self.pa_gain_var, self.pa_vox_var, self.paptt_var, self.txpwr_var):
            v.trace_add("write", lambda *_: self._show_pa())

        # audio: source, then only the controls of that source
        af = self.audio_frame = ttk.Frame(p)
        af.grid(row=6, column=0, sticky="ew", pady=(10, 0))
        af.columnconfigure(0, weight=1)
        sf = ttk.Frame(af)
        sf.grid(row=0, column=0, sticky="ew")
        ttk.Label(sf, text="Audio", width=11).pack(side="left")
        segments(sf, self.audio_src_var, (("PC", "pc"), (tr("Microphone"), "mic")), self._on_audio_src).pack(side="left")
        tip(ttk.Button(sf, text="…", width=3, style="Small.TButton", command=lambda: self.open_settings("audio")),
            tr("Input, gate, speech pauses")).pack(side="right")
        self.pc_box = pc_all = ttk.Frame(af)
        pc = ttk.Frame(pc_all)
        pc.pack(fill="x")
        self.pc_audio_btn = ttk.Button(pc, text=tr("Start PC audio"), command=self._toggle_pc_audio, width=17)
        self.pc_audio_btn.pack(side="left")
        ttk.Label(pc, textvariable=self.pc_audio_state_var, foreground=theme.FG_DIM,
                  wraplength=180).pack(side="left", padx=(8, 0))
        # level of the PC input, also before transmitting
        mr = self.pc_meter_row = ttk.Frame(pc_all)
        mr.columnconfigure(0, weight=1)
        self.pc_meter = LevelMeter(mr)
        self.pc_meter.grid(row=0, column=0, sticky="ew", padx=(0, 8))
        self.pc_meter_lbl = ttk.Label(mr, text="", width=8, anchor="e")
        self.pc_meter_lbl.grid(row=0, column=1)
        tip(self.pc_meter, tr("Level of the PC input with peak hold. It must never get red. With the automatic level anything from "
                              "the quarter upwards is enough; without it the peaks should reach -6 to -3 dB."))
        ck = ttk.Checkbutton(mr, text=tr("Automatic level"), variable=self.alc_var, command=lambda: update_cfg(alc=self.alc_var.get()))
        ck.grid(row=1, column=0, sticky="w", pady=(4, 0))
        tip(ck, tr("Brings quiet and loud speech to the same level and makes it denser, without overdriving. For the PC microphone "
                   "and the voice memories; FT8/FT4 and WSJT-X are not touched."))
        self.pc_gain_lbl = ttk.Label(mr, text="", width=8, anchor="e", foreground=theme.FG_DIM)
        self.pc_gain_lbl.grid(row=1, column=1, pady=(4, 0))
        self.pc_silent = ttk.Label(mr, foreground=theme.WARN, wraplength=320, justify="left")
        self.mic_box = mic = ttk.Frame(af)
        mic.columnconfigure(1, weight=1)
        ttk.Label(mic, text=tr("Gain"), width=11).grid(row=0, column=0, sticky="w")
        ttk.Scale(mic, from_=1, to=50, variable=self.mic_gain_var,
                  command=lambda v: self._on_mic_param("gain")).grid(row=0, column=1, sticky="ew", padx=(0, 8))
        self.mic_gain_lbl = ttk.Label(mic, text="10.0×", width=6, anchor="e")
        self.mic_gain_lbl.grid(row=0, column=2)
        self.mic_meter = tk.Canvas(mic, width=200, height=16, highlightthickness=0, bg=theme.FIELD)
        self.mic_meter.grid(row=1, column=0, columnspan=2, sticky="ew", padx=(0, 8), pady=(6, 0))
        tip(self.mic_meter, tr("Level with peak hold. Below the blue mark (gate) nothing is sent."))
        self.mic_meter_lbl = ttk.Label(mic, text="—", width=9, anchor="e")
        self.mic_meter_lbl.grid(row=1, column=2, sticky="e", pady=(6, 0))
        self.ptt_state_lbl = ttk.Label(mic, textvariable=self.ptt_state_var)
        self.ptt_state_lbl.grid(row=2, column=0, columnspan=3, sticky="w", pady=(4, 0))
        self._mic_peak_hold = 0.0
        self._mic_peak_age = 0
        self.audio_src_var.trace_add("write", lambda *_: self._show_audio_source())
        self._show_audio_source()

        # CW: the memories take the place of the audio controls
        mf = self.cw_mem_box = ttk.Frame(p)
        mf.grid(row=6, column=0, sticky="ew", pady=(10, 0))
        cf = ttk.Frame(mf)
        cf.grid(row=0, column=0, columnspan=3, sticky="ew", pady=(0, 4))
        ttk.Label(cf, text=tr("DX call"), width=11).pack(side="left")
        self.cw_dx_entry = ttk.Entry(cf, width=12, font=(theme.MONO, 12))
        self.cw_dx_entry.pack(side="left", fill="x", expand=True)
        tip(self.cw_dx_entry, tr("Call sign for {CALL}, the same field as in the logbook (F11)."))
        self.cw_mem_btn = []
        for i, v in enumerate(self.cw_mem_vars):
            mf.columnconfigure(i % 3, weight=1, uniform="m")
            b = ttk.Button(mf, style="Small.TButton", command=lambda i=i: self._cw_mem_send(i))
            b.grid(row=1 + i // 3, column=i % 3, sticky="ew", padx=(0 if i % 3 == 0 else 4, 0), pady=2)
            tip(b, lambda v=v: v.get())
            show = lambda *_a, b=b, v=v, i=i: b.config(
                text=f"{i + 1}  " + v.get().replace("{CALL}", tr("call")).replace("{MYCALL}", tr("me")).replace("{MEIN}", tr("me")).replace("{NR}", tr("no."))[:10])
            v.trace_add("write", show)
            show()
            self.cw_mem_btn.append(b)
        self.mode_var.trace_add("write", lambda *_: self._show_mode_box())
        self._show_mode_box()
        self.own_lbl = tk.Label(p, text="", anchor="w", bg=theme.BG, fg=theme.FG_DIM, wraplength=340, justify="left")
        self.own_lbl.grid(row=7, column=0, sticky="ew", pady=(8, 0))
        tip(self.own_lbl, tr("Only while transmitting through the SX1280: whether the own signal is heard in the downlink. A rough "
                             "value, it depends on the receiving side."))

    # ---- power amplifier ----
    def _pa_num(self, var, default):
        try:
            return float(var.get().replace(",", "."))
        except ValueError:
            return default

    def _pwr_text(self, v):
        """Value behind the power slider: with a PA what leaves the PA (gain as entered)."""
        v = int(v)
        if not self.pa_on_var.get():
            return f"{v:+d} dBm · {10 ** (v / 10):.3g} mW"
        w = 10 ** ((v + self._pa_num(self.pa_gain_var, 0)) / 10 - 3)
        return f"{v:+d} dBm · ≈ {w:.2g} W" if w < 10 else f"{v:+d} dBm · ≈ {w:.0f} W"

    def _show_pa(self):
        """The PA appears in the main window only while it is switched on in the settings."""
        on = self.pa_on_var.get()
        self.pwr_scale.scale.configure(to=self._pa_num(self.pa_max_var, 13) if on else 13)
        self.pwr_scale._update_value_label()
        vox = on and self.paptt_var.get() == "vox" and self.txpwr_var.get() < self._pa_num(self.pa_vox_var, -99)
        self.pa_hint_var.set(tr("Below the RF VOX threshold of the PA: it may not switch on.") if vox else "")
        if vox:
            self.pa_hint_lbl.pack(anchor="w")
        else:
            self.pa_hint_lbl.pack_forget()
        if hasattr(self, "pa_box"):
            self.pa_box.grid() if on else self.pa_box.grid_remove()

    def _on_pa(self, what):
        if self._status_updating:
            return
        if what == "on":
            self._send_cmd_safe(f"pa {'on' if self.pa_on_var.get() else 'off'}")
        elif what == "lin":
            self._send_cmd_safe(f"pa lin {int(self.pa_lin_var.get())}")
        elif what == "max":
            self._send_cmd_safe(f"pa max {int(max(-18, min(13, self._pa_num(self.pa_max_var, 3))))}")
        else:
            update_cfg(pa={"name": self.pa_name_var.get().strip(), "gain": self._pa_num(self.pa_gain_var, 30),
                           "vox": self._pa_num(self.pa_vox_var, 1)})

    def _show_mode_box(self):
        cw = self.mode_var.get() == "cw"
        self.cw_mem_box.grid() if cw else self.cw_mem_box.grid_remove()
        self.audio_frame.grid() if self.panel_vars["audio"].get() and not cw else self.audio_frame.grid_remove()

    def _show_audio_source(self):
        show, hide = (self.pc_box, self.mic_box) if self.audio_src_var.get() == "pc" else (self.mic_box, self.pc_box)
        hide.grid_remove()
        show.grid(row=1, column=0, sticky="ew", pady=(8, 0))

    # ---- settings window ----
    def open_settings(self, page):
        self.settings_book.select(self.settings_pages[page])
        self.open_window("settings")

    def _build_settings(self, body):
        nb = self.settings_book = ttk.Notebook(body)
        nb.pack(fill="both", expand=True)
        self.settings_pages = {}
        for key, title, build in (("station", tr("Station"), self._build_set_station), ("tx", tr("Transmitter"), self._build_set_tx), ("audio", tr("TX audio"), self._build_set_audio),
                                  ("dsp", tr("TX sound"), self._build_set_dsp), ("rx", tr("Receiver"), self._build_set_rx)):
            f = ttk.Frame(nb, padding=16)
            nb.add(f, text=title)
            self.settings_pages[key] = f
            build(f)
        body.update_idletasks()                            # room for the PA fields too, which come and go
        nb.configure(height=max(f.winfo_reqheight() for f in self.settings_pages.values()))

    @staticmethod
    def _set_row(f, r, label, widget, hint=None):
        ttk.Label(f, text=label).grid(row=r, column=0, sticky="w", padx=(0, 20), pady=7)
        widget.grid(row=r, column=1, sticky="w", pady=7)
        if hint:
            tip(widget, hint)
        return widget

    def _build_set_station(self, f):
        f.columnconfigure(1, weight=1)
        for r, (name, var, hint) in enumerate((
                (tr("Own call sign"), self.call_var, tr("Used for FT8/FT4, the CW texts {MYCALL}, the logbook and the test beacon.")),
                (tr("Own locator"), self.grid_var, tr("Four or six characters, e.g. JO40 or JO40ab.")))):
            e = ttk.Entry(f, textvariable=var, width=14, font=(theme.MONO, 12))
            for ev in ("<Return>", "<FocusOut>"):
                e.bind(ev, lambda _e: self._store_station())
            self._set_row(f, r, name, e, hint)
        ttk.Button(f, text=tr("Locator from GPS"), command=self._grid_from_gps).grid(row=1, column=1, sticky="w", padx=(170, 0))
        self._set_row(f, 2, "Language / Sprache", segments(f, self.lang_var, i18n.LANGS, self._on_lang))

    def _grid_from_gps(self):
        loc = self.gpsdo_loc_var.get()
        if re.fullmatch(r"[A-Ra-r]{2}\d{2}([A-Xa-x]{2})?", loc):
            self.grid_var.set(loc)
            self._store_station()
        else:
            messagebox.showinfo(tr("Own locator"), tr("There is no position from the GPS yet."), parent=self.windows["settings"])

    def _on_lang(self):
        """The texts are looked up while the windows are built: a change needs a new start."""
        lang = self.lang_var.get()
        update_cfg(lang=lang)
        if self.worker.is_connected() and self.is_p4:
            self._send_cmd_safe(f"ui lang {lang}")         # display of the P4
        if lang == i18n.LANG:
            return
        if self.tx_enabled_var.get() or self._rf:
            messagebox.showinfo("Language / Sprache", "Takes effect after the next start.\nGilt ab dem nächsten Start.",
                                parent=self.windows["settings"])
        elif messagebox.askyesno("Language / Sprache", "Restart the program now?\nProgramm jetzt neu starten?",
                                 parent=self.windows["settings"]):
            self.restart = True
            self.on_quit()

    def _build_set_tx(self, f):
        f.columnconfigure(1, weight=1)
        # LR2021: the receiver pauses while sending; SX1280: the receiver keeps running
        w = segments(f, self.txdev_var, ((tr("LR2021 · half duplex"), "lr"), (tr("SX1280 · full duplex"), "sx")), self._on_txdev)
        self._set_row(f, 0, tr("TX path"), w)
        self._set_row(f, 1, tr("Power amplifier"), ttk.Checkbutton(
            f, text=tr("a PA follows the transmitter"), variable=self.pa_on_var, command=lambda: self._on_pa("on")),
            tr("Without a PA leave this off: then it does not appear in the main window, its PTT line stays off and the full power "
               "range is available."))
        self.pa_box = pb = ttk.Frame(f, padding=(12, 0, 0, 0))
        pb.grid(row=2, column=0, columnspan=2, sticky="ew")
        pb.columnconfigure(1, weight=1)

        def entry(var, what, unit, width=7):
            q = ttk.Frame(pb)
            EditEntry(q, var, lambda: self._on_pa(what), focus_out=True, width=width).pack(side="left")
            ttk.Label(q, text=unit, foreground=theme.FG_DIM).pack(side="left", padx=(6, 0))
            return q
        e = ttk.Entry(pb, textvariable=self.pa_name_var, width=26)
        e.bind("<FocusOut>", lambda _e: self._on_pa("name"))
        self._set_row(pb, 0, tr("Name"), e)
        self._set_row(pb, 1, tr("Gain"), entry(self.pa_gain_var, "gain", tr("dB, for the output power shown in the main window")))
        self._set_row(pb, 2, tr("Largest drive"), entry(self.pa_max_var, "max", tr("dBm; the P4 never goes above it, whoever sets the power")))
        # the PA's own RF VOX, or the firmware drives its PTT (GPIO23 -> BS170)
        pa = ttk.Frame(pb)
        segments(pa, self.paptt_var, ((tr("RF VOX of the PA"), "vox"), (tr("PTT on GPIO23"), "ptt")), self._on_paptt).pack(side="left")
        ttk.Label(pa, textvariable=self.paptt_state_txt, font=(theme.SANS, theme.SIZE, "bold")).pack(side="left", padx=12)
        self._set_row(pb, 3, tr("PA switching"), pa)
        self._set_row(pb, 4, tr("RF VOX switches from"), entry(self.pa_vox_var, "vox", tr("dBm drive")))
        self._set_row(pb, 5, tr("Linearity"), ttk.Checkbutton(
            pb, text=tr("correct the distortion of the PA (tables of the chip calibration)"), variable=self.pa_lin_var,
            command=lambda: self._on_pa("lin")))
        ttk.Label(f, text=tr("TX path and PA are stored in the P4 and can only be changed while not transmitting. FT8/FT4 takes the "
                             "same path."), foreground=theme.FG_DIM,
                  wraplength=520, justify="left").grid(row=3, column=1, sticky="w", pady=(0, 8))
        pf = ttk.Frame(f)
        pf.columnconfigure(0, weight=1)
        ttk.Scale(pf, from_=-2.0, to=2.0, variable=self.ppm_var, command=self._on_ppm_slider,
                  length=360).grid(row=0, column=0, sticky="ew")
        self.ppm_label = ttk.Label(pf, text="0.000 ppm", width=11, anchor="e")
        self.ppm_label.grid(row=0, column=1, padx=(8, 0))
        self._set_row(f, 4, tr("Frequency correction"), pf)
        if self.p4rx is not None:
            hf = ttk.Frame(f)
            self.p4rx.build_hang(hf).pack(side="left")
            ttk.Label(hf, text="ms", foreground=theme.FG_DIM).pack(side="left", padx=(6, 0))
            self._set_row(f, 5, tr("Hold time TX → RX"), hf)
            self._set_row(f, 6, tr("Transmit frequency"), ttk.Button(
                f, text=tr("Calibrate on the own downlink …"), command=lambda: self.p4rx.own.calibrate(f.winfo_toplevel())),
                tr("Full duplex only: sends a 3 s carrier through the satellite, measures its offset and suggests "
                   "the correction (sxcal)."))
        self._set_row(f, 7, tr("Chip calibration"), ttk.Button(
            f, text=tr("Measure this SX1280 …"), command=lambda: self.open_window("cal")),
            tr("Every SX1280 has its own power steps and phase shifts. The LR2021 in the same device measures them; the "
               "result makes the SSB signal cleaner."))

    def _build_set_audio(self, f):
        f.columnconfigure(1, weight=1)
        pf = ttk.Frame(f)
        self.pc_input_combo = ttk.Combobox(pf, textvariable=self.pc_input_var, state="readonly", width=44)
        self.pc_input_combo.pack(side="left")
        ttk.Button(pf, text=tr("Search again"), command=self._refresh_pc_inputs).pack(side="left", padx=(6, 0))
        self._set_row(f, 0, tr("PC input"), pf)
        tip(self.pc_input_combo, tr("Goes to the P4 with 8 kHz over the link. For other programs choose a suitable "
                                    "virtual audio source."))
        gf = ttk.Frame(f)
        # the firmware sets the gate from the background noise (12x its mean); this is the lowest threshold
        ttk.Scale(gf, from_=0.0, to=0.5, variable=self.mic_gate_var, length=260,
                  command=lambda v: self._on_mic_param("gate")).pack(side="left")
        self.mic_gate_lbl = ttk.Label(gf, text="0.020", width=6, anchor="e")
        self.mic_gate_lbl.pack(side="left", padx=(8, 12))
        self.mic_thr_var = tk.StringVar(value="")
        ttk.Label(gf, textvariable=self.mic_thr_var, foreground=theme.FG_DIM).pack(side="left")
        self._set_row(f, 1, tr("Microphone gate, at least"), gf)
        tip(gf.winfo_children()[0], tr("The P4 sets the threshold itself from the background noise. This value is "
                                       "the lower limit."))
        # the CW paddle doubles as the push-to-talk in SSB
        self._set_row(f, 2, tr("Microphone"), ttk.Checkbutton(f, text=tr("transmit only with the PTT key"), variable=self.ptt_req_var,
                                                        command=self._on_ptt_req),
                      tr("PTT is the CW paddle, either side of it. Switch this off to test without a key."))
        # speech pauses: the LR2021 leaks a carrier at zero amplitude, so it is switched off there
        vf = ttk.Frame(f)
        ttk.Checkbutton(vf, text=tr("Carrier off after"), variable=self.vox_var, command=self._on_vox).pack(side="left")
        sb = ttk.Spinbox(vf, from_=200, to=3000, increment=100, width=6, textvariable=self.vox_ms_var,
                         command=self._on_vox)
        sb.pack(side="left", padx=6)
        sb.bind("<Return>", lambda e: self._on_vox())
        sb.bind("<FocusOut>", lambda e: self._on_vox())
        ttk.Label(vf, text=tr("ms of silence")).pack(side="left")
        self._set_row(f, 3, tr("Speech pauses"), vf)
        tip(sb, tr("Stored in the P4, can only be changed while not transmitting."))
        self._refresh_pc_inputs()

    def _build_set_dsp(self, f):
        def group(col, row, title, var, which, rows, span=1):
            g = ttk.LabelFrame(f, padding=10)
            g.configure(labelwidget=ttk.Checkbutton(g, text=title, variable=var,
                                                    command=lambda: self._send_enable(which, var.get())))
            g.grid(row=row, column=col, rowspan=span, sticky="nsew", padx=(0 if col == 0 else 12, 0), pady=(0, 10))
            for label, v, a, b, step, name, prec, fmt in rows:
                LabeledScale(g, label, v, a, b, step,
                             lambda x, name=name, prec=prec: self.debounced_send.call(f"set {name} {x:.{prec}f}"),
                             fmt, label_width=17, value_width=13).pack(fill="x", pady=2)
        for c in (0, 1):
            f.columnconfigure(c, weight=1, uniform="d", minsize=420)
        group(0, 0, tr("Band-pass"), self.en_bp_var, "bp", (
            (tr("Lower limit"), self.bp_lo_var, 50, 1500, 10, "bp_lo", 0, "{:.0f} Hz"),
            (tr("Upper limit"), self.bp_hi_var, 500, 3600, 10, "bp_hi", 0, "{:.0f} Hz"),
            (tr("Slope"), self.bp_stages_var, 1, 10, 1, "bp_stages", 0, lambda v: tr("{0} dB/oct").format(int(v) * 12))))
        group(0, 1, "Equalizer", self.en_eq_var, "eq", (
            (tr("Bass, frequency"), self.eq_low_hz_var, 50, 1000, 10, "eq_low_hz", 0, "{:.0f} Hz"),
            (tr("Bass, level"), self.eq_low_db_var, -24, 24, 0.5, "eq_low_db", 1, "{:+.1f} dB"),
            (tr("Treble, frequency"), self.eq_high_hz_var, 500, 3500, 10, "eq_high_hz", 0, "{:.0f} Hz"),
            (tr("Treble, level"), self.eq_high_db_var, -24, 24, 0.5, "eq_high_db", 1, "{:+.1f} dB")))
        group(1, 0, tr("Compressor"), self.en_comp_var, "comp", (
            (tr("Threshold"), self.comp_thr_var, -60, 0, 0.5, "comp_thr", 1, "{:.1f} dB"),
            (tr("Ratio"), self.comp_ratio_var, 1, 20, 0.1, "comp_ratio", 1, "{:.1f}:1"),
            ("Attack", self.comp_att_var, 0.1, 200, 0.1, "comp_att", 1, "{:.1f} ms"),
            ("Release", self.comp_rel_var, 10, 2000, 1, "comp_rel", 0, "{:.0f} ms"),
            (tr("Make-up gain"), self.comp_makeup_var, 0, 40, 0.5, "comp_makeup", 1, "{:.1f} dB"),
            (tr("Knee"), self.comp_knee_var, 0, 24, 0.5, "comp_knee", 1, "{:.1f} dB"),
            (tr("Output limit"), self.comp_outlim_var, 0.01, 0.999, 0.001, "comp_outlim", 3, "{:.3f}")), span=2)

    def _build_set_rx(self, f):
        if self.p4rx is not None:
            self.p4rx.build_settings(f)
        else:
            ttk.Label(f, text=tr("Receiver not available.")).grid()

    # ---- test signals ----
    def _build_test(self, tab):
        cwf = ttk.LabelFrame(tab, text=tr("Continuous carrier"), padding=12)
        cwf.pack(fill="x")
        ttk.Button(cwf, text=tr("▶ Carrier on"), command=self._start_cw).pack(side="left")
        ttk.Button(cwf, text=tr("■ Carrier off"), command=self._stop_cw).pack(side="left", padx=(6, 0))
        ttk.Label(cwf, text=tr("TX has to be armed for this."), foreground=theme.FG_DIM).pack(side="left", padx=(16, 0))

        ftf = ttk.LabelFrame(tab, text=tr("Test beacon with the own call sign"), padding=12)
        ftf.pack(fill="x", pady=(12, 0))
        self.ftx_mode_var = tk.StringVar(value="FT2")
        self.ftx_f0_var = tk.IntVar(value=1500)
        self.ftx_alt_var = tk.BooleanVar(value=False)
        self.ftx_state_var = tk.StringVar(value="")
        r = ttk.Frame(ftf)
        r.pack(fill="x")
        ttk.Label(r, text=tr("Mode")).pack(side="left", padx=(0, 8))
        segments(r, self.ftx_mode_var, (("FT2", "FT2"), ("FT4", "FT4"), ("FT8", "FT8")), "").pack(side="left")
        ttk.Label(r, text=tr("Tone")).pack(side="left", padx=(16, 6))
        ttk.Spinbox(r, from_=300, to=3000, increment=50, width=6, textvariable=self.ftx_f0_var).pack(side="left")
        ttk.Label(r, text="Hz").pack(side="left", padx=(4, 16))
        ttk.Checkbutton(r, text=tr("every 2nd period only"), variable=self.ftx_alt_var).pack(side="left")
        r = ttk.Frame(ftf)
        r.pack(fill="x", pady=(10, 0))
        self.ftx_button = self._state_button(r, self._toggle_ftx)
        self.ftx_button.config(width=14)
        self.ftx_button.pack(side="left")
        tip(self.ftx_button, tr("Switches to SSB and PC audio, arms TX and transmits in every period."))
        ttk.Label(r, textvariable=self.ftx_state_var, width=40).pack(side="left", padx=12)
        self._ftx_tick()

    # ---- CW ----
    def _build_cw(self, body):
        nb = ttk.Notebook(body)
        nb.pack(fill="both", expand=True)
        for title, build in ((tr("Texts and PC keyer"), self._build_cw_pc), (tr("Keyer in the P4"), self._build_cw_p4)):
            f = ttk.Frame(nb, padding=14)
            nb.add(f, text=title)
            build(f)

    def _build_cw_pc(self, tab):
        tab.columnconfigure(0, weight=1, uniform="c")
        tab.columnconfigure(1, weight=1, uniform="c")

        # text
        tf = ttk.LabelFrame(tab, text=tr("Send text"), padding=10)
        tf.grid(row=0, column=0, columnspan=2, sticky="ew")
        tf.columnconfigure(0, weight=1)
        self.cw_text_entry = ttk.Entry(tf, textvariable=self.cw_text_var, font=(theme.MONO, 14))
        self.cw_text_entry.grid(row=0, column=0, sticky="ew")
        self.cw_text_entry.bind("<Return>", lambda _: self._start_cw_text())
        self.cw_text_btn = ttk.Button(tf, text=tr("▶ Send"), command=self._start_cw_text, width=10)
        self.cw_text_btn.grid(row=0, column=1, padx=(6, 0))
        tip(ttk.Button(tf, text=tr("■ Cancel"), command=self._abort_cw_text, width=12),
            tr("Escape does it as well.")).grid(row=0, column=2, padx=(6, 0))
        self.cw_sym_lbl = ttk.Label(tf, text="", font=(theme.MONO, 20, "bold"), foreground=theme.WARN)
        self.cw_sym_lbl.grid(row=1, column=0, sticky="w", pady=(4, 0))
        sm = ttk.LabelFrame(tab, text=tr("Memories"), padding=10)
        sm.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(10, 0))
        for i, v in enumerate(self.cw_mem_vars):
            c = 3 * (i % 2)
            sm.columnconfigure(c + 1, weight=1)
            ttk.Label(sm, text=str(i + 1)).grid(row=i // 2, column=c, padx=(0 if c == 0 else 12, 6))
            e = ttk.Entry(sm, textvariable=v)
            e.grid(row=i // 2, column=c + 1, sticky="ew", pady=2)
            e.bind("<FocusOut>", lambda _e: self._cw_mem_store())
            ttk.Button(sm, text="▶", width=3, style="Small.TButton", command=lambda i=i: self._cw_mem_send(i)).grid(
                row=i // 2, column=c + 2, padx=(4, 0))
        nf = ttk.Frame(sm)
        nf.grid(row=9, column=0, columnspan=6, sticky="w", pady=(6, 0))
        ttk.Label(nf, text=tr("{CALL} DX call   {MYCALL} own call   {LOC} own locator   {RST} report   {NR} serial "
                              "number, next:"), foreground=theme.FG_DIM).pack(side="left")
        ttk.Spinbox(nf, from_=1, to=999, width=5, textvariable=self.cw_nr_var).pack(side="left", padx=(6, 0))

        # speed and sidetone of the PC side
        cpf = ttk.LabelFrame(tab, text=tr("Speed and sidetone at the PC"), padding=10)
        cpf.grid(row=1, column=1, sticky="nsew", pady=(10, 0), padx=(6, 0))
        cpf.columnconfigure(1, weight=1)

        def cw_slider(r, label, var, from_, to, fmt, cb):
            ttk.Label(cpf, text=label).grid(row=r, column=0, sticky="w", pady=6)
            scale(cpf, var, from_, to, fmt, lambda: cb(float(var.get())), 160, 8).grid(
                row=r, column=1, sticky="ew", padx=(10, 0))
        cw_slider(0, tr("Speed"), self.cw_wpm_var, 5, 60, lambda v: f"{int(v)} WPM", self.keyer.set_wpm)
        cw_slider(1, tr("Dash : dot"), self.cw_weight_var, 2.0, 5.0, lambda v: f"{v:.2f}", self.keyer.set_weight)
        cw_slider(2, tr("Sidetone"), self.cw_tone_var, 400, 1000, lambda v: f"{int(v)} Hz", self.audio.set_freq)
        cw_slider(3, tr("Volume"), self.cw_vol_var, 0, 100, lambda v: f"{int(v)} %",
                  lambda v: self.audio.set_vol(v / 100))
        if not HAS_AUDIO:
            ttk.Label(cpf, text=tr("No sound: pyaudio and numpy are missing"), foreground=theme.ERR).grid(row=4, column=0,
                                                                                              columnspan=2)

        # paddle or key at the PC through a USB serial adapter
        pf = ttk.LabelFrame(tab, text=tr("Paddle or key at the PC (USB serial adapter)"), padding=10)
        pf.grid(row=1, column=0, sticky="nsew", pady=(10, 0), padx=(0, 6))
        pf.columnconfigure(1, weight=1)

        def row(r, label, w, colspan=2):
            ttk.Label(pf, text=label).grid(row=r, column=0, sticky="w", padx=(0, 10), pady=3)
            w.grid(row=r, column=1, columnspan=colspan, sticky="w", pady=3)
        all_ports = [p.device for p in serial.tools.list_ports.comports()] if HAS_SERIAL else []
        self.cw_port_combo = ttk.Combobox(pf, textvariable=self.cw_port_var, values=all_ports, width=16)
        if all_ports:
            self.cw_port_var.set(all_ports[0])
        row(0, "Port", self.cw_port_combo, 1)
        ttk.Button(pf, text=tr("Search again"), style="Small.TButton",
                   command=self._cw_refresh_ports).grid(row=0, column=2, sticky="w", padx=(6, 0))
        self.cw_baud_combo = ttk.Combobox(pf, textvariable=self.cw_baud_var, width=16,
                                          values=['1200', '2400', '4800', '9600', '19200', '38400', '115200'])
        row(1, tr("Baud rate"), self.cw_baud_combo)
        self.cw_mode_combo = ttk.Combobox(pf, textvariable=self.cw_mode_var, width=16,
                                          values=['Straight', 'Iambic A', 'Iambic B'])
        self.cw_mode_combo.bind('<<ComboboxSelected>>', self._cw_mode_changed)
        row(2, tr("Mode"), self.cw_mode_combo)
        pins = ttk.Frame(pf)
        self.cw_dit_combo = ttk.Combobox(pins, textvariable=self.cw_dit_var, width=5, values=READABLE_PINS)
        self.cw_dit_combo.pack(side="left")
        ttk.Label(pins, text=tr("Dash")).pack(side="left", padx=(12, 6))
        self._cw_dah_cb = ttk.Combobox(pins, textvariable=self.cw_dah_var, width=5, values=READABLE_PINS)
        self._cw_dah_cb.pack(side="left")
        row(3, tr("Dot / key"), pins)
        self.cw_active_low_cb = ttk.Checkbutton(pf, text=tr("Contact closes to ground (active low)"),
                                                variable=self.cw_active_low_var)
        self.cw_active_low_cb.grid(row=4, column=0, columnspan=3, sticky="w", pady=3)
        bf = ttk.Frame(pf)
        bf.grid(row=5, column=0, columnspan=3, sticky="ew", pady=(8, 0))
        self.cw_conn_btn = ttk.Button(bf, text=tr("Connect adapter"), command=self._cw_toggle, width=18)
        self.cw_conn_btn.pack(side="left")
        self.cw_tx_btn = ttk.Button(bf, text=tr("Keyer sends: off"), command=self._cw_toggle_tx, width=18)
        self.cw_tx_btn.pack(side="left", padx=(6, 0))
        tip(self.cw_tx_btn, tr("On: the PC keyer keys the transmitter (switches to CW and arms TX). Off: sidetone "
                               "only."))
        sf = ttk.Frame(pf)
        sf.grid(row=6, column=0, columnspan=3, sticky="w", pady=(8, 0))
        self.cw_conn_lbl = ttk.Label(sf, textvariable=self.cw_conn_status_var, foreground=theme.FG_DIM)
        self.cw_conn_lbl.pack(side="left")
        self.cw_key_lbl = ttk.Label(sf, text="", foreground=theme.FG_DIM)
        self.cw_key_lbl.pack(side="left", padx=(16, 0))

    def _build_cw_p4(self, df):
        """Keyer in the firmware (paddles wired to the P4): works without the PC."""
        df.columnconfigure(2, weight=1)

        def row(r, label, w):
            ttk.Label(df, text=label).grid(row=r, column=0, sticky="w", padx=(0, 16), pady=5)
            w.grid(row=r, column=1, sticky="w", pady=5)

        def spin(what, var, a, b, step, **kw):
            sp = ttk.Spinbox(df, from_=a, to=b, increment=step, width=7, textvariable=var,
                             command=lambda: self._dev_keyer_send(what), **kw)
            sp.bind("<Return>", lambda e: self._dev_keyer_send(what))
            return sp
        cb = ttk.Combobox(df, textvariable=self.dev_kmode_var, width=12, state="readonly", values=self._DEV_KMODES)
        cb.bind("<<ComboboxSelected>>", lambda e: self._dev_keyer_send("mode"))
        row(0, tr("Mode"), cb)
        sp = spin("wpm", self.dev_kwpm_var, 5, 60, 1)
        row(1, tr("Speed (WPM)"), sp)
        tip(sp, tr("The decoder uses this speed as well; wrong characters mean that the timing does not fit."))
        row(2, tr("Dash : dot"), spin("ratio", self.dev_kratio_var, 2.0, 5.0, 0.1, format="%.1f"))
        st = ttk.Frame(df)
        row(3, tr("Sidetone (Hz)"), spin("tone", self.dev_sthz_var, 300, 1200, 10))
        ttk.Scale(st, from_=0, to=100, variable=self.dev_stvol_var, length=200,
                  command=lambda v: self._dev_keyer_send("vol")).pack(side="left")
        self.dev_stvol_lbl = ttk.Label(st, text="30 %", width=6, anchor="e")
        self.dev_stvol_lbl.pack(side="left", padx=(6, 16))
        ttk.Checkbutton(st, text=tr("Test tone"), variable=self.dev_sttest_var,
                        command=lambda: self._dev_keyer_send("test")).pack(side="left")
        row(4, tr("Volume"), st)

        # live view: paddle contacts, key output, elements of the current character, decoded text
        lf = ttk.LabelFrame(df, text=tr("Display"), padding=10)
        lf.grid(row=5, column=0, columnspan=3, sticky="nsew", pady=(10, 0))
        df.rowconfigure(5, weight=1)
        lf.columnconfigure(0, weight=1)
        lf.rowconfigure(1, weight=1)
        self.dev_key_lbl = ttk.Label(lf, textvariable=self.dev_key_var, font=(theme.MONO, theme.SIZE, "bold"))
        self.dev_key_lbl.grid(row=0, column=0, sticky="w")
        tip(self.dev_key_lbl, tr("Paddle at the P4: GPIO33 (dot), GPIO36 (dash), contact to ground."))
        ttk.Label(lf, textvariable=self.dev_sym_var, font=(theme.MONO, 20, "bold"), foreground=theme.WARN,
                  width=8, anchor="w").grid(row=0, column=1, sticky="w")
        self.dev_decoded = tk.Text(lf, height=4, width=50, wrap="word", font=(theme.MONO, 12), state="disabled")
        self.dev_decoded.grid(row=1, column=0, columnspan=2, sticky="nsew", pady=(6, 0))
        ttk.Button(lf, text=tr("Clear"), style="Small.TButton",
                   command=self._dev_decoded_clear).grid(row=2, column=0, sticky="w", pady=(6, 0))

    def _on_audio_src(self):
        if self._status_updating:
            return
        if self.audio_src_var.get() != "pc":
            self._stop_pc_audio()
        self._send_cmd_safe(f"src {self.audio_src_var.get()}")

    def _refresh_pc_inputs(self):
        try:
            self.pc_input_map = {f"{index}: {name}": index
                                 for index, name in self.serial_audio.devices()}
            labels = list(self.pc_input_map)
            self.pc_input_combo["values"] = labels
            if labels and self.pc_input_var.get() not in self.pc_input_map:
                self.pc_input_var.set(labels[0])
        except Exception as exc:
            self.pc_audio_state_var.set(tr("Audio inputs: {0}").format(exc))

    def _start_pc_audio(self):
        if not self.is_p4 or not self.worker.is_connected():
            self.pc_audio_state_var.set(tr("Connect to the ESP32-P4"))
            return
        if self.audio_src_var.get() != "pc":
            self.pc_audio_state_var.set(tr("First choose PC as audio source"))
            return
        index = self.pc_input_map.get(self.pc_input_var.get())
        if index is None:
            self.pc_audio_state_var.set(tr("Choose an audio input"))
            return
        try:
            self.serial_audio.start(index)
            self.pc_audio_state_var.set(tr("running"))
        except Exception as exc:
            self.pc_audio_state_var.set(str(exc))

    capture_class = SerialAudioCapture

    def pc_input_device(self):
        return self.pc_input_map.get(self.pc_input_var.get())

    def _pc_audio_running(self):
        t = self.serial_audio.thread
        return bool(t and t.is_alive() and not self.serial_audio.stop_evt.is_set())

    def _toggle_pc_audio(self):
        self._stop_pc_audio() if self._pc_audio_running() else self._start_pc_audio()

    def _toggle_ftx(self):
        if self.ftx.running():
            self.ftx.stop()
            self._send_cmd_safe("tx 0")
            self.tx_enabled_var.set(False)
            self._update_tx_button()
            return
        if not self.is_p4 or not self.worker.is_connected():
            self.ftx_state_var.set(tr("Connect to the ESP32-P4"))
            return
        me, grid = self.station()
        if not me:
            self.ftx_state_var.set(tr("Enter your call sign first (Settings, Station)"))
            return
        mode, msg = self.ftx_mode_var.get(), f"CQ {me} {grid[:4]}".strip()
        symbols = ftx_tones(mode, msg)
        if not symbols:
            self.ftx_state_var.set(tr("Message cannot be encoded (is WSJT-X installed?)"))
            return
        self._stop_pc_audio()          # one audio source at a time
        if self.tune_var.get():
            self._toggle_tune()
        self.audio_src_var.set("pc")
        self.mode_var.set("usb")
        self._send_cmd_safe("mode usb")
        self._send_cmd_safe("src pc")
        self.tx_enabled_var.set(True)
        self._update_tx_button()
        self._send_cmd_safe("tx 1")
        try:
            f0 = max(300, min(3000, int(self.ftx_f0_var.get())))
        except (tk.TclError, ValueError):
            f0 = 1500
        self.ftx.start(mode, msg, symbols, f0, self.ftx_alt_var.get())

    def _ftx_tick(self):
        on = self.ftx.running()
        self.ftx_button.config(text=tr("● Beacon on air") if on else tr("Beacon: off"),
                               bg="#dc2626" if on else theme.BTN, fg="white" if on else theme.FG)
        self.ftx_state_var.set(self.ftx.state if on else "")
        self.after(200, self._ftx_tick)

    def _stop_pc_audio(self):
        self.serial_audio.stop()
        self.pc_audio_state_var.set(tr("off"))

    def _handle_mic_level(self, line):
        """!M pk=<0..1000> env=<0..1000> thr=<0..1000> gate=<0|1>"""
        kv = {}
        for p in line[3:].split():
            if "=" in p:
                k, v = p.split("=", 1)
                kv[k] = v
        try:
            pk   = int(kv.get("pk", 0)) / 1000.0
            env  = int(kv.get("env", 0)) / 1000.0
            thr  = int(kv.get("thr", 0)) / 1000.0
            gate = kv.get("gate") == "1"
            gmin = int(kv["min"]) / 1000.0 if "min" in kv else thr   # older firmware: thr is the setting
            nf   = int(kv["nf"]) / 1000.0 if "nf" in kv else None
        except ValueError:
            return

        # Peak hold decays after about a second so a short syllable stays readable
        if pk >= self._mic_peak_hold:
            self._mic_peak_hold = pk
            self._mic_peak_age = 0
        else:
            self._mic_peak_age += 1
            if self._mic_peak_age > 10:
                self._mic_peak_hold = max(pk, self._mic_peak_hold - 0.05)

        c = self.mic_meter
        w, h = max(c.winfo_width(), 50), 16
        c.delete("all")
        # bar: green while clean, orange approaching full scale, red at clipping
        lvl = min(pk, 1.0)
        colour = "#ff5c5c" if lvl >= 0.99 else "#cc8800" if lvl > 0.8 else "#2e8b2e"
        if lvl > 0:
            c.create_rectangle(0, 0, int(w * lvl), h, fill=colour, outline="")
        # gate threshold: below this nothing is transmitted
        tx = int(w * min(thr, 1.0))
        c.create_line(tx, 0, tx, h, fill="#7fc8ff", width=2)
        # peak hold
        px = int(w * min(self._mic_peak_hold, 1.0))
        if px > 1:
            c.create_line(px, 0, px, h, fill=theme.FG, width=2)

        self.mic_thr_var.set(tr("threshold {0:.3f}").format(thr) + (tr(" (noise {0:.3f})").format(nf) if nf is not None else ""))
        self.mic_meter_lbl.config(text=f"{lvl * 100:.0f} % {tr('open') if gate else tr('closed')}",
                                  foreground=theme.ERR if lvl >= 0.99 else (theme.ACCENT if gate else theme.FG_DIM))
        if abs(float(self.mic_gate_var.get()) - gmin) > 0.0005:
            self.mic_gate_var.set(gmin)
            self.mic_gate_lbl.config(text=f"{gmin:.3f}")

    def _on_ptt_req(self):
        if self._status_updating:
            return
        self._send_cmd_safe(f"ptt {1 if self.ptt_req_var.get() else 0}")

    def _on_txdev(self):
        if self._status_updating:
            return
        if self.txdev_var.get() == "lr" and not self._ask_lr(tr("Switch to the LR2021?")):
            self.txdev_var.set("sx")
            return
        self._send_cmd_safe(f"txdev {self.txdev_var.get()}")

    def _ask_lr(self, head):
        return messagebox.askokcancel(tr("TX path LR2021"), tr("{0}\n\nOnly if something is connected to the output of the "
                                                          "LR2021. Switching alone does not transmit yet.").format(head), icon="warning",
                                      default="cancel")

    def _tx_ready(self):
        """Before keying: a missing SX1280 blocks TX. Offers the LR2021, but never keys it in the same step."""
        if not self._sx_missing or not self.worker.is_connected():
            return True
        if self._ask_lr(tr("The SX1280 does not answer, transmitting is blocked.\nTransmit through the LR2021 instead?")):
            self._send_cmd_safe("txdev lr")
        return False

    def _on_paptt(self):
        if self._status_updating:
            return
        self._send_cmd_safe(f"paptt {1 if self.paptt_var.get() == 'ptt' else 0}")

    def _on_vox(self):
        if self._status_updating:
            return
        try:
            ms = max(200, min(3000, int(self.vox_ms_var.get())))
        except (tk.TclError, ValueError):
            return
        self._send_cmd_safe(f"vox {'on' if self.vox_var.get() else 'off'}")
        self._send_cmd_safe(f"vox ms {ms}")

    def _on_mic_param(self, what):
        if self._status_updating:
            return
        if what == "gain":
            v = float(self.mic_gain_var.get())
            self.mic_gain_lbl.config(text=f"{v:.1f}×")
            self.debounced_send.call(f"mic gain {v:.1f}")
        else:
            v = float(self.mic_gate_var.get())
            self.mic_gate_lbl.config(text=f"{v:.3f}")
            self.debounced_send.call(f"mic gate {v:.3f}")

    _DEV_KMODES = ["Straight", "Iambic A", "Iambic B"]

    def _handle_keyer_event(self, line):
        p = line[3:].strip()
        if p.startswith(("x=", "t=")):
            self._cw_text_event(p)
        elif p.startswith("e="):
            self._dev_sym += p[2:3]
            self.dev_sym_var.set(self._dev_sym)
        elif p.startswith("c="):
            self._dev_sym = ""
            self.dev_sym_var.set("")
            self._dev_decoded_append(p[2:3] or "?")
        elif p == "w":
            self._dev_decoded_append(" ")

    def _dev_decoded_append(self, s):
        self.dev_decoded.config(state="normal")
        self.dev_decoded.insert("end", s)
        if int(self.dev_decoded.index("end-1c").split(".")[0]) > 50:
            self.dev_decoded.delete("1.0", "2.0")
        self.dev_decoded.see("end")
        self.dev_decoded.config(state="disabled")

    def _dev_decoded_clear(self):
        self.dev_decoded.config(state="normal")
        self.dev_decoded.delete("1.0", "end")
        self.dev_decoded.config(state="disabled")
        self._dev_sym = ""
        self.dev_sym_var.set("")

    def _dev_keyer_send(self, what):
        if self._status_updating:
            return
        try:
            if what == "mode":
                self._send_cmd_safe(f"keyer mode {self._DEV_KMODES.index(self.dev_kmode_var.get())}")
            elif what == "wpm":
                self._send_cmd_safe(f"keyer wpm {int(self.dev_kwpm_var.get())}")
            elif what == "ratio":
                self._send_cmd_safe(f"keyer ratio {float(self.dev_kratio_var.get()):.1f}")
            elif what == "tone":
                self._send_cmd_safe(f"keyer tone {int(self.dev_sthz_var.get())}")
            elif what == "vol":
                v = int(float(self.dev_stvol_var.get()))
                self.dev_stvol_lbl.config(text=f"{v} %")
                self.debounced_send.call(f"keyer vol {v}")   # slider drags coalesce
            elif what == "test":
                self._send_cmd_safe(f"keyer test {1 if self.dev_sttest_var.get() else 0}")
        except (ValueError, tk.TclError) as e:
            self._log(tr("[KEYER] invalid value: {0}").format(e), "error")

    def _build_gpsdo(self, tab):
        bold = (theme.SANS, theme.SIZE, "bold")
        for c in (0, 1):
            tab.columnconfigure(c, weight=1)

        df = ttk.LabelFrame(tab, text="GPS", padding=10)
        df.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        rows = info_rows(df, (("Signal", self.gpsdo_sig_var), ("Position", self.gpsdo_fix_var),
                              ("UTC", self.gpsdo_utc_var), ("Locator", self.gpsdo_loc_var),
                              (tr("Satellites used"), self.gpsdo_sats_var), (tr("Satellites in view"), self.gpsdo_vis_var),
                              (tr("Altitude"), self.gpsdo_alt_var), (tr("Si5351 PLL"), self.gpsdo_clk1_var)))
        self.gpsdo_sig_label, self.gpsdo_fix_label = rows[0], rows[1]
        for lbl in rows[:2]:
            lbl.config(font=bold)

        # software GPSDO: SI5351 crystal steered by the GPS 1 PPS (P4 firmware)
        ff = ttk.LabelFrame(tab, text=tr("Frequency control (Si5351 on the 1 PPS)"), padding=10)
        ff.grid(row=0, column=1, sticky="nsew", padx=(6, 0))
        rows = info_rows(ff, ((tr("Control loop"), self.fll_state_var), (tr("Error now"), self.fll_err_var),
                              (tr("Largest error, 10 min"), self.fll_max_var), (tr("Oscillator"), self.fll_xtal_var),
                              ("Drift", self.fll_drift_var), (tr("Averaging"), self.fll_avg_var)))
        self.fll_state_lbl = rows[0]
        self.fll_state_lbl.config(font=bold)
        ttk.Label(ff, textvariable=self.fll_diag_var, foreground=theme.FG_DIM, wraplength=400,
                  justify="left").grid(row=6, column=0, columnspan=2, sticky="w", pady=(6, 0))

        sf = ttk.LabelFrame(tab, text=tr("Settings"), padding=10)
        sf.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(12, 0))
        sf.columnconfigure(1, weight=1)

        def row(r, label, w, state=None):
            ttk.Label(sf, text=label).grid(row=r, column=0, sticky="w", padx=(0, 20), pady=5)
            w.grid(row=r, column=1, sticky="w", pady=5)
            if state is None:
                return None
            lbl = ttk.Label(sf, textvariable=state, font=bold)
            lbl.grid(row=r, column=2, sticky="w", padx=(12, 0))
            return lbl
        w = ttk.Checkbutton(sf, text=tr("transmit only once GPS is locked"), variable=self.gps_gate_var,
                            command=self._on_gps_gate_toggle)
        self.txgate_tab_lbl = row(0, tr("TX lock"), w, self.txgate_var)
        tip(w, tr("With the 25 MHz clock the lock is on after every start (without GPS up to ±6 kHz off at 2.4 GHz). "
                  "With the 10 MHz OCXO it starts off, because that holds the frequency without GPS."))
        w = ttk.Checkbutton(sf, text=tr("steer the Si5351 by the 1 PPS"), variable=self.fll_disc_var,
                            command=self._on_fll_disc_toggle)
        self.fll_disc_lbl = row(1, tr("GPS discipline"), w, self.fll_disc_txt)
        tip(w, tr("Off: the reference runs free with the last (stored) correction. The error against GPS is still "
                  "measured and shown."))
        rf = ttk.Frame(sf)
        segments(rf, self.ref_sel_var, (("TCXO", "TCXO"), ("OCXO", "OCXO")), self._on_ref_select).pack(side="left")
        ttk.Checkbutton(rf, text=tr("change to the TCXO if the OCXO fails"), variable=self.ref_fb_var,
                        command=self._on_ref_fb_toggle).pack(side="left", padx=(16, 0))
        self.ref_state_lbl = row(2, tr("Reference"), rf, self.ref_state_txt)
        tip(rf.winfo_children()[0], tr("Switching restarts the receiver (new LR2021 calibration) and the GPS "
                                       "discipline. TCXO: TX lock on, OCXO: off."))
        hf = ttk.Frame(sf)
        ttk.Spinbox(hf, from_=0, to=3600, increment=30, width=6, textvariable=self.fll_hold_var).pack(side="left")
        ttk.Label(hf, text="s").pack(side="left", padx=(4, 8))
        ttk.Button(hf, text=tr("Set"), style="Small.TButton", command=self._send_hold).pack(side="left")
        row(3, tr("Holdover after losing GPS"), hf)
        tip(hf.winfo_children()[0], tr("For so long the frequency still counts as valid after GPS is lost. 0 = off."))
        w = ttk.Checkbutton(sf, text=tr("write the measurements to a CSV file"), variable=self.fll_log_var)
        row(4, tr("Log"), w)
        tip(w, self._fll_log_path())
        ttk.Button(tab, text=tr("Query now"),
                   command=lambda: self._send_cmd_safe("gpsdo")).grid(row=2, column=0, sticky="w", pady=(12, 0))

    def _send_hold(self):
        try:
            s = max(0, min(3600, int(self.fll_hold_var.get())))
        except (tk.TclError, ValueError):
            return
        self._send_cmd_safe(f"gpshold {s}")

    _LOG_MAX = 5000   # buffered console lines; oldest are dropped beyond this

    def _build_console(self, tab):
        tab.columnconfigure(0, weight=1)
        tab.rowconfigure(1, weight=1)

        # --- Toolbar: display filters ---
        tb = ttk.Frame(tab)
        tb.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        self.log_timestamps_var  = tk.BooleanVar(value=True)
        self.log_show_status_var = tk.BooleanVar(value=False)
        self.log_show_gpsdo_var  = tk.BooleanVar(value=True)
        self.log_autoscroll_var  = tk.BooleanVar(value=True)
        self.log_filter_var      = tk.StringVar(value="")
        self.log_count_var       = tk.StringVar(value=tr("0 lines"))
        for text, var, cmd, hint in (
                (tr("Time stamps"), self.log_timestamps_var, self._rerender_log, None),
                (tr("Status messages"), self.log_show_status_var, self._rerender_log,
                 tr("Running messages !S, !K, !M and !V. They are only recorded while this is on.")),
                ("GPSDO", self.log_show_gpsdo_var, self._rerender_log, None),
                (tr("Follow"), self.log_autoscroll_var, "", tr("Always scroll to the newest line."))):
            c = ttk.Checkbutton(tb, text=text, variable=var, command=cmd)
            c.pack(side="left", padx=(0, 12))
            if hint:
                tip(c, hint)
        ttk.Label(tb, text="Filter").pack(side="left", padx=(8, 6))
        fe = ttk.Entry(tb, textvariable=self.log_filter_var, width=18)
        fe.pack(side="left")
        fe.bind("<KeyRelease>", lambda e: self._rerender_log())
        ttk.Label(tb, textvariable=self.log_count_var, foreground=theme.FG_DIM).pack(side="right")

        # --- Log view (read-only) ---
        lf = ttk.Frame(tab)
        lf.grid(row=1, column=0, sticky="nsew")
        lf.columnconfigure(0, weight=1)
        lf.rowconfigure(0, weight=1)
        self.log_text = tk.Text(lf, wrap="word", font=(theme.MONO, 10), state="disabled", width=110, height=24)
        self.log_text.grid(row=0, column=0, sticky="nsew")
        sb = ttk.Scrollbar(lf, orient="vertical", command=self.log_text.yview)
        sb.grid(row=0, column=1, sticky="ns")
        self.log_text.config(yscrollcommand=sb.set)
        self.log_text.tag_configure("ts",     foreground=theme.FG_DIM)
        self.log_text.tag_configure("sent",   foreground=theme.INFO, font=(theme.MONO, 10, "bold"))
        self.log_text.tag_configure("ok",     foreground=theme.ACCENT)
        self.log_text.tag_configure("recv",   foreground=theme.FG)
        self.log_text.tag_configure("warn",   foreground=theme.WARN)
        self.log_text.tag_configure("error",  foreground=theme.ERR, font=(theme.MONO, 10, "bold"))
        self.log_text.tag_configure("gpsdo",  foreground=theme.INFO)
        self.log_text.tag_configure("status", foreground=theme.FG_DIM)
        self.log_text.tag_configure("info",   foreground=theme.FG_DIM, font=(theme.MONO, 10, "italic"))

        # --- Command line with history (Up/Down) ---
        cf = ttk.Frame(tab)
        cf.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        cf.columnconfigure(1, weight=1)
        ttk.Label(cf, text=tr("Command")).grid(row=0, column=0, padx=(0, 8))
        self.console_cmd_var = tk.StringVar()
        self.console_entry = ttk.Entry(cf, textvariable=self.console_cmd_var, font=(theme.MONO, theme.SIZE))
        self.console_entry.grid(row=0, column=1, sticky="ew")
        self.console_entry.bind("<Return>", self._console_send)
        self.console_entry.bind("<Up>",     lambda e: self._console_hist(-1))
        self.console_entry.bind("<Down>",   lambda e: self._console_hist(+1))
        ttk.Button(cf, text=tr("Transmit"), command=self._console_send).grid(row=0, column=2, padx=(6, 0))

        # --- Buttons ---
        bf = ttk.Frame(tab)
        bf.grid(row=3, column=0, sticky="ew", pady=(8, 0))
        for c, hint in (("get", tr("Configuration")), ("diag", tr("Diagnostics")), ("help", tr("List of commands"))):
            tip(ttk.Button(bf, text=c, command=lambda c=c: self._send_cmd_safe(c)), hint).pack(side="left", padx=(0, 6))
        ttk.Button(bf, text=tr("Save as …"), command=self._save_log).pack(side="right")
        ttk.Button(bf, text=tr("Clear"), command=self._clear_log).pack(side="right", padx=(0, 6))

    def _console_send(self, _event=None):
        cmd = self.console_cmd_var.get().strip()
        if not cmd:
            return "break"
        if not self._cmd_history or self._cmd_history[-1] != cmd:
            self._cmd_history.append(cmd)
        self._cmd_hist_idx = None
        self.console_cmd_var.set("")
        self._send_cmd_safe(cmd)
        return "break"

    def _console_hist(self, step):
        if not self._cmd_history:
            return "break"
        if self._cmd_hist_idx is None:
            self._cmd_hist_idx = len(self._cmd_history)
        self._cmd_hist_idx = max(0, min(len(self._cmd_history), self._cmd_hist_idx + step))
        if self._cmd_hist_idx < len(self._cmd_history):
            self.console_cmd_var.set(self._cmd_history[self._cmd_hist_idx])
        else:
            self.console_cmd_var.set("")
        self.console_entry.icursor("end")
        return "break"

    # CW KEYER
    def _cw_refresh_ports(self):
        if not HAS_SERIAL: return
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.cw_port_combo['values'] = ports
        if ports: self.cw_port_var.set(ports[0])

    def _cw_mode_changed(self, _=None):
        is_paddle = self.cw_mode_var.get() != 'Straight'
        self._cw_dah_cb.config(state='normal' if is_paddle else 'disabled')

    def _cw_set_widgets_state(self, state):
        for w in [self.cw_port_combo, self.cw_baud_combo, self.cw_mode_combo,
                  self.cw_dit_combo,  self._cw_dah_cb,    self.cw_active_low_cb]:
            try: w.config(state=state)
            except: pass
        if state == 'normal':
            self._cw_mode_changed()

    def _cw_toggle(self):
        if self._cw_running: self._cw_stop()
        else:                self._cw_start()

    def _cw_start(self):
        if not HAS_SERIAL:
            messagebox.showerror(tr("Error"), "pip install pyserial")
            return
        port = self.cw_port_var.get()
        if not port:
            messagebox.showerror(tr("Error"), tr("No port chosen for the adapter."))
            return
        mode_map = {'Straight': Keyer.STRAIGHT,
                    'Iambic A': Keyer.IAMBIC_A,
                    'Iambic B': Keyer.IAMBIC_B}
        self.keyer.set_mode(mode_map[self.cw_mode_var.get()])
        self.keyer.set_wpm(self.cw_wpm_var.get())
        self.audio.set_freq(self.cw_tone_var.get())
        self.audio.set_vol(self.cw_vol_var.get() / 100)
        is_paddle = self.cw_mode_var.get() != 'Straight'
        dah_pin = self.cw_dah_var.get() if is_paddle else None
        self.key_reader = KeyReader(
            port=port, baud=int(self.cw_baud_var.get()),
            dit_pin=self.cw_dit_var.get(), dah_pin=dah_pin,
            active_low=self.cw_active_low_var.get())
        ok, err = self.key_reader.connect()
        if not ok:
            messagebox.showerror("Adapter", tr("Connection failed:\n{0}").format(err))
            self.key_reader = None
            return
        self._cw_running = True
        self._cw_thread  = threading.Thread(target=self._cw_loop, daemon=True)
        self._cw_thread.start()
        self.cw_conn_btn.config(text=tr("Disconnect adapter"))
        self.cw_conn_status_var.set(tr("Adapter connected"))
        self.cw_conn_lbl.config(foreground=theme.ACCENT)
        self._cw_set_widgets_state('disabled')

    def _cw_stop(self):
        self._cw_running = False
        self.keyer.reset()
        if self.key_reader:
            self.key_reader.disconnect()
            self.key_reader = None
        # FIX B: reset shared key state so GUI shows "OFFEN" immediately
        self._cw_key_state = (False, False)
        self.cw_conn_btn.config(text=tr("Connect adapter"))
        self.cw_conn_status_var.set(tr("Adapter disconnected"))
        self.cw_conn_lbl.config(foreground=theme.FG_DIM)
        self.cw_key_lbl.config(text="", foreground=theme.FG_DIM)
        self._cw_set_widgets_state('normal')

    def _cw_loop(self):
        # FIX B: this is the ONLY place that calls key_reader.read() – eliminates
        # the race condition with _cw_gui_update() that caused GUI freezes.
        while self._cw_running:
            try:
                dit, dah = self.key_reader.read()
                self._cw_key_state = (dit, dah)
            except Exception:
                self.master.after(0, self._cw_stop)
                break
            self.keyer.tick(dit, dah)
            time.sleep(0.002)

    def _cw_gui_update(self):
        if self._cw_running:
            # FIX B: read from shared variable instead of calling key_reader.read()
            dit, dah = self._cw_key_state
            down = dit or dah
            self.cw_key_lbl.config(
                text=tr("key down") if down else tr("key up"),
                foreground=theme.ACCENT if down else theme.FG_DIM)
        sym = self.keyer.get_sym_buf()
        self.cw_sym_lbl.config(text=sym)
        self.master.after(50, self._cw_gui_update)

    def _cw_on_esc(self, _=None):
        self._abort_cw_text()
        if self.p4voice is not None:
            self.p4voice.stop()
        if self._cw_running:
            self._cw_stop()

    CW_CHARS = set("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.,?/=+-@ ")        # what the keyer of the P4 knows

    def _start_cw_text(self):
        self._send_cw(self.cw_text_var.get())

    def _send_cw(self, text):
        """Text sent by the keyer of the P4 (cwtext) with the speed set here: exact timing whatever the PC does."""
        text = " ".join(text.upper().split())
        if not text:
            return False
        bad = sorted(set(text) - self.CW_CHARS)
        if bad:
            messagebox.showerror(tr("CW text"), tr("Characters that cannot be sent: {0}").format(' '.join(bad)))
            return False
        if len(text) > 180:
            messagebox.showerror(tr("CW text"), tr("The text is too long (at most 180 characters)."))
            return False
        if self._cw_text:
            messagebox.showinfo(tr("CW text"), tr("A text is being sent already."))
            return False
        if not self.worker.is_connected():
            messagebox.showwarning(tr("Not connected"), tr("Connect to the P4 first."))
            return False
        if not self._tx_ready():
            return False
        # The P4 only radiates while TX is armed; arm for the text and disarm
        # afterwards unless the user had armed it already.
        self._cw_text, self._cw_text_arm = text, not self.tx_enabled_var.get()
        self._cw_text_t = time.monotonic()
        wait = 0
        if self.mode_var.get() != "cw":
            self._send_cmd_safe("mode cw")
            wait = 200                                     # TX guard time after a mode change
        if self._cw_text_arm:
            self._set_tx_armed(True)
        wpm = max(5, min(60, int(self.cw_wpm_var.get())))
        self.master.after(wait, lambda: self._cw_text and self._send_cmd_safe(f"cwtext @{wpm} {text}"))
        self.cw_text_btn.config(state="disabled")
        return True

    def _cw_text_event(self, p):
        """'!K x=<pos>': this character is being sent; '!K t=done|stop': finished."""
        if not self._cw_text:
            return
        if p.startswith("x="):
            i = int(p[2:])
            self._cw_text_t = time.monotonic()
            self.cw_sym_lbl.config(text=self._cw_text[max(0, i - 24):i])
        elif p.startswith("t="):
            self._cw_text_end()

    def _cw_text_end(self):
        self._cw_text = ""
        self.cw_text_btn.config(state="normal")
        self.cw_sym_lbl.config(text="")
        if self._cw_text_arm:
            self.master.after(600, self._disarm_if_idle)   # the last element is still on its way

    def _abort_cw_text(self):
        if self._cw_text:
            self._send_cmd_safe("cwtext stop")

    # memories: texts with place holders, in the CW window and (in CW) in the main window
    CW_MEM = ("CQ CQ DE {MYCALL} {MYCALL} K", "{CALL} DE {MYCALL} {MYCALL} K", "{CALL} DE {MYCALL} = UR {RST} {RST} = LOC {LOC} = K",
              "R {CALL} DE {MYCALL} TU 73 +", "{NR} {NR}", "?")

    def _cw_fill(self, text):
        me, loc = self.station()
        text = text.replace("{MEIN}", "{MYCALL}")          # name of the field in earlier versions
        log = self.p4log.v if self.p4log is not None else None
        val = {"MYCALL": me, "LOC": loc, "CALL": log["call"].get().strip() if log else "",
               "RST": (log["sent"].get().strip() if log else "") or "599", "NR": f"{self.cw_nr_var.get():03d}"}
        missing = [k for k in ("MYCALL", "CALL", "LOC") if "{" + k + "}" in text and not val[k]]
        if missing:
            messagebox.showwarning(tr("CW memory"), tr("Missing: ") + ", ".join(
                {"MYCALL": tr("own call sign (Settings, Station)"), "LOC": tr("own locator (Settings, Station)"),
                 "CALL": tr("call sign of the other station (logbook window or field “DX call”)")}[k] for k in missing))
            return None
        for k, v in val.items():
            text = text.replace("{" + k + "}", v)
        return text

    def _cw_mem_send(self, i):
        raw = self.cw_mem_vars[i].get()
        text = self._cw_fill(raw)
        if text and self._send_cw(text) and "{NR}" in raw:
            self.cw_nr_var.set(self.cw_nr_var.get() + 1)

    def _cw_mem_store(self):
        self.view_cfg["cw_mem"] = [v.get() for v in self.cw_mem_vars]
        self.save_view()

    def _set_tx_armed(self, on):
        self.tx_enabled_var.set(on)
        self._update_tx_button()
        self._send_cmd_safe(f"tx {'1' if on else '0'}")

    def _disarm_if_idle(self):
        if not (self.ptt_on_var.get() or self.tune_var.get() or self._cw_tx_active or self._cw_text):
            self._set_tx_armed(False)

    def _handle_status_push(self, line):
        """Parse firmware !S status push and sync GUI widgets.

        Format: '!S mode=0 tune=0 tx=1 pwr=13 ppm=0.0000 freq=2400400000.0'
        Sent by firmware on state change or heartbeat.
        """
        try:
            parts = line.strip().split()
            kv = {}
            for p in parts[1:]:
                if "=" in p:
                    k, v = p.split("=", 1)
                    kv[k] = v

            self._status_updating = True

            if "mode" in kv:
                new_mode = "cw" if kv["mode"] == "1" else "usb"
                if self.mode_var.get() != new_mode:
                    self.mode_var.set(new_mode)

            if "tune" in kv:
                new_tune = kv["tune"] == "1"
                if self.tune_var.get() != new_tune:
                    self.tune_var.set(new_tune)
                    self._update_tune_button()

            if "tx" in kv:
                new_tx = kv["tx"] == "1"
                if self.tx_enabled_var.get() != new_tx:
                    self.tx_enabled_var.set(new_tx)
                    self._update_tx_button()
                if not new_tx and self.ptt_on_var.get():
                    # Firmware disarmed (host timeout, clock/GPS gate, stop).
                    self.ptt_on_var.set(False)
                    self._update_ptt_button()

            if "pwr" in kv:
                new_pwr = int(kv["pwr"])
                if self.txpwr_var.get() != new_pwr:
                    self.txpwr_var.set(new_pwr)

            if "ppm" in kv:
                new_ppm = float(kv["ppm"])
                if abs(self.ppm_var.get() - new_ppm) > 0.0001:
                    self.ppm_var.set(new_ppm)
                    self.ppm_label.config(text=f"{new_ppm:.3f} ppm")

            if "freq" in kv:
                new_freq = float(kv["freq"])
                self.config.freq_hz = new_freq
                # compare with what is shown: also after a refused 'freq' the display returns to the truth
                if abs(self._ul_hz() - new_freq) > 0.5 and time.monotonic() - self._freq_t > 1.5:
                    self.freq_mhz_var.set(new_freq / 1_000_000)
                    self.freq_khz_var.set(self._fmt_khz(new_freq))
                    self._update_freq_display()

            if "rf" in kv:
                self._rf = kv["rf"] == "1"
                if not self._rf and kv.get("tx") == "0":
                    self._car = 0               # a missed '!V car=0'

            if "gps" in kv or "gate" in kv:
                self._update_txgate(kv.get("gps"), kv.get("gate"))

            if "dirty" in kv:
                self.cfg_dirty_var.set(tr("● not saved yet") if kv["dirty"] == "1" else "")

            if "kwpm" in kv:
                w = int(kv["kwpm"])
                if self.dev_kwpm_var.get() != w:
                    self.dev_kwpm_var.set(w)
            if "kmode" in kv:
                m = self._DEV_KMODES[max(0, min(2, int(kv["kmode"])))]
                if self.dev_kmode_var.get() != m:
                    self.dev_kmode_var.set(m)
            if "sthz" in kv:
                hz = int(kv["sthz"])
                if self.dev_sthz_var.get() != hz:
                    self.dev_sthz_var.set(hz)
            if "stvol" in kv:
                vol = int(kv["stvol"])
                if int(float(self.dev_stvol_var.get())) != vol:
                    self.dev_stvol_var.set(vol)
                    self.dev_stvol_lbl.config(text=f"{vol} %")
            if "src" in kv:
                src = "mic" if kv["src"] == "1" else "pc"
                if self.audio_src_var.get() != src:
                    self.audio_src_var.set(src)

            if kv.get("txdev") in ("lr", "sx") and self.txdev_var.get() != kv["txdev"]:
                self.txdev_var.set(kv["txdev"])
            pp = kv.get("paptt", "")
            if len(pp) == 2 and pp.isdigit():   # mode, line state
                mode = "ptt" if pp[0] == "1" else "vox"
                if self.paptt_var.get() != mode:
                    self.paptt_var.set(mode)
                self._pa_keyed = pp[1] == "1"
                self.paptt_state_txt.set((tr("PTT active") if pp[1] == "1" else tr("PTT off")) if mode == "ptt" else "")

            if "pa" in kv:
                for var, val in ((self.pa_on_var, kv["pa"] == "1"), (self.pa_lin_var, kv.get("palin") != "0"),
                                 (self.pa_max_var, kv.get("pamax", "3"))):
                    if var.get() != val:
                        var.set(val)

            self._tot = int(kv.get("tot", 0))
            self._sx_missing = kv.get("sxmiss") == "1"
            self._txlock = kv.get("lock") == "1"
            if "vox" in kv:
                on = kv["vox"] == "1"
                if self.vox_var.get() != on:
                    self.vox_var.set(on)
            if "vms" in kv:
                ms = int(kv["vms"])
                try:
                    cur = int(self.vox_ms_var.get())
                except (tk.TclError, ValueError):
                    cur = None
                f = self.focus_get()            # not while the user is typing in the field
                if cur != ms and (f is None or "spinbox" not in str(f)):
                    self.vox_ms_var.set(ms)

            if "ptt" in kv:
                # bit0 = pressed, bit1 = required, bit2 = currently blocking TX
                p = int(kv["ptt"])
                req = bool(p & 2)
                if self.ptt_req_var.get() != req:
                    self.ptt_req_var.set(req)
                if p & 4:
                    self.ptt_state_var.set(tr("PTT key open, microphone blocked"))
                    self.ptt_state_lbl.config(foreground=theme.WARN)
                elif p & 1:
                    self.ptt_state_var.set(tr("PTT key pressed"))
                    self.ptt_state_lbl.config(foreground=theme.ERR)
                else:
                    self.ptt_state_var.set(tr("PTT key needed") if req else "")
                    self.ptt_state_lbl.config(foreground=theme.FG_DIM)
            if "key" in kv or "pdl" in kv:
                pdl = int(kv.get("pdl", "0"))
                key = kv.get("key", "0") == "1"
                pdl_txt = ("dit " if pdl & 1 else "    ") + ("dah" if pdl & 2 else "   ")
                self.dev_key_var.set(tr("Paddle [{0}]   key {1}").format(pdl_txt, tr('down') if key else tr('open')))
                self.dev_key_lbl.config(foreground=theme.ERR if key else theme.FG_DIM)

            self._status_updating = False
        except Exception as e:
            self._status_updating = False
            self._log(f"[STATUS PARSE ERROR] {e}: {line!r}", "error")

    def _update_txgate_gps_lost(self, lost):
        """Keep the TX release shown in the strips in sync with the GPSDO line."""
        if lost == self._gps_lost:
            return
        self._gps_lost = lost
        self._update_txgate(None, None)

    def _update_txgate(self, gps, gate):
        if gps is not None:
            self._gps_ready = (gps == "1")
        if gate is not None:
            self._gps_gate = (gate == "1")
            if self.gps_gate_var.get() != self._gps_gate:
                self.gps_gate_var.set(self._gps_gate)
        if self._gps_ready is None:
            return
        if self._gps_lost:
            text, color = tr("GPS LOST, transmit frequency drifts"), theme.ERR
        elif self._gps_ready:
            text, color = tr("TX free, GPS disciplined"), theme.ACCENT
        elif self._gps_gate is False:
            text, color = tr("TX free without GPS discipline (lock off)"), theme.WARN
        else:
            why = getattr(self, "_gps_block", None)
            text, color = tr("TX BLOCKED: {0}").format(why or tr('GPSDO not ready yet')), theme.ERR
        self.txgate_var.set(text)
        self._gate_color = color
        self.txgate_tab_lbl.config(foreground=color)

    def _on_ref_select(self):
        self._ref_pending = time.time()
        self._send_cmd_safe(f"gpsref {self.ref_sel_var.get().lower()}")

    def _on_ref_fb_toggle(self):
        self._ref_pending = time.time()
        self._send_cmd_safe(f"gpsfb {'on' if self.ref_fb_var.get() else 'off'}")

    def _on_fll_disc_toggle(self):
        self._fll_disc_pending = time.time()
        self._send_cmd_safe(f"gpsdo {'on' if self.fll_disc_var.get() else 'off'}")

    def _on_gps_gate_toggle(self):
        if self._status_updating:
            return
        self._send_cmd_safe(f"gpsgate {1 if self.gps_gate_var.get() else 0}")

    def _parse_fw_line(self, line):
        m = re.search(r'\b(?:fw=|FW[:\] ]\s*)(\S+)\s+'
                      r'(?:git=(\S+)\s+)?built[= ]\s*(.+?)(?:\.\s*Type|\s*$)', line)
        if m:
            revision = f" git={m.group(2)}" if m.group(2) else ""
            self.fw_version_var.set(f"FW {m.group(1)}{revision}  ({m.group(3).strip()})")

    def _parse_cfg_line(self, line):
        """Indented lines of the 'get' reply: DSP, microphone and keyer values that the
        !S status does not carry. Only sets variables, sends nothing."""
        kv = {k: float(v) for k, v in re.findall(r"(\w+)=(-?\d+(?:\.\d+)?)", line)}
        word = line.split()[0]
        if word == "enable":
            names = {"bp": self.en_bp_var, "eq": self.en_eq_var, "comp": self.en_comp_var}
        elif word.startswith("keyer="):
            names = {"ratio": self.dev_kratio_var}
        elif word.startswith("src="):
            names = {"mic_gain": self.mic_gain_var, "mic_gate": self.mic_gate_var}
        elif word.startswith("comp_thr="):
            names = {"comp_thr": self.comp_thr_var, "ratio": self.comp_ratio_var, "att": self.comp_att_var,
                     "rel": self.comp_rel_var, "makeup": self.comp_makeup_var, "knee": self.comp_knee_var,
                     "outlim": self.comp_outlim_var}
        elif word.startswith(("bp_lo=", "eq_low_hz=")):
            names = {"bp_lo": self.bp_lo_var, "bp_hi": self.bp_hi_var, "bp_stages": self.bp_stages_var,
                     "eq_low_hz": self.eq_low_hz_var, "eq_low_db": self.eq_low_db_var,
                     "eq_high_hz": self.eq_high_hz_var, "eq_high_db": self.eq_high_db_var}
        else:
            return
        for k, var in names.items():
            if k in kv:
                var.set(bool(kv[k]) if isinstance(var, tk.BooleanVar) else
                        int(kv[k]) if isinstance(var, tk.IntVar) else kv[k])
        self.mic_gain_lbl.config(text=f"{self.mic_gain_var.get():.1f}×")
        self.mic_gate_lbl.config(text=f"{self.mic_gate_var.get():.3f}")

    def _on_mode_change(self):
        if self._status_updating:
            return
        self._send_cmd_safe(f"mode {self.mode_var.get()}")

    def _toggle_tune(self):
        new_state = not self.tune_var.get()
        if new_state and not self._tx_ready():
            return
        self.tune_var.set(new_state)
        self._update_tune_button()
        # The P4 firmware only radiates while TX is armed: arm with TUNE on,
        # disarm again with TUNE off (unless PTT is holding TX).
        if new_state and not self.tx_enabled_var.get():
            self.tx_enabled_var.set(True)
            self._update_tx_button()
            self._send_cmd_safe("tx 1")
        self._send_cmd_safe(f"tune {'1' if new_state else '0'}")
        if not new_state and not self.ptt_on_var.get():
            self._send_cmd_safe("tx 0")
            self.tx_enabled_var.set(False)
            self._update_tx_button()

    @staticmethod
    def _paint(button, text, bg=None, active=None):
        """State button: coloured while on, neutral while off."""
        button.config(text=text, bg=bg or theme.BTN, fg="white" if bg else theme.FG,
                      activebackground=active or theme.BTN_ACTIVE, activeforeground="white")

    def _update_tune_button(self):
        if self.tune_var.get():
            self._paint(self.tune_button, "● TUNE", "#dc2626", "#ef4444")
        else:
            self._paint(self.tune_button, tr("TUNE: off"))

    # ---- CAT (rigctl) ----
    def _toggle_cat(self):
        err = self.p4digi.set_cat(self.cat_var.get()) if self.p4digi is not None else tr("not available")
        if err:
            self.cat_var.set(False)
            messagebox.showerror(tr("CAT server"), tr("Port 4532 is not free: {0}").format(err))
        else:
            self._log(tr("CAT server on 127.0.0.1:4532 ") + (tr("on") if self.cat_var.get() else tr("off")), "info")
        self.view_cfg["cat"] = self.cat_var.get()
        self.save_view()

    def cat_ptt(self, on):
        """PTT from CAT. No dialogs: a program waits for the answer. CW: arms only, the text or the key keys."""
        if on and (not self.worker.is_connected() or self._sx_missing or self._txlock):
            return False
        if self.mode_var.get() == "cw":
            if on or not self._cw_text:
                self._set_tx_armed(on)
        elif self.ptt_on_var.get() != on:
            self._toggle_ptt()
        return True

    def cat_morse(self, text):
        text = " ".join(text.upper().split())[:180]
        if self.mode_var.get() != "cw" or not text or set(text) - self.CW_CHARS or self._cw_text \
                or self._sx_missing or not self.worker.is_connected():
            return False
        return self._send_cw(text)

    def cat_get_level(self, name):
        if name == "RFPOWER":
            return f"{(self.txpwr_var.get() + 18) / 31:.3f}"           # -18 ... +13 dBm
        if name == "KEYSPD":
            return str(int(self.cw_wpm_var.get()))
        if name == "AF":
            return f"{self.rxaudio.volume if self.rxaudio else 0:.3f}"
        if name == "STRENGTH" and self.p4rx is not None:
            return str(self.p4rx.s_meter())
        return None

    def cat_set_level(self, name, v):
        if name == "RFPOWER":
            self.txpwr_var.set(int(round(max(0.0, min(1.0, v)) * 31 - 18)))
            self._send_cmd_safe(f"txpwr {self.txpwr_var.get()}")
        elif name == "KEYSPD":
            self.cw_wpm_var.set(max(5, min(60, int(v))))
        elif name == "AF" and self.p4rx is not None:
            self.p4rx.vol.set(max(0.0, min(1.0, v)))
            self.p4rx._apply_vol()
        else:
            return False
        return True

    # ---- time ----
    def utc(self):
        """UTC from the GPS of the P4 when known, else the PC clock."""
        return time.time() + (self.utc_off if self.utc_off is not None else 0.0)

    def _time_sink(self, line, t):
        """Reader thread: answer to 'time' with its arrival time (the GUI queue would add up to 50 ms)."""
        m = re.search(r"utc=(\d+\.\d+)", line)
        sent, self._time_sent = self._time_sent, None
        if "valid=1" not in line or not m:                               # no GPS time (yet)
            self._time_smp.clear()
            self.utc_off = None
            return
        if sent is None:
            return
        rtt = t - sent
        if rtt < 0.25:
            self._time_smp.append((rtt, float(m.group(1)) - (sent + t) / 2))
            del self._time_smp[:-9]
            good = sorted(self._time_smp)[:5]                            # the quickest answers are the exact ones
            off = sorted(o for _r, o in good)
            self.utc_off = off[len(off) // 2]

    def _ask_time(self):
        try:
            if self.worker.is_connected() and self.is_p4:
                self._time_sent = time.time()
                self.worker.send_line("time")
            else:
                self._time_smp.clear()
                self.utc_off = None
        except Exception:
            pass
        self.master.after(2000 if len(self._time_smp) < 5 else 20000, self._ask_time)

    # ---- connection ----
    def _refresh_ports(self):
        ports = list_serial_ports() + discover_p4_network()
        self.port_map = {label: dev for dev, label in ports}
        labels = list(self.port_map.keys()) or [self.NO_PORTS]
        self.port_combo["values"] = labels
        if labels: self.port_var.set(labels[0])
        self._log(tr("Searched for devices again"), "info")

    def _connect(self):
        label = self.port_var.get().strip()
        port  = self.port_map.get(label)
        if not port and parse_tcp_target(label) and not label.startswith("/dev/"):
            host, tcp_port = parse_tcp_target(label)
            port = f"tcp://{host}:{tcp_port}"
        if not port or label == self.NO_PORTS:
            messagebox.showerror(tr("No device"), tr("No port chosen. Choose a serial port or enter the IP address of "
                                                   "the P4 (e.g. 192.168.1.50)."))
            return
        if not port.startswith("tcp://") and not HAS_SERIAL:
            messagebox.showerror(tr("Package missing"), "pip install pyserial")
            return
        self._cancel_reconnect()
        try:
            self._open_link(port, "ESP32-P4" in label or port.startswith("tcp://"))
        except Exception as e:
            messagebox.showerror(tr("Connection failed"), str(e))
            self.status_var.set(tr("Connection failed"))

    def _open_link(self, port, is_p4):
        """Open the port and start the usual polling (Connect and auto reconnect)."""
        self.worker.connect(port, baud=921600 if is_p4 else 115200)
        self._link_up(port, is_p4)

    def _link_up(self, port, is_p4):
        baud = 921600 if is_p4 else 115200
        self.is_p4 = is_p4
        self._link_port = port
        self._rf, self._car, self._pa_keyed = False, 0, None      # unknown until the first !S
        self._set_p4_tabs(self.is_p4)
        self._update_connection_bar()
        self.status_var.set(tr("Connected: {0}").format(port))
        self._log(tr("Connected to {0}, {1} 8N1; querying 'get' and 'status'").format(port, baud), "info")
        self.master.after(500, lambda: self._send_cmd_safe("get"))
        self.master.after(800, lambda: self._send_cmd_safe("status"))
        self._start_heartbeat()
        if self.p4digi is not None:
            self.master.after(2000, self.p4digi.sync_dsp)            # after the answer to "get"

    # ---- automatic reconnect after a broken link (USB EMI, network) ----
    RECONNECT_DELAYS = (1, 2, 3, 5)            # s; then every 5 s until it works or Disconnect

    def _link_lost(self):
        """The reader reported an error and the link is down, without Disconnect:
        try to reconnect. The firmware disarms TX itself when it loses its host;
        TX/PTT are not restored, only the P4 receiver (and with it FT decoding)."""
        if self._link_port is None or self._reconnect_id is not None:
            return
        self.ptt_on_var.set(False)
        self._update_ptt_button()
        p4rx = getattr(self, "p4rx", None)
        self._resume_rx = self._resume_rx or bool(p4rx is not None and p4rx.active)
        self._reconnect_n = 0
        self._log(tr("Connection lost — reconnecting automatically"), "error")
        self._schedule_reconnect()

    def _schedule_reconnect(self):
        d = self.RECONNECT_DELAYS[min(self._reconnect_n, len(self.RECONNECT_DELAYS) - 1)]
        self.status_var.set(tr("Connection lost, reconnecting in {0} s (attempt {1})").format(d, self._reconnect_n + 1))
        self._reconnect_id = self.master.after(int(d * 1000), self._try_reconnect)

    def _try_reconnect(self):
        self._reconnect_id = None
        if self._link_port is None:
            return
        if self.worker.is_connected():
            return
        self._reconnect_n += 1
        port = self._link_port
        is_p4 = self.is_p4 or port.startswith(("tcp://", "/dev/ttyACM", "/dev/cu.usbmodem"))
        res = []                                           # connecting may take seconds (TCP): not in the Tk thread

        def work():
            try:
                self.worker.connect(port, baud=921600 if is_p4 else 115200)
                res.append(None)
            except Exception as e:
                res.append(e)
        threading.Thread(target=work, daemon=True).start()
        self._reconnect_id = self.master.after(50, lambda: self._reconnect_wait(port, is_p4, res))

    def _reconnect_wait(self, port, is_p4, res):
        if not res:
            self._reconnect_id = self.master.after(50, lambda: self._reconnect_wait(port, is_p4, res))
            return
        self._reconnect_id = None
        if self._link_port != port:                        # disconnected by the user meanwhile
            if res[0] is None:
                self.worker.disconnect()
            return
        if res[0] is not None:
            self._log(tr("Reconnecting failed: {0}").format(res[0]), "error")
            self._schedule_reconnect()
            return
        self._link_up(port, is_p4)
        self._log(tr("Connected again after {0} attempt(s)").format(self._reconnect_n), "info")
        if self._resume_rx and getattr(self, "p4rx", None) is not None:
            self.master.after(1500, self._resume_p4rx)

    def _resume_p4rx(self):
        """Restart the P4 receiver with the current settings (it may still stream,
        but its LR2021 can be upset by the same disturbance: a fresh rx start)."""
        p4rx = self.p4rx
        if not self.worker.is_connected():
            return
        self._resume_rx = False
        if p4rx.active:
            p4rx.shutdown()
        p4rx.toggle()
        if p4rx.active:
            self._log(tr("Receiver started again after reconnecting"), "info")

    def _cancel_reconnect(self):
        if self._reconnect_id is not None:
            self.master.after_cancel(self._reconnect_id)
            self._reconnect_id = None
        self._reconnect_n = 0

    def _disconnect(self):
        self._cancel_reconnect()
        self._link_port = None                 # user Disconnect: no auto reconnect
        self._resume_rx = False
        if self._heartbeat_id is not None:
            self.master.after_cancel(self._heartbeat_id)
            self._heartbeat_id = None
        self.ftx.stop()
        self._stop_pc_audio()
        if getattr(self, "p4rx", None) is not None:
            self.p4rx.shutdown()            # rx stop on the P4, UDP receiver off
        if getattr(self, "p4digi", None) is not None:
            self.p4digi.bridge._set_ptt(False)
        if self.worker.is_connected():
            try:
                self.worker.send_line("stop")
                self.worker.send_line("tx 0")
            except Exception:
                pass
        self.worker.disconnect()
        self.ptt_on_var.set(False)
        self._update_ptt_button()
        self.is_p4 = False
        self._set_p4_tabs(False)
        self._rf, self._car, self._pa_keyed = False, 0, None
        self._gps_ready = None
        self.txgate_var.set("")
        self.cfg_dirty_var.set("")
        self._update_connection_bar()
        self.status_var.set(tr("Not connected"))
        self._log(tr("Disconnected"), "info")

    def _set_p4_tabs(self, enabled):
        """PC audio (serial/network to the P4) is only offered while a P4 is connected."""
        state = "normal" if enabled else "disabled"
        self.pc_audio_btn.config(state=state)
        self.ftx_button.config(state=state)

    def _start_heartbeat(self):
        """Request !S status every 2 s so GUI stays in sync with hardware encoder."""
        if self._heartbeat_id is not None:                 # never two chains (reconnect within 2 s)
            self.master.after_cancel(self._heartbeat_id)
            self._heartbeat_id = None
        if not self.worker.is_connected():
            return
        try:
            self.worker.send_line("status")
        except Exception:
            pass
        self._heartbeat_id = self.master.after(2000, self._start_heartbeat)

    def _send_cmd_safe(self, cmd):
        try:
            if not self.worker.is_connected():
                self._log(tr("[NOT CONNECTED] {0}").format(cmd), "error")
                return
            self.worker.send_line(cmd)
            self._log(cmd, "sent")
        except Exception as e:
            self._log(tr("[SEND ERROR] {0}").format(e), "error")

    def _send_enable(self, which, enabled):
        self._send_cmd_safe(f"enable {which} {'1' if enabled else '0'}")

    def _toggle_tx(self):
        new_state = not self.tx_enabled_var.get()
        if new_state and not self._tx_ready():
            return
        self.tx_enabled_var.set(new_state)
        self._update_tx_button()
        self._send_cmd_safe(f"tx {'1' if new_state else '0'}")

    def _toggle_ptt(self):
        if not self.worker.is_connected():
            self._log(tr("[NOT CONNECTED] PTT"), "error")
            return
        on = not self.ptt_on_var.get()
        if on and not self._tx_ready():
            return
        self.ptt_on_var.set(on)
        self._update_ptt_button()
        if on:
            self.tx_enabled_var.set(True)
            self._update_tx_button()
            self._send_cmd_safe("tx 1")
            self._send_cmd_safe("key 1")
        else:
            self._send_cmd_safe("key 0")
            self._send_cmd_safe("tx 0")
            self.tx_enabled_var.set(False)
            self._update_tx_button()

    def _handle_carrier(self, line):
        """'!V car=0|1|2': SSB stream off / carrier on / speech pause (carrier off).
        Repeated every second while not 0."""
        m = re.search(r"car=(\d)", line)
        if m:
            self._car, self._car_t = int(m.group(1)), time.monotonic()

    def _update_ptt_button(self):
        if not hasattr(self, "ptt_button"):
            return
        if self.ptt_on_var.get():
            self._paint(self.ptt_button, tr("● ON AIR"), "#dc2626", "#ef4444")
        else:
            self._paint(self.ptt_button, tr("PTT: off"))

    def _update_tx_button(self):
        if self.tx_enabled_var.get():
            self._paint(self.tx_button, tr("TX: armed"), "#b45309", "#d97706")
        else:
            self._paint(self.tx_button, tr("TX: off"))

    # ---- transmit state for the strips of all windows ----
    def _tx_source(self):
        """What is keying (or may key) the transmitter besides PTT and TUNE."""
        if self.ftx.running():
            return tr("Test beacon")
        if self.p4cal is not None and self.p4cal.running():
            return tr("Calibration")
        if self.p4digi is not None and self.p4digi.bridge.ptt:
            return "WSJT-X"
        if self._cw_text:
            return tr("CW text")
        if self.p4voice is not None and self.p4voice.running():
            return tr("Voice memories")
        if self.p4ft is not None and self.p4ft.tx_enable.get():
            return self.p4ft.mode.get()
        return ""

    def _tx_view(self):
        """Contents of the TX strips. Anything that may radiate counts as sending."""
        off, red, amber = (theme.BTN, theme.FG_DIM), ("#dc2626", "white"), ("#b45309", "white")
        none = ("–", *off)
        nopa = none if self.pa_on_var.get() else None
        if not self.worker.is_connected():
            if self._link_port is not None:
                return {"lamp": (tr("LINK LOST"), *amber), "car": none, "pa": nopa,
                        "gate": (tr("TX state unknown, the P4 switches off by itself without a link"), theme.WARN)}
            return {"lamp": (tr("NOT CONNECTED"), *off), "car": none, "pa": nopa, "gate": ("", theme.FG_DIM)}
        car = self._car if time.monotonic() - self._car_t < 3.5 else 0
        tune, ptt, keyed = self.tune_var.get(), self.ptt_on_var.get(), bool(self._pa_keyed)
        src = self._tx_source()
        if tune or ptt or keyed or self._rf or car:
            if car == 2 and not tune:
                text = tr("● ON AIR, PAUSE")
            elif not (tune or ptt or self._rf or car):
                text = tr("● PA KEYED")
            else:
                text = tr("● ON AIR: ") + ("TUNE" if tune else src) if tune or src else tr("● ON AIR")
                if self._tot >= 10:
                    text += f" {self._tot // 60}:{self._tot % 60:02d}"
            lamp = (text, *red)
        elif self.tx_enabled_var.get():
            lamp = (tr("TX ARMED") + (f": {src}" if src else ""), *amber)
        else:
            lamp = (tr("TX OFF"), *off)
        if not self.pa_on_var.get():
            pa = None                                      # no PA: no lamp for it
        elif self._pa_keyed is None:
            pa = none
        elif self.paptt_var.get() == "vox":
            pa = (tr("PA: RF VOX"), *(red if self._rf or car == 1 else off))
        else:
            pa = (tr("PA: KEYED"), *red) if keyed else (tr("PA: PTT off"), *off)
        gate = (self.txgate_var.get(), getattr(self, "_gate_color", theme.FG_DIM))
        # PTT line against RF: more than 3 s of contradiction (the status comes every 2 s) is a fault
        wrong = self.pa_on_var.get() and self._pa_keyed is not None and self.paptt_var.get() == "ptt" and keyed != self._rf
        self._pa_bad_t = (self._pa_bad_t or time.monotonic()) if wrong else None
        if self._txlock:
            gate = (tr("TX locked: time-out or transmitter fault. Release the key."), theme.ERR)
        elif wrong and time.monotonic() - self._pa_bad_t > 3:
            gate = (tr("PA KEYED, but the transmitter is off!") if keyed else tr("Transmitter runs, but the PA is not keyed!"), theme.ERR)
        elif self._sx_missing:
            gate = (tr("SX1280 does not answer, TX blocked"), theme.ERR)
        elif self._rf and self.p4rx is not None and self.p4rx.own.level == "bad":
            gate = (self.p4rx.own.text, theme.ERR)
        return {"lamp": lamp,
                "car": {1: (tr("CARRIER"), *red), 2: ("PAUSE", *amber)}.get(car, (tr("Carrier –"), *off)),
                "pa": pa, "gate": gate}

    def _show_state(self):
        view = self._tx_view()
        for strip in list(self.strips):
            if strip.winfo_exists():
                strip.show(view)
            else:
                self.strips.remove(strip)
        title = self.APP_TITLE
        if view["lamp"][0].startswith("●"):
            title = f"{view['lamp'][0]} · {title}"
        if self.master.title() != title:
            self.master.title(title)
        up = self.worker.is_connected()
        self.conn_dot.config(foreground=theme.ACCENT if up else theme.WARN if self._link_port else theme.DISABLED)
        rx = self.p4rx
        if rx is not None:
            self.own_lbl.config(text=rx.own.text, fg={"ok": theme.ACCENT, "warn": theme.WARN, "bad": theme.ERR}.get(
                rx.own.level, theme.FG_DIM))
        if rx is not None:
            parts = [tr("Receiver {0}").format(rx.status.get())] + ([rx.bl_short.get()] if rx.active and rx.bl_short.get() else [])
            self.bar_rx_var.set("   ·   ".join(parts))
        active = [n for n, on in ((tr("FT decoder"), self.p4ft is not None and self.p4ft.running),
                                  (tr("WSJT-X bridge"), self.p4digi is not None and self.p4digi.bridge.running),
                                  (tr("PC keyer"), self._cw_running),
                                  (tr("PC audio"), self._pc_audio_running())) if on]
        self.bar_active_var.set(tr("Active: ") + ", ".join(active) if active else "")
        self.pc_audio_btn.config(text=tr("Stop PC audio") if self._pc_audio_running() else tr("Start PC audio"))

    def _show_pc_level(self):
        self.serial_audio.eq, self.serial_audio.auto = self.tx_eq(), self.alc_var.get()
        on = self._pc_audio_running()
        if on != bool(self.pc_meter_row.winfo_manager()):
            self.pc_meter_row.pack(fill="x", pady=(6, 0)) if on else self.pc_meter_row.pack_forget()
        if not on:
            return
        p = self.serial_audio.take_peak()
        self.pc_meter.show(p)
        self.pc_meter_lbl.config(text=f"{20 * math.log10(p):.0f} dB" if p > 0.0005 else "—",
                                 foreground=theme.ERR if p >= 0.99 else theme.FG)
        c, alc = self.serial_audio, self.serial_audio.alc
        self.pc_gain_lbl.config(text=f"{alc.gain:+.0f} dB" if alc else "")
        if p > 0.985:
            self._pc_over = time.monotonic()
        text = tr("No signal: microphone muted, level at 0 % or wrong input? (sound settings of the PC; Settings, TX audio)") \
            if time.monotonic() - c.heard > 2 else tr("Input overdriven: turn the microphone down in the sound settings of the PC.") \
            if time.monotonic() - self._pc_over < 3 else ""
        self.pc_silent.config(text=text)
        self.pc_silent.grid(row=2, column=0, columnspan=2, sticky="w", pady=(4, 0)) if text else self.pc_silent.grid_remove()

    _pc_over = -99.0                                       # when the PC input was last overdriven

    def tx_eq(self):
        """Equalizer of the P4 for the automatic level: ((bass Hz, dB), (treble Hz, dB)) or None."""
        return ((self.eq_low_hz_var.get(), self.eq_low_db_var.get()), (self.eq_high_hz_var.get(), self.eq_high_db_var.get())) \
            if self.en_eq_var.get() else None

    def _tick_state(self):
        try:
            self._show_state()
            self._show_pc_level()
        finally:
            self.master.after(100, self._tick_state)      # must never stop: safety display

    def stop_all_tx(self):
        """Button "TX STOPP" of every window: un-key and disarm first, then end everything
        that would key again on its own."""
        self._cw_tx_active = False
        for c in ("key 0", "tune 0", "stop", "tx 0"):
            self._send_cmd_safe(c)
        self._cw_text_arm = False
        self._cw_text_end()
        self.cw_tx_btn.config(text=tr("Keyer sends: off"))
        if self.p4ft is not None:
            self.p4ft.stop_tx()                            # lrtx stop, no more slots
        self.ftx.stop()
        if self.p4cal is not None:
            self.p4cal.cancel()
        if self.p4voice is not None:
            self.p4voice.stop()
        if self.p4digi is not None:
            self.p4digi.bridge._set_ptt(False)
        for var, update in ((self.ptt_on_var, self._update_ptt_button), (self.tune_var, self._update_tune_button),
                            (self.tx_enabled_var, self._update_tx_button)):
            var.set(False)
            update()

    def _on_ppm_slider(self, _val):
        if self._status_updating:
            return
        ppm = self.ppm_var.get()
        self.ppm_label.config(text=f"{ppm:.3f} ppm")
        self._update_freq_display()
        self._send_cmd_safe(f"ppm {ppm:.4f}")

    @staticmethod
    def _fmt_khz(hz):
        """kHz text with as many decimals as needed (at least one)."""
        t = f"{hz / 1000:.3f}".rstrip("0")
        return t + "0" if t.endswith(".") else t

    def _ul_hz(self):
        try:
            return float(self.freq_khz_var.get().replace(",", ".")) * 1000
        except ValueError:
            return self.config.freq_hz

    def _update_freq_display(self):
        self.dl_khz_var.set(self._fmt_khz(self._ul_hz() + QO100_LO_HZ))

    def _tx_user_changed(self):
        """The TX frequency was changed in the TX panel: a coupled RX keeps it as offset."""
        if self.p4rx is not None:
            self.p4rx.tx_entered()

    def _set_uplink(self, hz, snap=100):
        """Limit, show and send an uplink frequency chosen in the TX panel."""
        hz = round(hz / snap) * snap
        hz = max(self.FREQ_MIN_HZ, min(self.FREQ_MAX_HZ, hz))
        self.freq_khz_var.set(self._fmt_khz(hz))
        self.freq_mhz_var.set(hz / 1_000_000)
        self._update_freq_display()
        self._freq_t = time.monotonic()
        self._send_cmd_safe(f"freq {hz:.1f}")
        self._tx_user_changed()

    def _freq_step(self, up):
        """One wheel step over the TX frequencies."""
        self._set_uplink(self._ul_hz() + (50 if up else -50), snap=1)

    def _on_freq_slider(self, _val):
        if self._status_updating:
            return
        self._set_uplink(self.freq_mhz_var.get() * 1_000_000)

    def _bad_freq(self):
        self.freq_khz_var.set(self._fmt_khz(self.freq_mhz_var.get() * 1_000_000))
        self._update_freq_display()
        messagebox.showerror(tr("Invalid frequency"), tr("The frequency has to be a number in kHz."))

    def _send_freq_from_entry(self):
        try:
            self._set_uplink(float(self.freq_khz_var.get().replace(",", ".")) * 1000)
        except ValueError:
            self._bad_freq()

    def _send_dl_from_entry(self):
        try:
            self._set_uplink(float(self.dl_khz_var.get().replace(",", ".")) * 1000 - QO100_LO_HZ)
        except ValueError:
            self._bad_freq()

    # ---- TX frequency for the receiver (split / offset, marker in its waterfall) ----
    def tx_downlink_hz(self):
        """Downlink frequency the transmitter lands on (uplink + QO-100 LO)."""
        try:
            return float(self.freq_khz_var.get().replace(",", ".")) * 1000 + QO100_LO_HZ
        except (ValueError, AttributeError):
            return self.config.freq_hz + QO100_LO_HZ

    def set_tx_downlink_hz(self, dl_hz, send=True):
        """Set the TX by downlink frequency (exact Hz, no 100 Hz snapping)."""
        ul_hz = max(self.FREQ_MIN_HZ, min(self.FREQ_MAX_HZ, round(dl_hz - QO100_LO_HZ)))
        self.freq_khz_var.set(self._fmt_khz(ul_hz))
        self.freq_mhz_var.set(ul_hz / 1_000_000)
        self._update_freq_display()
        if send:
            self._send_cmd_safe(f"freq {ul_hz}")
        self._freq_t = time.monotonic()
        return ul_hz + QO100_LO_HZ

    def _start_cw(self): self._send_cmd_safe("cw")
    def _stop_cw(self):
        self._send_cmd_safe("stop")

    def _cw_toggle_tx(self):
        if not self.worker.is_connected():
            messagebox.showwarning(tr("Not connected"),
                                   tr("Connect to the P4 first."))
            return
        self._cw_tx_active = not self._cw_tx_active
        if self._cw_tx_active:
            # PC keyer may key the firmware: make sure it is in CW mode
            self._send_cmd_safe("mode cw")
            if not self.tx_enabled_var.get():
                self._set_tx_armed(True)
            self.cw_tx_btn.config(text=tr("● Keyer sends: on"))
        else:
            # Only release the key/carrier. The mode is a persistent user
            # setting now (OLED, flash, on-device keyer) — never flip it here.
            self._send_cmd_safe("stop")
            self.cw_tx_btn.config(text=tr("Keyer sends: off"))
            self._disarm_if_idle()

    def _send_all(self):
        self._send_cmd_safe(f"mode {self.mode_var.get()}")
        hz = max(self.FREQ_MIN_HZ, min(self.FREQ_MAX_HZ, self._ul_hz()))
        self._send_cmd_safe(f"freq {hz:.1f}")
        try:
            ppm = float(str(self.ppm_var.get()).replace(",", "."))
            if -100 <= ppm <= 100: self._send_cmd_safe(f"ppm {ppm}")
        except: pass
        self._send_cmd_safe(f"txpwr {int(self.txpwr_var.get())}")
        self._send_cmd_safe(f"enable bp   {'1' if self.en_bp_var.get()   else '0'}")
        self._send_cmd_safe(f"enable eq   {'1' if self.en_eq_var.get()   else '0'}")
        self._send_cmd_safe(f"enable comp {'1' if self.en_comp_var.get() else '0'}")
        self._send_cmd_safe(f"set bp_lo {self.bp_lo_var.get():.0f}")
        self._send_cmd_safe(f"set bp_hi {self.bp_hi_var.get():.0f}")
        self._send_cmd_safe(f"set bp_stages {int(self.bp_stages_var.get())}")
        self._send_cmd_safe(f"set eq_low_hz {self.eq_low_hz_var.get():.0f}")
        self._send_cmd_safe(f"set eq_low_db {self.eq_low_db_var.get():.1f}")
        self._send_cmd_safe(f"set eq_high_hz {self.eq_high_hz_var.get():.0f}")
        self._send_cmd_safe(f"set eq_high_db {self.eq_high_db_var.get():.1f}")
        self._send_cmd_safe(f"set comp_thr {self.comp_thr_var.get():.1f}")
        self._send_cmd_safe(f"set comp_ratio {self.comp_ratio_var.get():.1f}")
        self._send_cmd_safe(f"set comp_att {self.comp_att_var.get():.1f}")
        self._send_cmd_safe(f"set comp_rel {self.comp_rel_var.get():.0f}")
        self._send_cmd_safe(f"set comp_makeup {self.comp_makeup_var.get():.1f}")
        self._send_cmd_safe(f"set comp_knee {self.comp_knee_var.get():.1f}")
        self._send_cmd_safe(f"set comp_outlim {self.comp_outlim_var.get():.3f}")
        self._log(tr("All settings sent"), "info")

    @staticmethod
    def _classify_log(msg, tag):
        if tag != "recv":
            return tag
        if msg.startswith(("!S ", "!K ", "!M ", "!V ")):
            return "status"
        if msg.startswith("GPSDO:"):
            return "gpsdo"
        if msg.startswith("OK"):
            return "ok"
        if msg.startswith(("ERR", "[SERIAL ERROR]", "[STATUS PARSE")):
            return "error"
        if msg.startswith("WARN"):
            return "warn"
        return "recv"

    def _log_visible(self, entry):
        _, tag, msg = entry
        if tag == "status" and not self.log_show_status_var.get():
            return False
        if tag == "gpsdo" and not self.log_show_gpsdo_var.get():
            return False
        f = self.log_filter_var.get().strip().lower()
        return not f or f in msg.lower()

    def _log_insert(self, entry):
        ts, tag, msg = entry
        self.log_text.config(state="normal")
        if self.log_timestamps_var.get():
            stamp = time.strftime("%H:%M:%S", time.localtime(ts)) + f".{int((ts % 1) * 1000):03d} "
            self.log_text.insert("end", stamp, "ts")
        glyph = {"sent": "→ ", "info": "· "}.get(tag, "← ")
        self.log_text.insert("end", glyph + msg + "\n", tag)
        self.log_text.config(state="disabled")
        if self.log_autoscroll_var.get():
            self.log_text.see("end")

    def _rerender_log(self):
        self.log_text.config(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.config(state="disabled")
        for e in self._log_buf:
            if self._log_visible(e):
                self._log_insert(e)

    def _log(self, msg, tag="recv"):
        tag = self._classify_log(msg, tag)
        entry = (time.time(), tag, msg)
        self._log_buf.append(entry)
        if len(self._log_buf) > self._LOG_MAX:
            del self._log_buf[:1000]
            self._rerender_log()
        elif self._log_visible(entry):
            self._log_insert(entry)
        self.log_count_var.set(tr("{0} lines").format(len(self._log_buf)))

    def _clear_log(self):
        self._log_buf.clear()
        self._rerender_log()
        self.log_count_var.set(tr("0 lines"))

    def _save_log(self):
        path = filedialog.asksaveasfilename(
            title=tr("Save console"), parent=self.windows["console"],
            defaultextension=".log",
            initialfile=time.strftime("qo100tx_%Y%m%d_%H%M%S.log"),
            filetypes=[(tr("Log"), "*.log"), ("Text", "*.txt"), (tr("All files"), "*.*")])
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8") as fh:
                for ts, tag, msg in self._log_buf:
                    stamp = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(ts))
                    fh.write(f"{stamp}.{int((ts % 1) * 1000):03d} {tag:<6} {msg}\n")
            self._log(tr("Saved: {0} ({1} lines, unfiltered)").format(path, len(self._log_buf)), "info")
        except Exception as e:
            self._log(tr("[SAVE ERROR] {0}").format(e), "error")

    @staticmethod
    def _fll_log_path():
        return os.path.join(os.path.expanduser("~"), "qo100_gpsdo_log.csv")

    def _parse_fll(self, line, sig):
        """Software-GPSDO fields of the P4 GPSDO line."""
        import re
        m = re.search(r'fll=(\S+)\s+err=([-+]?[\d.]+)ppm\s+xtal=([\d.]+)Hz'
                      r'(?:\s+drift=([-+]?[\d.]+)Hz/s)?\s+avg=(\d+)s'
                      r'(?:\s+hold=(\d+)s/(\d+)s)?', line)
        if not m:
            return
        state, err, xtal = m.group(1), float(m.group(2)), float(m.group(3))
        r = re.search(r'ref=(\d+)MHz\s+osc=(\S+)', line)
        ref_hz = float(r.group(1)) * 1e6 if r else 25e6
        osc = r.group(2) if r else "xtal"
        drift = float(m.group(4) or 0.0)
        hz = err * 2400.4   # ppm -> Hz at the 2400.4 MHz uplink
        colors = {"lock": theme.ACCENT, "hold": theme.WARN, "track": theme.WARN, "wait": theme.FG_DIM, "free": theme.WARN}
        texts = {"lock": tr("LOCKED"), "track": tr("locking"), "wait": tr("waiting for 1 PPS"),
                 "free": tr("FREE-RUNNING (GPS discipline off)")}
        g = re.search(r'corr=(\d+)\s+bad=(\d+)\s+rej=(\d+)\s+pps=(\d)\s+d1=(-?[\d.]+)\s+jit=(-?[\d.]+)\.\.(-?[\d.]+)', line)
        if g:
            self.fll_diag_var.set(tr("corrections {0} · bad windows {1} · rejected PPS {2} · PPS jitter {3}..{4}").format(g.group(1), g.group(2), g.group(3), g.group(6), g.group(7)))
        c = re.search(r'cfg=(\d+)MHz\s+fb=(\w+)', line)
        if c:
            cfg, fb = int(c.group(1)), c.group(2)
            if time.time() - getattr(self, "_ref_pending", 0) > 3:
                self.ref_sel_var.set("TCXO" if cfg == 25 else "OCXO")
                self.ref_fb_var.set(fb != "off")
            act = "TCXO" if ref_hz == 25e6 else "OCXO"
            if fb == "active":
                self.ref_state_txt.set(tr("FALLBACK: OCXO failed, running on the TCXO"))
                self.ref_state_lbl.config(foreground=theme.ERR)
            else:
                self.ref_state_txt.set(tr("active: {0}").format(act))
                self.ref_state_lbl.config(foreground=theme.ACCENT)
        d = re.search(r'disc=(on|off)', line)
        if d:
            on = d.group(1) == "on"
            # follow the firmware, except right after a click (its answer is on the way)
            if time.time() - getattr(self, "_fll_disc_pending", 0) > 3:
                self.fll_disc_var.set(on)
            self.fll_disc_txt.set(tr("on") if on else tr("off, free-running"))
            self.fll_disc_lbl.config(foreground=theme.ACCENT if on else theme.WARN)
        if state == "lock" and osc == "warmup":
            text = tr("LOCKED, OCXO warming up (TX blocked)")
        elif state == "hold":
            text = tr("HOLDOVER {0} of {1} s (no PPS)").format(m.group(6), m.group(7))
        else:
            text = texts.get(state, state)
        self.fll_state_var.set(text)
        self.fll_state_lbl.config(foreground=colors.get(state, theme.FG_DIM))
        now = time.time()
        if state in ("lock", "hold", "track", "free") and xtal > 0:
            self.fll_err_var.set(tr("{0:+.4f} ppm ({1:+.0f} Hz at 2.4 GHz)").format(err, hz))
            self._fll_hist.append((now, err))
        while self._fll_hist and now - self._fll_hist[0][0] > 600:
            self._fll_hist.popleft()
        if self._fll_hist:
            mx = max(abs(e) for _, e in self._fll_hist)
            self.fll_max_var.set(f"{mx:.4f} ppm ({mx * 2400.4:.0f} Hz)")
        if xtal > 0:
            name = "OCXO" if osc != "xtal" else tr("TCXO/crystal")
            self.fll_xtal_var.set(f"{name} {xtal:.3f} Hz")
            self.fll_drift_var.set(tr("{0:+.4f} Hz/s ({1:+.2f} Hz/s at 2.4 GHz)").format(drift, drift / ref_hz * 2400400000.0))
        self.fll_avg_var.set(f"{m.group(5)} s")
        if m.group(7) and not self._fll_hold_synced:
            self._fll_hold_synced = True
            self.fll_hold_var.set(int(m.group(7)))
        if self.fll_log_var.get():
            try:
                path = self._fll_log_path()
                header = "time,state,err_ppm,err_hz_2g4,xtal_hz,drift_hz_s,avg_s,gps\n"
                if os.path.exists(path):
                    with open(path) as f:
                        if f.readline() != header:   # older column layout: keep it aside
                            os.replace(path, path + ".old")
                new = not os.path.exists(path)
                with open(path, "a") as f:
                    if new:
                        f.write(header)
                    f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')},{state},{err:.5f},{hz:.1f},"
                            f"{xtal:.3f},{drift:.4f},{m.group(5)},{sig}\n")
            except OSError:
                self.fll_log_var.set(False)

    @staticmethod
    def _tx_block_reason(line):
        """Why the firmware's gps_ready (TX release) is still false.

        Mirrors board.c: Si5351 ok, FLL locked on the PPS, OCXO warm,
        fix with >= 3 satellites and fresh NMEA. Returns None if all is met."""
        import re
        f = dict(re.findall(r'(\w+)=(\S+)', line))
        clk1, fll, osc = f.get("clk1", "ok"), f.get("fll", "lock"), f.get("osc", "warm")
        if clk1 == "fail":
            return tr("Si5351 not found")
        if clk1 != "ok":
            return tr("Si5351 not locked ({0}, check the 10 MHz reference)").format(clk1.upper())
        if f.get("sig") == "stale":
            return tr("no data from the GPS receiver")
        if f.get("fix") != "locked":
            return tr("no GPS fix")
        if int(f.get("sats", "0") or 0) < 3:
            return tr("too few satellites")
        if fll == "free":
            return tr("GPS discipline off")
        if fll == "wait":
            return tr("no 1 PPS pulse from the GPS")
        if fll == "track":
            return tr("locking on the PPS")
        if osc == "warmup":
            return tr("OCXO warming up (2 min)")
        return None

    def _parse_gpsdo_line(self, line):
        """Parse a GPSDO status line and update the GPS window."""
        import re
        m = re.search(
            r'sig=(\S+)\s+fix=(\S+)\s+sats=(\d+)\s+vis=(\d+)\s+clk1=(\S+)'
            r'(?:\s+utc=(\S+))?'
            r'(?:\s+loc=(\S+))?'
            r'(?:\s+alt=(-?\d+)m)?'
            r'(?:\s+lost=(\d))?',
            line)
        if not m:
            return
        sig  = m.group(1)
        fix  = m.group(2)
        sats = m.group(3)
        vis  = m.group(4)
        clk1 = m.group(5)
        utc  = m.group(6) or "--:--:--"
        loc  = m.group(7) or "------"
        alt  = (m.group(8) + " m") if m.group(8) else "--"
        lost = (m.group(9) == "1") or sig == "lost"

        if clk1 == "fail":
            self.gpsdo_sig_var.set(tr("Si5351 not found"))
            self.gpsdo_sig_label.config(foreground=theme.ERR)
        elif clk1 in ("lol", "los"):
            self.gpsdo_sig_var.set(tr("Si5351 not locked ({0})").format(clk1.upper()))
            self.gpsdo_sig_label.config(foreground=theme.ERR)
        elif lost:
            # Had a fix, lost it: the 24 MHz reference is free-wheeling on the
            # NEO-7M's own oscillator, so the TX frequency is drifting.
            self.gpsdo_sig_var.set(tr("LOST, reference drifts"))
            self.gpsdo_sig_label.config(foreground=theme.ERR)
        elif sig == "hold":
            self.gpsdo_sig_var.set(tr("gone, frequency is held"))
            self.gpsdo_sig_label.config(foreground=theme.WARN)
        elif sig == "stable":
            self.gpsdo_sig_var.set(tr("stable"))
            self.gpsdo_sig_label.config(foreground=theme.ACCENT)
        elif sig == "stale":
            self.gpsdo_sig_var.set(tr("no data from the receiver"))
            self.gpsdo_sig_label.config(foreground=theme.WARN)
        else:
            self.gpsdo_sig_var.set(tr("waiting for satellites"))
            self.gpsdo_sig_label.config(foreground=theme.WARN)

        if fix == "locked":
            self.gpsdo_fix_var.set(tr("valid"))
            self.gpsdo_fix_label.config(foreground=theme.ACCENT)
        else:
            self.gpsdo_fix_var.set(tr("no fix"))
            self.gpsdo_fix_label.config(foreground=theme.ERR if lost else theme.FG_DIM)

        why = self._tx_block_reason(line)
        if why != getattr(self, "_gps_block", None):
            self._gps_block = why
            self._update_txgate(None, None)
        self._update_txgate_gps_lost(lost)
        self._parse_fll(line, sig)

        self.gpsdo_sats_var.set(sats)
        self.gpsdo_vis_var.set(vis)
        self.gpsdo_clk1_var.set(clk1)
        self.gpsdo_utc_var.set(utc)
        self.gpsdo_loc_var.set(loc)
        self.gpsdo_alt_var.set(alt)

    def _poll_rx(self):
        processed = 0
        latest_status = None
        try:
            while processed < 20:
                line = self.rx_queue.get_nowait()
                processed += 1
                if line.startswith("!S "):
                    if "board=p4" in line and not self.is_p4:
                        self.is_p4 = True
                        self._set_p4_tabs(True)
                    latest_status = line  # keep only the newest status push
                    # Only buffered when enabled — otherwise the 2 s heartbeat
                    # would flush useful lines out of the console history.
                    if self.log_show_status_var.get():
                        self._log(line, "recv")
                elif line.startswith("!V "):
                    self._handle_carrier(line)
                    if self.log_show_status_var.get():
                        self._log(line, "recv")
                elif line.startswith("!K "):
                    self._handle_keyer_event(line)
                    if self.log_show_status_var.get():
                        self._log(line, "recv")
                elif line.startswith("!M "):
                    self._handle_mic_level(line)
                    if self.log_show_status_var.get():
                        self._log(line, "recv")
                elif line.startswith("CALQ:"):             # recording of the chip calibration: not logged
                    if self.p4cal is not None:
                        self.p4cal.handle_line(line)
                elif self.p4sys is not None and line.startswith(("SYS:", "SYST:", "SYSC:")):
                    self.p4sys.handle_line(line)       # polled every 2 s: not logged
                elif self.p4rx is not None and line.startswith("BL:"):
                    self.p4rx.handle_line(line)        # beacon lock, once a second: not logged
                else:
                    quiet = self.p4sys is not None and line.startswith("RX:") and self.p4sys.handle_line(line)
                    if not quiet:
                        self._log(line, "recv")
                    if self.p4rx is not None and line.startswith(("RX:", "NET ", "WARN: no network")):
                        self.p4rx.handle_line(line)
                    if line.startswith("[AUDIO]"):
                        self.pc_audio_state_var.set(line[8:].strip())
                    elif line.startswith("[AUDIO ERROR]"):
                        self.pc_audio_state_var.set(line[13:].strip())
                    if line.startswith("[SERIAL ERROR]") and not self.worker.is_connected():
                        self.status_var.set(tr("Connection lost"))
                        self._link_lost()
                    # the P4 is disarmed: the PC keyer does not transmit any more
                    if ("OK tx=OFF" in line or "TX disabled" in line) and getattr(self, "_cw_tx_active", False):
                        self._cw_tx_active = False
                        self.cw_tx_btn.config(text=tr("Keyer sends: off"))
                    if line.startswith("ERR: cwtext") or (getattr(self, "_cw_text", "") and line.startswith(
                            ("ERR: mode cw", "ERR: TX not armed", "ERR: unknown command", "ERR: text too long"))):
                        self._cw_text_end()
                    if getattr(self, "p4ft", None) is not None:
                        self.p4ft.handle_line(line)
                    if getattr(self, "p4cal", None) is not None:
                        self.p4cal.handle_line(line)
                    if getattr(self.p4rx, "own", None) is not None:
                        self.p4rx.own.handle_line(line)
                    if line.startswith("GPSDO:"):
                        self._parse_gpsdo_line(line)
                    elif "fw=" in line or ("FW" in line and "built" in line):
                        self._parse_fw_line(line)
                    elif line.startswith("  ") and "=" in line:
                        self._parse_cfg_line(line)
        except queue.Empty:
            pass
        except Exception as e:
            # A malformed line must not permanently stop the receive timer.
            self._log(f"[RX PARSE ERROR] {e}", "error")
        if latest_status is not None:
            try:
                self._handle_status_push(latest_status)
            except Exception as e:
                self._log(f"[STATUS PARSE ERROR] {e}", "error")
        delay = 10 if processed >= 20 else 50
        self.master.after(delay, self._poll_rx)


def main():
    root = tk.Tk()
    theme.apply(root)                  # dark: black / dark green, white text
    app = QO100ControlApp(root)

    def on_close():
        app.store_geometry()
        app._cw_stop()
        app.audio.close()
        if app.rxaudio is not None:
            app.rxaudio.close()
        app._disconnect()
        if getattr(app, "p4digi", None) is not None:
            app.p4digi.shutdown()      # remove the virtual sound cards again
        root.destroy()

    app.on_quit = on_close
    root.protocol("WM_DELETE_WINDOW", on_close)
    osdep.quit_with(root, on_close)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        on_close()
    if app.restart:
        os.execv(sys.executable, [sys.executable, *sys.argv])

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
