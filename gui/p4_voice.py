"""Voice memories (CQ call and the like): record from the chosen PC input, send as PC audio, repeat with pauses."""
import os
import threading
import time
import tkinter as tk
import wave
from tkinter import ttk

from i18n import tr
import theme
from gui_widgets import tip

FOLDER = os.path.expanduser("~/.qo100_voice")
SLOTS = 4
MAX_S = 30                            # longest recording
MAX_REPEAT = 10                       # a call never repeats longer than this by itself


class _Collector:
    """Takes the place of the link while recording: SerialAudioCapture hands its frames here."""
    def __init__(self):
        self.data = bytearray()
        self.full = threading.Event()

    def send_audio_frame(self, pcm):
        self.data += pcm
        if len(self.data) >= MAX_S * 16000:
            self.full.set()
            raise RuntimeError(tr("ended after {0} s").format(MAX_S))


def load(path):
    with wave.open(path, "rb") as w:
        if (w.getnchannels(), w.getsampwidth(), w.getframerate()) != (1, 2, 8000):
            raise ValueError(tr("the WAV has to be mono, 16 bit, 8 kHz"))
        return w.readframes(w.getnframes())


def save(path, pcm):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with wave.open(tmp, "wb") as w:
        w.setparams((1, 2, 8000, 0, "NONE", ""))
        w.writeframes(pcm)
    os.replace(tmp, path)


class VoiceSender:
    """Sends a recording at real-time pace; between the repeats no audio flows, so the P4 stops its carrier."""
    LEAD = 0.1

    def __init__(self, worker):
        self.worker = worker
        self.thread, self.stop_evt = None, threading.Event()
        self.state, self.error = "", ""

    def running(self):
        return bool(self.thread and self.thread.is_alive())

    def start(self, pcm, repeat, pause):
        self.stop()
        self.stop_evt = threading.Event()
        self.error = ""
        self.thread = threading.Thread(target=self._run, args=(pcm, max(1, min(MAX_REPEAT, repeat)), pause, self.stop_evt),
                                       daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_evt.set()
        if self.thread and self.thread.is_alive() and self.thread is not threading.current_thread():
            self.thread.join(timeout=1.0)

    def _run(self, pcm, repeat, pause, stop):
        pcm = bytes(1600) + pcm + bytes(1600)              # 0.1 s silence around it
        try:
            for n in range(repeat):
                self.state = tr("sending {0}/{1}").format(n + 1, repeat) if repeat > 1 else "sendet"
                t0 = time.monotonic()
                for i in range(0, len(pcm), 320):
                    d = t0 + i / 16000 - self.LEAD - time.monotonic()
                    if stop.wait(max(0, d)):
                        return
                    self.worker.send_audio_frame(pcm[i:i + 320])
                if stop.wait(max(0, t0 + len(pcm) / 16000 - time.monotonic())):
                    return
                if n + 1 < repeat:
                    self.state = tr("listening for {0:g} s").format(pause)
                    if stop.wait(pause):
                        return
        except Exception as e:
            self.error = str(e)
        finally:
            self.state = ""


class VoiceTab:
    def __init__(self, app, tab):
        self.app, self.tab = app, tab
        self.sender = VoiceSender(app.worker)
        self.rec = self.rec_slot = self.col = None
        self.armed = False
        self.names = [tk.StringVar(value=t) for t in app.view_cfg.get("voice", [tr("CQ call"), "", "", ""])[:SLOTS]]
        self.names += [tk.StringVar() for _ in range(SLOTS - len(self.names))]
        self.info = [tk.StringVar() for _ in range(SLOTS)]
        self.repeat, self.pause = tk.IntVar(value=1), tk.DoubleVar(value=6)
        self.state = tk.StringVar()
        f = ttk.LabelFrame(tab, text=tr("Recordings"), padding=10)
        f.pack(fill="x")
        self.play_btn, self.rec_btn = [], []
        for i in range(SLOTS):
            ttk.Label(f, text=str(i + 1)).grid(row=i, column=0, padx=(0, 8))
            e = ttk.Entry(f, textvariable=self.names[i], width=22)
            e.grid(row=i, column=1, pady=3)
            e.bind("<FocusOut>", lambda _e: self._store_names())
            ttk.Label(f, textvariable=self.info[i], width=8, anchor="e").grid(row=i, column=2, padx=8)
            b = ttk.Button(f, text=tr("▶ Send"), width=11, command=lambda i=i: self.play(i))
            b.grid(row=i, column=3)
            self.play_btn.append(b)
            b = ttk.Button(f, text=tr("● Record"), width=13, command=lambda i=i: self.record(i))
            b.grid(row=i, column=4, padx=(6, 0))
            self.rec_btn.append(b)
        tip(self.rec_btn[0], tr("Records from the PC input (Settings, TX audio), at most {0} s. Nothing is "
                                "transmitted while recording.").format(MAX_S))
        r = ttk.Frame(tab)
        r.pack(fill="x", pady=(12, 0))
        ttk.Label(r, text=tr("Repeat")).pack(side="left")
        ttk.Spinbox(r, from_=1, to=MAX_REPEAT, width=4, textvariable=self.repeat).pack(side="left", padx=6)
        ttk.Label(r, text=tr("times, pause to listen")).pack(side="left")
        ttk.Spinbox(r, from_=2, to=60, width=4, textvariable=self.pause).pack(side="left", padx=6)
        ttk.Label(r, text="s").pack(side="left")
        ttk.Button(r, text=tr("■ Stop"), command=self.stop).pack(side="right")
        ttk.Label(tab, textvariable=self.state).pack(anchor="w", pady=(10, 0))
        self._refresh()

    def _path(self, i):
        return os.path.join(FOLDER, f"{i + 1}.wav")

    def _store_names(self):
        self.app.view_cfg["voice"] = [v.get() for v in self.names]
        self.app.save_view()

    def _refresh(self):
        for i in range(SLOTS):
            try:
                n = len(load(self._path(i))) / 16000
                self.info[i].set(f"{n:.1f} s")
                self.play_btn[i].state(["!disabled"])
            except Exception:
                self.info[i].set("leer")
                self.play_btn[i].state(["disabled"])

    def running(self):
        return self.sender.running()

    def play(self, i):
        a = self.app
        if self.rec is not None or self.running():
            return
        if not a.is_p4 or not a.worker.is_connected():
            self.state.set(tr("Connect to the P4 first"))
            return
        if a._rf or a.ptt_on_var.get() or a.tune_var.get() or a.ftx.running():
            self.state.set(tr("End the running transmission first"))
            return
        if not a._tx_ready():
            return
        try:
            pcm = load(self._path(i))
            if a.alc_var.get():
                from p4_alc import SpeechLevel
                pcm = SpeechLevel(a.tx_eq()).whole(pcm)
            rep, pause = int(self.repeat.get()), float(self.pause.get())
        except Exception as e:
            self.state.set(tr("Error: {0}").format(e))
            return
        a._stop_pc_audio()
        a._send_cmd_safe("src pc")                         # disarms when the source changes: before tx 1
        if a.mode_var.get() != "usb":
            a._send_cmd_safe("mode usb")
        self.armed = True
        a._set_tx_armed(True)
        self.sender.worker = a.worker
        self.sender.start(pcm, rep, max(2, pause))
        self._watch()

    def _watch(self):
        if self.running():
            self.state.set(tr("Memory {0}").format(self.sender.state) if self.sender.state else "")
            self.tab.after(100, self._watch)
            return
        self.state.set(tr("Aborted: {0}").format(self.sender.error) if self.sender.error else "")
        if self.armed:
            self.armed = False
            self.tab.after(600, self.app._disarm_if_idle)  # the P4 still has buffered audio

    def stop(self):
        self.sender.stop()
        if self.rec is not None:
            self.rec.stop()

    def record(self, i):
        if self.rec is not None:
            self.rec.stop()                                # ends _rec_watch
            return
        if self.running():
            return
        a = self.app
        dev = a.pc_input_device()
        if dev is None:
            self.state.set(tr("No PC input chosen (Settings, TX audio)"))
            return
        a._stop_pc_audio()
        self.col, self.rec_slot = _Collector(), i
        import queue
        self.rec = a.capture_class(self.col, queue.Queue())
        self.rec.start(dev)
        self.rec_btn[i].config(text=tr("■ Done"))
        self._rec_watch()

    def _rec_watch(self):
        if self.rec.thread.is_alive():
            self.state.set(tr("recording {0:.1f} s").format(len(self.col.data) / 16000))
            self.tab.after(100, self._rec_watch)
            return
        i, pcm = self.rec_slot, bytes(self.col.data[:MAX_S * 16000])
        self.rec = None
        self.rec_btn[i].config(text=tr("● Record"))
        if len(pcm) < 8000:
            self.state.set(tr("recording too short, nothing stored"))
            return
        try:
            save(self._path(i), pcm)
            self.state.set(tr("recording {0} stored").format(i + 1))
        except OSError as e:
            self.state.set(tr("Not stored: {0}").format(e.strerror))
        self._refresh()
