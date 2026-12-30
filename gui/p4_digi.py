"""WSJT-X (FT8 etc.) bridge for the P4 transceiver, PC side.

- Two virtual sound cards (PulseAudio/PipeWire null sinks):
    QO100-RX: the GUI plays the demodulated RX audio into it; WSJT-X input =
              "Monitor of QO100-RX".
    QO100-TX: WSJT-X output; the GUI reads its monitor and sends the audio to
              the P4 (8 kHz PCM, the same path as "PC audio") while PTT is on.
- A Hamlib "NET rigctl" server (default 127.0.0.1:4532), also without the bridge (menu Device) for logging and
  contest programs: frequency, split, mode, PTT, power, CW speed and CW text. WSJT-X sets the
  downlink frequency (RX dial), split/TX frequency and PTT. PTT on arms the
  transmitter; the firmware pauses the receiver itself (never TX and RX).
- The TX audio is shown here (level, audio spectrogram), so transmissions can
  be watched in the app.

Frequencies on the CAT link are QO-100 downlink Hz (e.g. 10489540000).
"""
import queue
import socket
import subprocess
import threading
import time
import tkinter as tk
from i18n import tr
import osdep
import theme
from tkinter import messagebox, ttk

import numpy as np

from gui_widgets import info_rows, load_cfg, update_cfg

RIG_PORT = 4532
SINK_RX, SINK_TX = "qo100_rx", "qo100_tx"
FS = 8000
FRAME = 160                      # samples per frame to the P4 (20 ms)

DUMP_STATE = (
    "1\n"                                            # protocol version
    "2\n"                                            # rig model (NET rigctl)
    "0\n"                                            # ITU region
    "100000.000000 30000000000.000000 0x1ff -1 -1 0x3 0x0\n"     # RX range
    "0 0 0 0 0 0 0\n"
    "100000.000000 30000000000.000000 0x1ff 1 20000 0x3 0x0\n"   # TX range
    "0 0 0 0 0 0 0\n"
    "0x1ff 1\n"
    "0 0\n"
    "0x1ff 2700\n"
    "0 0\n"
    "0\n0\n0\n0\n"                                   # max_rit, max_xit, max_ifshift, announces
    "\n\n"                                           # preamp, attenuator lists
    "0x202\n0x202\n0x40005008\n0x5008\n0x0\n0x0\n"     # get/set func (NB, NR), level (AF, RFPOWER, KEYSPD, STRENGTH), parm
    "vfo_ops=0x0\n"
    "ptt_type=0x1\n"                                 # RIG_PTT_RIG: PTT over CAT
    "targetable_vfo=0x0\n"
    "has_set_vfo=0x1\n"
    "has_get_vfo=0x1\n"
    "has_set_freq=0x1\n"
    "has_get_freq=0x1\n"
    "has_set_conf=0x0\n"
    "has_get_conf=0x0\n"
    "has_power2mW=0x0\n"
    "has_mW2power=0x0\n"
    "timeout=1000\n"
    "done\n")


# ---- virtual sound cards ----------------------------------------------------
def _pactl(*args):
    return subprocess.run(["pactl", *args], capture_output=True, text=True, timeout=5)


def ensure_sinks():
    """Create the two null sinks if missing. Returns the module ids we loaded."""
    have = _pactl("list", "short", "sinks").stdout
    loaded = []
    for name, desc in ((SINK_RX, "QO100-RX"), (SINK_TX, "QO100-TX")):
        if f"\t{name}\t" in have:
            continue
        r = _pactl("load-module", "module-null-sink", f"sink_name={name}",
                   f"sink_properties=device.description={desc}", "rate=48000", "channels=1")
        if r.returncode != 0:
            raise RuntimeError(f"pactl: {r.stderr.strip() or r.stdout.strip()}")
        loaded.append(r.stdout.strip())
    return loaded


def remove_sinks(module_ids):
    for m in module_ids:
        _pactl("unload-module", m)


# ---- the bridge ---------------------------------------------------------------
class CatServer:
    """TCP side of the rigctl protocol, only for programs on this PC. handler(line) -> reply."""

    def __init__(self, handler, on_event, on_close):
        self.handler, self.on_event, self.on_close = handler, on_event, on_close
        self.srv, self.clients, self.running = None, {}, False

    def start(self, port=RIG_PORT):
        if self.running:
            return
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            srv.bind(("127.0.0.1", port))                 # fails while another rigctld runs
            srv.listen(4)
        except OSError:
            srv.close()
            raise
        srv.settimeout(0.5)
        self.srv, self.running, self.port = srv, True, srv.getsockname()[1]
        threading.Thread(target=self._accept, args=(srv,), daemon=True).start()

    def stop(self):
        self.running = False
        for s in [self.srv, *self.clients]:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except (OSError, AttributeError):
                pass
            try:
                s.close()
            except (OSError, AttributeError):
                pass
        self.srv = None

    def client(self):
        return ", ".join(self.clients.values())

    def _accept(self, srv):
        while self.running and self.srv is srv:
            try:
                conn, addr = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            conn.settimeout(None)
            self.clients[conn] = f"{addr[0]}:{addr[1]}"
            self.on_event(tr("CAT connected: {0}").format(self.clients[conn]))
            threading.Thread(target=self._serve, args=(conn,), daemon=True).start()

    def _serve(self, conn):
        try:
            f = conn.makefile("rwb", buffering=0)
            while self.running:
                line = f.readline(512)
                if not line:
                    break
                text = line.decode(errors="replace").strip()
                # CW text may hold anything: never split it
                cmds = [text] if text.startswith(("b", "\\send_morse")) else [c.strip() for c in text.split(";")]
                cmds = [c for c in cmds if c]
                if any(c in ("q", "Q", "\\quit") for c in cmds):
                    break                                 # rigctld closes on quit
                for cmd in cmds:
                    try:
                        r = self.handler(cmd)
                    except (ValueError, IndexError):
                        r = "RPRT -1\n"                   # invalid parameter
                    except Exception:
                        r = "RPRT -6\n"                   # I/O error
                    f.write(r.encode())
        except OSError:
            pass
        finally:
            self.clients.pop(conn, None)
            conn.close()
            self.on_event(tr("CAT disconnected"))
            self.on_close(len(self.clients))


class DigiBridge:
    """Audio both ways plus the rigctl server. Calls into the Tk app go through
    app.after (call_tk); everything else runs in its own threads."""

    def __init__(self, app, rxtab):
        self.app, self.rxtab = app, rxtab
        self.running = False
        self.ptt = False
        self.split = False
        self.mode = "USB"
        self.modules = []
        self.mac = None                              # macOS: the opened BlackHole devices
        self.rx_q = queue.Queue(maxsize=200)
        self.tx_level = 0.0
        self.tx_peak = 0.0
        self.tx_spec = queue.Queue(maxsize=50)       # audio spectra for the monitor
        self.events = queue.Queue()
        self._threads = []
        self._procs = []
        self.cat_always = False                      # CAT server without the bridge (menu)
        self.cat = CatServer(self.handle, self.events.put, lambda n: None if n else self._set_ptt(False))   # never leave TX on

    # -- life cycle --
    def start(self, port=RIG_PORT):
        if self.running:
            return
        self._set_ptt(False)
        self.cat.start(port)                         # first: fails while another rigctld runs
        try:
            self._open_cards()
        except Exception:
            if not self.cat_always:
                self.cat.stop()
            raise
        self.mode = "USB"
        self.running = True
        for target, arg in zip((self._rx_writer, self._tx_reader), self._procs):
            th = threading.Thread(target=target, args=(arg,), daemon=True)
            th.start()
            self._threads.append(th)
        if getattr(self.app, "rxaudio", None) is not None:
            self.app.rxaudio.taps.append(self._rx_tap)
        self.events.put(tr("Bridge running: sound cards {0} / {1}, rigctl 127.0.0.1:{2}").format(
            *((osdep.MAC_RX, osdep.MAC_TX) if osdep.MAC else ("QO100-RX", "QO100-TX")), port))

    def _open_cards(self):
        """The two virtual sound cards, as objects with stdin (receiver -> WSJT-X) and stdout (WSJT-X -> transmitter)."""
        if osdep.MAC:
            try:
                self.mac = osdep.MacCards()
            except LookupError as e:
                raise RuntimeError(tr("sound card “{0}” not found, see “Setting up WSJT-X”").format(e.args[0]))
            self._procs = list(self.mac.cards)
            return
        self.modules = ensure_sinks()
        pa = subprocess.Popen(["pacat", "--playback", f"--device={SINK_RX}", "--rate=8000", "--channels=1",
                               "--format=s16le", "--latency-msec=60", "--stream-name=QO100 RX"],
                              stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        rec = subprocess.Popen(["parec", f"--device={SINK_TX}.monitor", "--rate=8000", "--channels=1",
                                "--format=s16le", "--latency-msec=20", "--stream-name=QO100 TX"],
                               stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        self._procs = [pa, rec]

    def stop(self):
        if not self.running:
            return
        self._set_ptt(False)
        self.running = False
        if getattr(self.app, "rxaudio", None) is not None and self._rx_tap in self.app.rxaudio.taps:
            self.app.rxaudio.taps.remove(self._rx_tap)
        for p in self._procs:
            try:
                p.terminate()
            except Exception:
                pass
        if not self.cat_always:
            self.cat.stop()
        for th in self._threads:
            th.join(timeout=1.5)
        self._threads, self._procs = [], []
        if self.mac is not None:
            self.mac.close()
            self.mac = None
        remove_sinks(self.modules)
        self.modules = []
        self.events.put(tr("Bridge stopped"))

    # -- RX audio: GUI -> QO100-RX --
    def _rx_tap(self, data):
        try:
            self.rx_q.put_nowait(data)
        except queue.Full:
            pass

    def _rx_writer(self, proc):
        while self.running:
            try:
                data = self.rx_q.get(timeout=0.3)
            except queue.Empty:
                continue
            if self.ptt and self.app.txdev_var.get() != "sx":
                continue                                  # LR2021: nothing received while sending
            try:
                proc.stdin.write(data)
                proc.stdin.flush()
            except Exception:
                break

    # -- TX audio: QO100-TX -> P4 --
    def _tx_reader(self, proc):
        n = FRAME * 2
        spec_buf = np.zeros(0, np.float32)
        while self.running:
            data = proc.stdout.read(n)
            if not data or len(data) < n:
                break
            a = np.frombuffer(data, dtype="<i2").astype(np.float32) / 32768
            self.tx_level = 0.8 * self.tx_level + 0.2 * float(np.sqrt(np.mean(a * a)))
            self.tx_peak = max(self.tx_peak * 0.95, float(np.max(np.abs(a))))
            if not self.ptt:
                continue
            try:
                self.app.worker.send_audio_frame(data)
            except Exception as e:
                self.events.put(tr("TX audio: {0}").format(e))
            spec_buf = np.concatenate((spec_buf, a))
            if len(spec_buf) >= 1024:
                s = np.abs(np.fft.rfft(spec_buf[:1024] * np.hanning(1024))) + 1e-9
                spec_buf = spec_buf[1024:]
                try:
                    self.tx_spec.put_nowait(20 * np.log10(s[:385]))     # 0..3000 Hz
                except queue.Full:
                    pass

    # -- PTT and frequencies (into the Tk thread) --
    def call_tk(self, fn, *args):
        if threading.current_thread() is threading.main_thread():
            return fn(*args)
        done = threading.Event()
        box = {}

        def run():
            try:
                box["r"] = fn(*args)
            except Exception as e:
                box["e"] = e
            done.set()
        self.app.after(0, run)
        done.wait(2.0)
        if "e" in box:
            raise box["e"]
        return box.get("r")

    def _set_ptt(self, on):
        if on == self.ptt:
            return
        self.ptt = on

        def tk_side():
            app = self.app
            if not self.running:                     # CAT only: PTT as the button does it
                return app.cat_ptt(on)
            if on:
                for c in ("mode usb", "src pc", "tx 1"):
                    app._send_cmd_safe(c)
                if hasattr(app, "tx_enabled_var"):
                    app.tx_enabled_var.set(True)
                    app._update_tx_button()
                if hasattr(app, "ptt_on_var"):
                    app.ptt_on_var.set(True)
                    app._update_ptt_button()
            else:
                app._send_cmd_safe("tx 0")
                if hasattr(app, "tx_enabled_var"):
                    app.tx_enabled_var.set(False)
                    app._update_tx_button()
                if hasattr(app, "ptt_on_var"):
                    app.ptt_on_var.set(False)
                    app._update_ptt_button()
        if self.call_tk(tk_side) is False:
            self.ptt = False
            return False
        self.events.put(tr("PTT ON (CAT)") if on else tr("PTT OFF"))
        return True

    def _rx_freq(self):
        return self.call_tk(lambda: self.rxtab._rx_dl()) or 0.0

    def _set_rx_freq(self, hz):
        def f():
            self.rxtab.dl_khz.set(f"{hz / 1000:.3f}")
            self.rxtab.retune(follow=False)
        self.call_tk(f)

    def _tx_freq(self):
        return self.call_tk(lambda: self.rxtab._tx_dl()) or 0.0

    def _set_tx_freq(self, hz):
        def f():
            self.rxtab.tx_mode.set("split")
            self.rxtab._push_tx(hz)
        self.call_tk(f)

    def _set_split(self, on):
        self.split = on

        def f():
            if on:
                self.rxtab.tx_mode.set("split")
            else:
                self.rxtab.tx_mode.set("coupled")
                self.rxtab.tx_to_rx()
        self.call_tk(f)

    CAT_MODE = {"USB": "USB", "LSB": "LSB", "CW": "CW", "DIG": "PKTUSB"}

    def _mode(self):
        """With the bridge WSJT-X gets back what it asked for; else the mode of the receiver."""
        return self.mode if self.running else self.CAT_MODE.get(self.call_tk(self.rxtab.mode.get), "USB")

    def _set_mode(self, m):
        self.mode = m
        if self.running:
            return                                   # the bridge keeps DIG / USB

        def f():
            r = {"PKTUSB": "DIG", "CWR": "CW"}.get(m, m)
            if self.rxtab.mode.get() != r:
                self.rxtab.mode.set(r)
                self.rxtab._apply_mode()
            tx = "cw" if r == "CW" else "usb"
            if self.app.mode_var.get() != tx:
                self.app.mode_var.set(tx)
                self.app._on_mode_change()
        self.call_tk(f)

    # -- rigctl server --
    def handle(self, cmd):
        """One rigctl command -> reply text (Hamlib NET rigctl protocol)."""
        ok = "RPRT 0\n"
        p = cmd.split()
        c, a = p[0], p[1:]
        if c in ("\\dump_state", "dump_state"):
            return DUMP_STATE
        if c in ("\\chk_vfo", "chk_vfo"):
            return "0\n"
        if c in ("\\get_powerstat",):
            return "1\n"
        if c in ("\\get_lock_mode",):
            return "0\n"
        if c == "f":
            return f"{self._rx_freq():.0f}\n"
        if c == "F" and a:
            self._set_rx_freq(float(a[-1]))
            return ok
        if c == "m":
            return f"{self._mode()}\n{500 if self._mode() == 'CW' else 2700}\n"
        if c == "M" and a:
            if a[0] not in ("USB", "LSB", "PKTUSB", "CW", "CWR"):
                return "RPRT -1\n"
            self._set_mode(a[0])
            return ok
        if c in ("l", "\\get_level") and a:
            r = self.call_tk(self.app.cat_get_level, a[0])
            return "RPRT -11\n" if r is None else f"{r}\n"
        if c in ("L", "\\set_level") and len(a) > 1:
            return ok if self.call_tk(self.app.cat_set_level, a[0], float(a[1])) else "RPRT -11\n"
        if c in ("u", "\\get_func", "U", "\\set_func") and a and a[0] in ("NB", "NR"):
            var = self.rxtab.nb_var if a[0] == "NB" else self.rxtab.nr_var
            if c in ("u", "\\get_func"):
                return f"{int(self.call_tk(var.get))}\n"
            self.call_tk(lambda: (var.set(a[1] == "1"), self.rxtab._apply_dsp()))
            return ok
        if c.startswith("b") or c == "\\send_morse":       # "bTEXT" or "b TEXT"
            text = cmd[len("\\send_morse"):] if c == "\\send_morse" else cmd[1:]
            return ok if self.call_tk(self.app.cat_morse, text.strip()) else "RPRT -9\n"
        if c == "\\stop_morse":
            self.call_tk(self.app._abort_cw_text)
            return ok
        if c in ("_", "\\get_info"):
            return "QO-100 Transceiver ESP32-P4\n"
        if c == "t":
            return f"{1 if self.ptt else 0}\n"
        if c == "T" and a:
            return ok if self._set_ptt(a[-1] not in ("0",)) is not False else "RPRT -9\n"     # rejected
        if c == "v":
            return "VFOA\n"
        if c == "V":
            return ok
        if c == "s":
            return f"{1 if self.split else 0}\nVFOB\n"
        if c == "S" and a:
            self._set_split(a[0] == "1")
            return ok
        if c == "i":
            return f"{self._tx_freq():.0f}\n"
        if c == "I" and a:
            self._set_tx_freq(float(a[-1]))
            return ok
        if c == "x":
            return f"{self._mode()}\n2700\n"
        if c == "X":
            return ok
        if c in ("q", "Q"):
            return ""
        return "RPRT -11\n"                              # not implemented


# ---- window ----------------------------------------------------------------------
class DigiTab:
    HELP = (
        tr("WSJT-X, File → Settings:\n\nRadio: rig “Hamlib NET rigctl”, network server 127.0.0.1:4532, PTT method "
           "“CAT”, mode “None” or “USB”, split “Rig” or “Fake It”.\n\nAudio: input “Monitor of QO100-RX”, output "
           "“QO100-TX”. Set the level so that about 30–60 % is shown here.\n\nFrequency: downlink, e.g. 10489.540 MHz "
           "(FT8). Leave the beacon lock on, then it is exact.\n\nStarting the bridge tunes the receiver to the FT8 "
           "frequency in DIG (linear gain, no limiter, NR/NB off) and switches band-pass, equalizer and compressor "
           "of the transmitter off; stopping it restores them. When transmitting through the LR2021 the receiver "
           "pauses and comes back after the hold time."))

    def __init__(self, app, tab, rxtab):
        self.app = app
        self.bridge = DigiBridge(app, rxtab)
        self.tab = tab
        top = ttk.Frame(tab)
        top.pack(fill="x")
        self.btn = ttk.Button(top, text=tr("▶ Start bridge"), command=self.toggle)
        self.btn.pack(side="left")
        ttk.Button(top, text=tr("Setting up WSJT-X …"), command=self.show_help).pack(side="right")
        self.state = tk.StringVar(value=tr("off"))
        ttk.Label(tab, textvariable=self.state, foreground=theme.FG_DIM).pack(anchor="w", pady=(8, 0))
        info = ttk.LabelFrame(tab, text=tr("State"), padding=10)
        info.pack(fill="x", pady=10)
        info.columnconfigure(2, weight=1)
        self.v = {k: tk.StringVar(value="–") for k in ("cat", "ptt", "rx", "tx", "lvl")}
        info_rows(info, (("CAT", self.v["cat"]), ("PTT", self.v["ptt"]), ("RX (Downlink)", self.v["rx"]),
                         ("TX (Downlink)", self.v["tx"]), (tr("TX audio"), self.v["lvl"])))
        self.meter = ttk.Progressbar(info, length=260, maximum=100)
        self.meter.grid(row=4, column=2, padx=(16, 0), sticky="ew")
        ttk.Label(tab, text=tr("Transmitted audio, 0–3 kHz (only runs during PTT)"),
                  foreground=theme.FG_DIM).pack(anchor="w")
        self.W, self.H = 770, 120
        self.canvas = tk.Canvas(tab, width=self.W, height=self.H, bg="black", highlightthickness=0)
        self.canvas.pack(anchor="w", pady=(4, 0))
        self.img = tk.PhotoImage(master=tab, width=self.W, height=self.H)
        self.canvas.create_image(0, 0, image=self.img, anchor="nw")
        self.rows = np.zeros((self.H, self.W, 3), np.uint8)
        self._tick()

    def toggle(self):
        b = self.bridge
        rx = b.rxtab
        if b.running:
            b.stop()
            self.btn.config(text=tr("▶ Start bridge"))
            if getattr(self, "_prev_mode", None) and rx.mode.get() == "DIG":
                rx.mode.set(self._prev_mode)            # back to the mode before
                rx._apply_mode()
            self.sync_dsp()
            return
        try:
            b.start()
        except Exception as e:
            b.stop()
            self.state.set(tr("Error: {0}").format(e))
            b.running = False
            return
        self.btn.config(text=tr("■ Stop bridge"))
        self._prev_mode = rx.mode.get()
        # as the FT8/FT4 window does it: digital frequency, DIG (linear audio), wide filter, TX on the same dial, receiver on
        ft = getattr(self.app, "p4ft", None)
        if ft is not None:
            ft._ensure_qrg()
        if rx.mode.get() != "DIG":
            rx.mode.set("DIG")
            rx._apply_mode()
        rx.tx_mode.set("coupled")
        rx.tx_to_rx()
        if not rx.active and self.app.worker.is_connected():
            rx.toggle()
        self.sync_dsp()

    def _dsp(self):
        a = self.app
        return (("bp", a.en_bp_var), ("eq", a.en_eq_var), ("comp", a.en_comp_var))

    def sync_dsp(self):
        """Band-pass, equalizer and compressor of the transmitter: off while the bridge runs, afterwards as before. What was on
        is kept in the settings file, so a crash or a lost link in between does not leave them off (the P4 stores them)."""
        if not self.app.worker.is_connected():
            return
        kept = load_cfg().get("digi_dsp")
        if self.bridge.running:
            if not isinstance(kept, dict):
                update_cfg(digi_dsp={k: bool(v.get()) for k, v in self._dsp()})
            want = {k: False for k, _v in self._dsp()}
        elif isinstance(kept, dict):
            want = kept
            update_cfg(digi_dsp=None)
        else:
            return
        for k, v in self._dsp():
            if k in want and bool(v.get()) != bool(want[k]):
                v.set(bool(want[k]))
                self.app._send_enable(k, want[k])

    def show_help(self):
        help_ = self.HELP
        if osdep.MAC:
            help_ += "\n\n" + tr(
                "macOS: the bridge needs the free virtual sound cards “BlackHole 2ch” and “BlackHole 16ch” (existential.audio, or: brew "
                "install blackhole-2ch blackhole-16ch). In WSJT-X choose “BlackHole 2ch” as input and “BlackHole 16ch” as output.")
        messagebox.showinfo(tr("Setting up WSJT-X"), help_, parent=self.tab)

    def shutdown(self):
        self.bridge.stop()
        self.bridge.cat.stop()

    def set_cat(self, on):
        """CAT server also without the bridge. Returns an error text or None."""
        b = self.bridge
        b.cat_always = on
        try:
            if on:
                b.cat.start()
            elif not b.running:
                b.cat.stop()
        except OSError as e:
            b.cat_always = False
            return str(e)
        return None

    def _tick(self):
        try:
            self._tick_work()
        finally:
            self.tab.after(100, self._tick)

    def _tick_work(self):
        b = self.bridge
        while not b.events.empty():
            self.state.set(b.events.get_nowait())
        if b.running:
            self.v["cat"].set(b.cat.client() or tr("waiting for WSJT-X"))
            self.v["ptt"].set(tr("ON AIR") if b.ptt else tr("off"))
            try:
                rx, tx = self.bridge.rxtab._rx_dl(), self.bridge.rxtab._tx_dl()
                self.v["rx"].set(f"{rx / 1e3:.3f} kHz" if rx else "–")
                self.v["tx"].set(f"{tx / 1e3:.3f} kHz" if tx else "–")
            except Exception:
                pass
            db = 20 * np.log10(b.tx_level + 1e-9)
            self.v["lvl"].set(tr("{0:.0f} dBFS (peak {1:.0f})").format(db, 20 * np.log10(b.tx_peak + 1e-09)))
            self.meter["value"] = max(0, min(100, (db + 60) / 60 * 100))
        new = []
        while not b.tx_spec.empty():
            new.append(b.tx_spec.get_nowait())
        if new:
            for s in new:
                v = np.clip((s - s.max() + 60) / 60, 0, 1)
                row = np.interp(np.linspace(0, len(v) - 1, self.W), np.arange(len(v)), v)
                rgb = np.stack((row * 255, row * 220, 60 + row * 60), axis=1).astype(np.uint8)
                self.rows = np.roll(self.rows, 1, axis=0)
                self.rows[0] = rgb
            hdr = f"P6 {self.W} {self.H} 255\n".encode()
            self.img.configure(data=hdr + self.rows.tobytes(), format="PPM")
