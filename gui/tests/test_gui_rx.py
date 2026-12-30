"""Headless tests of the actual GUI serial worker and RX callbacks."""
import os
os.environ.setdefault("QO100_LANG", "de")             # one language for the whole test run
import importlib.util
from pathlib import Path
import queue
import sys
import threading
import types
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("qo100_gui_test", ROOT / "gui.py")
gui = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = gui
spec.loader.exec_module(gui)


class Var:
    def __init__(self, value=None):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


class FakeThread:
    def __init__(self, target=None, args=(), daemon=True):
        self.target, self.args, self.alive = target, args, False

    def start(self):
        self.alive = True

    def is_alive(self):
        return self.alive


class Port:
    def __init__(self, read=None):
        self.is_open = True
        self.read_action = read

    def read(self, count):
        if self.read_action:
            return self.read_action()
        raise OSError("USB re-enumerated")

    def close(self):
        self.is_open = False


class Worker:
    def __init__(self):
        self.connected, self.lines = True, []

    def is_connected(self):
        return self.connected

    def send_line(self, line):
        self.lines.append(line)


class Master:
    def __init__(self):
        self.timers = []

    def after(self, delay, callback):
        self.timers.append((delay, callback))

    def focus_get(self):
        return None


def make_view():
    view = types.SimpleNamespace(worker=Worker(), master=Master(), rx_queue=queue.Queue(), log=[],
                                 p4sys=None, p4rx=None, is_p4=False,   # P4 system/RX panels not built here
                                 lost=[])
    for field in ["fw_version_var", "status_var", "log_show_status_var"]:
        setattr(view, field, Var())
    view.log_show_status_var.set(False)
    view._log = lambda line, tag="recv": view.log.append((line, tag))
    view._handle_status_push = lambda line: None
    view._handle_mic_level = lambda line: None
    view._link_lost = lambda: view.lost.append(True)
    for name in ["_parse_fw_line", "_poll_rx"]:
        setattr(view, name, types.MethodType(getattr(gui.QO100ControlApp, name), view))
    return view


def status():
    return "!M pk=0.1 env=0.02 thr=0.05 gate=1 nf=0.004 min=0.02"


class SerialTests(unittest.TestCase):
    def active_worker(self, port):
        worker = gui.SerialWorker(queue.Queue())
        worker.ser = port
        worker.thread = FakeThread()
        worker.thread.start()
        return worker

    def test_current_reader_error_disconnects_and_closes(self):
        port = Port()
        worker = self.active_worker(port)
        stop = worker.stop_evt
        self.assertTrue(worker.is_connected())
        worker._rx_loop(port, stop)
        self.assertFalse(worker.is_connected())
        self.assertFalse(port.is_open)
        self.assertTrue(stop.is_set())
        self.assertIn("[SERIAL ERROR] USB re-enumerated", worker.rx_queue.get_nowait())

    def test_p4_audio_frame_has_fixed_length_header(self):
        port = Port()
        writes = []
        port.write = writes.append
        worker = self.active_worker(port)
        worker.send_audio_frame(b"\x01\x00\xfe\xff")
        self.assertEqual(writes, [b"\xff\xa6\x02\x01\x00\xfe\xff"])
        with self.assertRaises(ValueError):
            worker.send_audio_frame(b"\x01")

    def test_old_reader_error_does_not_clear_new_connection(self):
        old, new = Port(), Port()
        worker = self.active_worker(new)
        stop = worker.stop_evt
        worker._rx_loop(old, threading.Event())
        self.assertIs(worker.ser, new)
        self.assertIs(worker.stop_evt, stop)
        self.assertTrue(worker.is_connected())
        self.assertTrue(new.is_open)
        self.assertTrue(worker.rx_queue.empty())

    def test_reconnect_uses_distinct_stop_event(self):
        ports = [Port(), Port()]
        worker = gui.SerialWorker(queue.Queue())
        with patch.object(gui, "HAS_SERIAL", True), \
             patch.object(gui, "serial", types.SimpleNamespace(Serial=lambda **kwargs: ports.pop(0))), \
             patch.object(gui.threading, "Thread", FakeThread):
            worker.connect("COM1")
            old_thread, old_stop = worker.thread, worker.stop_evt
            worker.disconnect()
            worker.connect("COM2")
            current = worker.ser
            self.assertIsNot(worker.stop_evt, old_stop)
            self.assertTrue(old_stop.is_set())
            old_thread.target(*old_thread.args)
            self.assertIs(worker.ser, current)
            self.assertTrue(worker.is_connected())
            self.assertTrue(current.is_open)

    def test_old_reader_discards_late_bytes(self):
        new = Port()
        worker = self.active_worker(new)
        old = Port(read=lambda: b"old firmware response\n")
        worker._rx_loop(old, threading.Event())
        self.assertTrue(worker.rx_queue.empty())
        self.assertIs(worker.ser, new)
        self.assertTrue(new.is_open)


class GuiTests(unittest.TestCase):
    def test_version_old_and_git_formats(self):
        cases = [
            ("FW: 2.3.0-rx built Nov 11 2026 22:09:09", "FW 2.3.0-rx"),
            ("  fw=2.3.0-rx  built=Nov 11 2026 22:09:09", "FW 2.3.0-rx"),
            ("SX1280_SDR control ready. FW 2.3.1-rx git=abc123 built Nov 12 2026 08:19:00. Type 'help'.", "git=abc123"),
            ("FW: 2.3.1-rx git=abc123-dirty built Nov 12 2026 08:19:00", "git=abc123-dirty"),
            ("  fw=2.3.1-rx  git=abc123  built=Nov 12 2026 08:19:00", "git=abc123"),
            ("[FW] 2.3.1-rx git=abc123 built Nov 12 2026 08:19:00", "git=abc123"),
        ]
        for line, expected in cases:
            with self.subTest(line=line):
                view = make_view()
                view._parse_fw_line(line)
                self.assertIn(expected, view.fw_version_var.get())
                self.assertIn("Nov 1", view.fw_version_var.get())
                self.assertNotIn("Type", view.fw_version_var.get())

    def test_command_replies_visible_with_status_pushes_hidden(self):
        view = make_view()
        for line in ["FW: 2.3.1-rx git=abc123 built Nov 12 2026 08:19:00", "Commands: help get", status(), "!S ignored=1"]:
            view.rx_queue.put(line)
        view._poll_rx()
        self.assertEqual([line for line, tag in view.log], [
            "FW: 2.3.1-rx git=abc123 built Nov 12 2026 08:19:00", "Commands: help get"])   # !M/!S pushes hidden
        self.assertTrue(view.master.timers)
        self.assertEqual(gui.QO100ControlApp._classify_log(status(), "recv"), "status")

    def test_tx_block_reason_names_first_missing_condition(self):
        line = ("GPSDO: sig=wait fix=locked sats=6 vis=9 clk1={} utc=19:40:00 fll={} err=+0.0ppm "
                "xtal=1.00Hz avg=8s ref=10MHz osc={} disc=on")
        r = gui.QO100ControlApp._tx_block_reason
        self.assertIn("Si5351", r(line.format("lol", "wait", "warmup")))
        self.assertIn("PPS", r(line.format("ok", "wait", "warm")))
        self.assertIn("OCXO", r(line.format("ok", "lock", "warmup")))
        self.assertIsNone(r(line.format("ok", "lock", "warm")))

    def test_reader_failure_updates_connection_status(self):
        view = make_view()
        view.worker.connected = False
        view.status_var.set("🟢 Connected")
        view.rx_queue.put("[SERIAL ERROR] USB re-enumerated")
        view._poll_rx()
        self.assertIn("Verbindung unterbrochen", view.status_var.get())
        self.assertEqual(view.lost, [True])          # automatic reconnect requested

    def test_queued_old_error_does_not_mark_new_connection_failed(self):
        view = make_view()
        view.status_var.set("🟢 Connected")
        view.rx_queue.put("[SERIAL ERROR] old connection failed")
        view._poll_rx()
        self.assertEqual(view.status_var.get(), "🟢 Connected")

    def test_bad_status_does_not_stop_console_receive_timer(self):
        view = make_view()
        def bad(line):
            raise ValueError("bad status")
        view._handle_mic_level = bad
        view.rx_queue.put(status())
        view._poll_rx()
        self.assertIn("[RX PARSE ERROR]", view.log[0][0])
        self.assertTrue(view.master.timers)
        view.rx_queue.put("Commands: help get")
        view._poll_rx()
        self.assertEqual(view.log[-1][0], "Commands: help get")

    def test_bad_push_does_not_stop_console_receive_timer(self):
        view = make_view()
        def bad(line):
            raise ValueError("bad push")
        view._handle_status_push = bad
        view.rx_queue.put("!S invalid=1")
        view._poll_rx()
        self.assertIn("[STATUS PARSE ERROR]", view.log[0][0])
        self.assertTrue(view.master.timers)


if __name__ == "__main__":
    unittest.main()
