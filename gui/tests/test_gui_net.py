"""Network link of the GUI against a local stand-in for the P4 TCP server."""
import os
os.environ.setdefault("QO100_LANG", "de")             # one language for the whole test run
import importlib.util
from pathlib import Path
import queue
import socket
import sys
import threading
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("qo100_gui_net_test", ROOT / "gui.py")
gui = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = gui
spec.loader.exec_module(gui)


class TargetTest(unittest.TestCase):
    def test_parse(self):
        self.assertEqual(gui.parse_tcp_target("192.168.1.50"), ("192.168.1.50", 7300))
        self.assertEqual(gui.parse_tcp_target("tcp://p4.local:7400"), ("p4.local", 7400))
        self.assertIsNone(gui.parse_tcp_target("(no ports found)"))
        self.assertIsNone(gui.parse_tcp_target("host:abc"))


class TcpWorkerTest(unittest.TestCase):
    def test_lines_and_audio_over_tcp(self):
        srv = socket.socket()
        srv.bind(("127.0.0.1", 0))
        srv.listen(1)
        port = srv.getsockname()[1]
        got = bytearray()

        def server():
            c, _ = srv.accept()
            c.sendall(b"!S board=p4 tx=0\r\n")
            end = time.monotonic() + 2
            c.settimeout(0.1)
            while time.monotonic() < end and len(got) < 15:
                try:
                    got.extend(c.recv(64))
                except socket.timeout:
                    pass
            c.close()

        t = threading.Thread(target=server, daemon=True)
        t.start()
        q = queue.Queue()
        w = gui.SerialWorker(q)
        w.connect(f"tcp://127.0.0.1:{port}")
        self.assertTrue(w.is_connected())
        self.assertEqual(q.get(timeout=2), "!S board=p4 tx=0")
        w.send_line("status")
        w.send_audio_frame(b"\x01\x00\x02\x00")
        t.join(3)
        self.assertEqual(bytes(got), b"status\r\n\xff\xa6\x02\x01\x00\x02\x00")
        # The P4 closing the connection marks the worker disconnected.
        deadline = time.monotonic() + 2
        while w.is_connected() and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertFalse(w.is_connected())
        srv.close()


if __name__ == "__main__":
    unittest.main()
