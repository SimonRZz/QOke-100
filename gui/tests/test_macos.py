"""The macOS parts, simulated: there is no Mac in the test bench. Tk itself (Aqua) is not covered by this."""
import os
os.environ.setdefault("QO100_LANG", "de")             # one language for the whole test run
import socket
import sys
import tempfile
import tkinter as tk
import types
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import osdep  # noqa: E402
import p4_digi  # noqa: E402
from test_gui_layout import AppTest as _Base  # noqa: E402

IFCONFIG = """lo0: flags=8049<UP,LOOPBACK,RUNNING,MULTICAST> mtu 16384
\tinet 127.0.0.1 netmask 0xff000000
en0: flags=8863<UP,BROADCAST,SMART,RUNNING,SIMPLEX,MULTICAST> mtu 1500
\tinet6 fe80::1%en0 prefixlen 64 secured scopeid 0xb
\tinet 192.168.1.20 netmask 0xffffff00 broadcast 192.168.1.255
en7: flags=8863<UP,BROADCAST,RUNNING> mtu 1500
\tinet 169.254.3.4 netmask 0xffff0000 broadcast 169.254.255.255
"""


class SystemTest(unittest.TestCase):
    def test_broadcast_addresses(self):
        self.assertEqual(osdep.broadcasts(IFCONFIG), ["192.168.1.255", "169.254.255.255"])
        self.assertEqual(osdep.broadcasts("2: eth0    inet 10.0.0.2/24 brd 10.0.0.255 scope global eth0"), ["10.0.0.255"])

    def test_programs_inside_the_application(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d, "Applications", "wsjtx.app", "Contents", "MacOS")
            p.mkdir(parents=True)
            (p / "jt9").touch()
            with patch.object(osdep, "MAC", True), patch.object(osdep, "_tools", {}), patch.object(osdep.shutil, "which", lambda n: None), \
                    patch.object(osdep.os.path, "expanduser", lambda x: x.replace("~", d)):
                self.assertEqual(osdep.tool("jt9"), str(p / "jt9"))
                self.assertEqual(osdep.tool("ft8code"), "ft8code")      # not there: the plain name, gives the usual error

    def test_receive_buffer_takes_what_it_gets(self):
        class S:
            def setsockopt(self, _l, _o, v):
                if v > 1 << 20:
                    raise OSError(55, "No buffer space available")
        self.assertEqual(osdep.receive_buffer(S(), 4 << 20), 1 << 20)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.assertEqual(osdep.receive_buffer(s, 1 << 18), 1 << 18)
        s.close()

    def test_wheel(self):
        e = lambda **k: types.SimpleNamespace(**{"num": "??", "delta": 0, **k})
        self.assertEqual((osdep.notches(e(num=4)), osdep.notches(e(num=5))), (1, -1))
        with patch.object(osdep, "MAC", True):
            self.assertEqual(osdep.notches(e(delta=1)), 0.25)
            self.assertEqual(osdep.notches(e(delta=-120)), -1)
            self.assertEqual(osdep.notches(e(delta=-25)), -3)


class Stream:
    def __init__(self, src=None):
        self.out, self.src, self.closed = [], src, False

    def write(self, b, exception_on_underflow):
        self.out.append(b)

    def read(self, n, exception_on_overflow):
        a, self.src = self.src[:n], self.src[n:]
        return a.astype("<i2").tobytes()

    def stop_stream(self):
        pass

    def close(self):
        self.closed = True


class Audio:
    """PyAudio with the two BlackHole devices."""
    names = (("MacBook Pro Microphone", 1, 0), ("BlackHole 2ch", 2, 2), ("BlackHole 16ch", 16, 16))

    def __init__(self):
        self.streams = []

    def get_device_count(self):
        return len(self.names)

    def get_device_info_by_index(self, i):
        n, a, b = self.names[i]
        return {"index": i, "name": n, "maxInputChannels": a, "maxOutputChannels": b}

    def open(self, **k):
        t = np.arange(48000) / 48000
        x = 8000 * np.sin(2 * np.pi * 1500 * t) + 8000 * np.sin(2 * np.pi * 7000 * t)       # the second one must not alias
        s = Stream(np.column_stack((x, np.zeros_like(x))))
        s.k = k
        self.streams.append(s)
        return s

    def terminate(self):
        pass


class CardTest(unittest.TestCase):
    def test_both_directions(self):
        with patch.dict(sys.modules, {"pyaudio": types.SimpleNamespace(PyAudio=Audio, paInt16=8)}):
            c = osdep.MacCards()
            rx, tx = c.cards
            self.assertEqual((c.pa.streams[0].k["output_device_index"], c.pa.streams[1].k["input_device_index"]), (1, 2))
            t = np.arange(8000) / 8000
            for i in range(0, 8000, 160):
                rx.stdin.write((9000 * np.sin(2 * np.pi * 1000 * t[i:i + 160])).astype("<i2").tobytes())
            y = np.frombuffer(b"".join(c.pa.streams[0].out), "<i2").reshape(-1, 2)
            self.assertEqual(len(y), 48000)
            self.assertTrue((y[:, 0] == y[:, 1]).all())
            f = np.abs(np.fft.rfft(y[:, 0] * np.hanning(48000)))
            self.assertEqual(int(np.argmax(f)), 1000)
            self.assertLess(20 * np.log10(f[6900:7100].max() / f[1000]), -45)          # no image
            self.assertAlmostEqual(np.abs(y).max(), 9000, delta=250)
            x = np.frombuffer(b"".join(tx.stdout.read(320) for _ in range(49)), "<i2")
            f = np.abs(np.fft.rfft(x * np.hanning(len(x))))
            g = np.fft.rfftfreq(len(x), 1 / 8000)
            self.assertAlmostEqual(g[int(np.argmax(f))], 1500, delta=2)
            self.assertLess(20 * np.log10(f[(g > 900) & (g < 1100)].max() / f.max()), -45)
            c.close()
            self.assertEqual(tx.stdout.read(320), b"")

    def test_missing_driver_is_named(self):
        class None_(Audio):
            names = Audio.names[:2]
        with patch.dict(sys.modules, {"pyaudio": types.SimpleNamespace(PyAudio=None_, paInt16=8)}), patch.object(osdep, "MAC", True):
            b = types.SimpleNamespace(_procs=[], mac=None)
            with self.assertRaisesRegex(RuntimeError, "BlackHole 16ch"):
                p4_digi.DigiBridge._open_cards(b)


class MacGuiTest(_Base):
    """The whole GUI with the buttons for macOS: every inherited test runs again."""
    def setUp(self):
        p = patch.object(osdep, "MAC", True)
        p.start()
        self.addCleanup(p.stop)
        super().setUp()

    def test_state_buttons_are_labels_and_work(self):
        a = self.app
        b = a.ptt_button
        self.assertIsInstance(b, osdep.LabelButton)
        self.assertIsInstance(a.strips[0].stop, osdep.LabelButton)
        b.invoke()
        self.assertEqual(self.link.lines, ["tx 1", "key 1"])
        self.assertEqual(str(b.cget("bg")), "#dc2626")
        b._set(over=True)
        self.assertEqual(str(b.cget("bg")), "#ef4444")
        b._set(down=True)
        b._set(over=False)
        b._release(None)                                          # let go outside the button: nothing happens
        self.assertEqual(len(self.link.lines), 2)
        a.strips[0].stop.invoke()
        self.assertIn("tx 0", self.link.lines)
        a.ftx_button.config(state="disabled")
        n = len(self.link.lines)
        a.ftx_button.invoke()
        self.assertEqual(len(self.link.lines), n)


del _Base

if __name__ == "__main__":
    unittest.main()
