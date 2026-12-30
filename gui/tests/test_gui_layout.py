"""The whole GUI with a stand-in for the P4 link: windows, menu, TX state, settings file.

Needs a display (skipped without). Nothing is shown: the main window stays withdrawn.
No serial port, socket or sound card is opened, and the settings go to a temporary folder."""
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import tkinter as tk
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("QO100_LANG", "de")             # the checks below look at the German texts
spec = importlib.util.spec_from_file_location("qo100_gui_layout_test", ROOT / "gui.py")
gui = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = gui
spec.loader.exec_module(gui)
import gui_widgets  # noqa: E402
import p4_ft  # noqa: E402
import p4_rx  # noqa: E402

STATUS = ("!S board=p4 mode={mode} tune=0 tx={tx} pwr=5 ppm=0.1000 freq=2400123456.0 gps=1 gate=1 dirty=1 kwpm=25 "
          "kmode=1 key=0 pdl=1 sthz=600 stvol=55 src=1 ptt=6 rf={rf} codec=1 vox=0 vms=900 ctl=- txdev=sx paptt={pa} tot=0 lock=0 pa={en} pamax=6 palin=1")
CFG = ["  keyer=2 wpm=22 ratio=3.4 sidetone=650 Hz vol=40%", "  src=mic mic_gain=14.0 mic_gate=0.030 ptt=1",
       "  enable bp=0 eq=1 comp=0", "  bp_lo=150.0 bp_hi=2800.0 bp_stages=6",
       "  eq_low_hz=200.0 eq_low_db=-3.0 eq_high_hz=1600.0 eq_high_db=9.0",
       "  comp_thr=-12.0 ratio=4.0 att=10.0ms rel=300.0ms makeup=2.0 knee=6.0 outlim=0.900"]


class Link:
    """Stands in for SerialWorker."""
    def __init__(self):
        self.up, self.lines, self.audio_sink, self.ser = True, [], None, None

    def is_connected(self):
        return self.up

    def send_line(self, line):
        self.lines.append(line)

    def disconnect(self):
        self.up = False


class SettingsFileTest(unittest.TestCase):
    def test_other_keys_survive(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "c.json")
            with open(path, "w") as f:
                json.dump({"lnb_corr_hz": -6637.9}, f)               # file of the earlier GUI
            self.assertTrue(gui_widgets.update_cfg(path, gui={"panels": {"wf": False}}))
            self.assertTrue(gui_widgets.update_cfg(path, lnb_corr_hz=12.0))
            self.assertEqual(gui_widgets.load_cfg(path), {"lnb_corr_hz": 12.0, "gui": {"panels": {"wf": False}}})

    def test_broken_file_is_empty(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "c.json")
            for text in ("", "[1]", "{"):
                Path(path).write_text(text)
                self.assertEqual(gui_widgets.load_cfg(path), {})

    def test_geometry_is_moved_onto_the_screen(self):
        fit = gui_widgets.fit_geometry
        self.assertEqual(fit("800x600+5000+-40", 1366, 768), "800x600+566+0")
        self.assertEqual(fit("2000x900+0+0", 1366, 768), "1366x768+0+0")
        self.assertIsNone(fit("1x1+0+0", 1366, 768))
        self.assertIsNone(fit(None, 1366, 768))


class AppTest(unittest.TestCase):
    CFG_TEXT = '{"lnb_corr_hz": -6637.9}'

    def setUp(self):
        try:
            self.root = tk.Tk()
        except tk.TclError as e:
            self.skipTest(f"no display: {e}")
        self.root.withdraw()
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.cfg = os.path.join(tmp.name, "rx.json")
        Path(self.cfg).write_text(self.CFG_TEXT)
        for p in (patch.object(gui, "HAS_SERIAL", False), patch.object(gui, "HAS_AUDIO", False),
                  patch.object(gui, "discover_p4_network", lambda: []), patch.object(gui, "messagebox"),
                  patch.object(gui_widgets, "CFG_PATH", self.cfg), patch.object(p4_rx, "RX_CFG", self.cfg),
                  patch.object(p4_ft, "CFG_PATH", os.path.join(tmp.name, "ft.json")),
                  patch.object(p4_ft, "QSO_LOG", os.path.join(tmp.name, "qso.log"))):
            p.start()
            self.addCleanup(p.stop)
        gui.theme.apply(self.root)
        self.errors = []
        self.root.report_callback_exception = lambda *a: self.errors.append(a[1])
        self.app = gui.QO100ControlApp(self.root)
        self.app.worker = self.link = Link()
        self.app._link_port = "test"

    def tearDown(self):
        if hasattr(self, "app"):
            self.assertEqual(self.errors, [])
            for i in self.root.tk.call("after", "info"):
                self.root.tk.call("after", "cancel", i)
            self.root.destroy()

    def receive(self, *lines):
        for l in lines:
            self.app.rx_queue.put(l)
        while not self.app.rx_queue.empty():
            self.app._poll_rx()
        bad = [m for _t, tag, m in self.app._log_buf if tag == "error"]
        self.assertEqual(bad, [])

    def status(self, mode=0, tx=0, rf=0, pa="10", en=1):
        self.receive(STATUS.format(mode=mode, tx=tx, rf=rf, pa=pa, en=en))

    def lamp(self):
        self.app._show_state()
        texts = {s.lamp.cget("text") for s in self.app.strips}
        self.assertEqual(len(texts), 1)                       # the same in every window
        return texts.pop()

    def test_every_window_shows_the_tx_state(self):
        a = self.app
        tops = [w for w in self.root.winfo_children() if isinstance(w, tk.Toplevel)]
        self.assertEqual(len(tops), len(a.WINDOWS))
        for w in tops:
            self.assertTrue(any(isinstance(c, gui_widgets.TxStrip) for c in w.winfo_children()))

    def test_status_with_all_windows_closed(self):
        a = self.app
        self.assertFalse(any(w.is_open() for w in a.windows.values()))
        self.status(mode=1, tx=1)
        self.receive("!M pk=420 env=180 thr=60 gate=1 nf=4 min=20", "!K e=.", "!K c=E",
                     "SYS: up=60 reset=1 heap=1000 heap_min=900 psram=0 tchip=40 cpu0=3 cpu1=100",
                     "SYST: ui:0:1.2:2600", "GPSDO: sig=stable fix=locked sats=9 vis=14 clk1=ok utc=19:40:00")
        self.assertEqual((a.mode_var.get(), a.txpwr_var.get(), a.txdev_var.get(), a.paptt_var.get()),
                         ("cw", 5, "sx", "ptt"))
        self.assertEqual((a.dev_kwpm_var.get(), a.dev_kmode_var.get(), a.vox_var.get(), a.vox_ms_var.get()),
                         (25, "Iambic A", False, 900))
        self.assertEqual(a.freq_khz_var.get(), "2400123.456")     # not rounded to 0.1 kHz
        self.assertEqual(a.gpsdo_sats_var.get(), "9")
        self.assertEqual(self.link.lines, [])                     # following the status sends nothing

    def test_windows_can_be_closed_and_reopened(self):
        a = self.app
        for key, w in a.windows.items():
            w.overrideredirect(True)                              # no window manager, no focus change
            for _ in range(2):
                a.open_window(key)
                w.geometry("+20000+20000")
                self.root.update()
                self.assertTrue(w.is_open())
                self.status()
                w.close()
                self.assertFalse(w.is_open())
                self.status(tx=1)
        self.assertLessEqual(set(a.WINDOWS), set(a.view_cfg["geometry"]))

    def test_lamp(self):
        a = self.app
        self.status()
        self.assertEqual(self.lamp(), "TX AUS")
        self.status(tx=1)
        self.assertEqual(self.lamp(), "TX SCHARF")
        self.status(tx=1, pa="11")
        self.assertEqual(self.lamp(), "● PA GETASTET")
        self.assertEqual(a.strips[0].pa.cget("text"), "PA: GETASTET")
        self.status(tx=1, rf=1, pa="11")
        self.assertTrue(self.lamp().startswith("● SENDEN"))
        self.assertIn("SENDEN", self.root.title())
        self.receive("!V car=2")
        self.assertEqual(self.lamp(), "● SENDEN, PAUSE")
        self.status()                                             # disarmed: a lost "car=0" does not matter
        self.assertEqual(self.lamp(), "TX AUS")
        self.receive("!V car=1")
        a._car_t -= 10                                            # not repeated any more
        self.assertEqual(self.lamp(), "TX AUS")
        a.p4ft.tx_enable.set(True)
        self.status(tx=1)
        self.assertEqual(self.lamp(), "TX SCHARF: FT8")
        self.link.up = False
        self.assertEqual(self.lamp(), "VERBINDUNG WEG")

    def test_the_pa_only_shows_when_there_is_one(self):
        a = self.app
        a.pa_gain_var.set("37")
        self.status(en=0)
        self.lamp()
        self.assertFalse(a.strips[0].pa.winfo_manager())
        self.assertFalse(a.pa_box.winfo_manager())
        self.assertIn("mW", a.pwr_scale.value_label.cget("text"))
        self.assertEqual(float(a.pwr_scale.scale.cget("to")), 13)
        self.status(en=0, pa="11", rf=1)                          # a PTT line left over means nothing without a PA
        self.assertTrue(self.lamp().startswith("● SENDEN"))
        self.status(en=1, pa="00")
        self.lamp()
        self.assertTrue(a.strips[0].pa.winfo_manager())
        self.assertEqual(a.pwr_scale.value_label.cget("text"), "+5 dBm · ≈ 16 W")
        self.assertEqual(float(a.pwr_scale.scale.cget("to")), 6)
        self.assertEqual(a.pa_hint_var.get(), "")
        a.txpwr_var.set(0)
        self.assertIn("VOX", a.pa_hint_var.get())
        self.assertEqual(self.link.lines, [])
        a.pa_on_var.set(False); a._on_pa("on")
        a.pa_max_var.set("4"); a._on_pa("max")
        self.assertEqual(self.link.lines, ["pa off", "pa max 4"])

    def test_station_is_entered_once(self):
        a = self.app
        self.assertEqual(a.station(), ("", ""))
        self.assertIn("Rufzeichen", a.p4ft.me_txt.get())
        a.p4ft.tx_enable.set(True); a.p4ft._tx_toggle()
        self.assertFalse(a.p4ft.tx_enable.get())                  # nothing goes out without a call sign
        a._toggle_ftx()
        self.assertEqual([l for l in self.link.lines if l.startswith("tx")], [])
        a.call_var.set("me1aa "); a.grid_var.set("jo40AB"); a._store_station()
        self.assertEqual(gui_widgets.load_cfg()["station"], {"call": "ME1AA", "grid": "JO40ab"})
        self.assertEqual(a.p4ft.msgs[5].get(), "CQ ME1AA JO40")
        self.assertEqual(a.p4log._me(), ("ME1AA", "JO40ab"))

    def test_call_sign_of_the_ft_window_is_taken_over_for_good(self):
        Path(p4_ft.CFG_PATH).write_text('{"call": "ME1AA", "grid": "JO40", "offset": 812.0}')
        self.assertEqual(gui.load_station(), ("ME1AA", "JO40"))
        self.app.p4ft._save()                                     # the FT window writes its file without them
        self.assertNotIn("call", Path(p4_ft.CFG_PATH).read_text())
        self.assertEqual(gui.load_station(), ("ME1AA", "JO40"))

    def test_configuration_reply_sets_the_controls(self):
        a = self.app
        self.receive("CFG:", *CFG)
        self.assertEqual((a.en_bp_var.get(), a.en_eq_var.get(), a.en_comp_var.get()), (False, True, False))
        self.assertEqual((a.bp_lo_var.get(), a.bp_stages_var.get(), a.eq_high_db_var.get()), (150, 6, 9))
        self.assertEqual((a.comp_ratio_var.get(), a.dev_kratio_var.get(), a.comp_rel_var.get()), (4, 3.4, 300))
        self.assertEqual((a.mic_gain_var.get(), a.mic_gate_var.get()), (14, 0.03))
        self.assertEqual(self.link.lines, [])

    def test_menu_switches_use_the_same_variables(self):
        a = self.app
        m = a.menus[gui.tr("Transmit")]
        for label, var, cmd in (("Kompressor", a.en_comp_var, "enable comp 0"),
                                ("Mikrofon nur mit PTT-Taste", a.ptt_req_var, "ptt 0"),
                                ("TX-Sperre ohne GPS", a.gps_gate_var, "gpsgate 0")):
            self.assertTrue(var.get())
            m.invoke(m.index(label))
            self.assertFalse(var.get())
            self.assertEqual(self.link.lines[-1], cmd)
        m = a.menus[gui.tr("Receive")]
        m.invoke(m.index("Rauschminderung (NR)"))
        self.assertTrue(a.p4rx.rx.demod.nr_on)

    def test_sound_sliders_send_their_settings(self):
        def walk(w):
            yield w
            for c in w.winfo_children():
                yield from walk(c)
        self.receive(*CFG)
        for s in walk(self.app.settings_pages["dsp"]):
            if isinstance(s, gui_widgets.LabeledScale):
                s.on_change(float(s.var.get()))
                self.app.debounced_send._fire()
        self.assertEqual(self.link.lines, [
            "set bp_lo 150", "set bp_hi 2800", "set bp_stages 6", "set eq_low_hz 200", "set eq_low_db -3.0",
            "set eq_high_hz 1600", "set eq_high_db 9.0", "set comp_thr -12.0", "set comp_ratio 4.0", "set comp_att 10.0",
            "set comp_rel 300", "set comp_makeup 2.0", "set comp_knee 6.0", "set comp_outlim 0.900"])

    def test_waterfall_follows_the_window(self):
        rx = self.app.p4rx
        row = p4_rx.np.zeros(p4_rx.SPEC_N, p4_rx.np.float16)
        hist = [(rx.rx.centre_if, p4_rx.FS, row)] * p4_rx.HIST_ROWS
        for w, h in ((500, 100), (1500, 600), (1800, 1101)):
            rx._resized(type("E", (), {"width": w, "height": h + rx.Y_WF}))
            rx._render(hist)
            rx._render(hist, 2)
            self.assertEqual((rx.img.width(), rx.img.height()), (w, h))

    def test_waterfall_store_and_smooth_movement(self):
        np, rx = p4_rx.np, self.app.p4rx
        r, c = np.random.default_rng(3), rx.rx.centre_if
        rows = [(c + (25000 if i > 300 else 0), p4_rx.FS, r.normal(size=p4_rx.SPEC_N).astype(np.float16)) for i in range(900)]
        s = p4_rx.SpecStore()
        s.sync(rows[:600])
        for i in range(607, 901, 7):                              # rows arrive one after the other
            s.sync(rows[i - 600:i])
        last = i
        fresh = p4_rx.SpecStore()
        fresh.sync(rows[last - 600:last])
        a = s.pool(c - 9000, c + 9000, 500, 600)
        self.assertTrue(np.array_equal(a, fresh.pool(c - 9000, c + 9000, 500, 600)))
        for span, w in ((3000.0, 700), (60000.0, 900)):           # the brightest bin of a pixel is never lost
            want = p4_rx.pool_rows(np.stack([x[2] for x in rows[last - 20:last]][::-1]).astype(np.float32), c + 25000, p4_rx.FS,
                                   c - span / 2, c + span / 2, w)
            got = s.pool(c - span / 2, c + span / 2, w, 20) / 100
            self.assertTrue((got >= want - 0.011).all())

        rx._resized(type("E", (), {"width": 800, "height": 200 + rx.Y_WF}))
        rx.rx.hist = rows[:600]
        rx._goal = None
        rx._set_view(c, 40000)
        rx._render(rx.rx.hist)
        for px in (30, -200, 7.4, 799):                           # sideways: shifted picture = drawn from scratch
            rx._set_view(rx.vc + px * 50.0, 40000)
            rx._render(rx.rx.hist)
            moved, rx._pooled = rx._pooled.copy(), None
            rx._render(rx.rx.hist)
            self.assertTrue(np.array_equal(moved, rx._pooled))

        def settle():
            end = time.time() + 3
            while rx._goal is not None and time.time() < end:
                self.root.update()
                time.sleep(0.005)
            self.assertIsNone(rx._goal)
        rx._set_view(c, 40000)
        f = rx._px2f(200)
        ev = type("E", (), {"x": 200, "y": rx.Y_WF + 10})
        for _i in range(3):
            rx._wheel(ev, -1)
        settle()
        self.assertAlmostEqual(rx.vspan, 40000 * 0.8 ** 3, delta=1)      # every notch counts
        self.assertAlmostEqual(rx._px2f(200), f, delta=0.1)               # the point under the pointer stays
        vc = rx.vc
        rx._pan(0.1); rx._pan(0.1)
        settle()
        self.assertAlmostEqual(rx.vc - vc, 0.2 * rx.vspan, delta=rx.vspan / 800)
        for _i in range(30):
            rx._pan(0.5)                                          # against the edge of the window
        settle()
        rx.full_view()
        settle()
        self.assertIsNone(rx.vc)                                  # follows the receiver again

    def test_waterfall_without_pillow(self):
        rx = self.app.p4rx
        with patch.object(p4_rx, "ImageTk", None):
            rx.img, rx.ov_img = (tk.PhotoImage(master=self.root) for _i in range(2))
            rx._render([(rx.rx.centre_if, p4_rx.FS, p4_rx.np.zeros(p4_rx.SPEC_N, p4_rx.np.float16))] * 5)
            self.assertEqual((rx.img.width(), rx.img.height()), (rx.W, rx.wf_h))

    def test_pc_input_level(self):
        a, c, np = self.app, self.app.serial_audio, p4_rx.np
        a._show_pc_level()
        self.assertFalse(a.pc_meter_row.winfo_manager())          # nothing runs, nothing to show
        with patch.object(a, "_pc_audio_running", lambda: True):
            c.heard = time.monotonic()
            c._measure((np.sin(np.arange(160) / 5) * 16384).astype("<i2").tobytes())
            a._show_pc_level()
            self.assertEqual(a.pc_meter_lbl.cget("text"), "-6 dB")
            self.assertFalse(a.pc_silent.winfo_manager())
            c.heard -= 5
            c._measure(bytes(320))                                # muted microphone
            a._show_pc_level()
            self.assertTrue(a.pc_silent.winfo_manager())
            self.assertEqual(a.pc_meter_lbl.cget("text"), "—")
            c._measure((np.ones(160) * 32767).astype("<i2").tobytes())
            a._show_pc_level()
            self.assertIn("übersteuert", a.pc_silent.cget("text"))
        self.assertEqual((c.auto, c.eq), (True, ((190, -2), (1700, 13.5))))
        a.en_eq_var.set(False); a.alc_var.set(False)
        a._show_pc_level()
        self.assertEqual((c.auto, c.eq), (False, None))
        self.assertAlmostEqual(gui_widgets.LevelMeter.pos(0.03162), 0.5, delta=0.01)

    def test_stop_unkeys_first(self):
        a = self.app
        a._toggle_ptt()
        self.assertEqual(self.link.lines, ["tx 1", "key 1"])
        self.assertEqual(self.lamp(), "● SENDEN")
        a.p4ft.tx_enable.set(True)
        self.link.lines.clear()
        a.stop_all_tx()
        self.assertEqual(self.link.lines, ["key 0", "tune 0", "stop", "tx 0", "lrtx stop"])
        self.assertFalse(a.ptt_on_var.get() or a.tx_enabled_var.get() or a.tune_var.get() or a.p4ft.tx_enable.get())
        self.assertEqual(self.lamp(), "TX AUS")

    def test_key_buttons_take_no_keyboard_focus(self):
        for b in (self.app.ptt_button, self.app.tx_button, self.app.tune_button, self.app.ftx_button):
            self.assertEqual(str(b.cget("takefocus")), "0")

    def test_half_typed_frequency_is_not_used(self):
        rx = self.app.p4rx
        e = next(w for w in rx.freq_box.winfo_children() if isinstance(w, gui_widgets.EditEntry))
        rx.dl_khz.set("10489550.0")
        self.assertEqual(e.get(), "10489550.0")
        e.delete(0, "end")
        e.insert(0, "1048")
        rx.dl_khz.set("10489551.0")                               # beacon lock while typing
        self.assertEqual((e.get(), rx.dl_khz.get()), ("1048", "10489551.0"))
        e.delete(0, "end")
        e.insert(0, "10489560,5")
        e.commit()
        self.assertEqual(rx.dl_khz.get(), "10489560.5")
        e.delete(0, "end")
        e.insert(0, "abc")
        e.commit()
        self.assertAlmostEqual(float(e.get()), 10489560.5)        # back to the tuned frequency

    def test_typed_tx_frequency_becomes_the_offset(self):
        a, rx = self.app, self.app.p4rx
        rx.dl_khz.set("10489600.0")
        rx.retune(follow=False)
        a.dl_khz_var.set("10489601.1")
        a._send_dl_from_entry()
        self.assertEqual(self.link.lines[-1], "freq 2400101000.0")
        self.assertEqual(rx.tx_off.get(), "1100")
        rx.step(1)                                                # coupled: the distance stays
        self.assertAlmostEqual(rx._tx_dl() - rx._rx_dl(), 1100, delta=1)

    def test_panels_are_remembered(self):
        a = self.app
        a.panel_vars["wf"].set(False)
        a._toggle_panel("wf")
        self.assertFalse(a.p4rx.wf_panel.winfo_manager())
        d = gui_widgets.load_cfg()
        self.assertFalse(d["gui"]["panels"]["wf"])
        self.assertEqual(d["lnb_corr_hz"], -6637.9)
        a._load_view()
        self.assertFalse(a.panel_vars["wf"].get())
        self.assertTrue(a.panel_vars["audio"].get())


class DamagedSettingsTest(AppTest):
    CFG_TEXT = '{"lnb_corr_hz": "x", "gui": {"panels": [1], "geometry": {"main": "bad", "ft": 5}}}'

    def test_panels_are_remembered(self):
        self.assertTrue(self.app.panel_vars["wf"].get())          # defaults


if __name__ == "__main__":
    unittest.main()
