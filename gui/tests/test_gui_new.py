"""New functions of 12/2026: logbook, own signal against the beacon, CW texts by the P4, voice memories, SX1280 missing."""
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_gui_layout import STATUS, AppTest as _Base, gui  # noqa: E402
import p4_align  # noqa: E402
import p4_band  # noqa: E402
import p4_ft  # noqa: E402
import p4_log  # noqa: E402
import p4_own  # noqa: E402
import p4_voice  # noqa: E402

FS, N, C, LO = 125000, 16384, 739512500, 9750000000.0


def spectra(lines, rows=30, seed=1):
    """Rows like P4Receiver._spectrum: noise plus carriers (IF Hz, dB over the noise bin)."""
    r, w, out = np.random.default_rng(seed), np.blackman(N), []
    for k in range(rows):
        x = (r.normal(size=N) + 1j * r.normal(size=N)) / np.sqrt(2)
        for f, db in lines:
            x = x + 10 ** (db / 20) * np.sqrt((w ** 2).sum()) / w.sum() * np.exp(2j * np.pi * (f - C) / FS * (np.arange(N) + k * N / 2))
        row = 10 * np.log10(np.abs(np.fft.fftshift(np.fft.fft(x * w))) ** 2)
        out.append((row - np.median(row)).astype(np.float16))
    return np.stack(out)


class OwnSignalTest(unittest.TestCase):
    TX = 10489520000.0

    def test_level(self):
        for d in (-10, 0, 6):
            r = spectra([(p4_own.BEACON_HZ - LO, 25), (self.TX - LO + 1000, 25 + d)])
            snr = p4_own.own_level(r, FS, C, LO, self.TX, False)
            self.assertGreater(snr, -9 if d < 0 else -1)

    def test_ft8_among_others(self):
        others = [(self.TX - LO + f, 22) for f in (400, 900, 2100, 2600)]
        bcn = (p4_own.BEACON_HZ - LO, 25)
        self.assertGreater(p4_own.own_level(spectra([bcn] + others), FS, C, LO, self.TX, False), 0)     # the whole channel
        self.assertLess(p4_own.own_level(spectra([bcn] + others), FS, C, LO, self.TX, False, (1500, 50)), -22)
        r = p4_own.own_level(spectra([bcn, (self.TX - LO + 1520, 15)] + others), FS, C, LO, self.TX, False, (1500, 50))
        self.assertGreater(r, -22)

    def test_not_heard_and_outside(self):
        r = spectra([(p4_own.BEACON_HZ - LO, 25)])
        self.assertLess(p4_own.own_level(r, FS, C, LO, self.TX, True), 0)
        self.assertIsNone(p4_own.own_level(r, FS, C, LO, self.TX + 60000, True))

    def test_on_the_beacon(self):
        for f, narrow, want in ((p4_own.BEACON_HZ, True, True), (p4_own.BEACON_HZ - 2000, False, True),
                                (p4_own.BEACON_HZ + 2000, True, False), (self.TX, False, False)):
            self.assertEqual(p4_own.on_beacon(f, narrow), want)

    def test_carrier_offset(self):
        f = self.TX - LO
        others = [(f + 700, 30)]                                       # was there before: must not be taken
        before = spectra(others, 20)
        hit = p4_own.find_carrier(spectra(others + [(f - 137, 22)], 20, 2), before, FS, C, f)
        self.assertAlmostEqual(hit[0] - f, -137, delta=1.5)
        self.assertIsNone(p4_own.find_carrier(spectra(others, 20, 3), before, FS, C, f))


class AlignTest(unittest.TestCase):
    F = p4_align.BEACON_HZ - LO + 3200                                  # LNB 3.2 kHz off

    def beacon(self, cn0, seed, extra=()):
        """F1A at the given C/N0: the tone changes every 3 rows; dB over a noise bin as in spectra()."""
        db = cn0 - 10 * np.log10(FS / N * 1.7268)
        a = [spectra([(self.F + (400 if k % 2 else 0), db)] + list(extra), 3, seed * 100 + k) for k in range(8)]
        return np.concatenate(a)

    def test_level_and_frequency(self):
        for cn0 in (20, 26, 35, 45):
            r = [p4_align.beacon_level(self.beacon(cn0, s), FS, C, p4_align.BEACON_HZ - LO, p4_align.SEARCH, 6.0)
                 for s in range(1, 5)]
            self.assertNotIn(None, r, cn0)
            self.assertTrue(all(abs(f - self.F) < 25 for f, _ in r), (cn0, r))
            self.assertAlmostEqual(np.mean([x for _, x in r]), cn0, delta=1.0)

    def test_tracking_through_the_pause_on_one_tone(self):
        r = np.concatenate([spectra([(self.F + 400, 26 - 11.2)], 12, 5), self.beacon(26, 6)[:12]])
        f, v = p4_align.beacon_level(r, FS, C, self.F, 30.0, 3.0, False)
        self.assertAlmostEqual(v, 26, delta=1.2)

    def test_noise_and_single_carrier_are_no_beacon(self):
        f = p4_align.BEACON_HZ - LO
        for s in range(6):
            self.assertIsNone(p4_align.beacon_level(spectra([], 24, 50 + s), FS, C, f, p4_align.SEARCH, 6.0))
        self.assertIsNone(p4_align.beacon_level(spectra([(f + 1000, 35)], 24, 9), FS, C, f, p4_align.SEARCH, 6.0))


class AdifTest(unittest.TestCase):
    def test_round_trip(self):
        with tempfile.TemporaryDirectory() as d:
            log = p4_log.Log(os.path.join(d, "l.adi"))
            q = p4_log.qso("dx1aa", "FT4", 2400040000, 10489540100, 0, "-05", "+03", "jo40", "Jürgen <x>", "a  b", "ab1cd", "jo31")
            log.add(q)
            log.add(p4_log.qso("DX2BB", "SSB", 2400150000, 10489650100, 60))
            got = log.read()
            self.assertEqual([g["CALL"] for g in got], ["DX1AA", "DX2BB"])
            self.assertEqual((got[0]["MODE"], got[0]["SUBMODE"], got[0]["NAME"], got[0]["GRIDSQUARE"]),
                             ("MFSK", "FT4", "Juergen (x)", "JO40"))
            self.assertEqual((got[1]["QSO_DATE"], got[1]["TIME_ON"], got[1]["FREQ"]), ("19700101", "000100", "2400.150000"))
            log.write_all(got[1:])
            self.assertEqual(len(log.read()), 1)
            self.assertEqual(len(p4_log.Log(log.path + ".bak").read()), 2)

    def test_old_ft_log(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d, "q.log")
            p.write_text("2026-12-07 13:45 UTC FT8 DX1AA JO40 ME1AA\n2026-12-08 10:00 UTC FT4 DX2BB  ME1AA\nrubbish\n")
            a, b = p4_log.old_ft_log(str(p))
            self.assertEqual((a["CALL"], a["GRIDSQUARE"], a["STATION_CALLSIGN"]), ("DX1AA", "JO40", "ME1AA"))
            self.assertEqual((b["CALL"], b.get("GRIDSQUARE"), b["SUBMODE"]), ("DX2BB", "", "FT4"))


class NewGuiTest(_Base):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        for p in (patch.object(p4_log, "LOG_PATH", os.path.join(d.name, "log.adi")),
                  patch.object(p4_voice, "FOLDER", os.path.join(d.name, "voice"))):
            p.start()
            self.addCleanup(p.stop)
        super().setUp()
        self.link.audio = []
        self.link.send_audio_frame = self.link.audio.append

    def wait(self, cond, s=3):
        t = time.time() + s
        while not cond() and time.time() < t:
            self.root.update()
            time.sleep(0.01)
        self.assertTrue(cond())

    def sent(self):
        return [l for l in self.link.lines if l != "status"]

    def test_cw_text_is_sent_by_the_p4(self):
        self.status(mode=1)
        self.app.cw_text_var.set("cq  test")
        self.app._start_cw_text()
        self.wait(lambda: any(l.startswith("cwtext") for l in self.sent()))
        self.assertEqual(self.sent()[-2:], ["tx 1", "cwtext @18 CQ TEST"])
        self.receive("!K x=2")
        self.assertEqual(self.app.cw_sym_lbl.cget("text"), "CQ")
        self.assertIn("CW-Text", self.app._tx_source())
        self.receive("!K t=done")
        self.wait(lambda: self.sent()[-1] == "tx 0")
        self.assertNotIn("stop", self.sent())

    def test_receive_mode_takes_the_transmitter_along(self):
        self.status()
        rx = self.app.p4rx
        rx.mode.set("CW"); rx._apply_mode()
        self.assertEqual(self.sent()[-1], "mode cw")
        rx.mode.set("USB"); rx._apply_mode()
        self.assertEqual(self.sent()[-1], "mode usb")
        rx.tx_mode.set("split")
        n = len(self.sent())
        rx.mode.set("CW"); rx._apply_mode()
        self.assertEqual(self.sent()[n:], [])

    def test_zero_beat(self):
        rx = self.app.p4rx
        rx.mode.set("CW"); rx._apply_mode()
        dial = rx.rx.dial_if = int(C + 8000)
        rx.rx.hist = [(C, FS, r) for r in spectra([(dial + 163.0, 14), (dial + 900, 30)], 30)]
        rx.dl_khz.set(f"{(dial + rx._lo_hz()) / 1000:.3f}")
        self.assertTrue(rx.zero_beat())
        self.assertAlmostEqual(float(rx.dl_khz.get()) * 1000 - rx._lo_hz() - dial, 163, delta=2)
        rx.rx.hist = [(C, FS, r) for r in spectra([], 30)]
        self.assertFalse(rx.zero_beat())

    def test_pc_keyer_sends_planned_times(self):
        self.status(mode=1, tx=1)
        k = self.app.keyer
        k.set_mode(gui.Keyer.IAMBIC_B); k.set_wpm(20)
        self.app._cw_tx_active = True
        t = 5000.0
        while t < 6200:                                                 # dash held, called every 7 ms only
            k.tick(False, t < 5300, t)
            t += 7
        e = [l.split() for l in self.sent() if l.startswith("kt ")]
        d = np.diff([float(x[1]) for x in e])
        self.assertEqual([x[2] for x in e], ["1", "0", "1", "0"])
        np.testing.assert_allclose(d, [180, 60, 180], atol=0.02)

    def test_cw_memory_fills_the_fields(self):
        self.status(mode=1, tx=1)
        self.app.p4ft.call.set("ME1AA")
        self.app.p4log.v["call"].set("dx1aa")
        self.app.cw_mem_vars[0].set("{CALL} DE {MEIN} {RST} {NR}")
        self.app._cw_mem_send(0)
        self.wait(lambda: any(l.startswith("cwtext") for l in self.sent()))
        self.assertEqual(self.sent()[-1], "cwtext @18 DX1AA DE ME1AA 599 001")
        self.assertEqual(self.app.cw_nr_var.get(), 2)

    def test_missing_sx1280_never_keys_the_lr2021(self):
        line = STATUS.format(mode=0, tx=0, rf=0, pa="00", en=0).replace("txdev=sx", "txdev=sx sxmiss=1")
        self.receive(line)
        self.app._show_state()
        self.assertIn("gesperrt", self.app.strips[0].gate.cget("text"))
        n = len(self.sent())
        gui.messagebox.askokcancel.return_value = False
        self.app._toggle_ptt(); self.app._toggle_tune(); self.app._toggle_tx()
        self.assertEqual(self.sent()[n:], [])
        gui.messagebox.askokcancel.return_value = True
        self.app._toggle_ptt()
        self.assertEqual(self.sent()[n:], ["txdev lr"])                # changed over, but not keyed
        self.assertFalse(self.app.ptt_on_var.get())

    def test_refused_frequency_returns_to_the_display(self):
        self.status()
        self.app.set_tx_downlink_hz(10489650000)
        self.app._freq_t -= 5
        self.status()
        self.assertEqual(self.app.freq_khz_var.get(), "2400123.456")

    def test_ft_qso_is_logged_once_and_only_when_sent(self):
        ft = self.app.p4ft
        ft.call.set("ME1AA"); ft.dx_call.set("DX1AA"); ft._make_msgs(snr=-7); ft.txsel.set(5)
        for answer, n in (("ERR: TX not armed (tx 1)", 0), ("OK lrft ft8 f0=1500.0 carrier=1.0 Hz 79 symbols", 1),
                          ("OK lrft ft8 f0=1500.0 carrier=1.0 Hz 79 symbols", 1)):
            with patch.object(p4_ft, "ft8_tones", lambda m: "0" * 79), patch.object(ft, "_tx_offset", lambda: 0.0):
                ft._send_now()
            self.app.rx_queue.put(answer)
            self.app._poll_rx()
            self.assertEqual(len(self.app.p4log.qsos), n)
        self.assertEqual(self.app.p4log.qsos[0]["RST_SENT"], "-07")

    def qso(self, first, slow=1.4, slots=12):
        """A whole FT8 QSO in simulated time; the partner answers what it heard in the slot before. -> what I sent."""
        ft, now, sent, jobs = self.app.p4ft, [1766700000.0], [], []
        ft.call.set("ME1AA"); ft.grid.set("JO40"); ft.dx_call.set(""); ft._make_msgs(); ft.txsel.set(6); ft.txslot.set("1.")
        ft.autoseq.set(True); ft.tx_enable.set(True); ft.running = True; ft.tx_count = 0

        def partner():
            m = sent[-1][1].split() if sent and sent[-1][0] == int(now[0] // 15) - 1 else []
            return first if m[:1] == ["CQ"] else None if m[:2] != ["DX1AA", "ME1AA"] else {
                "RR73": "ME1AA DX1AA 73", "73": None}.get(m[2], "ME1AA DX1AA " + ("RR73" if m[2][0] == "R" else "R-09"))
        heard = {}

        def decode(_audio, _mode, t0, depth=3, _known=()):
            m = heard.get(int(t0 // 15))
            return [(-12, 0.3, 1500, m, False)] if m else []

        class Later:                                       # a decoder that takes its time
            def __init__(self, target, args=(), daemon=None):
                self.go = lambda: jobs.append((now[0] + (slow if len(args) > 3 else 3.3), target, args))
            start = property(lambda self: self.go)
        with patch.object(p4_ft.threading, "Thread", Later), patch.object(self.app, "utc", lambda: now[0]), \
                patch.object(ft.eng, "slot", lambda *a: np.zeros(8)), patch.object(ft.eng, "decode", decode), \
                patch.object(ft, "_send_now", lambda: (sent.append((int(now[0] // 15), ft.msgs[ft.txsel.get() - 1].get())),
                                                       setattr(ft, "tx_count", ft.tx_count + 1))):
            while now[0] < 1766700000 + 15 * slots:
                slot = int(now[0] // 15)
                if slot % 2 and slot not in heard:
                    heard[slot] = partner()
                for j in [j for j in jobs if j[0] <= now[0]]:
                    jobs.remove(j); j[1](*j[2])
                self.root.update()
                ft._tick_work()
                now[0] += 0.1
        ft.running = False; ft.tx_enable.set(False)
        return [(k - int(1766700000 // 15), m) for k, m in sent]

    def test_ft_qso_runs_by_itself_without_losing_a_slot(self):
        got = self.qso("ME1AA DX1AA JN58")
        self.assertEqual(got, [(0, "CQ ME1AA JO40"), (2, "DX1AA ME1AA -12"), (4, "DX1AA ME1AA RR73")])
        self.assertEqual(self.app.p4log.qsos[-1]["CALL"], "DX1AA")
        # the decoder late: the transmission waits for it, up to 1 s
        self.assertEqual([m.split()[-1] for _, m in self.qso("ME1AA DX1AA JN58", 2.1)][:3], ["JO40", "-12", "RR73"])

    def test_ft_refuses_a_tx_dial_beside_the_receiver(self):
        self.status()
        ft = self.app.p4ft
        ft.call.set("ME1AA"); ft._make_msgs(); ft.txsel.set(6)
        self.app.p4rx.dl_khz.set("10489540.500")
        for off, sent in ((2508, 0), (-1400, 0), (0, 1), (-300, 1)):     # a small TX offset stays inside the window
            self.app.freq_khz_var.set(self.app._fmt_khz(10489540500 + off - gui.QO100_LO_HZ))
            ft.tx_enable.set(True); n = len(self.sent())
            with patch.object(p4_ft, "ft8_tones", lambda m: "0" * 79):
                ft._send_now()
            self.assertEqual(sum(l.startswith("lrft") for l in self.sent()[n:]), sent)
            self.assertEqual(ft.tx_enable.get(), bool(sent))
        self.assertIn("TX = RX", str(ft.rows))
        ft.tx_enable.set(False)

    def test_ft_arms_and_disarms_tx(self):
        ft, now = self.app.p4ft, [1766700000.0]
        self.app.call_var.set("ME1AA"); ft._make_msgs(); ft.txsel.set(6)
        self.status()
        with patch.object(self.app, "utc", lambda: now[0]), patch.object(p4_ft, "ft8_tones", lambda m: "0" * 79), \
                patch.object(ft, "_tx_offset", lambda: 0.0):
            ft.tx_enable.set(True); ft._tx_toggle()
            self.assertEqual(self.sent(), ["tx 1"])
            ft._send_now()
            self.receive("OK lrft ft8 f0=1500.0 carrier=1.0 Hz 79 symbols")
            ft.tx_enable.set(False)                                      # e.g. the last 73 is on the air
            ft._arming()
            self.assertNotIn("tx 0", self.sent())                        # let it finish
            now[0] += 14
            ft._arming()
            self.assertEqual(self.sent()[-1], "tx 0")
            ft.tx_enable.set(True); ft.stop_tx()                         # the stop button does not wait
            self.assertEqual(self.sent()[-2:], ["tx 0", "lrtx stop"])
            self.app._set_tx_armed(True); ft.tx_enable.set(True); ft.tx_enable.set(False); ft._arming()
            self.assertTrue(self.app.tx_enabled_var.get())               # armed by hand before: stays
            ft.tx_enable.set(True); self.app._set_tx_armed(False); ft.armed -= 5; ft._arming()
            self.assertFalse(ft.tx_enable.get())                         # disarmed elsewhere: no more slots

    def test_ft_tone_moves_only_the_transmitter(self):
        self.status()
        ft, rx = self.app.p4ft, self.app.p4rx
        rx.dl_khz.set("10489540.000"); rx.retune(follow=False); rx.tx_to_rx()
        n, dial = len(self.sent()), rx.dl_khz.get()
        ft.set_tone(733.3)
        self.assertEqual((ft.offset.get(), rx.dl_khz.get(), self.sent()[n:]), ("733", dial, []))
        ft.set_tone(9000)
        self.assertEqual(float(ft.offset.get()), p4_ft.TX_HI - 50)
        p = np.ones(360); p[140:170] = 50; p[60:75] = 20
        f = p4_ft.free_spot(p, 10, 50)
        self.assertTrue(f + 50 <= 1400 or f >= 1700, f)
        self.assertLess(abs(f - 1500), 300)
        ft.fall._resized(type("E", (), {"width": 500}))
        rx.active = True
        rx.rx.hist = [(C, FS, r) for r in spectra([(C + 2000.0, 25)], 5)]; rx.rx.dial_if = C + 1000; rx.rx.rows_total += 5
        ft.fall.update(rx)
        rx.active = False
        self.assertAlmostEqual(int(np.argmax(ft.fall.p)) * 10, 1000, delta=15)

    def test_bridge_prepares_receiver_and_sound(self):
        self.status()
        self.app.p4digi.bridge.rxtab.goto(10489650.0, "USB")
        digi, rx, a = self.app.p4digi, self.app.p4rx, self.app
        a.en_bp_var.set(True); a.en_eq_var.set(True); a.en_comp_var.set(False)
        run = lambda on: lambda *_a: setattr(digi.bridge, "running", on)
        with patch.object(digi.bridge, "start", run(True)), patch.object(digi.bridge, "stop", run(False)), patch.object(rx, "toggle"):
            n = len(self.sent())
            digi.toggle()
            self.assertEqual((rx.mode.get(), float(rx.dl_khz.get()), rx.filt_name.get()), ("DIG", 10489540.0, "4 kHz"))
            self.assertEqual([l for l in self.sent()[n:] if l.startswith("enable")], ["enable bp 0", "enable eq 0"])
            self.assertAlmostEqual(rx._tx_dl(), 10489540000, delta=1)
            n = len(self.sent())
            digi.toggle()
            self.assertEqual([l for l in self.sent()[n:] if l.startswith("enable")], ["enable bp 1", "enable eq 1"])
            self.assertFalse(a.en_comp_var.get())
            digi.sync_dsp()
            self.assertEqual(len([l for l in self.sent()[n:] if l.startswith("enable")]), 2)

    def test_ft_compound_calls(self):
        for c, want in (("SP/OH4MS", True), ("DL1ABC", False), ("9A1AA", False), ("R3LO", False), ("F5RRS", False), ("OE2BRO", False),
                        ("DL1ABC/P", False), ("DL2026X", True), ("K1ABC", False), ("2E0ABC", False), ("S51AB", False)):
            self.assertEqual(p4_ft.compound(c), want, c)
        ft = self.app.p4ft
        ft.call.set("ME1AA"); ft.grid.set("JO40"); ft.dx_call.set("SP/OH4MS"); ft._make_msgs(snr=-4); ft.txsel.set(1); ft.tx_enable.set(True)
        self.assertEqual(ft.msgs[0].get(), "<SP/OH4MS> ME1AA JO40")
        ft._autoseq([(-4, 0.1, 1200, "ME1AA <...> -02", False)])
        self.assertEqual((ft.txsel.get(), ft.msgs[2].get()), (3, "<SP/OH4MS> ME1AA R-04"))
        ft._autoseq([(-4, 0.1, 1200, "<ME1AA> SP/OH4MS RR73", False)])
        self.assertEqual(ft.txsel.get(), 5)
        ft.tx_enable.set(False)

    def test_ft_decode_line_and_doubt(self):
        f = lambda l: p4_ft.DECODE_RE.match(l).groups()
        self.assertEqual(f("000003 -21  0.4 1500 ~  DL1OOO DK0XY R-12                   ? a2")[4:], ("DL1OOO DK0XY R-12", "?"))
        self.assertEqual(f("000004 -21  0.4 1500 ~  DL1OOO DK0XY R-12                     a2")[4:], ("DL1OOO DK0XY R-12", None))
        self.assertEqual(f("120000   4  0.4 1500 ~  CQ DX DK0XY JO31")[4:], ("CQ DX DK0XY JO31", None))
        ft = self.app.p4ft
        ft.call.set("ME1AA"); ft.dx_call.set("DX1AA"); ft.txsel.set(4); ft.tx_enable.set(True)
        ft._autoseq([(-22, 0.3, 1500, "ME1AA DX1AA 73", True)])
        self.assertTrue(ft.tx_enable.get())                              # a guess does not end the QSO
        ft.tx_enable.set(False)

    def test_logbook_entry(self):
        self.status()
        log = self.app.p4log
        log.v["call"].set("dx3cc")
        self.assertEqual(log.v["sent"].get(), "59")
        log.save()
        self.assertEqual(log.qsos[-1]["CALL"], "DX3CC")
        self.assertEqual(log.v["call"].get(), "")
        log.v["call"].set("DX3CC")
        self.assertIn("Schon 1×", log.info.get())

    def test_voice_memory_repeats_and_disarms(self):
        self.app.is_p4 = True
        self.status()
        v = self.app.p4voice
        p4_voice.save(v._path(0), b"\x01\x02" * 1600)                   # 0.2 s
        v._refresh()
        v.repeat.set(2); v.pause.set(2)
        with patch.object(p4_voice.VoiceSender, "LEAD", 0.1):
            v.play(0)
            self.assertIn("tx 1", self.sent())
            self.wait(lambda: not v.running() and self.sent()[-1] == "tx 0", 6)
        self.assertEqual(len(self.link.audio), 2 * 20)                   # 0.4 s each with the silence around it


    def test_utc_from_the_p4(self):
        a = self.app
        for d in (0.01, 0.2, 0.012, 0.011, 0.3):                         # round trips; the slow ones are inexact
            a._time_sent = 1000.0
            a._time_sink(f"TIME: utc={1000 + d / 2 + 0.5 + (0.1 if d > 0.1 else 0):.6f} valid=1", 1000.0 + d)
        self.assertAlmostEqual(a.utc_off, 0.5, delta=0.02)
        self.assertAlmostEqual(a.utc() - time.time(), 0.5, delta=0.02)
        a._time_sent = 1.0
        a._time_sink("TIME: utc=0.000000 valid=0", 1.0)
        self.assertIsNone(a.utc_off)

    def test_cat(self):
        self.status(tx=0)
        b = self.app.p4digi.bridge
        self.assertEqual(b.handle("f"), f"{self.app.p4rx._rx_dl():.0f}\n")
        self.assertEqual(b.handle("M CW 500"), "RPRT 0\n")
        self.assertEqual((self.app.p4rx.mode.get(), self.app.mode_var.get()), ("CW", "cw"))
        self.assertEqual(b.handle("T 1"), "RPRT 0\n")                    # CW: armed, not keyed
        self.assertIn("tx 1", self.sent())
        self.assertNotIn("key 1", self.sent())
        b._set_ptt(False)
        self.assertEqual(self.sent()[-1], "tx 0")
        b.handle("M USB 0")
        self.assertEqual(b.handle("T 1"), "RPRT 0\n")
        self.assertEqual(self.sent()[-1], "key 1")
        b.handle("T 0")
        self.assertEqual(self.sent()[-2:], ["key 0", "tx 0"])
        b.handle("L RFPOWER 0")
        self.assertEqual(self.sent()[-1], "txpwr -18")
        self.assertEqual(b.handle("Z 1"), "RPRT -11\n")
        self.app._sx_missing = True                                     # refused without a dialog
        n = len(self.sent())
        self.assertEqual(b.handle("T 1"), "RPRT -9\n")
        self.assertEqual((self.sent()[n:], b.ptt), ([], False))

    def test_band_sweep_covers_the_transponder(self):
        for fs in (125000, 250000):
            cs = p4_band.sweep_centres(fs, LO)
            f = np.arange(10489500000, 10490000001, 1000) - LO
            self.assertTrue((np.abs(f[:, None] - np.array(cs)) <= 0.4 * fs + 1300).any(axis=1).all())
        r = np.linspace(-10, 0, N) + np.where(np.arange(N) == 5000, 20, 0)
        g = p4_band.flatten(r)
        self.assertLess(np.abs(np.delete(g, 5000)[200:-200]).max(), 0.5)
        self.assertGreater(g[5000], 19)


for _n in [n for n in dir(_Base) if n.startswith("test_")]:             # the inherited tests run in their own file
    setattr(NewGuiTest, _n, None)
del _Base

if __name__ == "__main__":
    unittest.main()
