#!/usr/bin/env python3
# SX1280 dummy-load run while the LR2021 streams I/Q.
# usage: sxrun.py <tune|cw|ssb|off> <seconds<=25> <out.npy> [dbm<=12]
# Records the I/Q stream (complex64) and packet times; TX only within the window; always ends with tx 0.
import socket, struct, sys, threading, time, math, os
import numpy as np, serial

HDR = struct.Struct("<4sIQIIHH4x")
mode, secs, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
dbm = int(sys.argv[4]) if len(sys.argv) > 4 else 0
assert secs <= 25 and dbm <= 12
PRE, POST = 4.0, 3.0
AMP = float(os.environ.get("AMP", "0.35"))
TONES = [(float(a.split(":")[0]), float(a.split(":")[1]) if ":" in a else AMP) for a in os.environ.get("TONES", "700,1900").split(",")]

ser = serial.Serial(os.environ.get("P4PORT", "/dev/ttyACM0"), 921600, timeout=0.05)
lock = threading.Lock(); log = []; t0 = time.time()

def send(c):
    with lock: ser.write((c + "\r\n").encode())
    log.append("%6.2f > %s" % (time.time() - t0, c))

def reader(stop):
    buf = b""
    while not stop.is_set():
        d = ser.read(4096)
        if not d: continue
        buf += d
        while b"\n" in buf:
            l, buf = buf.split(b"\n", 1)
            s = l.decode("utf-8", "replace").strip()
            if s.startswith("!S"):
                import re
                for k in ("pwr", "txdev"):
                    m = re.search(r" %s=(\S+)" % k, s)
                    if m and k not in found: found[k] = m.group(1)
                st_times.append(time.time() - t0)
                import re
                m = re.search(r" gps=(\d)", s)
                if m and m.group(1) != getattr(reader, "g", None):
                    reader.g = m.group(1); log.append("%6.2f   [gps=%s]" % (time.time() - t0, m.group(1)))
            if s.startswith("GPSDO") and "gpsdo" in sys.argv[5:]:
                import re
                m = re.search(r"sig=\w+ fix=\w+ sats=\d+", s)
                if m: log.append("%6.2f   [%s]" % (time.time() - t0, m.group(0)))
            if s and not s.startswith(("!S", "!M", "!V", "GPSDO")) and "\xff" not in s:
                log.append("%6.2f   %s" % (time.time() - t0, s[:200]))

rec = []; chunks = []; st_times = []; found = {}   # found: power and TX path before the run, put back at the end
def udp(stop):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
    s.bind(("", 7302)); s.settimeout(0.3)
    while not stop.is_set():
        try: p, _ = s.recvfrom(4096)
        except socket.timeout: continue
        if len(p) < HDR.size: continue
        m, seq, fp, r, f, fl, n = HDR.unpack_from(p)
        rec.append((time.time() - t0, fp, n // 4)); chunks.append(p[HDR.size:HDR.size + n])

stop = threading.Event()
th = [threading.Thread(target=reader, args=(stop,), daemon=True), threading.Thread(target=udp, args=(stop,), daemon=True)]
for t in th: t.start()
try:
    send("status"); time.sleep(0.4)
    send("txdev sx"); time.sleep(0.3)
    send("txpwr %d" % dbm); time.sleep(0.2)
    if mode == "ssb": send("mode usb"); send("src pc")
    elif mode in ("cw", "tune"): send("mode cw")
    time.sleep(0.3)
    end_pre = time.time() + PRE
    while time.time() < end_pre:          # keep the host watchdog alive (status)
        time.sleep(0.5)
    ton = time.time() - t0
    if mode != "off": send("tx 1")
    if mode == "tune": send("tune 1")
    t_end = time.time() + secs; n = 0; ph1 = ph2 = 0.0; nextf = time.time(); kstate = False; knext = time.time()
    while time.time() < t_end:
        now = time.time()
        if mode == "ssb" and now >= nextf:   # two-tone 700/1900 Hz, 160 samples every 20 ms
            k = np.arange(160)
            if not isinstance(ph1, list): ph1 = [0.0] * len(TONES)
            x = sum(am * np.sin(ph1[i] + 2 * np.pi * fr / 8000 * k) for i, (fr, am) in enumerate(TONES))
            ph1 = [(ph1[i] + 2 * np.pi * fr / 8000 * 160) % (2 * np.pi) for i, (fr, am) in enumerate(TONES)]
            pcm = (x * 32767).astype("<i2").tobytes()
            with lock: ser.write(b"\xff\xa6" + bytes((160,)) + pcm)
            nextf += 0.02
        if mode == "cw" and now >= knext:    # 100 ms dits at 50 % for the first half, then key down
            if now < t_end - secs / 2: kstate = not kstate; send("key %d" % kstate); knext = now + 0.1
            elif not kstate: kstate = True; send("key 1"); knext = t_end
        if mode != "ssb" and now - getattr(sys, "_last_ka", 0) > 0.5:
            send("status"); sys._last_ka = now
            if "gpsdo" in sys.argv[5:] and int(now * 2) % 4 == 0: send("gpsdo")
        time.sleep(0.002)
    toff = time.time() - t0
finally:
    send("key 0"); send("tune 0"); send("tx 0"); time.sleep(0.5)
    send("tx 0"); time.sleep(0.3)
send("sx stat"); time.sleep(POST)
stop.set(); [t.join(1) for t in th]
send("txdev " + found.get("txdev", "lr"))
if "pwr" in found: time.sleep(0.2); send("txpwr " + found["pwr"])
time.sleep(0.3); ser.close()
for l in log:
    if "> status" not in l: print(l)
if len(st_times) > 2:
    g = np.diff(np.array(st_times)); k = int(np.argmax(g))
    print("status replies %d, max interval %.2f s at %.1f s" % (len(st_times), g[k], st_times[k]))
if rec:
    a = np.array(rec); dt = np.diff(a[:, 0])
    print("packets %d, median %.2f ms, gaps>20ms: %s" % (len(a), 1e3 * np.median(dt),
          ", ".join("%.2fs:%.0fms" % (a[i, 0], 1e3 * dt[i]) for i in np.where(dt > 0.02)[0]) or "none"))
    jumps = np.where(np.diff(a[:, 1]) != a[:-1, 2])[0]
    print("index jumps (lost/inserted pairs): %d" % len(jumps))
    iq = np.frombuffer(b"".join(chunks), dtype="<i2").astype(np.float32).reshape(-1, 2)
    np.save(out, {"iq": (iq[:, 0] + 1j * iq[:, 1]).astype(np.complex64), "t": a, "ton": ton, "toff": toff}, allow_pickle=True)
    print("ton %.2f toff %.2f, saved %s" % (ton, toff, out))
else:
    print("no I/Q packets")
