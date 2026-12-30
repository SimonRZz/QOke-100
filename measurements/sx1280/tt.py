#!/usr/bin/python3
# One two-tone run into the 60 dB chain with RTL capture, one result line.
# usage: tt.py "label" "cmd1;cmd2;..." [tones] [secs<=12]
import sys, subprocess, os, re, time
D = os.path.dirname(os.path.abspath(__file__)); S = os.environ.get("SXWORK", "/tmp"); P = "/usr/bin/python3"
label, cmds = sys.argv[1], [c for c in sys.argv[2].split(";") if c.strip()]
tones = sys.argv[3] if len(sys.argv) > 3 else "700:0.35,1900:0.35"
secs = min(12, float(sys.argv[4])) if len(sys.argv) > 4 else 12
if cmds:
    o = subprocess.run([P, D + "/p4cmd.py"] + [c + "@0.3" for c in cmds], capture_output=True, text=True).stdout
    if "ERR" in o: print(label, "CMD ERR", o.strip()[:200]); sys.exit(1)
u8 = S + "/rtl_tt.u8"
rtl = subprocess.Popen(["rtl_sdr", "-f", "900200000", "-s", "2400000", "-g", "20", "-n", str(2400000 * 20), u8],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
time.sleep(1)
env = dict(os.environ, TONES=tones)
o = subprocess.run(["timeout", "45", P, D + "/sxrun.py", "ssb", str(secs), S + "/g_tt.npy", "12"], capture_output=True, text=True, env=env).stdout
late = re.search(r"ring underruns \d+|late \d+", o); late = late.group(0).replace("ring underruns", "ru") if late else "ru ?"
rtl.wait(timeout=60)
a = subprocess.run(["timeout", "120", P, D + "/rtlana.py", u8, "0", "20", "ssb"], capture_output=True, text=True).stdout
for f in (u8, S + "/g_tt.npy"):
    if os.path.exists(f): os.remove(f)
v = {k: float(x) for k, x in re.findall(r"(IMD3-500|IMD3 3100|IMD5-1700|IMD5 4300|opp-700|opp-1900|img-14100) ([+-][\d.]+)", a)}
oob = re.search(r"in-band ([+-][\d.]+)", a)
if len(v) < 4: print(label, "ANALYSIS FAIL", a[-300:]); sys.exit(1)
worst = max(v["IMD3-500"], v["IMD3 3100"], v["IMD5-1700"], v["IMD5 4300"])
print("%-34s %s | IMD3 %+.1f %+.1f | IMD5 %+.1f %+.1f | worst %+.1f | oob %s | opp %+.1f %+.1f | img %+.1f" % (
    label, late, v["IMD3-500"], v["IMD3 3100"], v["IMD5-1700"], v["IMD5 4300"], worst, oob.group(1) if oob else "?",
    v.get("opp-700", 0), v.get("opp-1900", 0), v.get("img-14100", 0)), flush=True)
