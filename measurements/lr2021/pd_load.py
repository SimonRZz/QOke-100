#!/usr/bin/env python3
"""Load a predistortion table (curve.py --pd output) into the P4: lrtx pd <i> <r> <deg>, then lrtx pd on|off.
usage: pd_load.py pd.csv [--port /dev/ttyACM0] [--off]"""
import argparse
import time

import numpy as np
import serial

ap = argparse.ArgumentParser()
ap.add_argument("csv")
ap.add_argument("--port", default="/dev/ttyACM0")
ap.add_argument("--off", action="store_true", help="load but leave predistortion off")
a = ap.parse_args()
t = np.loadtxt(a.csv, delimiter=",", comments="#")
with serial.Serial(a.port, 921600, timeout=0.2) as p:
    time.sleep(0.3); p.reset_input_buffer()
    ok = 0
    for i, r, ph in t:
        p.write(f"lrtx pd {int(i)} {r:.3f} {ph:.2f}\r\n".encode()); time.sleep(0.03)
        ok += p.read_all().decode("ascii", "replace").count("OK pd")
    p.write(f"lrtx pd {'off' if a.off else 'on'}\r\n".encode()); time.sleep(0.2)
    print(f"{ok}/{len(t)} entries acknowledged;", [l for l in p.read_all().decode("ascii", "replace").splitlines() if "pd=" in l or "OK pd" in l or "ERR" in l][-1:])
