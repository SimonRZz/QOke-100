#!/usr/bin/env python3
"""P4 serial smoke test. RF is only used with --rf-test and a dummy load."""

import argparse
import math
import re
import struct
import time

import serial


def exchange(port, command, delay=0.15):
    port.write((command + "\r\n").encode("ascii"))
    time.sleep(delay)
    return port.read_all().decode("ascii", "replace")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--rf-test", action="store_true",
                        help="brief CW and SSB at -18 dBm; only with dummy load")
    parser.add_argument("--mic-test", action="store_true",
                        help="read built-in microphone meter with RF disabled")
    parser.add_argument("--settings-test", action="store_true",
                        help="restore defaults and save them to NVS with RF disabled")
    args = parser.parse_args()
    with serial.Serial(args.port, 921600, timeout=0.2, write_timeout=1) as port:
        time.sleep(1.5)
        port.reset_input_buffer()
        port.write(b"\r\n")
        print(exchange(port, "get", .4))
        status = exchange(port, "status")
        print(status)
        print(exchange(port, "gpsdo"))
        print(exchange(port, "diag"))
        if not re.search(r"!S board=p4 .*gps=1 .*rf=0 codec=1", status):
            raise RuntimeError("P4, GPS, codec or idle RF status not verified")
        if args.mic_test:
            print(exchange(port, "tx 0"))
            print(exchange(port, "src mic", 1.5))
            print(exchange(port, "src pc"))
        if args.settings_test:
            print(exchange(port, "tx 0"))
            print(exchange(port, "defaults"))
            saved = exchange(port, "save")
            print(saved)
            if "OK saved to flash" not in saved:
                raise RuntimeError("NVS save failed")
            config = exchange(port, "get")
            print(config)
            if "config=flash" not in config:
                raise RuntimeError("Firmware did not report saved configuration")
        if not args.rf_test:
            return
        try:
            print(exchange(port, "txpwr -18"))
            print(exchange(port, "mode cw"))
            print(exchange(port, "tx 1"))
            time.sleep(.2)
            print(exchange(port, "key 1", .2))
            cw = exchange(port, "status")
            print(cw)
            if not re.search(r"!S board=p4 .*rf=1", cw):
                raise RuntimeError("LR2021 did not enter CW TX")
            cw_diag = exchange(port, "diag")
            print(cw_diag)
            if "lr_active=1" not in cw_diag:
                raise RuntimeError("LR2021 run not active")
            print(exchange(port, "key 0"))
            print(exchange(port, "mode usb"))
            time.sleep(.2)
            # 1 kHz at low level, 1 s of 8 kHz PCM frames.
            for frame in range(50):
                pcm = b"".join(struct.pack("<h", int(2000 * math.sin(
                    2 * math.pi * 1000 * (frame * 160 + i) / 8000)))
                    for i in range(160))
                port.write(b"\xff\xa6\xa0" + pcm)
                if frame == 25:
                    port.write(b"status\r\n")
                time.sleep(.02)
            ssb = port.read_all().decode("ascii", "replace")
            print(ssb)
            if not re.search(r"!S board=p4 .*rf=1", ssb):
                raise RuntimeError("SSB test audio did not key the radio")
            print(exchange(port, "diag"))
            print(exchange(port, "status"))
        finally:
            print(exchange(port, "stop"))
            print(exchange(port, "tx 0"))
            print(exchange(port, "status"))


if __name__ == "__main__":
    main()
