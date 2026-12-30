import socket, sys, time
# usage: p4cmd.py "cmd1" "cmd2" ...   each cmd: wait N s for replies (cmd may be "sleep:N")
import serial
class S:
    def __init__(s): s.p = serial.Serial(__import__("os").environ.get("P4PORT","/dev/ttyACM0"), 921600, timeout=0.3)
    def settimeout(s, t): pass
    def recv(s, n):
        d = s.p.read(n)
        if not d: raise socket.timeout
        return d
    def sendall(s, b): s.p.write(b)
    def close(s): s.p.close()
s = S()
s.settimeout(0.3)
def drain(t):
    end = time.time() + t; buf = b""
    while time.time() < end:
        try:
            d = s.recv(65536)
            if not d: break
            buf += d
        except socket.timeout:
            pass
    for l in buf.decode("utf-8", "replace").splitlines():
        if l.startswith(("!S", "!M", "!V", "BL:")) or not l.strip() or l[:1] == "\xff":
            continue
        print("  " + l[:300])
drain(0.5)
for c in sys.argv[1:]:
    if c.startswith("sleep:"):
        time.sleep(float(c[6:])); continue
    wait = 2.0
    if "@" in c: c, w = c.rsplit("@", 1); wait = float(w)
    print(">", c); s.sendall((c + "\r\n").encode()); drain(wait)
s.close()
