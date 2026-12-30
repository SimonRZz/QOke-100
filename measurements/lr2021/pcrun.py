# pcrun.py <secs> <level> [pre-cmd ...] : lrssb iq with PC audio (two-tone 700/1900) streamed over serial
import sys, time, serial, numpy as np, threading
T=float(sys.argv[1]); L=float(sys.argv[2]); pre=sys.argv[3:]
p=serial.Serial("/dev/ttyACM0",921600,timeout=0.05); out=[]
def rd():
    while not stop: out.append(p.read(4096))
stop=False; th=threading.Thread(target=rd); th.start()
def cmd(c,w=0.3): p.write((c+"\r\n").encode()); time.sleep(w)
for c in pre+["lrssb set iq_src audio","lrssb set vox 0",f"lrssb set iq_ms {int(T*1000)}","tx 1"]: cmd(c)
n=int((T+1.5)*8000); t=np.arange(n)/8000; x=(L/2*(np.sin(2*np.pi*700*t)+np.sin(2*np.pi*1900*t))*32767).astype('<i2')
N=160; t0=time.time(); started=False
for i in range(0,n,N):
    if not started and i>=1600: p.write(b"lrssb iq\r\n"); started=True
    p.write(bytes([0xFF,0xA6,N])+x[i:i+N].tobytes())
    d=t0+(i+N)/8000-time.time()
    if d>0: time.sleep(d)
cmd("tx 0",0.5); cmd("lrssb iq show",1.5); cmd("lrssb set iq_src two"); cmd("lrssb set vox 1")
stop=True; th.join()
for l in b"".join(out).decode(errors="replace").splitlines():
    if l.startswith(("OK","ERR","LRSSB iq last","LRSSB iq src","!M")) and "!M" not in l[:2]: print(" ",l[:200])
