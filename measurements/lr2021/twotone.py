# usage: python3 twotone.py capture.iq F1 F2 RATE   (rtl_sdr 2.4 MS/s, FC 939.95 MHz, signal ~+47.9 kHz)
# Two-tone analysis (rtl_sdr capture). Aligns on the strongest line; the other tone is +-(f2-f1).
import sys, numpy as np
FS=2.4e6; F1=float(sys.argv[2]); F2=float(sys.argv[3]); RATE=float(sys.argv[4]); d=F2-F1
raw=np.fromfile(sys.argv[1],dtype=np.uint8).astype(np.float32)-127.4
x=raw[0::2]+1j*raw[1::2]; x=x[48000:]
k=8; fs2=FS/k; f0=47.9e3                               # 300 kS/s, sees +-150 kHz
y=x*np.exp(-2j*np.pi*f0*np.arange(len(x))/FS); L=len(y)//k*k; z=y[:L].reshape(-1,k).mean(1)
# TX detection on a narrow (10 kS/s) copy: the wide one has too little SNR
zn=z[:len(z)//30*30].reshape(-1,30).mean(1); pn=np.convolve(np.abs(zn)**2,np.ones(100)/100,'same')
noise=np.median(pn[:int(1.0*fs2/30)]); on=pn>noise*4
a=(np.argmax(on)+int(0.3*fs2/30))*30; b=(len(on)-np.argmax(on[::-1])-int(0.3*fs2/30))*30; z=z[a:b]
B=int(0.25*fs2); nb=len(z)//B; w=np.hanning(B); NF=B; fr=np.fft.fftfreq(NF,1/fs2); ref=None; acc=0
for i in range(nb):
    s=np.abs(np.fft.fft(z[i*B:(i+1)*B]*w,NF))**2; j=np.argmax(s)
    if ref is None: ref=j
    acc=acc+np.roll(s,ref-j)
db=10*np.log10(acc/nb+1e-15); r0=fr[ref]
def at(f):   # level near f (relative frequency to the strongest line)
    m=np.abs(fr-(r0+f))<10; return db[m].max()
# which tone is the strongest?
off = -F1 if at(+d) > at(-d) else -F2                  # offset: frequency of 'carrier' relative to strongest
L1,L2=at(off+F1),at(off+F2); T=10*np.log10((10**(L1/10)+10**(L2/10))/2)
pep=10*np.log10(10**(L1/20)+10**(L2/20))*2             # PEP of two tones (amplitude sum)
fl=np.median(db[(np.abs(fr-r0)>500)&(np.abs(fr-r0)<60000)])
print(f"  tones {L1-T:+.1f}/{L2-T:+.1f} dB, floor {fl-T:.0f} dBc/{fs2/NF:.0f} Hz bin, {nb} x 0.25 s")
rows=[("carrier",0),("IMD3 2f1-f2",F1-d),("IMD3 2f2-f1",F2+d),("IMD5 3f1-2f2",F1-2*d),("IMD5 3f2-2f1",F2+2*d),
      ("IMD7",F1-3*d),("IMD7",F2+3*d),("image -f1",-F1),("image -f2",-F2),
      ("rate image f1-fs",F1-RATE),("rate image f2+fs",F2+RATE),("rate image f2-fs",F2-RATE),("rate image f1+fs",F1+RATE)]
for n,f in rows:
    if abs(f)<fs2/2-1000 and abs(off+f)<fs2/2-500: print(f"  {n:18s} {f:+9.0f} Hz {at(off+f)-T:+6.1f} dBc (per tone) {at(off+f)-pep:+6.1f} dB PEP")
