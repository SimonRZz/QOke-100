# two.py cap.u8 f1 f2 : two-tone SSB analysis, drift of the measuring chain removed
import sys, numpy as np
FS=2.4e6; F1=float(sys.argv[2]); F2=float(sys.argv[3]); D=F2-F1
x=np.fromfile(sys.argv[1],np.uint8); print("ADC clip share %.4f%%"%(100*np.mean((x==0)|(x==255))))
x=x.astype(np.float32)-127.4; z=x[0::2]+1j*x[1::2]; del x
n=int(FS); mid=len(z)//2; s=np.abs(np.fft.fft(z[mid:mid+n]*np.hanning(n)))**2; f=np.fft.fftfreq(n,1/FS)
s[(f<20000)|(f>90000)]=0; k=np.argmax(s); fa=f[k]
lo = fa if s[np.argmin(np.abs(f-(fa+D)))] > s[np.argmin(np.abs(f-(fa-D)))] else fa-D   # lower tone
fc=lo-F1                                                                               # carrier position
k2=200; fs=FS/k2; y=z*np.exp(-2j*np.pi*fc*np.arange(len(z))/FS); y=y[:len(y)//k2*k2].reshape(-1,k2).mean(1); del z
a=np.convolve(np.abs(y)**2,np.ones(1200)/1200,'same'); m=a>a.max()*0.3; i0=np.argmax(m)+int(0.4*fs); i1=len(m)-np.argmax(m[::-1])-int(0.4*fs); y=y[i0:i1]
# drift: track lower tone per 0.25 s, integrate, remove
B=int(0.25*fs); fr=[]
for i in range(0,len(y)-B,B):
    seg=y[i:i+B]*np.exp(-2j*np.pi*F1*np.arange(i,i+B)/fs); S_=np.abs(np.fft.fft(seg,16*B))**2; ff=np.fft.fftfreq(16*B,1/fs)
    w=np.abs(ff)<30; fr.append(ff[w][np.argmax(S_[w])])
fr=np.array(fr); t=(np.arange(len(fr))+0.5)*B/fs; pc=np.polyfit(t,fr,3)
tt=np.arange(len(y))/fs; ph=2*np.pi*np.polyval(np.polyint(pc),tt); y=y*np.exp(-1j*ph)
print(f"carrier at {fc/1e3:+.3f} kHz, {len(y)/fs:.1f} s, chain drift {fr[0]:+.1f}..{fr[-1]:+.1f} Hz (removed)")
N=int(fs*4); nb=len(y)//N; F=np.fft.fftshift(np.fft.fftfreq(N,1/fs)); acc=0
for i in range(nb): acc=acc+np.fft.fftshift(np.abs(np.fft.fft(y[i*N:(i+1)*N]*np.hanning(N)))**2)
acc/=nb
def lv(fq,w=3): m=np.abs(F-fq)<w; return 10*np.log10(acc[m].max())
def pw(c,w): m=np.abs(F-c)<=w; return acc[m].sum()
L1,L2=lv(F1),lv(F2); T=10*np.log10((10**(L1/10)+10**(L2/10))/2); PEP=10*np.log10((10**(L1/20)+10**(L2/20))**2)
print(f"tones {L1-T:+.1f}/{L2-T:+.1f} dB;  purity (+-1 / +-40 Hz) f1 {100*pw(F1,1)/pw(F1,40):.0f}%  f2 {100*pw(F2,1)/pw(F2,40):.0f}%")
for nme,fq in [("carrier",0),("opp. sideband -f1",-F1),("opp. sideband -f2",-F2),("IMD3 2f1-f2",F1-D),("IMD3 2f2-f1",F2+D),
               ("IMD5 3f1-2f2",F1-2*D),("IMD5 3f2-2f1",F2+2*D),("IMD7",F1-3*D),("IMD7",F2+3*D)]:
    print(f"  {nme:18s} {fq:+6.0f} Hz {lv(fq)-T:+6.1f} dBc/tone {lv(fq)-PEP:+6.1f} dB PEP")
fl=np.median(10*np.log10(acc[(np.abs(F)>4500)&(np.abs(F)<5800)]))-PEP-10*np.log10(fs/N)
print(f"  floor 4.5-5.8 kHz: {fl:.0f} dB PEP/Hz;  restart sidebands f1+-3.33 Hz: {lv(F1+10/3,0.4)-L1:+.1f}/{lv(F1-10/3,0.4)-L1:+.1f} dB")
