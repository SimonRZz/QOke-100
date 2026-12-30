# RTL-SDR (2.4 MS/s, fc 900.2 MHz) view of the SX1280 via Ham It Down. usage: rtlana.py file.u8 t0 t1 tune|ssb [c0_hz]
import sys, numpy as np
fn, t0, t1, kind = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
c0 = float(sys.argv[5]) if len(sys.argv) > 5 else 50015.0
fs = 2.4e6; r = np.memmap(fn, np.uint8, mode="r")
a, b = int(t0 * fs) * 2, int(t1 * fs) * 2
z = (r[a:b].astype(np.float32) - 127.5); z = z[0::2] + 1j * z[1::2]
if kind == "ssb":   # window: where the signal is on (power in 50 ms blocks above half of the maximum)
    B = int(0.05 * fs); pw = np.array([np.mean(np.abs(z[i:i + B]) ** 2) for i in range(0, len(z) - B, B)])
    on = np.where(pw > 0.3 * np.percentile(pw, 90))[0]; z = z[(on[0] + 10) * B:(on[-1] - 4) * B]
    # tones: strongest line and its partner 1200 Hz away
    n0 = 1 << 20; Z = np.abs(np.fft.fftshift(np.fft.fft(z[:n0] * np.hanning(n0)))) ** 2; F = np.fft.fftshift(np.fft.fftfreq(n0, 1 / fs))
    m = (F > 0) & (F < 150000); k = np.where(m)[0][np.argmax(Z[m])]; fk = F[k]
    lv = lambda x: Z[np.abs(F - x) < 5].sum()
    c0 = fk - 700 if lv(fk + 1200) > lv(fk - 1200) else fk - 1900
    print("window %.1f s, c0 %+.1f Hz" % (len(z) / fs, c0))
z *= np.exp(-2j * np.pi * c0 / fs * np.arange(len(z)))           # carrier -> 0 Hz
D = 50; h = np.sinc(np.arange(-400, 401) / D) * np.blackman(801); h /= h.sum()
y = np.convolve(z, h, mode="valid")[::D]; fs2 = fs / D            # 48 kS/s
n = 1 << 15; w = np.blackman(n); f = np.fft.fftshift(np.fft.fftfreq(n, 1 / fs2))
P = np.zeros(n); c = 0
for s in range(0, len(y) - n, n // 2): P += np.abs(np.fft.fftshift(np.fft.fft(y[s:s + n] * w))) ** 2; c += 1
P /= c; fl = np.median(P); db = lambda v: 10 * np.log10(v)
def pk(fc, sp=20):
    m = np.abs(f - fc) < sp; k = np.where(m)[0][np.argmax(P[m])]; return f[k], db(P[np.abs(f - f[k]) < 4].sum())
print("%d spectra, RBW %.1f Hz, ADC peak %.0f" % (c, fs2 / n * 1.73, np.abs(z).max()))
if kind == "tune":
    fc, pc = pk(0, 200); print("carrier %+.1f Hz, %.1f dB over floor" % (fc, pc - db(fl)))
    for off in (10170, -10170, 20340, -20340, 1000, -1000, 5000, -5000):
        fo, po = pk(fc + off, 300); print("  %+6d: %+.0f Hz %+.1f dBc" % (off, fo - fc, po - pc))
    for off in (100, 300, 1000, 3000, 10000):
        m = np.abs(f - fc - off) < 15; print("  noise +%d Hz: %.1f dBc/Hz" % (off, db(P[m].mean() / (fs2 / n * 1.73)) - pc))
else:
    L = {"700": 700, "1900": 1900, "opp-700": -700, "opp-1900": -1900, "IMD3-500": -500, "IMD3 3100": 3100,
         "IMD5-1700": -1700, "IMD5 4300": 4300, "carrier": 0, "+10.17k": 10170 + 1900,
         "img-14100": -14100, "img-15300": -15300, "img+16700": 16700, "img+17900": 17900}
    res = {k: pk(o, 25) for k, o in L.items()}; ref = max(res["700"][1], res["1900"][1])
    print("  " + " | ".join("%s %+.1f" % (k, v[1] - ref) for k, v in res.items()))
    o = (np.abs(f - 1300) > 1500) & (np.abs(f) < 20000); k = np.where(o)[0][np.argmax(P[o])]
    inb = (f > 200) & (f < 2800); oob = (np.abs(f - 1300) > 3000) & (np.abs(f) < 8000)
    print("  worst outside 0..2800: %+.0f Hz %+.1f dB; power 3-8 kHz off vs in-band %+.1f dB" % (f[k], db(P[np.abs(f - f[k]) < 4].sum()) - ref, db(P[oob].sum() / P[inb].sum())))
