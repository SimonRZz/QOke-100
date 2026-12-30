# dynamic AM/AM + AM/PM of an SSB two-tone (RTL 2.4 MS/s capture). usage: ttfit.py file.u8 [f1 f2]
import sys, numpy as np
fs = 2.4e6; f1, f2 = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (700., 1900.)
r = np.memmap(sys.argv[1], np.uint8, mode="r"); z = r.astype(np.float32) - 127.5; z = z[0::2] + 1j * z[1::2]
B = int(0.05 * fs); pw = np.array([np.mean(np.abs(z[i:i + B]) ** 2) for i in range(0, len(z) - B, B)])
on = np.where(pw > 0.3 * np.percentile(pw, 90))[0]; z = z[(on[0] + 10) * B:(on[-1] - 4) * B][:int(6 * fs)]
n0 = 1 << 21; Z = np.abs(np.fft.fft(z[:n0] * np.hanning(n0))) ** 2; F = np.fft.fftfreq(n0, 1 / fs)
m = (F > 0) & (F < 150000); fk = F[np.where(m)[0][np.argmax(Z[m])]]
lv = lambda x: Z[np.abs(F - x) < 5].sum(); c0 = fk - f1 if lv(fk + f2 - f1) > lv(fk - (f2 - f1)) else fk - f2
D = 50; h = np.sinc(np.arange(-400, 401) / D * 0.25) * np.blackman(801); h /= h.sum()   # ~12 kHz LPF
y = np.convolve(z * np.exp(-2j * np.pi * c0 / fs * np.arange(len(z))), h, mode="same")[::D]; fs2 = fs / D
t = np.arange(len(y)) / fs2
# exact tone frequencies from a long FFT of y, then complex amplitudes fitted per 20 ms window (absorbs LO drift)
N = len(y); Y = np.abs(np.fft.fft(y * np.hanning(N))); FF = np.fft.fftfreq(N, 1 / fs2)
fr = [FF[np.argmax(np.where(np.abs(FF - f) < 30, Y, 0))] for f in (f1, f2)]
W = int(0.02 * fs2); x = np.zeros_like(y); lev = []
for s0 in range(0, N - W + 1, W):
    tt = t[s0:s0 + W]; X = np.stack([np.exp(2j * np.pi * f * tt) for f in fr], 1)
    A, *_ = np.linalg.lstsq(X, y[s0:s0 + W], rcond=None); x[s0:s0 + W] = X @ A; lev.append(np.abs(A))
y = y[:len(y) // W * W]; x = x[:len(y)]; lev = np.array(lev).mean(0)
print("c0 %+.1f Hz, tones %+.1f %+.1f Hz, levels %.1f / %.1f dB, residual %.1f dB" % (c0, fr[0], fr[1], 20*np.log10(lev[0]), 20*np.log10(lev[1]), 20 * np.log10(np.linalg.norm(y - x) / np.linalg.norm(x))))
pk = np.abs(x).max(); xd = 20 * np.log10(np.abs(x) / pk + 1e-9); q = y / np.where(np.abs(x) > 1e-9, x, 1)
print(" ideal dB | gain dB | phase deg | n")
for lo in range(-30, 0, 3):
    s = (xd >= lo) & (xd < lo + 3)
    if s.sum() < 50: continue
    g = np.median(np.abs(q[s])); p = np.degrees(np.angle(np.mean(q[s] / np.abs(q[s]))))
    print("  %+4d.. | %+6.2f  | %+6.1f    | %d" % (lo, 20 * np.log10(g), p, s.sum()))
# timing: which delay of |y| best matches |x|
for k in range(-3, 4):
    print("  delay %+d samples (%.0f us): |y| vs |x| corr %.4f" % (k, k / fs2 * 1e6, np.corrcoef(np.abs(np.roll(y, -k))[10:-10], np.abs(x)[10:-10])[0, 1]))
# separate delays of amplitude and phase of the ideal signal (fractional, via FFT), per-window complex gain refit
def fdel(v, tau):
    V = np.fft.fft(v); f = np.fft.fftfreq(len(v), 1 / fs2); return np.fft.ifft(V * np.exp(-2j * np.pi * f * tau))
amp, phs = np.abs(x), x / np.maximum(np.abs(x), 1e-12)
pu = np.unwrap(np.angle(x))
res = {}
for ta in np.arange(-80e-6, 81e-6, 20e-6):
    for tp in np.arange(-80e-6, 81e-6, 20e-6):
        m = np.real(fdel(amp, ta)) * np.exp(1j * np.real(fdel(pu, tp)))
        g = np.vdot(m, y) / np.vdot(m, m); res[(ta, tp)] = 20 * np.log10(np.linalg.norm(y - g * m) / np.linalg.norm(g * m))
k = min(res, key=res.get)
print("best: amplitude delay %+.0f us, phase delay %+.0f us -> residual %.1f dB (both 0: %.1f dB)" % (k[0] * 1e6, k[1] * 1e6, res[k], res[(0.0, 0.0)] if (0.0, 0.0) in res else np.nan))
for tp in (-40e-6, -20e-6, 0, 20e-6, 40e-6):
    print("  phase delay %+3.0f us: " % (tp * 1e6) + " ".join("%+.1f" % res.get((ta, tp), np.nan) for ta in np.arange(-80e-6, 81e-6, 20e-6)))
