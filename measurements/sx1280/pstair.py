# AM/AM + AM/PM per power setting from the sx ptest staircase (5 ms full / 5 ms step), RTL 2.4 MS/s.
# usage: pstair.py file.u8 pwr [out.npy]
import sys, numpy as np
fs = 2.4e6; pwr = int(sys.argv[2]); NL = pwr + 18                      # steps -18..pwr-1 (pwr itself = reference)
r = np.fromfile(sys.argv[1], np.uint8).astype(np.float32) - 127.5; z = r[0::2] + 1j * r[1::2]
B = 240; nb = len(z) // B                                                 # 0.1 ms blocks
pw = (np.abs(z[:nb * B]) ** 2).reshape(nb, B).mean(1)
on = np.where(pw > 0.01 * pw.max())[0]; s0, s1 = on[0] + 300, on[-1] - 300
n = 1 << 21; Z = np.abs(np.fft.fft(z[s0 * B:s0 * B + n])); f = np.fft.fftfreq(n, 1 / fs); fc = f[np.argmax(Z)]
z = z * np.exp(-2j * np.pi * fc / fs * np.arange(len(z))); c = z[:nb * B].reshape(nb, B).mean(1)
from numpy.lib.stride_tricks import sliding_window_view as sw
lmax = np.r_[np.zeros(150), sw(pw, 301).max(1), np.zeros(150)]           # local full power (+-15 ms)
low = pw < 0.88 * lmax                                                    # step levels <= -0.6 dB
runs = []; i = s0
while i < s1:
    if low[i]:
        j = i
        while j < s1 and low[j]: j += 1
        if 35 < j - i < 65: runs.append((i, j))
        i = j
    else: i += 1
st = np.array([a for a, b in runs]); d = np.diff(st)
rel = np.array([c[a + 10:b - 3].mean() / (0.5 * (c[a - 45:a - 3].mean() + c[b + 10:b + 45].mean())) for a, b in runs])
db = 20 * np.log10(np.abs(rel))
# level index: next run 10 ms later = next level; the lowest level starts a cycle
lvl = np.full(len(runs), -1)
starts = [i for i in range(len(runs)) if db[i] < -27]
for s in starts:
    L = 0; lvl[s] = 0
    for i in range(s + 1, len(runs)):
        if db[i] < -27: break
        L += round(d[i - 1] / 100); lvl[i] = L
print("fc %+.0f Hz, %d step runs, %d cycles, spacing hist %s" % (fc, len(runs), len(starts), dict(zip(*np.unique(np.round(d / 100), return_counts=True)))))
out = np.full((NL + 1, 2), np.nan); out[NL] = (0, 0)
print(" set dBm | meas dB rel %+d | error dB | phase deg (spread)  n" % pwr)
for L in range(NL):
    v = rel[lvl == L]
    if not len(v): continue
    g = 20 * np.log10(np.abs(v).mean()); p = np.degrees(np.angle(v.mean())); out[L] = (g, p)
    print("  %+3d    |  %+6.2f        | %+5.2f   | %+6.2f (%.2f)  %d" % (L - 18, g, g - (L - 18 - pwr), p, np.degrees(np.angle(v)).std(), len(v)))
if len(sys.argv) > 3: np.save(sys.argv[3], out)
