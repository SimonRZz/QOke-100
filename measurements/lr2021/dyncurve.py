#!/usr/bin/env python3
"""Dynamic AM/AM and AM/PM curve from a two-tone capture (rtl_sdr, sig two, f1/f2).

The output's two fundamentals are fitted per 0.1 s block (common drift tracked); the ideal
input is rebuilt from them with equal tone amplitudes (as sent). Every output sample is then
compared with the ideal input: complex gain z / x, averaged coherently per input-radius bin.
Input radius in I/Q units: peak of the two-tone = AMP.

usage: dyncurve.py capture.iq --f1 700 --f2 1900 --amp 56 [--prev pd.csv] [--out dcurve.csv] [--pd pd.csv]
--prev: the table that was active during the capture; the new table is composed with it.
"""
import argparse
import numpy as np

FS = 2.4e6
N = 64


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("iq")
    ap.add_argument("--f1", type=float, default=700)
    ap.add_argument("--f2", type=float, default=1900)
    ap.add_argument("--amp", type=float, default=56)
    ap.add_argument("--fc-offset", type=float, default=47.9e3)
    ap.add_argument("--prev", default=None)
    ap.add_argument("--out", default="dcurve.csv")
    ap.add_argument("--pd", default="pd.csv")
    ap.add_argument("--norm", type=float, default=None, help="radius whose output stays (default 0.9*amp)")
    a = ap.parse_args()

    raw = np.fromfile(a.iq, dtype=np.uint8).astype(np.float32) - 127.4
    x = (raw[0::2] + 1j * raw[1::2])[48000:]
    k = 60; fs = FS / k                                         # 40 kS/s
    y = x * np.exp(-2j * np.pi * a.fc_offset * np.arange(len(x)) / FS)
    L = len(y) // k * k; z = y[:L].reshape(-1, k).mean(1)
    sm = np.convolve(np.abs(z) ** 2, np.ones(4000) / 4000, "same"); noise = np.median(sm[: int(1.0 * fs)])
    on = sm > noise * 4; t0 = np.argmax(on) + int(0.5 * fs); t1 = len(on) - np.argmax(on[::-1]) - int(0.2 * fs)
    z = z[t0:t1]
    # block-wise fit of the two fundamentals; the stronger line gives the drifting offset
    B = int(0.1 * fs); d = a.f2 - a.f1
    xin = np.zeros(len(z), complex); used = np.zeros(len(z), bool)
    NF = 1 << 15; fr = np.fft.fftfreq(NF, 1 / fs)
    for s in range(0, len(z) - B, B):
        seg = z[s:s + B]; sp = np.abs(np.fft.fft(seg * np.hanning(B), NF))
        j = np.argmax(sp); fa = fr[j]
        # is the strongest line f1 or f2? check which neighbour (+d or -d) carries the other tone
        up = sp[np.argmin(np.abs(fr - (fa + d)))]; dn = sp[np.argmin(np.abs(fr - (fa - d)))]
        g1 = fa if up > dn else fa - d                          # frequency of f1 in this block
        t = np.arange(B) / fs
        # refine g1 with a small grid search on the fit residual
        best = None
        for df in np.arange(-6, 6.01, 0.5):
            e1 = np.exp(2j * np.pi * (g1 + df) * t); e2 = np.exp(2j * np.pi * (g1 + df + d) * t)
            A = np.c_[e1, e2]; c, *_ = np.linalg.lstsq(A, seg, rcond=None)
            r = np.linalg.norm(seg - A @ c)
            if best is None or r < best[0]: best = (r, c, e1, e2)
        _, c, e1, e2 = best
        m = (abs(c[0]) + abs(c[1])) / 2                         # equal tones at the input
        xin[s:s + B] = m * (np.exp(1j * np.angle(c[0])) * e1 + np.exp(1j * np.angle(c[1])) * e2)
        used[s:s + B] = True
    z = z[used]; xi = xin[used]
    rin = np.abs(xi) / np.abs(xi).max() * a.amp                # input radius in I/Q units
    gain = z / np.where(np.abs(xi) > 1e-9, xi, 1e-9)
    bins = np.clip(np.round(rin).astype(int), 0, N - 1)
    G = np.full(N, np.nan, complex); cnt = np.zeros(N, int)
    for b in range(N):
        m = bins == b; cnt[b] = m.sum()
        if cnt[b] > 50:
            # coherent mean of z * conj(x) / |x|^2 weighted by |x|^2 (= sum z conj x / sum |x|^2)
            G[b] = np.sum(z[m] * np.conj(xi[m])) / np.sum(np.abs(xi[m]) ** 2)
    ref = int(round(0.9 * a.amp)) if a.norm is None else int(a.norm)
    G = G / G[ref]
    out = np.abs(G) * np.arange(N); phs = np.degrees(np.angle(G))
    np.savetxt(a.out, np.c_[np.arange(N), out, phs, cnt], fmt="%.4f", delimiter=",", header="in,out,phase_deg,count")
    print(f"{len(z)} samples, gain normalised at radius {ref}")
    for i in list(range(0, 12, 2)) + list(range(12, int(a.amp) + 1, 4)):
        if not np.isnan(out[i]): print(f"  in {i:2d}: out {out[i]:6.2f} ({20*np.log10(max(abs(G[i]),1e-6)):+5.1f} dB) phase {phs[i]:+6.1f} deg  n={cnt[i]}")

    # new table: for wanted r find the radius u to send so that |G(u)| u = r; phase -arg G(u)
    valid = ~np.isnan(out)
    ui = np.arange(N)[valid]; uo = np.maximum.accumulate(out[valid]); up = phs[valid]
    want = np.arange(N, dtype=float)
    u = np.interp(want, uo, ui)
    beyond = want > uo[-1]
    u[beyond] = ui[-1] + (want[beyond] - uo[-1])               # beyond the measured range: unit gain
    u = np.clip(u, 0, 63)                                      # the chip saturates near radius 64
    ph = -np.interp(u, ui, up)
    if a.prev:   # the capture already went through prev: compose (send prev(u) for wanted r)
        pv = np.loadtxt(a.prev, delimiter=",", comments="#")
        pr, pp = pv[:, 1], pv[:, 2]
        u2 = np.interp(u, np.arange(N), pr); ph = ph + np.interp(u, np.arange(N), pp); u = u2
    np.savetxt(a.pd, np.c_[np.arange(N), u, ph], fmt="%.3f", delimiter=",", header="wanted,input,phase_deg")
    print(f"table -> {a.pd}: " + " ".join(f"{r}:{u[r]:.1f}/{ph[r]:+.0f}" for r in (2, 4, 8, 16, 24, 32, 40, 48, 56, 63)))


if __name__ == "__main__":
    main()
