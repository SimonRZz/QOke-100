// SSB/CW demodulator, see rx_dsp.h. Port of p4_rx.Demod (numpy) to C.
#include "rx_dsp.h"

#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#define FS1 25000              // demodulator rate (as in p4_rx.py)
#define N_MAX 4096             // largest band-pass FFT
#define AGC_BLOCK_S 0.008f     // AGC block, 8 ms
#define AGC_HANG 50            // blocks (0.4 s)
#define AGC_DECAY 0.985f       // per block (~10 dB/s)
#define PI_D 3.14159265358979323846

typedef struct { float re, im; } cpx;

struct rx_dsp {
    uint32_t fs_in, fs_out, dec;
    // mixer
    double off_hz;
    cpx rot, step;
    unsigned renorm;
    // decimating FIR (real taps on complex data), history stored twice
    int ntap1;
    float *h1;
    cpx *hist;
    int hpos, dcnt;
    // band-pass, overlap-save
    rx_dsp_mode mode;
    float lo, hi, pitch;
    int M, N, L;
    cpx *H, *work, *ovl, *inq, *tw;
    float *kw_long, *kw_short;  // Kaiser(8) windows for 2049 and 1025 taps, computed once
    int inq_n;
    // resampler 25 k -> fs_out
    double rs_pos, rs_step, trim_ppm;
    float rs_h[4];             // last four 25 kS/s samples (cubic interpolation)
    // AGC
    int blk, blk_n, hang;
    float *blkbuf;
    float agc, target, gain, vol_amp;
    uint32_t dropped;
    // noise blanker on the input I/Q (p4_rx.P4Receiver._blank)
    bool nb_on;
    float nb_thr, nb_ref;
    uint32_t nb_blanked;
    // spectral noise reduction on the audio (p4_rx.SpectralNR, 512 points at 16 kHz)
    bool nr_on;
    float nr_level;
    int nr_n;
    int nr_frames, nr_len;     // nr_len: transform in use
    float *nr_in, *nr_ola, *nr_win, *nr_noise, *nr_smooth, *nr_prev, *nr_tmp;   // nr_smooth: mean presence probability
    cpx *nr_buf, *nr_tw;
};

#define NR_N 512               // speech; CW: NR_CW_N
#define NR_CW_N 1024
#define NR_MAX NR_CW_N
#define NR_H 128               // 75 % overlap
#define NR_BINS (NR_MAX / 2 + 1)      // buffers
#define NR_INIT 8              // frames averaged for the first noise estimate
#define NR_XI_H1 31.6228f      // SNR assumed for "speech present" (15 dB)
#define NR_XI_MIN 0.01995f     // -17 dB
#define NR_DD 0.97f            // weight of the previous frame in the prior SNR
#define NR_AL 0.894f           // smoothing of the noise per frame (8 ms)
#define NR_LSA 145             // exp(E1(v)/2) over log2(v) = -14 .. 4, steps of 1/8
static float nr_lsa[NR_LSA];
#define NB_CHUNK 256

static void nr_reset(rx_dsp *d);

// k-th smallest (destroys a)
static float select_k(float *a, int n, int k)
{
    int lo = 0, hi = n - 1;
    while (lo < hi) {
        float piv = a[(lo + hi) / 2];
        int i = lo, j = hi;
        while (i <= j) {
            while (a[i] < piv) i++;
            while (a[j] > piv) j--;
            if (i <= j) { float t = a[i]; a[i] = a[j]; a[j] = t; i++; j--; }
        }
        if (k <= j) hi = j;
        else if (k >= i) lo = i;
        else return a[k];
    }
    return a[k];
}

// ---------------------------------------------------------------- helpers
static double bessel_i0(double x)
{
    double s = 1, t = 1;
    for (int k = 1; k < 60; k++) {
        t *= (x / (2.0 * k)) * (x / (2.0 * k));
        s += t;
        if (t < 1e-12 * s) break;
    }
    return s;
}

// exp(E1(v)/2) for the noise reduction (series below 1, continued fraction above)
static void lsa_table(void)
{
    for (int i = 0; i < NR_LSA; i++) {
        double v = pow(2.0, i / 8.0 - 14), e;
        if (v < 1) {
            double t = -1;
            e = -0.5772156649 - log(v);
            for (int k = 1; k < 30; k++) { t *= -v / k; e += t / k; }
        } else {
            double f = 0;
            for (int k = 60; k > 0; k--) f = k / (1 + k / (v + f));
            e = exp(-v) / (v + f);
        }
        nr_lsa[i] = (float)exp(e / 2);
    }
}

static double sinc(double x) { return x == 0 ? 1.0 : sin(PI_D * x) / (PI_D * x); }

static void fft_twiddles(cpx *tw, int n)
{
    for (int k = 0; k < n / 2; k++) {
        double a = -2.0 * PI_D * k / n;
        tw[k].re = (float)cos(a);
        tw[k].im = (float)sin(a);
    }
}

// In-place radix-2 FFT. inverse: conjugated twiddles, no scaling.
static void fft(cpx *x, int n, const cpx *tw, int inverse)
{
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { cpx t = x[i]; x[i] = x[j]; x[j] = t; }
    }
    for (int len = 2; len <= n; len <<= 1) {
        int half = len >> 1, stride = n / len;
        for (int i = 0; i < n; i += len) {
            for (int k = 0; k < half; k++) {
                cpx w = tw[k * stride];
                if (inverse) w.im = -w.im;
                cpx a = x[i + k], b = x[i + k + half];
                cpx t = {b.re * w.re - b.im * w.im, b.re * w.im + b.im * w.re};
                x[i + k].re = a.re + t.re;
                x[i + k].im = a.im + t.im;
                x[i + k + half].re = a.re - t.re;
                x[i + k + half].im = a.im - t.im;
            }
        }
    }
}

static void update_step(rx_dsp *d)
{
    double f = d->off_hz - (d->mode == RX_DSP_CW ? d->pitch : 0.0);
    double a = -2.0 * PI_D * f / d->fs_in;
    d->step.re = (float)cos(a);
    d->step.im = (float)sin(a);
}

// Band-pass design as p4_rx.FftFilter.set_band: Kaiser(8) low-pass of half the
// width, shifted to the band centre. Single precision (the P4 has no double FPU);
// the window is precomputed.
static void design_band(rx_dsp *d)
{
    float lo, hi;
    switch (d->mode) {
    case RX_DSP_LSB: lo = -d->hi; hi = -d->lo; break;
    case RX_DSP_CW: lo = d->pitch - d->lo / 2; hi = d->pitch + d->lo / 2; break;
    default: lo = d->lo; hi = d->hi; break;
    }
    if (lo > hi) { float t = lo; lo = hi; hi = t; }
    int M = d->mode == RX_DSP_CW ? 1025 : 2049;
    int N = M == 1025 ? 2048 : 4096;
    const float *kw = M == 1025 ? d->kw_short : d->kw_long;
    float half = (hi - lo) / 2.0f;
    if (half < 10.0f) half = 10.0f;
    float centre = (lo + hi) / 2.0f, sum = 0;
    float *tmp = (float *)d->work;          // real taps first, in the work buffer
    const float k = 2.0f * half / FS1, pi = (float)PI_D;
    for (int n = 0; n < M; n++) {
        float x = k * (n - (M - 1) / 2.0f);
        float v = (x == 0 ? 1.0f : sinf(pi * x) / (pi * x)) * kw[n];
        tmp[n] = v;
        sum += v;
    }
    // band shift by a recursive phasor (renormalised), no large sin/cos arguments
    float a = 2.0f * pi * centre / FS1;
    cpx r = {1, 0}, st = {cosf(a), sinf(a)};
    for (int n = 0; n < M; n++) {
        float v = tmp[n] / sum;
        d->H[n].re = v * r.re;
        d->H[n].im = v * r.im;
        cpx t = {r.re * st.re - r.im * st.im, r.re * st.im + r.im * st.re};
        if ((n & 255) == 255) { float m = 1.0f / sqrtf(t.re * t.re + t.im * t.im); t.re *= m; t.im *= m; }
        r = t;
    }
    for (int n = M; n < N; n++) d->H[n].re = d->H[n].im = 0;
    bool resize = N != d->N;
    if (resize) fft_twiddles(d->tw, N);
    d->M = M; d->N = N; d->L = N - M + 1;
    fft(d->H, N, d->tw, 0);
    if (resize) {               // overlap and input queue hold raw input: keep them unless the size changes
        memset(d->ovl, 0, sizeof(cpx) * (N_MAX / 2));
        d->inq_n = 0;
    }
}

static float *kaiser(int M)
{
    float *w = malloc(sizeof(float) * M);
    if (!w) return NULL;
    double i0b = bessel_i0(8.0);
    for (int n = 0; n < M; n++) {
        double r = 2.0 * n / (M - 1) - 1.0;
        w[n] = (float)(bessel_i0(8.0 * sqrt(1.0 - r * r)) / i0b);
    }
    return w;
}

// ---------------------------------------------------------------- public
rx_dsp *rx_dsp_new(uint32_t fs_in, uint32_t fs_out)
{
    if (fs_in < FS1 || fs_in % FS1 || fs_out < 8000 || fs_out > FS1) return NULL;
    rx_dsp *d = calloc(1, sizeof(*d));
    if (!d) return NULL;
    d->fs_in = fs_in; d->fs_out = fs_out; d->dec = fs_in / FS1;
    d->ntap1 = d->dec > 5 ? 63 * (int)d->dec / 5 * 2 + 1 : 63;   // as p4_rx.Demod.set_fs
    d->h1 = malloc(sizeof(float) * d->ntap1);
    d->hist = calloc(2 * d->ntap1, sizeof(cpx));
    d->H = malloc(sizeof(cpx) * N_MAX);
    d->work = malloc(sizeof(cpx) * N_MAX);
    d->ovl = calloc(N_MAX / 2, sizeof(cpx));
    d->inq = malloc(sizeof(cpx) * N_MAX);
    d->tw = malloc(sizeof(cpx) * N_MAX / 2);
    d->blk = (int)(fs_out * AGC_BLOCK_S + 0.5f);
    d->blkbuf = malloc(sizeof(float) * d->blk);
    d->nr_in = malloc(sizeof(float) * NR_MAX);
    d->nr_ola = malloc(sizeof(float) * NR_MAX);
    d->nr_win = malloc(sizeof(float) * NR_MAX);
    d->nr_noise = malloc(sizeof(float) * NR_BINS);
    d->nr_smooth = malloc(sizeof(float) * NR_BINS);
    d->nr_prev = malloc(sizeof(float) * NR_BINS);
    d->nr_tmp = malloc(sizeof(float) * 2 * NR_BINS);
    d->nr_buf = malloc(sizeof(cpx) * NR_MAX);
    d->nr_tw = malloc(sizeof(cpx) * NR_MAX / 2);
    d->kw_long = kaiser(2049);
    d->kw_short = kaiser(1025);
    if (!d->nr_in || !d->nr_ola || !d->nr_win || !d->nr_noise || !d->nr_smooth || !d->nr_prev || !d->nr_tmp ||
        !d->nr_buf || !d->nr_tw || !d->kw_long || !d->kw_short || !d->h1 || !d->hist || !d->H || !d->work || !d->ovl || !d->inq || !d->tw || !d->blkbuf) {
        rx_dsp_free(d);
        return NULL;
    }
    // decimation low-pass: Blackman, 9 kHz (p4_rx.lowpass)
    double sum = 0;
    for (int n = 0; n < d->ntap1; n++) {
        double m = n - (d->ntap1 - 1) / 2.0, k = 2.0 * PI_D * n / (d->ntap1 - 1);
        double w = 0.42 - 0.5 * cos(k) + 0.08 * cos(2 * k);
        d->h1[n] = (float)(sinc(2.0 * 9000.0 / fs_in * m) * w);
        sum += d->h1[n];
    }
    for (int n = 0; n < d->ntap1; n++) d->h1[n] = (float)(d->h1[n] / sum);
    d->mode = RX_DSP_USB; d->lo = 200; d->hi = 2900; d->pitch = 700;
    d->target = 0.5f; d->gain = 1.0f; d->agc = 1e-4f;
    rx_dsp_set_volume(d, 70);
    d->N = 0;
    design_band(d);
    lsa_table();
    d->nb_thr = 8.0f; d->nr_level = 0.5f;
    nr_reset(d);
    rx_dsp_restart(d);
    return d;
}

void rx_dsp_free(rx_dsp *d)
{
    if (!d) return;
    free(d->h1); free(d->hist); free(d->H); free(d->work); free(d->ovl);
    free(d->inq); free(d->tw); free(d->blkbuf); free(d->kw_long); free(d->kw_short);
    free(d->nr_in); free(d->nr_ola); free(d->nr_win); free(d->nr_noise); free(d->nr_smooth);
    free(d->nr_prev); free(d->nr_tmp); free(d->nr_buf); free(d->nr_tw);
    free(d);
}

void rx_dsp_restart(rx_dsp *d)
{
    d->rot.re = 1; d->rot.im = 0; d->renorm = 0;
    memset(d->hist, 0, sizeof(cpx) * 2 * d->ntap1);
    d->hpos = 0; d->dcnt = 0;
    memset(d->ovl, 0, sizeof(cpx) * (N_MAX / 2));
    d->inq_n = 0;
    d->rs_pos = 0;
    memset(d->rs_h, 0, sizeof(d->rs_h));
    d->rs_step = (double)FS1 / d->fs_out / (1.0 + d->trim_ppm * 1e-6);
    d->blk_n = 0;
    if (d->nr_in) nr_reset(d);
    update_step(d);
}

void rx_dsp_set_mode(rx_dsp *d, rx_dsp_mode mode, float lo, float hi)
{
    const bool cw = (d->mode == RX_DSP_CW) != (mode == RX_DSP_CW);
    d->mode = mode; d->lo = lo; d->hi = hi;
    if (cw) nr_reset(d);
    design_band(d);
    update_step(d);
}

void rx_dsp_config(rx_dsp *d, rx_dsp_mode mode, float lo, float hi, float pitch)
{
    bool same = d->mode == mode && d->lo == lo && d->hi == hi && (mode != RX_DSP_CW || d->pitch == pitch);
    const bool cw = (d->mode == RX_DSP_CW) != (mode == RX_DSP_CW);
    d->mode = mode; d->lo = lo; d->hi = hi; d->pitch = pitch;
    if (cw) nr_reset(d);
    if (!same) design_band(d);
    update_step(d);
}

void rx_dsp_set_pitch(rx_dsp *d, float hz)
{
    d->pitch = hz;
    if (d->mode == RX_DSP_CW) design_band(d);
    update_step(d);
}

void rx_dsp_set_offset(rx_dsp *d, double hz) { d->off_hz = hz; update_step(d); }
void rx_dsp_set_agc_target(rx_dsp *d, float t) { d->target = t; }
void rx_dsp_set_af_gain_db(rx_dsp *d, float db) { d->gain = powf(10.0f, db / 20.0f); }

void rx_dsp_set_volume(rx_dsp *d, int vol)
{
    if (vol < 0) vol = 0;
    if (vol > 100) vol = 100;
    d->vol_amp = vol ? powf(10.0f, (vol - 100) * 0.3f / 20.0f) : 0.0f;   // 100 = 0 dB, 70 = -9 dB, 1 = -30 dB
}

void rx_dsp_set_trim_ppm(rx_dsp *d, double ppm)
{
    d->trim_ppm = ppm;
    d->rs_step = (double)FS1 / d->fs_out / (1.0 + ppm * 1e-6);
}

rx_dsp_stat rx_dsp_get_stat(const rx_dsp *d)
{
    rx_dsp_stat s = {.agc = d->agc, .dropped = d->dropped, .taps = (uint32_t)d->M, .nb_blanked = d->nb_blanked};
    s.delay_ms = 1000.0f * ((d->ntap1 - 1) / 2.0f / d->fs_in + (d->M - 1) / 2.0f / FS1 +
                            (float)d->L / FS1 + (float)d->blk / d->fs_out + (d->nr_on ? (float)d->nr_len / d->fs_out : 0));
    return s;
}

// ---------------------------------------------------------------- processing
static size_t agc_push(rx_dsp *d, float v, int16_t *out, size_t n, size_t max)
{
    d->blkbuf[d->blk_n++] = v;
    if (d->blk_n < d->blk) return n;
    d->blk_n = 0;
    float pk = 0;
    for (int i = 0; i < d->blk; i++) {
        float a = fabsf(d->blkbuf[i]);
        if (a > pk) pk = a;
    }
    if (pk > d->agc) { d->agc = pk; d->hang = AGC_HANG; }
    else if (d->hang > 0) d->hang--;
    else { d->agc *= AGC_DECAY; if (d->agc < 1e-7f) d->agc = 1e-7f; }
    float g = d->target / d->agc * d->gain;
    for (int i = 0; i < d->blk; i++) {
        float y = tanhf(d->blkbuf[i] * g) * 0.95f * d->vol_amp * 32767.0f;
        if (n < max) out[n++] = (int16_t)lrintf(y);
        else d->dropped++;
    }
    return n;
}

static void nr_reset(rx_dsp *d)
{
    const int n = d->mode == RX_DSP_CW ? NR_CW_N : NR_N;
    if (n != d->nr_len) {
        d->nr_len = n;
        for (int i = 0; i < n; i++) d->nr_win[i] = sqrtf(0.5f - 0.5f * cosf(2.0f * (float)PI_D * i / n));
        fft_twiddles(d->nr_tw, n);
    }
    memset(d->nr_in, 0, sizeof(float) * NR_MAX);
    memset(d->nr_ola, 0, sizeof(float) * NR_MAX);
    d->nr_n = n - NR_H;
    d->nr_frames = 0;
}

// Gains for CW (p4_rx.CwNR): tones by their presence over ~1 s (kept in nr_prev), times the keying of the moment.
static void nr_cw_gain(rx_dsp *d, const float *P, float *G, int bins, float floor_g)
{
    float *lg = d->nr_prev, *q = d->nr_noise;
    if (d->nr_frames == 1) for (int k = 0; k < bins; k++) lg[k] = 1;
    float m1 = 0, m0 = 0;                           // presence of the bins k - 2 and k - 1
    for (int k = 0; k <= bins; k++) {
        float m = 0, s = 0;
        if (k < bins) {
            float a = P[k], b = q[k];
            if (k) { a += 0.5f * P[k - 1]; b += 0.5f * q[k - 1]; }
            if (k < bins - 1) { a += 0.5f * P[k + 1]; b += 0.5f * q[k + 1]; }
            const float r = a / b;
            lg[k] = 0.992f * lg[k] + 0.008f * (r < 30 ? r : 30);
            m = (lg[k] - 1.35f) / 1.5f;
            m = m < 0 ? 0 : m > 1 ? 1 : m;
            s = r > 60 ? 1.0f : 1.0f / (1.0f + expf(-1.2f * (r - 2.0f)));
            G[k] = s;
        }
        if (k) {                                    // a tone opens its neighbours too
            const float w = fmaxf(m0, fmaxf(m1, m));
            G[k - 1] = floor_g + (1 - floor_g) * w * G[k - 1];
        }
        m1 = m0; m0 = m;
    }
}

// One audio sample into the noise reduction; finished hops go on to the AGC.
static size_t nr_push(rx_dsp *d, float v, int16_t *out, size_t n, size_t max)
{
    if (!d->nr_on) return agc_push(d, v, out, n, max);
    d->nr_in[d->nr_n++] = v;
    const int N = d->nr_len == NR_CW_N ? NR_CW_N : NR_N, bins = N / 2 + 1;
    if (d->nr_n < N) return n;
    // MMSE noise estimate with the speech presence probability (Gerkmann/Hendriks 2012) and log-spectral
    // amplitude gain (Ephraim/Malah 1985), as p4_rx.SpectralNR; see there for the why.
    const float floor_g = powf(10.0f, -(8.0f + 12.0f * d->nr_level) / 20.0f);
    for (int i = 0; i < N; i++) d->nr_buf[i] = (cpx){d->nr_in[i] * d->nr_win[i], 0};
    memmove(d->nr_in, d->nr_in + NR_H, sizeof(float) * (N - NR_H));
    d->nr_n = N - NR_H;
    fft(d->nr_buf, N, d->nr_tw, 0);
    float *P = d->nr_tmp, *xi = P + NR_BINS, sum = 0;
    for (int k = 0; k < bins; k++) {
        P[k] = d->nr_buf[k].re * d->nr_buf[k].re + d->nr_buf[k].im * d->nr_buf[k].im + 1e-12f;
        sum += P[k];
    }
    if (d->nr_frames < NR_INIT) {
        if (sum < bins * 1e-10f) {               // silence (start, filter latency) tells nothing
            for (int i = 0; i < NR_H; i++) n = agc_push(d, 0.0f, out, n, max);
            return n;
        }
        if (!d->nr_frames)
            for (int k = 0; k < bins; k++) { d->nr_noise[k] = d->nr_prev[k] = 0; d->nr_smooth[k] = 0.5f; }
        d->nr_frames++;
        for (int k = 0; k < bins; k++) d->nr_noise[k] += (P[k] - d->nr_noise[k]) / d->nr_frames;
    }
    for (int k = 0; k < bins; k++) {
        float q = d->nr_noise[k], e = P[k] / q * (NR_XI_H1 / (1 + NR_XI_H1));
        float p = e > 40 ? 1.0f : 1.0f / (1.0f + (1.0f + NR_XI_H1) * expf(-e));
        d->nr_smooth[k] = 0.9f * d->nr_smooth[k] + 0.1f * p;
        if (d->nr_smooth[k] > 0.99f && p > 0.99f) p = 0.99f;                 // never stuck after a jump of the level
        q = NR_AL * q + (1 - NR_AL) * (p * q + (1 - p) * P[k]);
        if (q < 1e-12f) q = 1e-12f;
        d->nr_noise[k] = q;
        float g = P[k] / q;
        if (g > 1e3f) g = 1e3f;
        xi[k] = NR_DD * d->nr_prev[k] / q + (1 - NR_DD) * (g > 1 ? g - 1 : 0);
        if (xi[k] < NR_XI_MIN) xi[k] = NR_XI_MIN;
    }
    if (d->mode == RX_DSP_CW) {
        nr_cw_gain(d, P, xi, bins, floor_g);
        for (int k = 0; k < bins; k++) {
            d->nr_buf[k].re *= xi[k]; d->nr_buf[k].im *= xi[k];
            if (k > 0 && k < N / 2) { d->nr_buf[N - k].re *= xi[k]; d->nr_buf[N - k].im *= xi[k]; }
        }
    } else {
    float x0 = xi[0];                               // previous bin, unsmoothed
    for (int k = 0; k < bins; k++) {
        float x = 0.5f * xi[k] + 0.25f * (x0 + xi[k < bins - 1 ? k + 1 : k]);
        x0 = xi[k];
        float g = P[k] / d->nr_noise[k], w = x / (1 + x);
        if (g > 1e3f) g = 1e3f;
        int i = (int)((log2f(fmaxf(w * g, 1e-9f)) + 14.0f) * 8.0f + 0.5f);
        float G = w * nr_lsa[i < 0 ? 0 : i >= NR_LSA ? NR_LSA - 1 : i];
        if (G > 1) G = 1;
        d->nr_prev[k] = G * G * P[k];
        if (G < floor_g) G = floor_g;
        d->nr_buf[k].re *= G; d->nr_buf[k].im *= G;
        if (k > 0 && k < N / 2) { d->nr_buf[N - k].re *= G; d->nr_buf[N - k].im *= G; }
    }
    }
    fft(d->nr_buf, N, d->nr_tw, 1);
    for (int i = 0; i < N; i++) d->nr_ola[i] += d->nr_buf[i].re * (2.0f * NR_H / N / N) * d->nr_win[i];
    for (int i = 0; i < NR_H; i++) n = agc_push(d, d->nr_ola[i], out, n, max);
    memmove(d->nr_ola, d->nr_ola + NR_H, sizeof(float) * (N - NR_H));
    memset(d->nr_ola + N - NR_H, 0, sizeof(float) * NR_H);
    return n;
}

void rx_dsp_set_nr(rx_dsp *d, bool on, float level)
{
    if (on && !d->nr_on) nr_reset(d);
    d->nr_on = on;
    d->nr_level = level < 0 ? 0 : level > 1 ? 1 : level;
}

void rx_dsp_set_nb(rx_dsp *d, bool on, float thr)
{
    if (on && !d->nb_on) d->nb_ref = 0;
    d->nb_on = on;
    d->nb_thr = thr < 2 ? 2 : thr;
}

static size_t band_block(rx_dsp *d, int16_t *out, size_t n, size_t max)
{
    int M1 = d->M - 1, N = d->N, L = d->L;
    memcpy(d->work, d->ovl, sizeof(cpx) * M1);
    memcpy(d->work + M1, d->inq, sizeof(cpx) * L);
    memcpy(d->ovl, d->work + N - M1, sizeof(cpx) * M1);
    fft(d->work, N, d->tw, 0);
    for (int k = 0; k < N; k++) {
        cpx a = d->work[k], h = d->H[k];
        d->work[k].re = a.re * h.re - a.im * h.im;
        d->work[k].im = a.re * h.im + a.im * h.re;
    }
    fft(d->work, N, d->tw, 1);
    float scale = 1.0f / N;
    for (int i = 0; i < L; i++) {
        float *h = d->rs_h;                             // real part = demodulated audio
        h[0] = h[1]; h[1] = h[2]; h[2] = h[3]; h[3] = d->work[M1 + i].re * scale;
        while (d->rs_pos < 1.0) {                       // Catmull-Rom between h[1] and h[2]
            float t = (float)d->rs_pos;
            float v = h[1] + 0.5f * t * (h[2] - h[0] + t * (2.0f * h[0] - 5.0f * h[1] + 4.0f * h[2] - h[3] +
                                                          t * (3.0f * (h[1] - h[2]) + h[3] - h[0])));
            n = nr_push(d, v, out, n, max);
            d->rs_pos += d->rs_step;
        }
        d->rs_pos -= 1.0;
    }
    return n;
}

// Noise blanker for one chunk: marks impulses above thr x the running median
// magnitude, widened by +-3 samples (as p4_rx._blank).
static void nb_mark(rx_dsp *d, const int16_t *iq, size_t m, uint8_t *hit)
{
    float mag[NB_CHUNK], tmp[NB_CHUNK];
    for (size_t i = 0; i < m; i++) {
        float a = iq[2 * i], b = iq[2 * i + 1];
        mag[i] = tmp[i] = a * a + b * b;                     // squared: compare with thr^2
    }
    float med = select_k(tmp, (int)m, (int)m / 2);
    d->nb_ref = d->nb_ref > 0 ? 0.9f * d->nb_ref + 0.1f * sqrtf(med) : sqrtf(med);
    float lim = d->nb_thr * d->nb_ref;
    lim *= lim;
    memset(hit, 0, m);
    for (size_t i = 0; i < m; i++)
        if (mag[i] > lim) {
            size_t a = i >= 3 ? i - 3 : 0, b = i + 3 < m ? i + 3 : m - 1;
            for (size_t j = a; j <= b; j++) hit[j] = 1;
        }
}

size_t rx_dsp_process(rx_dsp *d, const int16_t *iq, size_t pairs, int16_t *out, size_t out_max)
{
    size_t n = 0;
    const int T = d->ntap1;
    uint8_t hit[NB_CHUNK];
    size_t c0 = 0, cm = 0;
    for (size_t p = 0; p < pairs; p++) {
        if (p >= c0 + cm) {                                  // next chunk for the blanker
            c0 = p;
            cm = pairs - p < NB_CHUNK ? pairs - p : NB_CHUNK;
            if (d->nb_on) nb_mark(d, iq + 2 * c0, cm, hit);
        }
        float xr = iq[2 * p] * (1.0f / 32768.0f), xi = iq[2 * p + 1] * (1.0f / 32768.0f);
        if (d->nb_on && hit[p - c0]) { xr = xi = 0; d->nb_blanked++; }
        cpx r = d->rot;
        cpx y = {xr * r.re - xi * r.im, xr * r.im + xi * r.re};
        d->rot.re = r.re * d->step.re - r.im * d->step.im;
        d->rot.im = r.re * d->step.im + r.im * d->step.re;
        if (++d->renorm >= 1024) {
            d->renorm = 0;
            float m = 1.0f / sqrtf(d->rot.re * d->rot.re + d->rot.im * d->rot.im);
            d->rot.re *= m; d->rot.im *= m;
        }
        d->hist[d->hpos] = d->hist[d->hpos + T] = y;
        d->hpos = (d->hpos + 1) % T;
        if (++d->dcnt < (int)d->dec) continue;
        d->dcnt = 0;
        // newest sample is at hist[hpos + T - 1]; h1 is symmetric, so order does not matter
        const cpx *w = d->hist + d->hpos;
        float sr = 0, si = 0;
        for (int k = 0; k < T; k++) { sr += d->h1[k] * w[k].re; si += d->h1[k] * w[k].im; }
        d->inq[d->inq_n].re = sr;
        d->inq[d->inq_n].im = si;
        if (++d->inq_n == d->L) {
            d->inq_n = 0;
            n = band_block(d, out, n, out_max);
        }
    }
    return n;
}
