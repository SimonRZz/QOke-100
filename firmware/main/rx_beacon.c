// Beacon lock on the P4, see rx_beacon.h. Port of p4_rx.find_beacon / BeaconLock.
#include "rx_beacon.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"

#define NFFT 1024
#define FS1 31250              // after stage 1: rate / d1 (d1 = 4 at 125 k, 8 at 250 k)
#define D2 4                   // -> 7812.5 Hz (7.6 Hz bins, as the GUI)
#define T1MAX 63               // stage 1: 8 * d1 - 1 taps
#define T2 63
#define WIN 2500.0             // search half-width around the expected tone (Hz)
#define THR_DB 8.0f
#define AVG 0.125f             // exponential average per FFT (131 ms): ~1 s
// BeaconLock constants (p4_rx.py)
#define CONFIRM 4
#define DEADBAND 1.0            // Hz: smaller errors are left alone (was 3; FT8 tones are 6.25 Hz apart)
#define SLEW 2.0
#define FAST 40.0
#define TRACK 50.0             // Hz: larger errors after lock need a keyed confirmation (was 1500:
                               // in a beacon gap the lock followed SSB stations off by kHz)
#define PI_F 3.14159265358979f
// Coarse search: no beacon in the window for SCAN_IDLE s (e.g. a wrong stored
// correction, the LNB after a cold start) -> move the window in SCAN_STEP steps
// up to +-SCAN_N/2 * SCAN_STEP and take a lock only on the keyed tone pair.
#define SCAN_STEP 5000.0       // Hz, 2 * WIN: the windows join up
#define SCAN_N 9               // 0, +1, -1, ... +-4 steps: +-20 kHz
#define SCAN_IDLE 10           // s without the beacon before the search starts
#define SCAN_DWELL 5           // measurements per position (10 while candidates are seen)

typedef struct { float re, im; } cpx;

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static volatile bool enabled;
static double lo_nom = 9750000000.0, corr = 1500.0;
static volatile uint32_t changes;

// loop state
static bool locked;
static double rate_hz, last_err;
static int miss, ncand;
static double cand[8];
static float snr;
static const char *state = "off";
static int scan_i, scan_idle, scan_dwell;   // coarse search position and timers
static double scan_if, win_if;              // wanted / applied window offset (Hz, IF)

// signal chain
static uint32_t fs_in, centre;
static double mix_off;                  // IF of the window centre minus LR2021 centre
static cpx rot = {1, 0}, step = {1, 0};
static unsigned renorm;
static float h1[T1MAX], h2[T2];
static cpx z1[2 * T1MAX], z2[2 * T2];
static int p1, p2, c1, c2, D1 = 4, T1 = 31;
static cpx buf[NFFT], work[NFFT], tw[NFFT / 2];
static int nbuf;
static float pwr[NFFT], hann[NFFT];
static int nspec;
// The last RAW spectra (~1 s): the beacon is keyed F1A, so the power moves
// between its two tones; a steady carrier (test generator, spur with its
// phase-noise skirt 400 Hz away) never does. Used to accept a new lock.
#define NRAW 8
static float raw[NRAW][NFFT];
static int nraw;
static bool keyed_seen;                 // a candidate of the current confirmation was keyed
static bool ready;

static void lowpass(float *h, int n, float cut, float fs)
{
    double s = 0;
    for (int i = 0; i < n; i++) {
        float m = i - (n - 1) / 2.0f, x = 2.0f * cut / fs * m;
        float w = 0.42f - 0.5f * cosf(2 * PI_F * i / (n - 1)) + 0.08f * cosf(4 * PI_F * i / (n - 1));
        h[i] = (x == 0 ? 1.0f : sinf(PI_F * x) / (PI_F * x)) * w;
        s += h[i];
    }
    for (int i = 0; i < n; i++) h[i] /= (float)s;
}

static void fft(cpx *x, int n)
{
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { cpx t = x[i]; x[i] = x[j]; x[j] = t; }
    }
    for (int len = 2; len <= n; len <<= 1) {
        int half = len >> 1, stride = n / len;
        for (int i = 0; i < n; i += len)
            for (int k = 0; k < half; k++) {
                cpx w = tw[k * stride], a = x[i + k], b = x[i + k + half];
                cpx t = {b.re * w.re - b.im * w.im, b.re * w.im + b.im * w.re};
                x[i + k] = (cpx){a.re + t.re, a.im + t.im};
                x[i + k + half] = (cpx){a.re - t.re, a.im - t.im};
            }
    }
}

static void init_tables(void)
{
    if (ready) return;
    for (int k = 0; k < NFFT / 2; k++) tw[k] = (cpx){cosf(-2 * PI_F * k / NFFT), sinf(-2 * PI_F * k / NFFT)};
    for (int i = 0; i < NFFT; i++) hann[i] = 0.5f - 0.5f * cosf(2 * PI_F * i / NFFT);
    ready = true;
}

static double lo_total(void) { return lo_nom + corr; }

// Expected IF of the window centre (lower tone + half the tone spacing).
static void retarget(void)
{
    win_if = scan_if;
    double f_if = RX_BEACON_HZ - lo_total() + RX_BEACON_SHIFT / 2 + win_if;
    mix_off = f_if - (double)centre;
    if (!fs_in) return;
    float a = (float)(-2.0 * M_PI * fmod(mix_off / fs_in, 1.0));
    step = (cpx){cosf(a), sinf(a)};
}

static void reset_loop(void)
{
    locked = false; rate_hz = 0; miss = 0; ncand = 0; last_err = NAN; snr = 0;
    scan_i = 0; scan_idle = 0; scan_dwell = 0; scan_if = 0;
}

// Next coarse search position inside the LR2021 window (DSP task, outside the lock).
static void scan_next(void)
{
    double base = mix_off - win_if;                          // window offset without search
    for (int n = 0; n < SCAN_N; n++) {
        scan_i = (scan_i + 1) % SCAN_N;
        double o = ((scan_i + 1) / 2) * SCAN_STEP * (scan_i % 2 ? 1 : -1);
        if (fabs(base + o) <= 0.4 * fs_in - WIN - 1000) { scan_if = o; break; }
    }
    scan_dwell = 0;
    locked = false; ncand = 0; keyed_seen = false; miss = 0; rate_hz = 0;
}

void rx_beacon_enable(bool on)
{
    portENTER_CRITICAL(&lock);
    enabled = on;
    reset_loop();
    state = on ? "search" : "off";
    portEXIT_CRITICAL(&lock);
}
bool rx_beacon_enabled(void) { return enabled; }

void rx_beacon_set_lo(double hz)
{
    portENTER_CRITICAL(&lock); lo_nom = hz; reset_loop(); changes++; portEXIT_CRITICAL(&lock);
}
void rx_beacon_set_corr(double hz)
{
    portENTER_CRITICAL(&lock); corr = hz; reset_loop(); changes++; portEXIT_CRITICAL(&lock);
}
double rx_beacon_lo(void)
{
    portENTER_CRITICAL(&lock); double v = lo_total(); portEXIT_CRITICAL(&lock);
    return v;
}
uint32_t rx_beacon_changes(void) { return changes; }

void rx_beacon_session(uint32_t r, uint32_t c)
{
    init_tables();
    if (r != fs_in) {
        fs_in = r;
        D1 = r / FS1;
        T1 = 8 * D1 - 1;
        if (T1 > T1MAX) T1 = T1MAX;
        lowpass(h1, T1, 12000.0f, (float)r);
        lowpass(h2, T2, 3000.0f, (float)FS1);
    }
    centre = c;
    memset(z1, 0, sizeof(z1)); memset(z2, 0, sizeof(z2));
    p1 = p2 = c1 = c2 = 0; nbuf = 0; nspec = 0; nraw = 0;
    rot = (cpx){1, 0};
    memset(pwr, 0, sizeof(pwr));
    retarget();
}

void rx_beacon_feed(const int16_t *iq, size_t pairs)
{
    if (!enabled || !fs_in || (fs_in != 125000 && fs_in != 250000)) return;
    for (size_t i = 0; i < pairs; i++) {
        float xr = iq[2 * i] * (1.0f / 32768), xi = iq[2 * i + 1] * (1.0f / 32768);
        cpx y = {xr * rot.re - xi * rot.im, xr * rot.im + xi * rot.re};
        cpx r = {rot.re * step.re - rot.im * step.im, rot.re * step.im + rot.im * step.re};
        rot = r;
        if (++renorm >= 1024) {
            renorm = 0;
            float m = 1.0f / sqrtf(rot.re * rot.re + rot.im * rot.im);
            rot.re *= m; rot.im *= m;
        }
        z1[p1] = z1[p1 + T1] = y;
        p1 = (p1 + 1) % T1;
        if (++c1 < D1) continue;
        c1 = 0;
        cpx s = {0, 0};
        for (int k = 0; k < T1; k++) { s.re += h1[k] * z1[p1 + k].re; s.im += h1[k] * z1[p1 + k].im; }
        z2[p2] = z2[p2 + T2] = s;
        p2 = (p2 + 1) % T2;
        if (++c2 < D2) continue;
        c2 = 0;
        cpx u = {0, 0};
        for (int k = 0; k < T2; k++) { u.re += h2[k] * z2[p2 + k].re; u.im += h2[k] * z2[p2 + k].im; }
        buf[nbuf++] = u;
        if (nbuf < NFFT) continue;
        nbuf = 0;
        cpx mean = {0, 0};
        for (int k = 0; k < NFFT; k++) { mean.re += buf[k].re; mean.im += buf[k].im; }
        mean.re /= NFFT; mean.im /= NFFT;
        for (int k = 0; k < NFFT; k++)
            work[k] = (cpx){(buf[k].re - mean.re) * hann[k], (buf[k].im - mean.im) * hann[k]};
        fft(work, NFFT);
        float a = nspec ? AVG : 1.0f;
        for (int k = 0; k < NFFT; k++) {
            int j = (k + NFFT / 2) % NFFT;                  // fftshift: index 0 = -fs/2
            float p = work[k].re * work[k].re + work[k].im * work[k].im;
            pwr[j] += a * (p - pwr[j]);
            raw[nraw % NRAW][j] = p;
        }
        nraw++;
        nspec++;
    }
}

static int cmpf(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

// Keying of a tone pair (bins lo, hi) over the raw spectra: share of the
// lower tone in each, spread max - min. F1A beacon: ~1; steady carrier: ~0.
static float keying(int lo, int hi)
{
    int n = nraw < NRAW ? nraw : NRAW;
    float mn = 1, mx = 0;
    for (int r = 0; r < n; r++) {
        float a = raw[r][lo - 1] + raw[r][lo] + raw[r][lo + 1];
        float b = raw[r][hi - 1] + raw[r][hi] + raw[r][hi + 1];
        float q = a / (a + b + 1e-30f);
        if (q < mn) mn = q;
        if (q > mx) mx = q;
    }
    return n >= 4 ? mx - mn : 0;
}

// Lower tone of the pair in the averaged spectrum: offset (Hz) from the
// expected lower tone, or NAN. Port of find_beacon (8 dB over the median).
// Both tones must be within 12 dB of each other (the beacon's are within a few
// dB; a strong single carrier only has its skirt 400 Hz away). *keyed: the
// pair alternated within the last second (F1A), required to take a new lock.
static double find(float *level, bool *keyed)
{
    float *tmp = (float *)work, *db = tmp + NFFT;          // scratch: work holds 2*NFFT floats
    memcpy(tmp, pwr, sizeof(float) * NFFT);
    qsort(tmp, NFFT, sizeof(float), cmpf);
    float med = tmp[NFFT / 2] + 1e-30f;
    for (int k = 0; k < NFFT; k++) db[k] = 10.0f * log10f(pwr[k] / med + 1e-12f);
    float fsb = (float)FS1 / D2, df = fsb / NFFT;
    // window centre is at index NFFT/2 and equals lower tone + SHIFT/2
    int i0 = NFFT / 2 + (int)((-RX_BEACON_SHIFT / 2 - WIN) / df);
    int i1 = NFFT / 2 + (int)((-RX_BEACON_SHIFT / 2 + WIN) / df);
    if (i0 < 1) i0 = 1;
    if (i1 > NFFT - 2) i1 = NFFT - 2;
    int sh = (int)lroundf(RX_BEACON_SHIFT / df), tol = (int)lroundf(20.0f / df);
    if (tol < 2) tol = 2;
    float best = -1e9f;
    int bi = -1, bk = -1;
    for (int i = i0; i <= i1; i++) {
        if (db[i] <= THR_DB || db[i] < db[i - 1] || db[i] < db[i + 1]) continue;
        int j = i + sh;
        if (j + tol >= NFFT) continue;
        int k = j - tol;
        for (int m = j - tol; m <= j + tol; m++) if (db[m] > db[k]) k = m;
        if (db[k] < THR_DB || fabsf(db[i] - db[k]) > 12.0f) continue;
        if (db[i] + db[k] > best) { best = db[i] + db[k]; bi = i; bk = k; }
    }
    if (bi < 0) return NAN;
    *keyed = keying(bi, bk) > 0.4f;
    float a = db[bi - 1], b = db[bi], c = db[bi + 1], den = a - 2 * b + c;
    float frac = den != 0 ? 0.5f * (a - c) / den : 0.0f;
    *level = b;
    return (bi + frac - NFFT / 2) * df + RX_BEACON_SHIFT / 2;   // 0 = exactly where expected
}

static double update(double err, bool have, bool keyed)
{
    if (!have) {
        ncand = 0; keyed_seen = false;
        if (locked && miss < 15) { miss++; return rate_hz; }   // beacon gap: coast on the drift
        return 0;
    }
    miss = 0;
    last_err = err;
    if (locked && fabs(err) <= TRACK) {
        ncand = 0;
        rate_hz += 0.1 * err;
        if (rate_hz > 20) rate_hz = 20;
        if (rate_hz < -20) rate_hz = -20;
        if (fabs(err) < DEADBAND && fabs(rate_hz) < 0.5) return 0;
        double lim = SLEW + fabs(rate_hz);
        if (fabs(err) > FAST && 0.5 * fabs(err) > lim) lim = 0.5 * fabs(err);
        double s = rate_hz + 0.3 * err;
        return s > lim ? lim : s < -lim ? -lim : s;
    }
    int n = 0;
    for (int i = 0; i < ncand; i++) if (fabs(cand[i] - err) < 30) cand[n++] = cand[i];
    if (n == 0) keyed_seen = false;                          // a new candidate series
    if (n < 8) cand[n++] = err;
    ncand = n;
    keyed_seen |= keyed;
    // a new lock (or a large jump after lock) only on a keyed pair: never on a
    // steady carrier, whose correction would be stored and taken over by the GUI
    if (ncand >= CONFIRM && keyed_seen) {
        double t[8];
        memcpy(t, cand, sizeof(double) * ncand);
        for (int i = 1; i < ncand; i++)                     // median (insertion sort)
            for (int j = i; j > 0 && t[j - 1] > t[j]; j--) { double x = t[j]; t[j] = t[j - 1]; t[j - 1] = x; }
        locked = true;
        ncand = 0; keyed_seen = false;
        return t[n / 2];
    }
    return 0;
}

void rx_beacon_tick(void)
{
    if (!enabled || !fs_in) return;
    if (fs_in != 125000 && fs_in != 250000) { state = "only_125/250_kS/s"; return; }
    if (fabs(mix_off) > 0.4 * fs_in - WIN - 1000) {          // beacon outside the LR2021 window
        portENTER_CRITICAL(&lock); ncand = 0; state = "outside"; portEXIT_CRITICAL(&lock);
        return;
    }
    if (nspec < 8) return;                                   // ~1 s of spectra after a (re)start
    float lev = 0;
    bool keyed = false;
    double off = find(&lev, &keyed);
    bool have = !isnan(off);
    if (have) off += win_if;                                 // error against the expected beacon
    // the window is centred on the expected tone: off is the beacon error directly
    // (measured downlink - true beacon), like err in the GUI
    portENTER_CRITICAL(&lock);
    snr = have ? lev : 0;
    double s = update(off, have, keyed);
    bool moved = false;                                      // window moved: spectra start over
    if (s != 0) {
        corr -= s;                                           // as _apply_corr_step
        changes++;
        if (win_if != 0 || fabs(s) > TRACK) { scan_if = 0; moved = true; }
    }
    // coarse search
    if (have || ncand) scan_idle = 0;
    else if (scan_idle < SCAN_IDLE) scan_idle++;
    if (s == 0 && scan_idle >= SCAN_IDLE && ++scan_dwell >= SCAN_DWELL) { scan_next(); moved = true; }
    else if (s == 0 && win_if != 0 && ncand && ++scan_dwell >= 2 * SCAN_DWELL) { scan_next(); moved = true; }
    if (s != 0) { scan_idle = 0; scan_dwell = 0; }
    state = !have ? (win_if != 0 || scan_idle >= SCAN_IDLE ? "sweep" : locked ? "gap" : "search") :
            locked ? "locked" :
            ncand >= CONFIRM && !keyed_seen ? "unkeyed" : "confirming";   // steady carrier: no lock
    portEXIT_CRITICAL(&lock);
    if (s != 0 || moved) retarget();
    if (moved) { nspec = 0; nraw = 0; }
}

void rx_beacon_status(char *out, size_t size)
{
    // copy under the lock, format outside: float printf with interrupts off delayed the 32 kHz TX ISR
    portENTER_CRITICAL(&lock);
    const char *st = state;
    const int en = enabled, lk = locked, nc = ncand;
    const double e = isnan(last_err) ? 0.0 : last_err, ra = rate_hz, sn = snr, co = corr, ln = lo_nom, wi = win_if;
    portEXIT_CRITICAL(&lock);
    snprintf(out, size, "BL: on=%d state=%s locked=%d err=%+.1fHz rate=%+.2fHz/s snr=%.0fdB corr=%+.1fHz lo=%.0f cand=%d/%d scan=%+.0fHz\r\n",
             en, st, lk, e, ra, sn, co, ln, nc, CONFIRM, wi);
}

bool rx_beacon_quality(int *snr_db)
{
    portENTER_CRITICAL(&lock);
    const bool l = locked; const float s = snr;
    portEXIT_CRITICAL(&lock);
    *snr_db = (int)lroundf(s);
    return l;
}

void rx_beacon_get(double *lo, double *c)
{
    portENTER_CRITICAL(&lock); *lo = lo_nom; *c = corr; portEXIT_CRITICAL(&lock);
}
