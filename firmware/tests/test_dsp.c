// Host test of the TX front end (EQ, compressor, band-pass, Hilbert):
//   gcc -O2 -I../main test_dsp.c ../main/tx_dsp.c -lm -o /tmp/test_dsp && /tmp/test_dsp
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "tx_dsp.h"

// level of the analytic signal at +hz and -hz for a tone of hz Hz
static void tone(double hz, double *up, double *lo)
{
    double ur = 0, ui = 0, lr = 0, li = 0; const int N = 8000;
    tx_dsp_reset();
    for (int i = 0; i < 16000 + N; i++) {
        float I, Q;
        tx_dsp_analytic((int16_t)(8000 * sin(2 * M_PI * hz * i / 8000)), &I, &Q);
        if (i < 16000) continue;
        double c = cos(2 * M_PI * hz * i / 8000), s = sin(2 * M_PI * hz * i / 8000);
        ur += I * c + Q * s; ui += Q * c - I * s;      // times exp(-jwt)
        lr += I * c - Q * s; li += Q * c + I * s;      // times exp(+jwt)
    }
    *up = 20 * log10(hypot(ur, ui) / N + 1e-12); *lo = 20 * log10(hypot(lr, li) / N + 1e-12);
}

int main(void)
{
    tx_dsp_config_t cfg;
    tx_dsp_defaults(&cfg);
    cfg.eq = cfg.comp = false;
    tx_dsp_configure(&cfg);
    double u1, l1, u, l;
    tone(1000, &u1, &l1);
    printf("1000 Hz: wanted %.1f dB, other sideband %.1f dB\n", u1, l1);
    assert(u1 > -30 && u1 < 0);
    const double f[] = {300, 700, 1200, 1900};     // the band-pass (7 stages, 2.7 kHz) is 12 dB down at 2.5 kHz
    for (int i = 0; i < 4; i++) {
        tone(f[i], &u, &l);
        printf("%4.0f Hz: wanted %+.1f dB re 1 kHz, other sideband %.1f dBc\n", f[i], u - u1, l - u);
        assert(fabs(u - u1) < 3 && l - u < -40);
    }
    tone(3500, &u, &l);
    printf("3500 Hz: %.1f dB re 1 kHz\n", u - u1);
    assert(u - u1 < -30);
    // silence stays silent, full scale stays finite
    tx_dsp_defaults(&cfg); tx_dsp_configure(&cfg); tx_dsp_reset();
    float I = 0, Q = 0;
    for (int i = 0; i < 8000; i++) tx_dsp_analytic(0, &I, &Q);
    assert(hypot(I, Q) < 1e-3);
    for (int i = 0; i < 8000; i++) { tx_dsp_analytic(i & 4 ? 32767 : -32768, &I, &Q); assert(isfinite(I) && isfinite(Q)); }
    puts("OK");
    return 0;
}
