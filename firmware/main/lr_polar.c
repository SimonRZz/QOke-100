// Polar SSB modulator for the LR2021, see lr_polar.h.
#include "lr_polar.h"

#include <math.h>
#include <string.h>

#define UNITS_PER_HZ (1048576.0 / 1000000.0)   // synthesizer word, 0xF40144
#define TWO_PI_F 6.28318530718f

void lr_polar_defaults(lr_polar_cfg *c, uint32_t rate, uint16_t code_full)
{
    memset(c, 0, sizeof(*c));
    c->rate = rate;
    c->max_dev_hz = rate / 2.0f;
    c->amp_gain = 1.0f;
    c->min_amp = 0.01f;
    c->code_full = code_full;
    for (int i = 0; i < LR_POLAR_PD_POINTS; i++) c->pd[i] = (float)i / (LR_POLAR_PD_POINTS - 1);
}

bool lr_polar_init(lr_polar *p, const lr_polar_cfg *c)
{
    if (!c->rate || c->rate % LR_POLAR_IN_RATE || c->code_full > 4095) return false;
    memset(p, 0, sizeof(*p));
    p->cfg = *c;
    p->up = c->rate / LR_POLAR_IN_RATE;
    return true;
}

void lr_polar_reset(lr_polar *p)
{
    lr_polar_cfg c = p->cfg;
    lr_polar_init(p, &c);
}

static float predistort(const lr_polar_cfg *c, float a)
{
    if (!c->pd_on) return a;
    float x = a * (LR_POLAR_PD_POINTS - 1);
    int i = (int)x;
    if (i >= LR_POLAR_PD_POINTS - 1) return c->pd[LR_POLAR_PD_POINTS - 1];
    float t = x - i;
    return c->pd[i] + t * (c->pd[i + 1] - c->pd[i]);
}

size_t lr_polar_push(lr_polar *p, float I, float Q, lr_polar_out *out, size_t max)
{
    size_t n = 0;
    const double T = 1.0 / p->cfg.rate;
    for (unsigned k = 1; k <= p->up && n < max; k++) {
        // linear interpolation of the (band-limited) analytic signal to the update rate
        float t = (float)k / p->up;
        float i = p->pi + t * (I - p->pi), q = p->pq + t * (Q - p->pq);
        float amp = sqrtf(i * i + q * q) * p->cfg.amp_gain;
        if (amp > 1) amp = 1;
        // the target phase follows the signal; near zero amplitude the angle is noise:
        // hold it (the PA is nearly off there, the error is not heard)
        if (amp >= p->cfg.min_amp) {
            float th = atan2f(q, i) / TWO_PI_F;
            float d = th - p->prev_theta;
            if (d > 0.5f) d -= 1.0f;
            if (d < -0.5f) d += 1.0f;
            p->phase_target += d;
            p->prev_theta = th;
        } else p->frozen++;
        // frequency for the next update: close the phase gap, within the clamp
        double f = (p->phase_target - p->phase_sent) / T;
        if (f > p->cfg.max_dev_hz) { f = p->cfg.max_dev_hz; p->clamped++; }
        if (f < -p->cfg.max_dev_hz) { f = -p->cfg.max_dev_hz; p->clamped++; }
        double u = f * UNITS_PER_HZ + p->unit_frac;
        int32_t units = (int32_t)lround(u);
        p->unit_frac = u - units;
        p->phase_sent += units / UNITS_PER_HZ * T;     // what the synthesizer really does
        float a = predistort(&p->cfg, amp);
        int code = (int)lroundf(a * p->cfg.code_full);
        out[n++] = (lr_polar_out){.freq_units = units, .pa_code = (uint16_t)(code < 0 ? 0 : code > 4095 ? 4095 : code)};
    }
    p->pi = I; p->pq = Q;
    return n;
}
