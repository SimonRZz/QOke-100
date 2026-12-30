// The biquad, compressor, Hilbert and polar SSB chain follows the Pico main.c.
#include "tx_dsp.h"

#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846f
#define TAPS 247
#define MAX_STAGES 10

typedef struct { float b0,b1,b2,a1,a2,z1,z2; } biquad_t;
typedef struct { float env,att,rel,thr,ratio,makeup,knee; } compressor_t;

static tx_dsp_config_t config;
static biquad_t hp[MAX_STAGES], lp[MAX_STAGES], low, high;
static compressor_t compressor;
static float hilb_h[TAPS], hilb_buf[2*TAPS], hilb_c[(TAPS+1)/4];   // buffer twice: contiguous window
static unsigned hilb_idx;
static unsigned silence_count;
static bool initialized;

static float clamp(float x, float lo, float hi) { return fminf(hi, fmaxf(lo, x)); }
static float biquad(biquad_t *q, float x)
{
    float y = q->b0*x + q->z1;
    q->z1 = q->b1*x - q->a1*y + q->z2;
    q->z2 = q->b2*x - q->a2*y;
    return y;
}

static void hp_init(biquad_t *q, float fc)
{
    float k = tanf(PI * fc / TX_SAMPLE_RATE), k2 = k*k;
    float norm = 1.0f/(1.0f + 1.41421356f*k + k2);
    *q = (biquad_t){.b0=norm,.b1=-2*norm,.b2=norm,
        .a1=2*(k2-1)*norm,.a2=(1-1.41421356f*k+k2)*norm};
}

static void lp_init(biquad_t *q, float fc)
{
    float k = tanf(PI * fc / TX_SAMPLE_RATE), k2 = k*k;
    float norm = 1.0f/(1.0f + 1.41421356f*k + k2);
    *q = (biquad_t){.b0=k2*norm,.b1=2*k2*norm,.b2=k2*norm,
        .a1=2*(k2-1)*norm,.a2=(1-1.41421356f*k+k2)*norm};
}

static void shelf_init(biquad_t *q, float fc, float db, bool high_shelf)
{
    float a=powf(10,db/40), w=2*PI*fc/TX_SAMPLE_RATE;
    float cw=cosf(w), alpha=sinf(w)*0.70710678f, aa=2*sqrtf(a)*alpha;
    float b0,b1,b2,a0,a1,a2;
    if (high_shelf) {
        b0=a*((a+1)+(a-1)*cw+aa);
        b1=-2*a*((a-1)+(a+1)*cw);
        b2=a*((a+1)+(a-1)*cw-aa);
        a0=(a+1)-(a-1)*cw+aa;
        a1=2*((a-1)-(a+1)*cw);
        a2=(a+1)-(a-1)*cw-aa;
    } else {
        b0=a*((a+1)-(a-1)*cw+aa);
        b1=2*a*((a-1)-(a+1)*cw);
        b2=a*((a+1)-(a-1)*cw-aa);
        a0=(a+1)+(a-1)*cw+aa;
        a1=-2*((a-1)+(a+1)*cw);
        a2=(a+1)+(a-1)*cw-aa;
    }
    *q=(biquad_t){b0/a0,b1/a0,b2/a0,a1/a0,a2/a0,0,0};
}

void tx_dsp_defaults(tx_dsp_config_t *c)
{
    *c=(tx_dsp_config_t){
        .bandpass=true,.eq=true,.comp=true,
        .bp_lo=50,.bp_hi=2700,.bp_stages=7,
        .eq_low_hz=190,.eq_low_db=-2,.eq_high_hz=1700,.eq_high_db=13.5f,
        .comp_thr=-2.5f,.comp_ratio=6.1f,.comp_att=41.1f,.comp_rel=1595,
        .comp_makeup=0,.comp_knee=16.5f,.comp_outlim=.940f,
        .amp_gain=1.1f,.amp_min_a=.000002f
    };
}

void tx_dsp_reset(void)
{
    memset(hilb_buf,0,sizeof(hilb_buf));
    hilb_idx=0;
    compressor.env=0;
    silence_count=0;
    for (int i=0;i<MAX_STAGES;i++) hp[i].z1=hp[i].z2=lp[i].z1=lp[i].z2=0;
    low.z1=low.z2=high.z1=high.z2=0;
}

void tx_dsp_configure(const tx_dsp_config_t *requested)
{
    config=*requested;
    config.bp_lo=clamp(config.bp_lo,50,3500);
    config.bp_hi=clamp(config.bp_hi,config.bp_lo+50,3600);
    config.bp_stages=(uint8_t)clamp(config.bp_stages,1,MAX_STAGES);
    config.eq_low_hz=clamp(config.eq_low_hz,50,3600);
    config.eq_high_hz=clamp(config.eq_high_hz,50,3600);
    config.comp_ratio=fmaxf(config.comp_ratio,1);
    config.comp_att=fmaxf(config.comp_att,.1f);
    config.comp_rel=fmaxf(config.comp_rel,1);
    config.comp_outlim=clamp(config.comp_outlim,.05f,.999f);
    config.amp_gain=fmaxf(config.amp_gain,.01f);
    config.amp_min_a=fmaxf(config.amp_min_a,1e-9f);
    for (int i=0;i<MAX_STAGES;i++) { hp_init(&hp[i],config.bp_lo); lp_init(&lp[i],config.bp_hi); }
    shelf_init(&low,config.eq_low_hz,config.eq_low_db,false);
    shelf_init(&high,config.eq_high_hz,config.eq_high_db,true);
    compressor=(compressor_t){.att=expf(-1/(config.comp_att*.001f*TX_SAMPLE_RATE)),
        .rel=expf(-1/(config.comp_rel*.001f*TX_SAMPLE_RATE)),.thr=config.comp_thr,
        .ratio=config.comp_ratio,.makeup=powf(10,config.comp_makeup/20),.knee=config.comp_knee};
    if (!initialized) {
        for (int n=0;n<TAPS;n++) {
            int k=n-(TAPS-1)/2;
            float h=(k && (k&1)) ? 2/(PI*k) : 0;
            hilb_h[n]=h*(.54f-.46f*cosf(2*PI*n/(TAPS-1)));
        }
        for (int j=0;j<(TAPS+1)/4;j++) hilb_c[j]=hilb_h[(TAPS-1)/2+2*j+1];   // odd taps right of the centre
        initialized=true;
    }
    tx_dsp_reset();
}

static float compress_sample(float x)
{
    float ax=fabsf(x);
    float coef=ax>compressor.env?compressor.att:compressor.rel;
    compressor.env=coef*compressor.env+(1-coef)*ax;
    float db=20*log10f(fmaxf(compressor.env,1e-8f));
    float gain_db=0;
    float d=db-compressor.thr;
    if (compressor.knee<=0) {
        if (d>0) gain_db=d*(1/compressor.ratio-1);
    } else {
        float half=compressor.knee/2;
        if (d>=half) gain_db=d*(1/compressor.ratio-1);
        else if (d>-half) {
            float t=(d+half)/compressor.knee;
            gain_db=half*(1/compressor.ratio-1)*t*t;
        }
    }
    return x*powf(10,gain_db/20)*compressor.makeup;
}

// The odd-length Hilbert FIR is antisymmetric and every second tap is zero:
// y = sum over odd k of h(k) * (x[c-k] - x[c+k]) around the centre c, 62 multiplies instead of 247.
static float hilbert(float x, float *delayed)
{
    hilb_buf[hilb_idx]=x; hilb_buf[hilb_idx+TAPS]=x;
    const float *c=&hilb_buf[hilb_idx+TAPS-(TAPS-1)/2];   // c[-j] is older, c[+j] newer
    float y=0;
    for (int j=0;j<(TAPS+1)/4;j++) { int k=2*j+1; y+=hilb_c[j]*(c[-k]-c[k]); }
    *delayed=c[0];
    if (++hilb_idx>=TAPS) hilb_idx=0;
    return y;
}

// Audio front end of the LR2021 SSB transmitter (lr_ssb.c): silence reset,
// EQ, compressor, band-pass, Hilbert -> analytic signal (upper sideband).
void tx_dsp_analytic(int16_t pcm, float *I, float *Q)
{
    float x=(float)pcm/32768;
    if (fabsf(x)<1e-5f) {
        if (silence_count<2*TX_SAMPLE_RATE) silence_count++;
    } else silence_count=0;
    if (silence_count==2*TX_SAMPLE_RATE) tx_dsp_reset();
    if (config.eq) { x=biquad(&low,x); x=biquad(&high,x); }
    if (config.comp) x=clamp(compress_sample(x),-config.comp_outlim,config.comp_outlim);
    if (config.bandpass) {
        for (int i=0;i<config.bp_stages;i++) x=biquad(&hp[i],x);
        for (int i=0;i<config.bp_stages;i++) x=biquad(&lp[i],x);
    }
    *Q=hilbert(x,I);
}
