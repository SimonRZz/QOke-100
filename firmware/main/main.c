#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "board.h"
#include "net.h"
#include "tx_dsp.h"
#include "rx.h"
#include "lrtx.h"
#include "sx_tx.h"
#include "chipcal.h"
#include "keyer.h"
#include "ui.h"
#include "lr_ssb.h"
#include "sysinfo.h"
#include "lwip/inet.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "driver/uart.h"
#include "esp_codec_dev.h"
#include "rx_audio.h"
#include "rx_beacon.h"
#include "rx_ctl.h"
#include "esp_codec_dev_defaults.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_system.h"
#include "lwip/inet.h"

#define FW_VERSION "p4-tx-0.2"
#define BASE_HZ 2400400000.0
#define AUDIO_RING 4096
#define HOST_TIMEOUT_US 5000000
#define SOURCE_TIMEOUT_US 250000
#define TX_MODE_GUARD_US 120000
#define NVS_MAGIC 0x50345458u
#define NVS_VERSION 1u

typedef struct {
    uint32_t magic, version;
    double frequency_hz;
    float ppm;
    int8_t power_dbm;
    uint8_t mode, source, ptt_required, keyer_mode, keyer_wpm;
    float keyer_ratio, mic_gain, mic_gate;
    uint16_t sidetone_hz;
    uint8_t sidetone_vol;
    tx_dsp_config_t dsp;
} settings_t;

static settings_t settings;
static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE audio_lock = portMUX_INITIALIZER_UNLOCKED;
static int16_t pc_ring[AUDIO_RING], mic_ring[AUDIO_RING];
static unsigned pc_write, pc_read, mic_write, mic_read;
static int64_t last_pc_us, last_mic_us, last_host_us, mode_change_us, dirty_us;
static bool dirty, loaded, tx_enabled, tune, soft_key, gps_gate = true;
static int64_t last_tx_req_us, tx_hang_us=400000;    // RX resumes 400 ms after the last TX request
static unsigned txrx_switches, rx_resume_errors;
static bool codec_ready, sidetone_test;
static float mic_dc, mic_env, mic_gate_gain, mic_peak;
static unsigned mic_hold;
// Noise gate threshold from the background noise: minimum statistics of the 100 ms mean of |x|
// over 3 blocks of 2 s (speech always has gaps within 6 s; the mean of a 100 ms piece of noise
// is steady, the minimum of the fast envelope itself would sit far below the noise). The gate
// opens above MIC_NF_OPEN x that floor and closes below half of it; settings.mic_gate is the
// lowest threshold (quiet room), MIC_THR_MAX the highest (steady loud noise must not lock speech out).
#define MIC_NF_BLOCK 16000
#define MIC_NF_OPEN 12.0f                   // the fast envelope of noise runs ~3x its mean |x|
#define MIC_THR_MAX 0.3f
static float mic_nf, mic_nf_min[3]={1,1,1}, mic_thr;
static unsigned mic_nf_n, mic_nf_i, mic_nf_k;
static float mic_nf_acc;
static i2s_chan_handle_t i2s_tx, i2s_rx;
static bool keyer_key, paddle_dit, paddle_dah;
static bool kt_key;                      // key of "kt" (keyer in the PC)
static volatile bool text_key;           // key of cwtext (keyer_task)
static bool dsp_dirty;
static net_config_t net_cfg;

// Control lock between the two host links. The link that arms TX owns it
// until TX is disarmed or the owner stays silent for HOST_TIMEOUT_US. The
// other link may still read state and may always disarm (tx 0, stop).
// The TX watchdog only counts activity of the owning link.
enum {LINK_USB=0, LINK_NET=1};
static const char *const link_names[]={"USB","NET"};
static int ctl_owner=-1, cur_link=LINK_USB;
static int64_t link_seen[2];

// Future CW paddle. Both pins are on the expansion header and use pull-ups.
#define CW_DIT_GPIO 33
#define CW_DAH_GPIO 36

// While a command runs, its replies go only to the link that sent it;
// everything else (status push, NET, CTL, GPS, keyer) goes to both links.
static TaskHandle_t cmd_task;
static int cmd_link;

static void reply(const char *fmt, ...)
{
    char line[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    size_t len = (n < sizeof(line)) ? n : sizeof(line)-1;
    int only=-1;
    if (cmd_task && cmd_task==xTaskGetCurrentTaskHandle()) only=cmd_link;
    if (only!=1) uart_write_bytes(UART_NUM_0, line, len);
    if (only!=0) net_send(line, len);
}

static void settings_defaults(settings_t *s)
{
    memset(s, 0, sizeof(*s));
    s->magic=NVS_MAGIC; s->version=NVS_VERSION;
    s->frequency_hz=BASE_HZ; s->power_dbm=3;       // 2 mW into the SG Labs PA v3 (it switches on from 1 mW)
    s->ptt_required=1; s->keyer_mode=2; s->keyer_wpm=18;
    s->keyer_ratio=3; s->mic_gain=10; s->mic_gate=.02f;
    s->sidetone_hz=700; s->sidetone_vol=30;
    tx_dsp_defaults(&s->dsp);
}

static void load_settings(void)
{
    settings_defaults(&settings);
    nvs_handle_t nvs;
    if (nvs_open("qo100tx", NVS_READONLY, &nvs) != ESP_OK) return;
    settings_t saved;
    size_t size=sizeof(saved);
    if (nvs_get_blob(nvs,"settings",&saved,&size)==ESP_OK && size==sizeof(saved) &&
        saved.magic==NVS_MAGIC && saved.version==NVS_VERSION &&
        saved.frequency_hz>=2400000000.0 && saved.frequency_hz<=2400500000.0 &&
        saved.power_dbm>=TX_MIN_DBM && saved.power_dbm<=TX_MAX_DBM) {
        settings=saved; loaded=true;
    }
    nvs_close(nvs);
}

static bool tx_any_active(void);
static volatile bool text_busy;          // cwtext is being sent (keyer_task)
static bool save_settings(void)
{
    // The flash write may interrupt the 8 kHz radio loop. Save only with RF idle.
    // (The LR2021 streams stall too: lrssb/lrtx code runs from flash, a late FIFO chunk breaks the run.)
    if (tune || soft_key || keyer_key || text_busy || tx_any_active()) return false;
    nvs_handle_t nvs;
    if (nvs_open("qo100tx",NVS_READWRITE,&nvs)!=ESP_OK) return false;
    settings_t copy;
    portENTER_CRITICAL(&state_lock); copy=settings; portEXIT_CRITICAL(&state_lock);
    esp_err_t err=nvs_set_blob(nvs,"settings",&copy,sizeof(copy));
    if (err==ESP_OK) err=nvs_commit(nvs);
    nvs_close(nvs);
    if (err==ESP_OK) { dirty=false; loaded=true; }
    return err==ESP_OK;
}

static void mark_dirty(void) { dirty=true; dirty_us=esp_timer_get_time(); }

static bool parse_bool(const char *s, bool *v)
{
    if (!s) return false;
    if (!strcasecmp(s,"1") || !strcasecmp(s,"on") || !strcasecmp(s,"true")) { *v=true; return true; }
    if (!strcasecmp(s,"0") || !strcasecmp(s,"off") || !strcasecmp(s,"false")) { *v=false; return true; }
    return false;
}

static bool parse_number(const char *s, double *value)
{
    if (!s) return false;
    char *end;
    double v=strtod(s,&end);
    if (end==s || *end || !isfinite(v)) return false;
    *value=v;
    return true;
}

// like atof, but nan/inf and garbage give 0
static double arg_num(const char *s) { double v; return parse_number(s,&v) ? v : 0; }

static void ring_push(int16_t *ring, unsigned *wr, unsigned *rd, int16_t sample)
{
    unsigned next=(*wr+1)&(AUDIO_RING-1);
    if (next==*rd) *rd=(*rd+1)&(AUDIO_RING-1);
    ring[*wr]=sample;
    *wr=next;
}

static bool ring_pop(int16_t *ring, unsigned *wr, unsigned *rd, int16_t *sample)
{
    if (*rd==*wr) return false;
    *sample=ring[*rd];
    *rd=(*rd+1)&(AUDIO_RING-1);
    return true;
}

// codec DMA: short, the sidetone passes through it (default 6 x 240 = 90 ms). Mic and sidetone tasks run above the
// demodulator (6) and the network (7-9) so that 18 ms are enough.
#define SND_DESC 6
#define SND_FRAMES 48
static esp_codec_dev_handle_t codec_dev;
static bool codec_init(void)
{
    i2s_chan_config_t chan=I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0,I2S_ROLE_MASTER);
    chan.auto_clear=true;
    chan.dma_desc_num=SND_DESC; chan.dma_frame_num=SND_FRAMES;
    if (i2s_new_channel(&chan,&i2s_tx,&i2s_rx)!=ESP_OK) return false;
    i2s_std_config_t std={
        .clk_cfg=I2S_STD_CLK_DEFAULT_CONFIG(16000),
        .slot_cfg=I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,I2S_SLOT_MODE_STEREO),
        .gpio_cfg={.mclk=GPIO_NUM_13,.bclk=GPIO_NUM_12,.ws=GPIO_NUM_10,
                   .dout=GPIO_NUM_9,.din=GPIO_NUM_11},
    };
    std.clk_cfg.mclk_multiple=I2S_MCLK_MULTIPLE_384;
    if (i2s_channel_init_std_mode(i2s_tx,&std)!=ESP_OK ||
        i2s_channel_init_std_mode(i2s_rx,&std)!=ESP_OK ||
        i2s_channel_enable(i2s_tx)!=ESP_OK ||
        i2s_channel_enable(i2s_rx)!=ESP_OK) return false;
    audio_codec_i2c_cfg_t i2c={.port=I2C_NUM_0,.addr=ES8311_CODEC_DEFAULT_ADDR,
        .bus_handle=board_i2c_bus()};
    const audio_codec_ctrl_if_t *ctrl=audio_codec_new_i2c_ctrl(&i2c);
    audio_codec_i2s_cfg_t data={.port=I2S_NUM_0,.rx_handle=i2s_rx,.tx_handle=i2s_tx};
    const audio_codec_data_if_t *data_if=audio_codec_new_i2s_data(&data);
    const audio_codec_gpio_if_t *gpio_if=audio_codec_new_gpio();
    if (!ctrl || !data_if || !gpio_if) return false;
    es8311_codec_cfg_t cfg={.ctrl_if=ctrl,.gpio_if=gpio_if,
        .codec_mode=ESP_CODEC_DEV_WORK_MODE_BOTH,.master_mode=false,.use_mclk=true,
        .pa_pin=GPIO_NUM_53,.pa_reverted=false,
        .hw_gain={.pa_voltage=5.0,.codec_dac_voltage=3.3},.mclk_div=384};
    const audio_codec_if_t *codec=es8311_codec_new(&cfg);
    if (!codec) return false;
    esp_codec_dev_cfg_t dev_cfg={.dev_type=ESP_CODEC_DEV_TYPE_IN_OUT,
        .codec_if=codec,.data_if=data_if};
    esp_codec_dev_handle_t dev=codec_dev=esp_codec_dev_new(&dev_cfg);
    if (!dev) return false;
    esp_codec_dev_sample_info_t sample={.bits_per_sample=16,.channel=2,
        .channel_mask=3,.sample_rate=16000};
    if (esp_codec_dev_open(dev,&sample)!=ESP_CODEC_DEV_OK) return false;
    esp_codec_dev_set_in_gain(dev,24.0f);
    esp_codec_dev_set_out_vol(dev,70);
    esp_codec_dev_set_out_mute(dev,true);           // sidetone_task unmutes when something plays
    return true;
}

// Microphone: the codec runs at 16 kHz, TX audio at 8 kHz. Low-pass before dropping every second
// sample (63-tap windowed sinc, -6 dB at 3.9 kHz, flat to ~3.2 kHz, stop band from ~4.6 kHz):
// without it, hiss and fan noise between 4 and 8 kHz folded back into the speech band.
#define MIC_TAPS 63
static bool lr_any_active(void);
static bool tx_any_active(void);
static int16_t mic_process(int16_t raw);
static void mic_task(void *arg)
{
    static int16_t stereo[320];
    static float h[MIC_TAPS], x[MIC_TAPS];
    float sum=0;
    for (int k=0;k<MIC_TAPS;k++) {
        float m=k-(MIC_TAPS-1)/2.0f, fc=3900.0f/16000;
        float w=0.42f-0.5f*cosf(2*(float)M_PI*k/(MIC_TAPS-1))+0.08f*cosf(4*(float)M_PI*k/(MIC_TAPS-1));
        h[k]=(m==0?2*fc:sinf(2*(float)M_PI*fc*m)/((float)M_PI*m))*w;
        sum+=h[k];
    }
    for (int k=0;k<MIC_TAPS;k++) h[k]/=sum;
    unsigned pos=0, phase=0;
    static int16_t out[80];
    while (true) {
        size_t n=0;
        if (i2s_channel_read(i2s_rx,stereo,sizeof(stereo),&n,pdMS_TO_TICKS(100))==ESP_OK && n) {
            unsigned m=0;
            for (unsigned i=0;i+1<n/2;i+=2) {          // left channel, 16 kHz
                x[pos]=stereo[i];
                if (++pos==MIC_TAPS) pos=0;
                if ((phase^=1)) continue;              // one output per two inputs
                float y=0;
                unsigned j=pos;                        // oldest sample first
                for (int k=0;k<MIC_TAPS;k++) { y+=h[k]*x[j]; if (++j==MIC_TAPS) j=0; }
                if (y>32767) y=32767; else if (y<-32768) y=-32768;
                if (m<80) out[m++]=(int16_t)lrintf(y);
            }
            // Not transmitting: run the front end here only for the level meter (!M); while an SSB
            // run pops the ring, it does that itself. (This task is on core 0: the receiver worker
            // keeps core 1 busy.)
            if (settings.source==1 && !tx_any_active()) for (unsigned i=0;i<m;i++) mic_process(out[i]);
            portENTER_CRITICAL(&audio_lock);
            for (unsigned i=0;i<m;i++) ring_push(mic_ring,&mic_write,&mic_read,out[i]);
            last_mic_us=esp_timer_get_time();
            portEXIT_CRITICAL(&audio_lock);
        }
    }
}

// Codec output: RX audio (rx_audio, 16 kHz mono) plus the CW sidetone.
// The tone follows the key edges by their time (key_at), not by when this loop happens to look: exact length at any
// speed. From the key to the codec: ST_LAG_US + one block + the DMA buffers (SND_DESC * SND_FRAMES), about 24 ms.
#define ST_LAG_US 3000
#define ST_RAMP 80                       // samples, 5 ms raised cosine
static bool key_at(int64_t t);
static void sidetone_task(void *arg)
{
    int16_t stereo[2*SND_FRAMES], rxa[SND_FRAMES];
    static float shape[ST_RAMP+1];
    for (int i=0;i<=ST_RAMP;i++) shape[i]=0.5f-0.5f*cosf(3.14159265f*i/ST_RAMP);
    float phase=0;
    int env=0;
    bool muted=true, env_on=false;
    int64_t last_use=0, t=0;                           // t: key time of the next sample
    while (true) {
        size_t got=rx_audio_read(rxa,SND_FRAMES);
        for (size_t i=got;i<SND_FRAMES;i++) rxa[i]=0;
        int64_t now=esp_timer_get_time(), want=now-ST_LAG_US-1000000LL*SND_FRAMES/16000;
        if (t-want>5000 || want-t>5000) t=want; else t+=(want-t)/16;    // sample clock against esp_timer, smoothly
        const bool cw=settings.mode==1;
        const bool k0=(cw && key_at(t)) || (sidetone_test && cw), k1=(cw && key_at(t+3000)) || (sidetone_test && cw);
        // speaker muted while nothing plays (no hiss after power-up); 1 s hold after the last use
        if (k0 || k1 || rx_audio_enabled()) last_use=now;
        bool want_mute=now-last_use>1000000;
        if (want_mute!=muted && codec_dev && esp_codec_dev_set_out_mute(codec_dev,want_mute)==ESP_CODEC_DEV_OK)
            muted=want_mute;
        const float vol=(settings.sidetone_vol/100.0f)*.2f, advance=2*3.14159265f*settings.sidetone_hz/16000;
        for (int i=0;i<SND_FRAMES;i++) {
            bool on=k0;
            if (k0!=k1 && (i&3)==0) on=key_at(t+i*1000000LL/16000);     // an edge inside: 0.25 ms steps
            else if (k0!=k1) on=env_on;
            env_on=on;
            if (on && env<ST_RAMP) env++;
            if (!on && env>0) env--;
            int32_t sample=rxa[i];
            if (env) sample+=(int32_t)(sinf(phase)*shape[env]*vol*32767);
            else phase=0;                              // every element starts at the zero crossing
            if (sample>32767) sample=32767;
            if (sample<-32768) sample=-32768;
            stereo[2*i]=stereo[2*i+1]=(int16_t)sample;
            if (env) { phase+=advance; if (phase>6.2831853f) phase-=6.2831853f; }
        }
        t+=1000000LL*SND_FRAMES/16000;
        size_t written=0;
        i2s_channel_write(i2s_tx,stereo,sizeof(stereo),&written,pdMS_TO_TICKS(100));
    }
}

static bool lr_any_active(void) { return lrtx_active() || lr_ssb_active(); }
static volatile int64_t sx_cw_until;     // end of the plain test carrier of "sx cw" (0 = off)
static bool tx_any_active(void) { return lr_any_active() || sx_tx_active() || sx_cw_until; }
static int16_t mic_process(int16_t raw);
// audio for lrssb iq (SSB through the LR2021): PC ring or microphone
static bool lr_audio_pop(int16_t *pcm)
{
    bool ok;
    portENTER_CRITICAL(&audio_lock);
    ok=settings.source==0 ? ring_pop(pc_ring,&pc_write,&pc_read,pcm) : ring_pop(mic_ring,&mic_write,&mic_read,pcm);
    portEXIT_CRITICAL(&audio_lock);
    if (ok && settings.source==1) *pcm=mic_process(*pcm);
    return ok;
}
static unsigned lr_audio_level(void)
{
    portENTER_CRITICAL(&audio_lock);
    unsigned n=settings.source==0 ? (pc_write-pc_read)&(AUDIO_RING-1) : (mic_write-mic_read)&(AUDIO_RING-1);
    portEXIT_CRITICAL(&audio_lock);
    return n;
}
static int16_t mic_process(int16_t raw)
{
    float x=raw/32768.0f;
    mic_dc+=.005f*(x-mic_dc);
    x=(x-mic_dc)*settings.mic_gain;
    float ax=fabsf(x);
    if (ax>mic_peak) mic_peak=ax;
    mic_env+=(ax>mic_env?.2f:.002f)*(ax-mic_env);
    mic_nf_acc+=ax;
    if (++mic_nf_k==800) {
        const float m=mic_nf_acc/800; mic_nf_acc=0; mic_nf_k=0;
        if (m<mic_nf_min[mic_nf_i]) mic_nf_min[mic_nf_i]=m;
    }
    if (++mic_nf_n>=MIC_NF_BLOCK) {
        mic_nf_n=0;
        mic_nf=fminf(mic_nf_min[0],fminf(mic_nf_min[1],mic_nf_min[2]));
        mic_nf_i=(mic_nf_i+1)%3; mic_nf_min[mic_nf_i]=1;
    }
    mic_thr=fminf(MIC_THR_MAX,fmaxf(settings.mic_gate,MIC_NF_OPEN*(mic_nf<1?mic_nf:0)));
    if (mic_env>mic_thr) mic_hold=2400;
    else if (mic_hold) mic_hold--;
    bool open=mic_env>mic_thr*.5f || mic_hold>0;
    mic_gate_gain=fminf(1,fmaxf(0,mic_gate_gain+(open?.05f:-.002f)));
    x=fminf(1,fmaxf(-1,x*mic_gate_gain));
    return (int16_t)(x*32767);
}

// ---- TX/RX switching ---------------------------------------------------------
// Never TX and RX at once (one LR2021). A transmit request pauses a running receiver;
// radio_task resumes it tx_hang_us after the last request, with the transmitter off.
// The PA switches itself by RF VOX.
static void note_tx_req(int64_t now)
{
    portENTER_CRITICAL(&state_lock);
    last_tx_req_us=now;
    portEXIT_CRITICAL(&state_lock);
}

static int64_t last_tx_req(void)
{
    portENTER_CRITICAL(&state_lock);
    int64_t v=last_tx_req_us;
    portEXIT_CRITICAL(&state_lock);
    return v;
}

// ---- transmitter: LR2021 (packet engine; CW/TUNE, SSB, FT8/FT4) --------------
static volatile int64_t lr_last_key_us;
// SX1280 on SPI3 (sx_tx.c). txdev 0: the LR2021 transmits, the receiver pauses (half
// duplex); txdev 1: the SX1280 transmits, the LR2021 keeps receiving (full duplex).
// FT8/FT4 as packets (lrft) always go through the LR2021. sxcal: Hz added to the SX1280's
// frequency. sx_cw_until ends the plain test carrier of "sx cw" (NRESET low).
static volatile uint8_t txdev;
// The SX1280 does not answer (module missing, no clock): TX is blocked. NEVER over to the LR2021 by itself, its
// output may be open: that takes "txdev lr" from the operator. Checked at boot, every 60 s while missing, and
// with "txdev sx" / "sx on".
static volatile bool sx_missing;
static inline bool sx_use(void) { return txdev==1; }
static volatile int32_t sxcal_hz;
static void sx_cw_end(void) { if (sx_cw_until) { sx_tx_reset(true); sx_cw_until=0; } }
static void sx_kill(void) { sx_tx_abort(); sx_cw_end(); }
// The one way to disarm: nothing may key any more. SX/LR runs see tx_enabled go away and end with their ramp
// (5 ms); the plain test carrier has no run and is switched off here.
static volatile bool text_stop;
static void tx_disarm(void)
{
    tx_enabled=false; tune=soft_key=kt_key=false; text_stop=true;
    sx_cw_end();
}
static void txdev_load(void)
{
    nvs_handle_t h; uint8_t d=0; int32_t c=0;
    if (nvs_open("qo100tx",NVS_READONLY,&h)==ESP_OK) { nvs_get_u8(h,"txdev",&d); nvs_get_i32(h,"sxcal",&c); nvs_close(h); }
    txdev=d==1; sxcal_hz=c>=-20000 && c<=20000 ? c : 0;
}
static bool txdev_save(void)
{
    nvs_handle_t h;
    if (nvs_open("qo100tx",NVS_READWRITE,&h)!=ESP_OK) return false;
    bool ok=nvs_set_u8(h,"txdev",txdev)==ESP_OK && nvs_set_i32(h,"sxcal",sxcal_hz)==ESP_OK && nvs_commit(h)==ESP_OK;
    nvs_close(h); return ok;
}
// PA PTT (GPIO23, board_pa_ptt): paptt 0 = the PA keys itself (RF VOX), output stays low; paptt 1 = the
// firmware keys it PA_PTT_LEAD_MS before each run and releases it PA_PTT_TAIL_MS after the RF has ended.
// Stored in NVS ("paptt").
#define PA_PTT_LEAD_MS 30
#define PA_PTT_TAIL_MS 300
static volatile uint8_t pa_ptt_mode;
static portMUX_TYPE ptt_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile int64_t pa_ptt_rf_us;     // last time RF was on (or a run was about to start)
// PA in the transmit path ("pa", stored). Off: no PTT line, no PA tables, full power range. On: the drive is limited to
// pa_max dBm, whoever sets it, and the PA tables take part in the predistortion (pa_lin).
static volatile bool pa_en, pa_lin=true;
static volatile int8_t pa_max=3;
static inline bool pa_ptt_used(void) { return pa_en && pa_ptt_mode; }
static int pwr_limit(int dbm) { return pa_en && dbm>pa_max ? pa_max : dbm; }
static void pa_apply(void)
{
    sx_pa=sx_paph=pa_en && pa_lin ? 1 : 0;
    settings.power_dbm=(int8_t)pwr_limit(settings.power_dbm);
}
static void pa_load(void)                // after paptt_load
{
    nvs_handle_t h; uint8_t en=pa_ptt_mode, lin=1; int8_t mx=3;
    if (nvs_open("qo100tx",NVS_READONLY,&h)==ESP_OK) {
        nvs_get_u8(h,"pa_en",&en); nvs_get_u8(h,"pa_lin",&lin); nvs_get_i8(h,"pa_max",&mx); nvs_close(h);
    }
    pa_en=en==1; pa_lin=lin!=0; pa_max=mx<TX_MIN_DBM||mx>TX_MAX_DBM?3:mx;
    pa_apply();
}
static bool pa_save(void)
{
    nvs_handle_t h;
    if (nvs_open("qo100tx",NVS_READWRITE,&h)!=ESP_OK) return false;
    bool ok=nvs_set_u8(h,"pa_en",pa_en)==ESP_OK && nvs_set_u8(h,"pa_lin",pa_lin)==ESP_OK &&
            nvs_set_i8(h,"pa_max",pa_max)==ESP_OK && nvs_commit(h)==ESP_OK;
    nvs_close(h); return ok;
}
static void paptt_load(void)
{
    nvs_handle_t h; uint8_t m=0;
    if (nvs_open("qo100tx",NVS_READONLY,&h)==ESP_OK) { nvs_get_u8(h,"paptt",&m); nvs_close(h); }
    pa_ptt_mode=m==1;
}
static bool paptt_save(void)
{
    nvs_handle_t h;
    if (nvs_open("qo100tx",NVS_READWRITE,&h)!=ESP_OK) return false;
    bool ok=nvs_set_u8(h,"paptt",pa_ptt_mode)==ESP_OK && nvs_commit(h)==ESP_OK;
    nvs_close(h); return ok;
}
// Before a run starts: key the PA and give it time to switch.
static void pa_ptt_lead(void)
{
    portENTER_CRITICAL(&ptt_lock);                     // against a release by pa_ptt_poll in between
    pa_ptt_rf_us=esp_timer_get_time();
    bool key=pa_ptt_used() && !board_pa_ptt_get();
    if (key) board_pa_ptt(true);
    portEXIT_CRITICAL(&ptt_lock);
    if (key) vTaskDelay(pdMS_TO_TICKS(PA_PTT_LEAD_MS));
}
// Every tick (txrx_task): keyed while RF is on, released after the tail. Mode 0 releases only with RF off.
static void pa_ptt_poll(int64_t now)
{
    bool rf=tx_any_active();
    portENTER_CRITICAL(&ptt_lock);
    if (rf) pa_ptt_rf_us=now;
    if (pa_ptt_used() && rf && !board_pa_ptt_get()) board_pa_ptt(true);
    if (board_pa_ptt_get() && !rf && (!pa_ptt_used() || now-pa_ptt_rf_us>PA_PTT_TAIL_MS*1000LL)) board_pa_ptt(false);
    portEXIT_CRITICAL(&ptt_lock);
}
static void sx_say(const char *s) { reply("%s\r\n",s); }
static char lr_msg[96] = "";
static void lr_say(const char *s) { strncpy(lr_msg, s, sizeof(lr_msg) - 1); }
// ---- CW keying ----------------------------------------------------------------
// The RF follows the key with a fixed delay, so that the PA PTT lead and the start of the transmitter do not
// eat the first element. keyer_task logs the key changes every ms; the sidetone is not delayed.
#define KEY_DELAY_SX_MS 20
#define KEY_DELAY_LR_MS 60               // the receiver has to pause first
#define KEY_ED 64
static struct { int64_t t; bool on; } key_ed[KEY_ED];   // every change of the key with its planned time
static unsigned key_ed_n;                // edges logged so far
static volatile int64_t last_local_key_us;
static bool cw_key_raw(void) { return settings.mode==1 && (soft_key || keyer_key || text_key || kt_key); }
static void key_push(int64_t t, bool k)  // state_lock held
{
    if (key_ed_n && key_ed[(key_ed_n-1)%KEY_ED].on==k) return;
    if (key_ed_n && t<key_ed[(key_ed_n-1)%KEY_ED].t) t=key_ed[(key_ed_n-1)%KEY_ED].t;
    key_ed[key_ed_n%KEY_ED].t=t; key_ed[key_ed_n%KEY_ED].on=k; key_ed_n++;
}
static void key_log(int64_t now, int64_t t)
{
    if (settings.mode==1 && keyer_key) last_local_key_us=now;
    portENTER_CRITICAL(&state_lock);
    key_push(t,cw_key_raw());
    portEXIT_CRITICAL(&state_lock);
}
static bool key_at(int64_t t)            // state of the key at that time
{
    bool k=false;
    portENTER_CRITICAL(&state_lock);
    unsigned n=key_ed_n<KEY_ED?key_ed_n:KEY_ED;
    for (unsigned i=1;i<=n;i++) if (key_ed[(key_ed_n-i)%KEY_ED].t<=t) { k=key_ed[(key_ed_n-i)%KEY_ED].on; break; }
    portEXIT_CRITICAL(&state_lock);
    return k;
}
_Static_assert(KEY_DELAY_LR_MS>LRTX_CW_AHEAD_MS,"the LR2021 asks for the key ahead of time");
static bool key_delayed(int64_t now)
{
    return key_at(now-1000LL*((sx_use()?KEY_DELAY_SX_MS:KEY_DELAY_LR_MS)+(pa_ptt_used()?PA_PTT_LEAD_MS:0)));
}
// "kt <ms> 0|1": key change of a keyer in the PC with the PC's own time. Link and PC delay every message
// differently; played KT_BUF_MS behind the quickest one, the rhythm comes out as it was keyed (with the RF delay
// on top, about 30 ms of jitter do no harm).
#define KT_BUF_MS 15
static void kt_edge(double ms, bool on)
{
    static int64_t off, last; static bool have;
    const int64_t now=esp_timer_get_time(), ts=(int64_t)(ms*1000), d=now-ts;
    if (!have || now-last>10000000 || d<off || d-off>300000) off=d;
    else off+=(now-last)/5000;                         // clocks drift apart: forget the quickest slowly
    have=true; last=now;
    portENTER_CRITICAL(&state_lock);
    kt_key=on && settings.mode==1;
    key_push(ts+off+KT_BUF_MS*1000,kt_key);
    portEXIT_CRITICAL(&state_lock);
}
// ---- time-out and lock ---------------------------------------------------------
// tx_lock: no new TX request counts until the request has been gone for 1 s. Set by the time-out
// (tx_tot_s of continuous request, gaps < 1 s included; TUNE at most 120 s) and after 3 failed SX1280 starts.
static volatile unsigned tx_tot_s=300;
static const char *volatile tx_lock;
static volatile int64_t tx_req_t0;       // start of the running request, 0 = none
// TX request: CW/TUNE with the key or tune; SSB: PC audio keys while it flows, the microphone with
// the PTT (paddle contacts or soft key), which also works without a host (field). The host watchdog
// applies to PC audio and software controls only.
static bool tx_request_raw(int64_t now, const board_gps_t *g, bool *allowed_out)
{
    bool host_live=now-last_host_us<HOST_TIMEOUT_US;
    bool ssb=settings.mode==0 && !tune;
    bool ptt=paddle_dit || paddle_dah;
    bool local_key=(settings.mode==1 && now-last_local_key_us<200000) ||
        (ssb && settings.source==1 && settings.ptt_required && ptt);
    bool allowed=tx_enabled && (g->gps_ready || !gps_gate) &&
        now-mode_change_us>=TX_MODE_GUARD_US && (host_live || local_key);
    if (allowed_out) *allowed_out=allowed;
    int64_t src_last=settings.source==0?last_pc_us:last_mic_us;
    return allowed && (tune || cw_key_raw() ||
        (ssb && now-src_last<SOURCE_TIMEOUT_US &&
         (!settings.source || !settings.ptt_required || ptt || soft_key)));
}
static bool lr_request(int64_t now, const board_gps_t *g, bool *allowed_out)
{
    bool a, r=tx_request_raw(now,g,&a);
    if (tx_lock || (sx_use() && sx_missing)) a=r=false;
    if (allowed_out) *allowed_out=a;
    return r;
}
static void tot_poll(int64_t now)        // txrx_task, every tick
{
    static int64_t last;
    board_gps_t g=board_gps();
    if (tx_request_raw(now,&g,NULL)) {
        if (!tx_req_t0) tx_req_t0=now;
        last=now;
        unsigned lim=tune && tx_tot_s>120 ? 120 : tx_tot_s;
        if (!tx_lock && now-tx_req_t0>lim*1000000LL) { tx_lock="time-out"; reply("TX: time-out after %u s; release the key/PTT first\r\n",lim); }
        else if (!tx_lock && sx_tx_fails()>=3) {
            tx_lock="SX1280 fails"; sx_missing=true;
            reply("TX: the SX1280 failed 3 times, TX is blocked (txdev lr: LR2021, if its output is connected)\r\n");
        }
        if (tx_lock) tune=false;
    } else if (tx_req_t0 && now-last>1000000) {
        tx_req_t0=0;
        if (tx_lock) { tx_lock=NULL; sx_tx_fails_clear(); reply("TX: lock released\r\n"); }
    }
}
// The controlling host has been silent for HOST_TIMEOUT_US: drop everything it had keyed, so that nothing
// starts again by itself when it comes back. The arming stays for local operation (paddle, microphone PTT).
static void host_lost(int64_t now)
{
    if (now-last_host_us<HOST_TIMEOUT_US) return;
    bool was=tune || soft_key || kt_key || text_busy || (tx_enabled && settings.mode==0 && settings.source==0) || sx_cw_until;
    if (!was) return;
    tune=soft_key=kt_key=false; text_stop=true; sx_cw_end();
    if (settings.mode==0 && settings.source==0) tx_enabled=false;
    reply("HOST: silent for 5 s; key released%s\r\n",tx_enabled?"":", TX disabled");
}

// LR2021 runs take frequency and power at the start: after a change the run ends (CW: ramp down) and
// radio_task starts it again, 150 ms after the last change.
static double lr_run_hz; static int lr_run_dbm;
static double tx_hz_now(void)
{
    portENTER_CRITICAL(&state_lock);
    double f=settings.frequency_hz; float p=settings.ppm;
    portEXIT_CRITICAL(&state_lock);
    return f*(1+p/1000000.0);
}
static bool lr_changed(int64_t now)
{
    return (lr_run_dbm!=settings.power_dbm || fabs(lr_run_hz-tx_hz_now())>0.5) && now-dirty_us>150000;
}
// SX1280 runs follow them while they run (every ms; the double arithmetic only after a change)
static void sx_live(double *hz, int *dbm)
{
    static double f0; static float p0; static int32_t c0; static double h;
    portENTER_CRITICAL(&state_lock);
    double f=settings.frequency_hz; float p=settings.ppm;
    portEXIT_CRITICAL(&state_lock);
    int32_t c=sxcal_hz;
    if (memcmp(&f,&f0,sizeof(f)) || p!=p0 || c!=c0) { f0=f; p0=p; c0=c; h=f*(1+p/1000000.0)+c; }
    *hz=h; *dbm=settings.power_dbm;
}

// Key of a running transmitter (polled every ms by the LR2021 task on core 1 or the SX task).
static bool lr_key_at(int64_t t) { return tune || (settings.mode==1 && key_delayed(t)); }
static bool lr_key_gate(void)
{
    int64_t now = esp_timer_get_time();
    board_gps_t g = board_gps();
    bool allowed, req = lr_request(now, &g, &allowed);
    bool key = allowed && lr_key_at(now);
    if (req || key || (allowed && text_busy)) { lr_last_key_us = now; note_tx_req(now); }
    if (!sx_use() && lr_changed(now)) return false;
    return allowed;
}
static bool lr_key_now(void) { return lr_key_gate() && lr_key_at(esp_timer_get_time()); }
// The run ends when the key has been up for the TX hang time and the ramp is down. Disarmed or TUNE off
// in USB: the key is up already (lr_key_now), only the ramp still has to finish.
static bool lr_cw_allowed(void)
{
    static int64_t off_us;
    int64_t now = esp_timer_get_time();
    if (rx_active()) return false;
    if (!tx_enabled || !(settings.mode == 1 || tune) || lr_changed(now)) {
        if (!off_us) off_us = now;
        return !lrtx_cw_silent() && now - off_us < 80000;
    }
    off_us = 0;
    return !(now - lr_last_key_us > tx_hang_us && lrtx_cw_silent());
}
// SSB run: ends 100 ms after the request goes away (PTT up, PC audio stopped ...), at once when disarmed
static bool lr_ssb_allowed(void)
{
    int64_t now = esp_timer_get_time();
    if (!tx_enabled || rx_active() || settings.mode != 0 || tune || lr_changed(now)) return false;
    board_gps_t g = board_gps();
    if (lr_request(now, &g, NULL)) { lr_last_key_us = now; note_tx_req(now); }
    return now - lr_last_key_us < 100000;
}
static bool lr_ft_allowed(void) { return tx_enabled && !rx_active(); }
// SX1280 runs: as the LR2021 ones, but the receiver keeps running
static bool sx_cw_allowed(void)
{
    if (!tx_enabled || !sx_use() || !(settings.mode==1 || tune)) return false;
    return esp_timer_get_time()-lr_last_key_us<=tx_hang_us;
}
static bool sx_ssb_allowed(void)
{
    if (!tx_enabled || !sx_use() || settings.mode!=0 || tune) return false;
    int64_t now=esp_timer_get_time();
    board_gps_t g=board_gps();
    if (lr_request(now,&g,NULL)) { lr_last_key_us=now; note_tx_req(now); }
    return now-lr_last_key_us<100000;
}
// Applies changed TX filter settings (not while the SX task uses them). Called from both
// radio_task and txrx_task: the first one to see the flag takes it.
static void dsp_apply(void)
{
    if (!dsp_dirty || sx_tx_active()) return;
    tx_dsp_config_t copy;
    portENTER_CRITICAL(&state_lock);
    bool take=dsp_dirty; copy=settings.dsp; dsp_dirty=false;
    portEXIT_CRITICAL(&state_lock);
    if (take) tx_dsp_configure(&copy);
}
// Why an SX run stopped being allowed: the inputs of lr_request / sx_*_allowed at that moment.
static const char *sx_why(void)
{
    static char b[112];
    int64_t now=esp_timer_get_time();
    board_gps_t g=board_gps();
    int64_t src_last=settings.source==0?last_pc_us:last_mic_us;
    snprintf(b,sizeof(b),"tx=%d tune=%d mode=%u gps=%d host=%lldms src=%lldms key=%lldms",
             tx_enabled,tune,settings.mode,g.gps_ready,(long long)((now-last_host_us)/1000),
             (long long)((now-src_last)/1000),(long long)((now-lr_last_key_us)/1000));
    return b;
}
// Full duplex (txdev sx): starts SX1280 runs. Runs here on core 0, because the RX worker on
// core 1 (higher priority) starves radio_task while the receiver streams.
static void sx_start_poll(int64_t now)
{
    board_gps_t g=board_gps();
    bool allowed;
    bool tx_req=lr_request(now,&g,&allowed);
    if (tx_req) note_tx_req(now);
    if (!(tx_req && allowed && !sx_tx_active() && !lr_any_active() && !sx_cw_until)) return;
    dsp_apply();
    lr_last_key_us=now;
    bool cw=settings.mode==1 || tune;
    uint32_t vms; bool vox=lr_ssb_vox(&vms);
    sx_tx_run r={.cw=cw,.key=lr_key_now,.allowed=cw?sx_cw_allowed:sx_ssb_allowed,
        .pop=lr_audio_pop,.level=lr_audio_level,.amp_gain=settings.dsp.amp_gain,
        .amp_min=settings.dsp.amp_min_a,.vox=vox,.vox_ms=vms,.say=sx_say,.why=sx_why,.live=sx_live};
    sx_live(&r.hz,&r.dbm);
    pa_ptt_lead();
    vTaskDelay(pdMS_TO_TICKS(sx_tx_begin(&r) ? 50 : 100));   // the run starts (or says why not)
}
static void txrx_task(void *arg)
{
    (void)arg;
    while (true) {
        int64_t now=esp_timer_get_time();
        pa_ptt_poll(now);
        tot_poll(now);
        host_lost(now);
        if (sx_use()) sx_start_poll(now);
        else if (rx_active()) {
            board_gps_t g=board_gps();
            if (lr_request(now,&g,NULL)) {
                note_tx_req(now);
                if (rx_pause()) txrx_switches++;
            }
        }
        vTaskDelay(1);
    }
}

// Starts LR2021 runs on a request (txrx_task has paused the receiver), resumes the receiver
// after the hang time; the run tasks key and end themselves (lr_key_now / lr_*_allowed).
static volatile bool lr_claim;           // lrft is taking the LR2021: radio_task keeps its hands off
// ---- FT8/FT4 through the SX1280 (txdev sx): GFSK baseband at 8 kHz, the receiver keeps running ----
#define FTS_MAX_SPS 1280
static uint8_t fts_tone[105]; static unsigned fts_nsym, fts_sps, fts_ntone; static uint32_t fts_n;
static float fts_spacing, fts_ph, *fts_pulse;           // pulse: 3 symbols
static int64_t fts_until;
static bool fts_iq(float *I, float *Q)
{
    const uint32_t total=fts_nsym*fts_sps;
    bool more=fts_n<total;
    uint32_t n=more?fts_n:total-1;
    int s=(int)(n/fts_sps); float f=0, centre=(fts_ntone-1)/2.0f;
    for (int k=s-1;k<=s+1;k++) {
        int j=(int)n-(k-1)*(int)fts_sps;
        if (j<0 || j>=(int)(3*fts_sps)) continue;
        int kk=k<0?0:k>=(int)fts_nsym?(int)fts_nsym-1:k;  // first/last symbol extended
        f+=((float)fts_tone[kk]-centre)*fts_pulse[j];
    }
    fts_ph+=2*3.14159265f*f*fts_spacing/8000;
    if (fts_ph>3.14159265f) fts_ph-=6.2831853f; else if (fts_ph<-3.14159265f) fts_ph+=6.2831853f;
    *I=cosf(fts_ph); *Q=sinf(fts_ph);
    if (more) fts_n++;
    return more;
}
static bool fts_allowed(void)
{
    board_gps_t g=board_gps();
    return tx_enabled && sx_use() && (g.gps_ready || !gps_gate) && esp_timer_get_time()<fts_until;
}
static bool cal_allowed(void) { return tx_enabled && sx_use() && esp_timer_get_time()<fts_until; }
static bool fts_begin(double hz, bool ft4, const uint8_t *tones, unsigned nsym)
{
    if (!fts_pulse && !(fts_pulse=malloc(3*FTS_MAX_SPS*sizeof(float)))) return false;
    fts_sps=ft4?384:1280; fts_nsym=nsym; fts_ntone=ft4?4:8; fts_spacing=ft4?20.833333f:6.25f;
    memcpy(fts_tone,tones,nsym);
    const float c=3.14159265f*sqrtf(2.0f/logf(2.0f)), bt=ft4?1.0f:2.0f;
    for (unsigned j=0;j<3*fts_sps;j++) {
        float t=(float)j/fts_sps-1.5f;
        fts_pulse[j]=0.5f*(erff(c*bt*(t+0.5f))-erff(c*bt*(t-0.5f)));
    }
    fts_n=0; fts_ph=0; fts_until=esp_timer_get_time()+(int64_t)(nsym*fts_sps/8+1000)*1000;
    sx_tx_run r={.hz=hz+sxcal_hz,.dbm=settings.power_dbm,.allowed=fts_allowed,.iq=fts_iq,.amp_gain=1,.amp_min=1e-6f,.say=sx_say};
    pa_ptt_lead();
    return sx_tx_begin(&r);
}

static void radio_task(void *arg)
{
    while (true) {
        int64_t now=esp_timer_get_time();
        dsp_apply();
        board_gps_t g=board_gps();
        bool allowed;
        bool tx_req=lr_request(now,&g,&allowed);
        if (tx_req) note_tx_req(now);
        if (sx_use()) {                               // full duplex: txrx_task starts the SX runs
            if (rx_paused() && !lr_any_active() && !lr_claim && now-last_tx_req()>=tx_hang_us) {   // e.g. after lrft or a switch from txdev lr
                if (rx_resume()) { rx_resume_errors++; vTaskDelay(pdMS_TO_TICKS(200)); }
            }
        } else if (!rx_active() && !tx_any_active() && !lr_claim) {
            bool cw=settings.mode==1 || tune;
            double hz=tx_hz_now();
            if (tx_req && allowed && now-last_tx_req()<tx_hang_us) {
                lr_last_key_us=now;
                lr_run_hz=hz; lr_run_dbm=settings.power_dbm;
                pa_ptt_lead();
                bool ok=cw ? lrtx_cw_begin((uint32_t)llround(hz),2*settings.power_dbm,lr_key_gate,lr_key_at,lr_say,lr_cw_allowed)
                           : lr_ssb_begin((uint32_t)llround(hz),2*settings.power_dbm,lr_ssb_allowed,lr_say);
                if (!ok) vTaskDelay(pdMS_TO_TICKS(100));
            } else if (rx_paused() && !tx_req && now-last_tx_req()>=tx_hang_us) {
                if (rx_resume()) { rx_resume_errors++; vTaskDelay(pdMS_TO_TICKS(200)); }   // retried while paused
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// SSB speech pauses (carrier off, lr_ssb.c): stored apart from settings_t (its NVS layout stays)
#define VOX_MS_MIN 200
#define VOX_MS_MAX 3000
static void vox_load(void)
{
    nvs_handle_t h; uint8_t en=1; uint32_t ms=800;
    if (nvs_open("qo100tx",NVS_READONLY,&h)==ESP_OK) {
        nvs_get_u8(h,"vox_en",&en); nvs_get_u32(h,"vox_ms",&ms); nvs_close(h);
    }
    if (ms<VOX_MS_MIN || ms>VOX_MS_MAX) ms=800;
    lr_ssb_set_vox(en!=0,ms);
}
static bool vox_save(void)
{
    uint32_t ms; bool en=lr_ssb_vox(&ms);
    nvs_handle_t h;
    if (nvs_open("qo100tx",NVS_READWRITE,&h)!=ESP_OK) return false;
    bool ok=nvs_set_u8(h,"vox_en",en)==ESP_OK && nvs_set_u32(h,"vox_ms",ms)==ESP_OK && nvs_commit(h)==ESP_OK;
    nvs_close(h);
    return ok;
}

// Is the SX1280 there? Short reset and register check, no RF. Not while anything transmits.
static void sx_probe(void)
{
    if (tx_any_active()) return;
    char l[200];
    bool ok=board_si_clk4_on() && sx_tx_on(l,sizeof(l));
    sx_tx_reset(true);
    if (ok) sx_tx_fails_clear();
    if (ok==sx_missing) {
        sx_missing=!ok;
        if (txdev==1) reply(ok?"TX: the SX1280 is back\r\n":
                            "TX: the SX1280 does not answer, TX is blocked (txdev lr: LR2021, if its output is connected)\r\n");
    }
}

static void print_status(void)
{
    board_gps_t gps=board_gps();
    uint32_t vox_ms; unsigned vox_on=lr_ssb_vox(&vox_ms);
    unsigned ptt=(paddle_dit||paddle_dah||soft_key?1:0) |
        (settings.ptt_required?2:0) |
        (settings.source && settings.ptt_required && !paddle_dit && !paddle_dah && !soft_key?4:0);
    reply("!S board=p4 mode=%u tune=%u tx=%u pwr=%d ppm=%.4f freq=%.1f "
          "gps=%u gate=%u dirty=%u kwpm=%u kmode=%u key=%u pdl=%u "
          "sthz=%u stvol=%u src=%u ptt=%u rf=%u codec=%u vox=%u vms=%lu ctl=%s txdev=%s sxmiss=%d paptt=%u%u tot=%u lock=%u pa=%u pamax=%d palin=%u\r\n",
          settings.mode,tune,tx_enabled,settings.power_dbm,settings.ppm,settings.frequency_hz,
          gps.gps_ready,gps_gate,dirty,settings.keyer_wpm,settings.keyer_mode,
          cw_key_raw()?1:0,(paddle_dit?1:0)|(paddle_dah?2:0),
          settings.sidetone_hz,settings.sidetone_vol,settings.source,ptt,tx_any_active(),codec_ready,
          vox_on,(unsigned long)vox_ms,ctl_owner<0?"-":link_names[ctl_owner],txdev?"sx":"lr",txdev==1 && sx_missing,
          (unsigned)pa_ptt_mode,(unsigned)board_pa_ptt_get(),
          tx_req_t0 ? (unsigned)((esp_timer_get_time()-tx_req_t0)/1000000) : 0u,tx_lock?1:0,(unsigned)pa_en,(int)pa_max,(unsigned)pa_lin);
}

static void print_config(void)
{
    reply("CFG:\r\n  fw=" FW_VERSION "  built=" __DATE__ " " __TIME__ "\r\n");
    reply("  board=ESP32-P4-NANO  audio=CH343 serial PCM 8000 Hz mono\r\n");
    reply("  freq=%.1f Hz (target)  ppm=%.4f  tx=%s  txpwr=%d dBm\r\n",
          settings.frequency_hz,settings.ppm,tx_enabled?"ON":"OFF",settings.power_dbm);
    reply("  gpsdo=%s (GPS discipline)\r\n",board_gpsdo_enabled()?"on":"off");
    { uint32_t ms; bool en=lr_ssb_vox(&ms); reply("  vox=%s ms=%lu (SSB carrier off in speech pauses)\r\n",en?"on":"off",(unsigned long)ms); }
    reply("  mode=%s  tune=%s  gps=%s  gpsgate=%s  config=%s\r\n",
          settings.mode?"CW":"USB",tune?"ON":"OFF",board_gps().gps_ready?"ready":"wait",
          gps_gate?"ON":"OFF",dirty?"unsaved":loaded?"flash":"defaults");
    reply("  keyer=%u wpm=%u ratio=%.1f sidetone=%u Hz vol=%u%%\r\n",
          settings.keyer_mode,settings.keyer_wpm,settings.keyer_ratio,
          settings.sidetone_hz,settings.sidetone_vol);
    reply("  src=%s mic_gain=%.1f mic_gate=%.3f ptt=%u\r\n",
          settings.source?"mic":"pc",settings.mic_gain,settings.mic_gate,settings.ptt_required);
    reply("  enable bp=%u eq=%u comp=%u\r\n",settings.dsp.bandpass,
          settings.dsp.eq,settings.dsp.comp);
    reply("  bp_lo=%.1f bp_hi=%.1f bp_stages=%u\r\n",settings.dsp.bp_lo,
          settings.dsp.bp_hi,settings.dsp.bp_stages);
    reply("  eq_low_hz=%.1f eq_low_db=%.1f eq_high_hz=%.1f eq_high_db=%.1f\r\n",
          settings.dsp.eq_low_hz,settings.dsp.eq_low_db,
          settings.dsp.eq_high_hz,settings.dsp.eq_high_db);
    reply("  comp_thr=%.1f ratio=%.1f att=%.1fms rel=%.1fms makeup=%.1f "
          "knee=%.1f outlim=%.3f\r\n",settings.dsp.comp_thr,settings.dsp.comp_ratio,
          settings.dsp.comp_att,settings.dsp.comp_rel,settings.dsp.comp_makeup,
          settings.dsp.comp_knee,settings.dsp.comp_outlim);
    reply("  amp_gain=%.3f amp_min_a=%.9f\r\n",settings.dsp.amp_gain,settings.dsp.amp_min_a);
}

static void print_help(void)
{
    reply("RX: rx start <Hz> [ip] | rx tune <Hz> | rx rate <pairs/s> | rx spi <kHz> | rx stop | rx gain 0..13 | rx ppm <v> | rx\r\n");
    reply("TX: get status version diag lr info gpsdo [on|off] vox [on|off|ms 200..3000] gpsgate 0|1 gpshold <0..3600 s> gpsref tcxo|ocxo|25|20|30|10 gpsfb on|off tx 0|1 mode usb|cw "
          "freq <Hz> ppm <value> txpwr <-18..13> tune 0|1 cw stop key 0|1 cwtext [@wpm] <text>|stop kt <ms> 0|1 txtot [s]\r\n");
    reply("Audio: src pc|mic (PC=serial 8k PCM) ptt 0|1 mic gain|gate <value>\r\n");
    reply("TX/RX: keying TX pauses a running receiver, it resumes after txhang [ms] (default 400)\r\n");
    reply("PA: ui on|off|sh1106 0|1|lang en|de (OLED, encoder) | paptt 0|1 (0 = PA RF VOX, 1 = firmware keys PTT on GPIO23, stored)\r\n");
    reply("    pa [on|off|max <dBm>|lin 0|1] (PA in the transmit path: drive limit, its tables in the predistortion; stored)\r\n");
    reply("Chip calibration: cal tab|set|par|save|reset|rx|cap|get, cal stair [dBm] [s], cal two <level 0..1> [dBm] [s] (see chipcal.c)\r\n");
    reply("Ref: clk0 0|1 (Si5351 32 MHz) | lrref 0|1 (LR2021 crystal / external 32 MHz in TCXO mode)\r\n");
    reply("LR2021 TX experiments: lrtx help (0x0293 raw I/Q)\r\n");
    reply("Keyer: keyer mode straight|a|b, wpm 5..60, ratio 2..5, "
          "tone 300..1200, vol 0..100, test 0|1\r\n");
    reply("DSP: enable bp|eq|comp 0|1; set bp_lo|bp_hi|bp_stages|eq_low_hz|"
          "eq_low_db|eq_high_hz|eq_high_db|comp_thr|comp_ratio|comp_att|"
          "comp_rel|comp_makeup|comp_knee|comp_outlim|amp_gain|amp_min_a <value>\r\n");
    reply("Diag: si <reg> [value] (SI5351 register, not saved)\r\n");
    reply("Net: net | net dhcp (default; no lease after %u s -> %s) | net auto (same + DHCP server, direct cable only)\r\n"
          "     | net static <ip> <mask> <gw>;\r\n"
          "     applies after reboot; TCP %u, discovery UDP %u. Control lock: the link that arms TX owns it (ctl=).\r\n",
          NET_FALLBACK_S,NET_FALLBACK_IP,NET_TCP_PORT,NET_DISCOVERY_PORT);
    reply("Memory: save defaults.  PC audio frame: FF A6 <samples:u8> <PCM16LE mono>.\r\n");
}

static void say_str(const char *s) { reply("%s", s); }
// LR2021 TX experiment (lrtx.c): only armed, with the receiver off.
static bool si_by_hand;                  // "si <reg> <value>" used: TX stays locked until a reboot
static char text_buf[200]; static volatile bool text_go; static unsigned text_wpm;   // cwtext: handed to keyer_task
static bool lrtx_allowed(void) { return tx_enabled && !rx_active() && !rx_paused(); }


static bool cmd_local;                    // command of the front panel (ui.c): no host link behind it
static void handle_command(char *line)
{
    char *args[40]={0}, *save=NULL;
    int n=0;
    for (char *p=strtok_r(line," \r\n\t",&save);p;p=strtok_r(NULL," \r\n\t",&save)) {
        if (n>=40) { reply("ERR: too many words\r\n"); return; }
        args[n++]=p;
    }
    if (!n) return;
    int64_t now=esp_timer_get_time();
    char *cmd=args[0];
    if (!cmd_local) link_seen[cur_link]=now;
    bool owner_live=ctl_owner>=0 && now-link_seen[ctl_owner]<HOST_TIMEOUT_US;
    if (ctl_owner>=0 && (cmd_local || ctl_owner!=cur_link) && !owner_live) {
        // The controlling host went silent. Never hand its armed TX to the
        // other link: disarm first, the new host has to arm on its own.
        int old=ctl_owner;
        tx_disarm(); ctl_owner=-1;
        TaskHandle_t t=cmd_task; cmd_task=NULL;   // tell both links
        reply("CTL %s timed out; TX disabled\r\n",link_names[old]);
        cmd_task=t;
    }
    bool foreign=ctl_owner>=0 && (cmd_local || ctl_owner!=cur_link);
    if (!foreign && !cmd_local) { host_lost(now); last_host_us=now; }   // back after a silence: release first, then count as live
    static const char *const read_only[]={"status","get","version","time","diag","gpsdo","net","help","i2c","lr","rx","clk0","lrref","sys","txhang","vox","txdev","sxcal","paptt","pa","ui",NULL};
    bool ro=false;
    for (int i=0;read_only[i];i++) if (!strcasecmp(cmd,read_only[i])) ro=true;
    if ((!strcasecmp(cmd,"gpsdo") || !strcasecmp(cmd,"vox") || !strcasecmp(cmd,"txdev") || !strcasecmp(cmd,"sxcal") || !strcasecmp(cmd,"paptt") || !strcasecmp(cmd,"pa") || !strcasecmp(cmd,"ui")) && n>=2) ro=false;
    bool disarm=!strcasecmp(cmd,"stop") || (!strcasecmp(cmd,"tx") && n>=2 && !strcmp(args[1],"0"));
    if (foreign && !ro && !disarm) {
        reply("ERR: %s has control; tx 0 there first (or it times out)\r\n",link_names[ctl_owner]);
        return;
    }
    if (!strcasecmp(cmd,"status")) { print_status(); return; }
    if (!strcasecmp(cmd,"get")) { print_config(); return; }
    if (!strcasecmp(cmd,"help")) { print_help(); return; }
    if (!strcasecmp(cmd,"version")) {
        reply("FW: " FW_VERSION " built " __DATE__ " " __TIME__ "\r\n"); return;
    }
    if (!strcasecmp(cmd,"gpsdo")) {
        // gpsdo [on|off]: GPS discipline of the SI5351 (stored); off keeps the last correction
        if (n>=2) {
            bool v; if (!parse_bool(args[1],&v)) goto bad;
            if (!board_gpsdo_set_enabled(v)) { reply("ERR: not stored\r\n"); return; }
        }
        char s[448]; board_gps_line(s,sizeof(s)); reply("%s",s); return;
    }
    if (!strcasecmp(cmd,"vox")) {
        // vox [on|off] | vox ms <200..3000>: SSB carrier off in speech pauses (stored; not during TX:
        // the flash write would stall the LR2021 stream)
        if (n>=2) {
            uint32_t ms; bool en=lr_ssb_vox(&ms);
            if (!strcasecmp(args[1],"ms") && n>=3) {
                double v; if (!parse_number(args[2],&v) || v<VOX_MS_MIN || v>VOX_MS_MAX) goto bad;
                ms=(uint32_t)v;
            } else if (!parse_bool(args[1],&en)) goto bad;
            if (tx_any_active()) { reply("ERR: tx 0 first\r\n"); return; }
            lr_ssb_set_vox(en,ms);
            if (!vox_save()) { reply("ERR: not stored\r\n"); return; }
            print_status();
        }
        uint32_t ms; bool en=lr_ssb_vox(&ms);
        reply("OK vox=%s ms=%lu\r\n",en?"on":"off",(unsigned long)ms); return;
    }
    if (!strcasecmp(cmd,"gpshold")) {
        // GPS holdover: seconds TX stays allowed after the PPS stops (0 = off).
        if (n>=2) {
            char *end; long v=strtol(args[1],&end,10);
            if (*end || v<0 || v>3600 || !board_gpsdo_set_hold((unsigned)v)) goto bad;
        }
        reply("OK gpshold=%u s\r\n",board_gpsdo_hold()); return;
    }
    if (!strcasecmp(cmd,"gpsref")) {
        // Si5351C reference: 25 / tcxo = board TCXO at XA, 20 = OCXO doubled (ATtiny), 30 = OCXO 3rd harmonic,
        // ocxo = the last OCXO path chosen;
        // (10 = OCXO direct, test only). Stored, switched at once; a running receiver restarts.
        if (n>=2) {
            long v;
            if (!strcasecmp(args[1],"tcxo")) v=25;
            else if (!strcasecmp(args[1],"ocxo")) v=board_gpsdo_ocxo_ref();   // last OCXO path (20/30)
            else { char *end; v=strtol(args[1],&end,10); if (*end) goto bad; }
            if (tx_any_active()) { reply("ERR: tx 0 first (no reference switch while transmitting)\r\n"); return; }
            if (!board_gpsdo_set_ref((unsigned)v)) goto bad;
            for (int i=0;i<50 && board_gpsdo_ref_pending();i++) vTaskDelay(pdMS_TO_TICKS(20));
        }
        reply("OK gpsref=%u MHz active=%u MHz fallback=%s\r\n",board_gpsdo_ref_cfg(),board_gpsdo_ref(),
              board_gpsdo_fallback()?"active":board_gpsdo_fallback_enabled()?"on":"off"); return;
    }
    if (!strcasecmp(cmd,"gpsfb")) {
        // gpsfb [on|off]: TCXO fallback when the OCXO signal is lost (stored)
        if (n>=2) {
            bool v; if (!parse_bool(args[1],&v)) goto bad;
            if (!board_gpsdo_set_fallback(v)) { reply("ERR: not stored\r\n"); return; }
        }
        reply("OK gpsfb=%s%s\r\n",board_gpsdo_fallback_enabled()?"on":"off",board_gpsdo_fallback()?" (active)":""); return;
    }
    if (!strcasecmp(cmd,"diag")) {
        portENTER_CRITICAL(&audio_lock);
        unsigned fill=(mic_write-mic_read)&(AUDIO_RING-1), w=mic_write;
        int16_t last=mic_ring[(mic_write-1)&(AUDIO_RING-1)];
        portEXIT_CRITICAL(&audio_lock);
        reply("DIAG: lr_active=%u audio_underruns=%u codec=%u mic: ring=%u write=%u last=%d dc=%.4f env=%.4f age=%lld ms\r\n",
              tx_any_active(),sx_tx_underruns(),codec_ready,fill,w,last,mic_dc,mic_env,(long long)((esp_timer_get_time()-last_mic_us)/1000));
        return;
    }
    if (!strcasecmp(cmd,"bl")) {
        // bl on|off | bl lo <nominal LNB LO Hz> | bl corr <Hz> | bl (status)
        char s[256];
        if (n>=2 && !strcasecmp(args[1],"on")) rx_beacon_enable(true);
        else if (n>=2 && !strcasecmp(args[1],"off")) rx_beacon_enable(false);
        else if (n>=3 && !strcasecmp(args[1],"lo")) { double v=arg_num(args[2]); if (v<1e9) goto bad; rx_beacon_set_lo(v); }
        else if (n>=3 && !strcasecmp(args[1],"corr")) { double v=arg_num(args[2]); if (fabs(v)>2e6) goto bad; rx_beacon_set_corr(v); }
        else if (n>=2) goto bad;
        rx_beacon_status(s,sizeof(s)); reply("%s",s); return;
    }
    if (!strcasecmp(cmd,"af")) {
        // af on|off | af usb|lsb [lo hi] | af cw [width] | af dial <IF Hz> | af off <Hz from centre>
        // af pitch <Hz> | af vol <0..100> | af agc <target 0..1> [gain dB] | af (status)
        char s[512];
        if (!codec_ready) { reply("ERR: codec not available\r\n"); return; }
        if (n>=2 && !strcasecmp(args[1],"on")) rx_audio_enable(true);
        else if (n>=2 && !strcasecmp(args[1],"off") && n==2) rx_audio_enable(false);
        else if (n>=2 && (!strcasecmp(args[1],"usb") || !strcasecmp(args[1],"lsb"))) {
            float lo=n>=4 ? (float)arg_num(args[2]) : 200, hi=n>=4 ? (float)arg_num(args[3]) : 2900;
            if (lo<0 || hi>6000 || hi-lo<50) goto bad;
            rx_audio_set_mode(!strcasecmp(args[1],"usb") ? RX_DSP_USB : RX_DSP_LSB,lo,hi);
        } else if (n>=2 && !strcasecmp(args[1],"cw")) {
            float w=n>=3 ? (float)arg_num(args[2]) : 500;
            if (w<20 || w>3000) goto bad;
            rx_audio_set_mode(RX_DSP_CW,w,0);
        } else if (n>=3 && !strcasecmp(args[1],"dial")) rx_audio_set_dial((uint32_t)arg_num(args[2]));
        else if (n>=3 && !strcasecmp(args[1],"dl")) { double f=arg_num(args[2]); if (f<1e9) goto bad; rx_audio_set_downlink(f); }
        else if (n>=3 && !strcasecmp(args[1],"off")) rx_audio_set_offset((int32_t)strtol(args[2],NULL,10));
        else if (n>=3 && !strcasecmp(args[1],"pitch")) { float p=(float)arg_num(args[2]); if (p<200 || p>2000) goto bad; rx_audio_set_pitch(p); }
        else if (n>=3 && !strcasecmp(args[1],"codec")) {
            int v=atoi(args[2]);
            if (v<0 || v>100 || !codec_dev || esp_codec_dev_set_out_vol(codec_dev,v)!=ESP_CODEC_DEV_OK) goto bad;
            reply("AFCODEC: out_vol=%d\r\n",v); return;
        }
        else if (n>=3 && !strcasecmp(args[1],"nb")) {
            bool on=!strcasecmp(args[2],"on") || !strcmp(args[2],"1");
            float thr=n>=4 ? (float)arg_num(args[3]) : 8;
            if (thr<2 || thr>50) goto bad;
            rx_audio_set_nb(on,thr);
        } else if (n>=3 && !strcasecmp(args[1],"nr")) {
            bool on=!strcasecmp(args[2],"on") || !strcmp(args[2],"1");
            float lvl=n>=4 ? (float)arg_num(args[3]) : 0.5f;
            if (lvl<0 || lvl>1) goto bad;
            rx_audio_set_nr(on,lvl);
        }
        else if (n>=3 && !strcasecmp(args[1],"auto")) rx_ctl_set_auto(!strcasecmp(args[2],"on") || !strcmp(args[2],"1"));
        else if (n>=2 && !strcasecmp(args[1],"save")) { if (!rx_ctl_save()) { reply("ERR: save failed\r\n"); return; } }
        else if (n>=2 && !strcasecmp(args[1],"bench")) { reply("AFBENCH: %lld us CPU per second of I/Q (125 kS/s)\r\n",(long long)rx_audio_bench()); return; }
        else if (n>=3 && !strcasecmp(args[1],"vol")) rx_audio_set_volume(atoi(args[2]));
        else if (n>=3 && !strcasecmp(args[1],"agc")) rx_audio_set_agc((float)arg_num(args[2]),n>=4 ? (float)arg_num(args[3]) : 0);
        else if (n>=2) goto bad;
        rx_audio_status(s,sizeof(s)); reply("%s",s);
        rx_ctl_status(s,sizeof(s)); reply("%s",s); return;
    }
    if (!strcasecmp(cmd,"rx")) {
        // rx start <Hz> [ip] | rx stop | rx gain <0..13> | rx ppm <value> | rx (status)
        char s[512];
        if (n>=2 && (!strcasecmp(args[1],"start") || !strcasecmp(args[1],"stop") || !strcasecmp(args[1],"tune")))
            rx_ctl_manual();                            // the user takes over: no autostart
        if (n>=3 && !strcasecmp(args[1],"start")) {
            if (lr_any_active()) { reply("ERR: transmitting, rx start after TX (never TX and RX together)\r\n"); return; }
            double hz=arg_num(args[2]);
            uint32_t ip=0;
            if (n>=4) { struct in_addr a; if (!inet_aton(args[3],&a)) goto bad; ip=a.s_addr; }
            else ip=net_client_ip();
            if (!ip && !rx_audio_enabled()) { reply("ERR: give the PC address: rx start <Hz> <ip> (or connect over the network, or af on for audio only)\r\n"); return; }
            if (rx_active()) {                          // e.g. the autostart session (audio on the P4)
                reply("ERR: rx is already running, send rx stop first\r\n"); return; }
            int e=rx_start((uint32_t)hz,ip);
            if (e) { extern uint32_t lr2021_iq_last_fail;
                     reply("ERR: rx start failed (%d) last_fail op=0x%04lX stat/err=0x%04lX\r\n",e,
                           (unsigned long)(lr2021_iq_last_fail>>16),(unsigned long)(lr2021_iq_last_fail&0xFFFF));
                     lr2021_iq_last_fail=0; return; }
            // the I/Q stream to the PC goes over Ethernet only (USB carries control, not 4 Mbit/s):
            // without a network say so; the stream starts by itself once the P4 has an address
            if (ip && !net_have_ip())
                reply("WARN: no network (link=%d): no I/Q stream to the PC until the LAN cable is in and the P4 has an IP\r\n",
                      net_link_up());
        } else if (n>=3 && !strcasecmp(args[1],"tune")) {
            int e=rx_tune((uint32_t)arg_num(args[2]));
            if (e) { reply("ERR: rx tune failed (%d)\r\n",e); return; }
        } else if (n>=2 && !strcasecmp(args[1],"stop")) rx_stop();
        else if (n>=3 && !strcasecmp(args[1],"rate")) { if (!rx_set_rate((uint32_t)strtoul(args[2],NULL,10))) { reply("ERR: rx rate 125000|250000|500000|1000000, only while stopped\r\n"); return; } }
        else if (n>=4 && !strcasecmp(args[1],"bus")) { if (!rx_set_bus((unsigned)strtoul(args[2],NULL,10),(unsigned)strtoul(args[3],NULL,10))) { reply("ERR: rx bus <max_read 0|4..1020> <level_every 0..64>, only while stopped\r\n"); return; } }
        else if (n>=3 && !strcasecmp(args[1],"spi")) { if (lr_any_active() || !rx_set_spi((int)strtol(args[2],NULL,10))) { reply("ERR: rx spi <1000..40000 kHz>, only while stopped\r\n"); return; } }
        else if (n>=3 && !strcasecmp(args[1],"gain")) { if (!rx_set_gain((unsigned)strtoul(args[2],NULL,10))) goto bad; }
        else if (n>=3 && !strcasecmp(args[1],"ppm")) { if (!rx_set_ppb((int32_t)lround(arg_num(args[2])*1000))) goto bad; }
        else if (n>=2) goto bad;
        rx_status(s,sizeof(s)); reply("%s",s); return;
    }
    if (!strcasecmp(cmd,"lr") && (rx_active() || lr_any_active())) { reply("ERR: lr diagnostics need rx stop (and no lrtx run) first\r\n"); return; }
    if (!strcasecmp(cmd,"lr")) {
        // Core2021-HF bring-up: "lr info" resets the LR2021 and reads status/version/errors.
        char s[384];
        if (n>=2 && !strcasecmp(args[1],"pins")) { board_lr_pins(s,sizeof(s)); reply("%s",s); return; }
        if (n>=2 && !strcasecmp(args[1],"scan")) { board_lr_scan(say_str); return; }
        if (n>=2 && !strcasecmp(args[1],"xscan")) {
            if (sx_tx_active()) { reply("ERR: SX1280 is transmitting\r\n"); return; }
            sx_tx_release(); board_xscan(say_str); return; }
        if (n>=2 && !strcasecmp(args[1],"tcxolib")) {
            // lr tcxolib [ticks] [calmask]: the library's TCXO setup, status/errors after each step
            board_lr_tcxo_lib(s,sizeof(s),n>=3?(uint32_t)strtoul(args[2],NULL,0):32000,n>=4?(uint8_t)strtoul(args[3],NULL,0):0x6F,n>=5?(uint8_t)(strtoul(args[4],NULL,0)&7):0);
            reply("%s",s); return;
        }
        if (n>=2 && !strcasecmp(args[1],"tcxo")) {
            // lr tcxo [ticks] [tune]: is the external 32 MHz at XTA seen? (resets the LR2021)
            uint32_t ticks = n>=3 ? (uint32_t)strtoul(args[2],NULL,0) : 32000;
            uint8_t tune = n>=4 ? (uint8_t)strtoul(args[3],NULL,0) : 0;
            if (tune > 7) goto bad;
            board_lr_tcxo_test(s,sizeof(s),ticks,tune); reply("%s",s); return;
        }
        if (n>=2 && !strcasecmp(args[1],"loop")) { board_spi_loop(s,sizeof(s)); reply("%s",s); return; }
        if (n>=2 && !strcasecmp(args[1],"pintest")) {
            // Wiring test: outputs LOW, then HIGH, each for <sec> seconds; then reboot.
            long sec = n>=3 ? strtol(args[2],NULL,10) : 30;
            if (sec<5 || sec>120) goto bad;
            static const char *const map =
                "  GPIO20=SCK (Core2021 pad 13)  GPIO21=MOSI (pad 12)\r\n"
                "  GPIO24=LR NSS (pad 14)  GPIO26=LR RESET (pad 10)\r\n";
            for (int lvl=0; lvl<=1; lvl++) {
                board_pintest_level(lvl);
                reply("PINTEST: all test pins %s (%s) for %ld s - measure at the module pads:\r\n%s",
                      lvl?"HIGH":"LOW", lvl?"3.3 V":"0 V", sec, map);
                for (long t=0; t<sec; t+=5) {
                    board_pintest_inputs(s,sizeof(s)); reply("%s",s);
                    vTaskDelay(pdMS_TO_TICKS(5000));
                }
            }
            reply("PINTEST done, rebooting\r\n"); vTaskDelay(pdMS_TO_TICKS(100)); esp_restart(); return;
        }
        if (n>=2 && strcasecmp(args[1],"info")) goto bad;
        // lr info [kHz]: SPI clock for the LR2021
        int khz = n>=3 ? (int)strtol(args[2],NULL,10) : 1000;
        if (khz<50 || khz>20000) goto bad;
        board_lr_info_ex(s,sizeof(s),khz); reply("%s",s); return;
    }
    if (!strcasecmp(cmd,"si") && n>=2) {
        // Diagnostic: read or write one SI5351 register (not saved).
        // "si drive 2|4|6|8" sets the CLK1 output drive strength.
        uint8_t reg, val;
        if (!strcasecmp(args[1],"drive") && n>=3) {
            int ma=atoi(args[2]);
            if (ma!=2 && ma!=4 && ma!=6 && ma!=8) goto bad;
            if (!board_si_read(17,&val)) { reply("ERR: SI5351 read failed\r\n"); return; }
            val=(uint8_t)((val&~3u)|(unsigned)(ma/2-1));
            if (!board_si_write(17,val)) { reply("ERR: SI5351 write failed\r\n"); return; }
            reply("OK si drive=%d mA reg17=0x%02X\r\n",ma,val); return;
        }
        char *end; long r=strtol(args[1],&end,0);
        if (*end || r<0 || r>255) goto bad;
        reg=(uint8_t)r;
        if (n>=3) {
            long v=strtol(args[2],&end,0);
            if (*end || v<0 || v>255) goto bad;
            if (tx_any_active() || tx_enabled) { reply("ERR: tx 0 first\r\n"); return; }
            si_by_hand=true;
            if (!board_si_write(reg,(uint8_t)v)) { reply("ERR: SI5351 write failed\r\n"); return; }
        }
        if (!board_si_read(reg,&val)) { reply("ERR: SI5351 read failed\r\n"); return; }
        reply("SI reg%u=0x%02X\r\n",reg,val); return;
    }
    if (!strcasecmp(cmd,"net")) {
        if (n==1) { char l[160]; net_status_line(l,sizeof(l)); reply("%s",l); return; }
        net_config_t c=net_cfg;
        if (n==2 && !strcasecmp(args[1],"auto")) c.mode=NET_AUTO;
        else if (n==2 && !strcasecmp(args[1],"dhcp")) c.mode=NET_DHCP;
        else if (n==5 && !strcasecmp(args[1],"static")) {
            struct in_addr ip,mask,gw;
            if (!inet_aton(args[2],&ip) || !inet_aton(args[3],&mask) || !inet_aton(args[4],&gw)) goto bad;
            c.mode=NET_STATIC; c.ip=ip.s_addr; c.mask=mask.s_addr; c.gw=gw.s_addr;
        } else goto bad;
        if (!net_save_config(&c)) { reply("ERR: network settings not saved\r\n"); return; }
        net_cfg=c;
        reply("OK net %s saved; reboot to apply\r\n",args[1]); return;
    }
    if (!strcasecmp(cmd,"reboot")) {
        if (lr_any_active() || tune || soft_key || keyer_key || tx_enabled) { reply("ERR: tx 0 first\r\n"); return; }
        if (dirty) save_settings();
        reply("OK rebooting\r\n"); vTaskDelay(pdMS_TO_TICKS(100)); esp_restart(); return;
    }
    if (!strcasecmp(cmd,"i2c")) {
        for (int addr=0x08;addr<=0x77;addr++)
            if (i2c_master_probe(board_i2c_bus(),addr,20)==ESP_OK)
                reply("I2C 0x%02x\r\n",addr);
        return;
    }
    if (!strcasecmp(cmd,"rx") || !strcasecmp(cmd,"lo") || !strcasecmp(cmd,"rclk")) {
        reply("ERR: RX hardware not installed on P4; Core2021 integration pending\r\n"); return;
    }
    if (!strcasecmp(cmd,"save")) {
        reply(save_settings()?"OK saved to flash\r\n":"ERR: stop TX before saving\r\n"); return;
    }
    if (!strcasecmp(cmd,"defaults")) {
        tx_disarm();
        portENTER_CRITICAL(&state_lock); settings_defaults(&settings); pa_apply(); dsp_dirty=true;
        portEXIT_CRITICAL(&state_lock);
        mark_dirty(); reply("OK defaults restored in RAM; save when RF is idle\r\n");
        print_status(); return;
    }
    if (!strcasecmp(cmd,"sys")) {
        // CPU load per core/task since the previous "sys", heap, temperatures, counters
        static char buf[2048];
        sysinfo_line(buf,sizeof(buf));
        for (char *save=NULL,*l=strtok_r(buf,"\r\n",&save);l;l=strtok_r(NULL,"\r\n",&save)) reply("%s\r\n",l);
        reply("SYSC: audio_underruns=%u txrx_switches=%u resume_errors=%u lr_active=%d tx=%d rx_active=%d rx_paused=%d\r\n",
              sx_tx_underruns(),txrx_switches,rx_resume_errors,lr_any_active(),tx_enabled,rx_active(),rx_paused());
        return;
    }
    if (!strcasecmp(cmd,"txhang")) {
        // txhang [ms]: receiver resumes this long after the last TX request
        if (n>=2) {
            if (foreign) { reply("ERR: %s has control\r\n",link_names[ctl_owner]); return; }
            long v=strtol(args[1],NULL,10); if (v<100 || v>5000) goto bad; tx_hang_us=(int64_t)v*1000;
        }
        reply("TXRX: hang_ms=%lld switches=%u resume_errors=%u rx_paused=%d rx_active=%d carrier=%d\r\n",
              (long long)(tx_hang_us/1000),txrx_switches,rx_resume_errors,rx_paused(),rx_active(),lr_any_active());
        return;
    }
    if ((!strcasecmp(cmd,"lrtx") || !strcasecmp(cmd,"lrssb")) && n>=2 && lrtx_allowed() &&
        (!strcasecmp(args[1],"run") || !strcasecmp(args[1],"burst") || !strcasecmp(args[1],"iq") ||
         (!strcasecmp(args[1],"cw") && n>=3 && !strcasecmp(args[2],"start")))) {
        if (sx_tx_active() || sx_cw_until) { reply("ERR: SX1280 transmitting\r\n"); return; }
        pa_ptt_lead();
    }
    if (!strcasecmp(cmd,"lrtx")) { lrtx_command(args,n,say_str,lrtx_allowed); return; }
    if (!strcasecmp(cmd,"lrssb")) { lr_ssb_command(args,n,say_str,lrtx_allowed); return; }
    if (!strcasecmp(cmd,"lrft") && n>=4) {
        // lrft ft8|ft4 <f0 Hz> <tone digits> : one FT transmission via the LR2021, now.
        // The PC times it to the slot. Carrier = TX dial + f0 + centre of the tones.
        bool ft4=!strcasecmp(args[1],"ft4");
        if (!ft4 && strcasecmp(args[1],"ft8")) goto bad;
        double f0=arg_num(args[2]);
        const char *t=args[3];
        size_t nsym=strlen(t), want=ft4?105:79;
        unsigned ntone=ft4?4:8;
        if (f0<100 || f0>3500 || nsym!=want) { reply("ERR: lrft ft8 <f0> <79 tones 0-7> | ft4 <f0> <105 tones 0-3>\r\n"); return; }
        uint8_t tones[105];
        for (size_t i=0;i<nsym;i++) { if (t[i]<'0' || t[i]>='0'+(int)ntone) goto bad; tones[i]=(uint8_t)(t[i]-'0'); }
        board_gps_t g=board_gps();
        if (!tx_enabled) { reply("ERR: TX not armed (tx 1)\r\n"); return; }
        if (gps_gate && !g.gps_ready) { reply("ERR: GPS gate: no GPS\r\n"); return; }
        if (tx_any_active()) { reply("ERR: transmitting\r\n"); return; }
        if (tx_lock) { reply("ERR: TX locked (%s)\r\n",tx_lock); return; }
        if (sx_use()) {                                // SX1280: full duplex, nothing to pause
            if (sx_missing) { reply("ERR: the SX1280 does not answer, TX is blocked\r\n"); return; }
            float sp=ft4?20.833333f:6.25f;
            double hz=tx_hz_now()+f0+(ntone-1)/2.0*sp;
            if (!fts_begin(hz,ft4,tones,(unsigned)nsym)) { reply("ERR: lrft: SX1280 busy\r\n"); return; }
            reply("OK lrft %s f0=%.1f carrier=%.1f Hz %u symbols (SX1280)\r\n",ft4?"ft4":"ft8",f0,hz,(unsigned)nsym); return;
        }
        note_tx_req(esp_timer_get_time());
        lr_claim=true;
        if (rx_active() && !rx_pause()) { lr_claim=false; reply("ERR: receiver did not pause\r\n"); return; }
        float spacing=ft4?20.833333f:6.25f;
        double hz=tx_hz_now()+f0+(ntone-1)/2.0*spacing;
        note_tx_req(esp_timer_get_time());
        pa_ptt_lead();
        bool ft_ok=lrtx_ft_begin((uint32_t)llround(hz),2*settings.power_dbm,ft4?6000:2400,ft4?288:384,ntone,spacing,ft4?1.0f:2.0f,
                           tones,(unsigned)nsym,say_str,lr_ft_allowed);
        lr_claim=false;
        if (!ft_ok) return;
        reply("OK lrft %s f0=%.1f carrier=%.1f Hz %u symbols\r\n",ft4?"ft4":"ft8",f0,hz,(unsigned)nsym); return;
    }
    if (!strcasecmp(cmd,"txdev")) {
        // txdev [lr|sx]: LR2021 (half duplex, the receiver pauses) or SX1280 (full duplex), stored
        if (n>=2) {
            int d=!strcasecmp(args[1],"lr")?0:!strcasecmp(args[1],"sx")?1:-1;
            if (d<0) goto bad;
            if (tx_any_active() || sx_cw_until) { reply("ERR: transmitting, not now\r\n"); return; }
            if (d && !board_si_clk4_on()) { reply("ERR: clk4 is off (no clock for the SX1280)\r\n"); return; }
            txdev=d; if (d) sx_probe();
            if (!txdev_save()) reply("ERR: NVS write\r\n");
        }
        if (txdev && sx_missing) reply("WARN: the SX1280 does not answer, TX is blocked\r\n");
        reply("TXDEV: %s (%s) sxcal=%+ldHz lr_active=%d sx_active=%d msg=%s",txdev?"sx":"lr",
              txdev?"SX1280, full duplex":"LR2021, half duplex",(long)sxcal_hz,lr_any_active(),sx_tx_active(),
              lr_msg[0]?lr_msg:"-\r\n"); return;
    }
    if (!strcasecmp(cmd,"paptt")) {
        // paptt [0|1]: PA keyed by its RF VOX (0) or by the firmware on GPIO23 (1), stored
        if (n>=2) {
            bool v; if (!parse_bool(args[1],&v)) goto bad;
            if (tx_any_active()) { reply("ERR: transmitting, not now\r\n"); return; }
            pa_ptt_mode=v; if (!v) board_pa_ptt(false);
            if (!paptt_save()) reply("ERR: NVS write\r\n");
        }
        reply("PAPTT: mode=%s ptt=%d lead=%dms tail=%dms (GPIO23)\r\n",pa_ptt_mode?"ptt":"vox",board_pa_ptt_get(),
              PA_PTT_LEAD_MS,PA_PTT_TAIL_MS); return;
    }
    if (!strcasecmp(cmd,"pa")) {
        // pa | pa on|off | pa max <dBm> | pa lin 0|1, stored
        if (n>=2) {
            bool v;
            if (tx_any_active()) { reply("ERR: transmitting, not now\r\n"); return; }
            if (n>=3 && !strcasecmp(args[1],"max")) {
                double m; if (!parse_number(args[2],&m) || m<TX_MIN_DBM || m>TX_MAX_DBM) goto bad;
                pa_max=(int8_t)m;
            } else if (n>=3 && !strcasecmp(args[1],"lin")) { if (!parse_bool(args[2],&v)) goto bad; pa_lin=v; }
            else if (parse_bool(args[1],&v)) { pa_en=v; if (!v) board_pa_ptt(false); }
            else goto bad;
            int8_t p=settings.power_dbm; pa_apply(); if (p!=settings.power_dbm) mark_dirty();
            if (!pa_save()) reply("ERR: NVS write\r\n");
        }
        reply("PA: %s max=%d dBm lin=%d switched by %s\r\n",pa_en?"on":"off",pa_max,pa_lin,pa_ptt_mode?"PTT":"RF VOX"); return;
    }
    if (!strcasecmp(cmd,"cal")) {
        // cal stair [dBm] [s] | cal two <level 0..1> [dBm] [s]: test signals of the chip calibration on CAL_HZ, outside
        // the uplink of QO-100, therefore without the GPS gate. The rest: chipcal.c
        bool stair=n>=2 && !strcasecmp(args[1],"stair"), two=n>=3 && !strcasecmp(args[1],"two");
        if (!stair && !two) { if (!chipcal_command(args,n,say_str,tx_any_active())) goto bad; return; }
        int k=stair?2:3;
        double lev=two?arg_num(args[2]):1, dbm=n>k?arg_num(args[k]):8, s=n>k+1?arg_num(args[k+1]):3;
        if (lev<=0 || lev>1 || dbm<0 || dbm>8 || s<0.5 || s>10) goto bad;
        if (!tx_enabled) { reply("ERR: TX not armed (tx 1)\r\n"); return; }
        if (!sx_use() || sx_missing) { reply("ERR: cal needs a working SX1280 (txdev sx)\r\n"); return; }
        if (tx_any_active() || tx_lock) { reply("ERR: transmitting or locked\r\n"); return; }
        fts_until=esp_timer_get_time()+(int64_t)(s*1e6);
        sx_tx_run r={.hz=CAL_HZ,.dbm=pwr_limit((int)dbm),.cw=stair,.key=cal_allowed,.allowed=cal_allowed,.amp_gain=1,.amp_min=1e-6f,
                     .ptest=stair?1:0,.say=sx_say};
        if (two) { chipcal_two_start((float)lev); r.iq=chipcal_two_iq; }
        pa_ptt_lead();
        if (!sx_tx_begin(&r)) { reply("ERR: cal: SX1280 busy\r\n"); return; }
        reply("OK cal %s %d dBm %.1f s\r\n",args[1],r.dbm,s); return;
    }
    if (!strcasecmp(cmd,"sxcal")) {
        // sxcal [<Hz>]: correction added to the SX1280 frequency (-20000..20000), stored
        if (n>=2) {
            long v=strtol(args[1],NULL,10);
            if (v<-20000 || v>20000) goto bad;
            if (tx_any_active()) { reply("ERR: transmitting, not now\r\n"); return; }
            sxcal_hz=v; if (!txdev_save()) reply("ERR: NVS write\r\n");
        }
        reply("SXCAL: %+ld Hz\r\n",(long)sxcal_hz); return;
    }
    if (!strcasecmp(cmd,"clk4")) {
        // clk4 [0|1]: Si5351 CLK4 = 52 MHz (PLL A /16 on the TCXO) for the SX1280
        if (n>=2) { bool v; if (!parse_bool(args[1],&v)) goto bad; if (!board_si_clk4(v)) { reply("ERR: SI5351 write\r\n"); return; } }
        reply("CLK4: %s (52 MHz)\r\n",board_si_clk4_on()?"ON":"OFF"); return;
    }
    if (!strcasecmp(cmd,"sx") && n>=2) {
        // sx on | off | stat | cw <MHz> <dBm> <s>: SX1280 on SPI3 (chip check, plain test carrier)
        if (!strcasecmp(args[1],"off")) { sx_kill(); sx_tx_reset(true); reply("SX: off (reset)\r\n"); return; }
        if (n>=3 && !strcasecmp(args[1],"rate")) { extern int sx_rate; int v=atoi(args[2]); if (v!=8000 && v!=16000 && v!=32000) goto bad; if (sx_tx_active()) { reply("ERR: SX1280 transmitting\r\n"); return; } sx_rate_defaults(v); extern float sx_dsplit; reply("SX: rate=%d dyn=%.2f afrac=%.2f dsplit=%.2f\r\n",sx_rate,sx_dyn,sx_afrac,sx_dsplit); return; }
        if (n>=3 && !strcasecmp(args[1],"fast")) { extern int sx_fast; if (sx_tx_active()) { reply("ERR: SX1280 transmitting\r\n"); return; } sx_fast=atoi(args[2])!=0; reply("SX: fast=%d\r\n",sx_fast); return; }
        if (n>=3 && !strcasecmp(args[1],"ramp")) { extern int sx_ramp; sx_ramp=(int)strtol(args[2],NULL,0)&0xFF; reply("SX: ramp=0x%02X\r\n",sx_ramp); return; }
        if (n>=3 && !strcasecmp(args[1],"pa")) { sx_pa=sx_paph=arg_num(args[2]); if (n>=4) sx_paph=arg_num(args[3]); reply("SX: pa amp=%.2f phase=%.2f\r\n",sx_pa,sx_paph); return; }
        if (n>=3 && !strcasecmp(args[1],"stab")) { extern int sx_stab; sx_stab=atoi(args[2]); reply("SX: stab=%d\r\n",sx_stab); return; }
        if (n>=3 && !strcasecmp(args[1],"cwp")) { extern int sx_cwp; if (sx_tx_active()) { reply("ERR: SX1280 transmitting\r\n"); return; } sx_cwp=atoi(args[2])!=0; reply("SX: cwp=%d\r\n",sx_cwp); return; }
        if (n>=3 && !strcasecmp(args[1],"sknee")) { extern int sx_sknee; sx_sknee=atoi(args[2]); reply("SX: sknee=%d\r\n",sx_sknee); return; }
        if (n>=3 && !strcasecmp(args[1],"pdelay")) { extern int sx_pdelay_us; if (sx_tx_active()) { reply("ERR: SX1280 transmitting\r\n"); return; } sx_pdelay_us=atoi(args[2]); reply("SX: pdelay=%d us\r\n",sx_pdelay_us); return; }
        if (n>=3 && !strcasecmp(args[1],"dsplit")) { extern float sx_dsplit; sx_dsplit=arg_num(args[2]); reply("SX: dsplit=%.2f\r\n",sx_dsplit); return; }
        if (n>=3 && !strcasecmp(args[1],"salign")) { extern int sx_salign; sx_salign=atoi(args[2]); reply("SX: salign=%d\r\n",sx_salign); return; }
        if (n>=3 && !strcasecmp(args[1],"sw")) { sx_sw=arg_num(args[2]); reply("SX: sw=%.2f\r\n",sx_sw); return; }
        if (n>=3 && !strcasecmp(args[1],"dyn")) { sx_dyn=arg_num(args[2]); reply("SX: dyn=%.2f\r\n",sx_dyn); return; }
        if (n>=3 && !strcasecmp(args[1],"lut")) { extern int sx_lut; sx_lut=atoi(args[2]); reply("SX: lut=%d\r\n",sx_lut); return; }
        if (n>=3 && !strcasecmp(args[1],"phalf")) { extern int sx_phalf; sx_phalf=atoi(args[2]); reply("SX: phalf=%d\r\n",sx_phalf); return; }
        if (n>=3 && !strcasecmp(args[1],"afrac")) { sx_afrac=arg_num(args[2]); reply("SX: afrac=%.2f\r\n",sx_afrac); return; }
        if (n>=3 && !strcasecmp(args[1],"ampm")) { extern float sx_ampm; sx_ampm=arg_num(args[2]); reply("SX: ampm=%.2f deg/dB\r\n",sx_ampm); return; }
        if (n>=3 && !strcasecmp(args[1],"ptest")) { extern int sx_ptest; sx_ptest=atoi(args[2]); reply("SX: ptest=%d\r\n",sx_ptest); return; }
        if (n>=3 && !strcasecmp(args[1],"adelay")) { extern int sx_adelay; sx_adelay=atoi(args[2]); reply("SX: adelay=%d\r\n",sx_adelay); return; }
        if (!strcasecmp(args[1],"stat")) { char s[160]; sx_tx_stats(s,sizeof(s)); reply("%s",s); return; }
        bool cw=!strcasecmp(args[1],"cw");
        if (!cw && strcasecmp(args[1],"on")) goto bad;
        double mhz=0; int dbm=0, secs=0;
        if (cw) {
            if (n<5) goto bad;
            mhz=arg_num(args[2]); dbm=atoi(args[3]); secs=atoi(args[4]);
            if (mhz<2400 || mhz>2450 || dbm<-18 || dbm>12 || secs<1 || secs>30) {
                reply("ERR: sx cw <2400..2450 MHz> <-18..12 dBm> <1..30 s>\r\n"); return; }
            if (!tx_enabled) { reply("ERR: TX not armed (tx 1)\r\n"); return; }
            if (!board_si_clk4_on()) { reply("ERR: clk4 is off (no clock for the SX1280)\r\n"); return; }
            if (lr_any_active()) { reply("ERR: LR2021 transmitting\r\n"); return; }
            if (gps_gate && !board_gps().gps_ready) { reply("ERR: GPS gate: no GPS\r\n"); return; }
        }
        if (sx_tx_active()) { reply("ERR: SX1280 transmitting (txdev sx)\r\n"); return; }
        char s1[200]="", s2[200]="";
        sx_cw_until=0;                                 // sx on resets the chip: a carrier ends
        bool ok=sx_tx_on(s1,sizeof(s1));
        sx_missing=!ok || !board_si_clk4_on(); if (ok) sx_tx_fails_clear();
        if (ok && cw) {
            pa_ptt_lead();
            ok=sx_tx_cw_test(mhz*1e6,dbm,s2,sizeof(s2));
            if (ok) sx_cw_until=esp_timer_get_time()+(int64_t)secs*1000000;
        }
        reply("%s%s",s1,s2);
        return;
    }
    if (!strcasecmp(cmd,"clk0")) {
        // clk0 [0|1]: Si5351 CLK0 = 32 MHz (PLL A /26, GPS-locked) for the LR2021
        if (n>=2) { bool v; if (!parse_bool(args[1],&v)) goto bad; if (!board_si_clk0(v)) { reply("ERR: SI5351 write\r\n"); return; } }
        reply("CLK0: %s (32 MHz, PLL A/26)\r\n",board_si_clk0_on()?"ON":"OFF"); return;
    }
    if (!strcasecmp(cmd,"lrref")) {
        // lrref [0|1]: LR2021 on its crystal (0) or on CLK0 in TCXO mode (1); 1 also turns CLK0 on
        if (n>=2) {
            bool v; if (!parse_bool(args[1],&v)) goto bad;
            if (rx_active() || rx_paused()) { reply("ERR: rx stop first\r\n"); return; }
            if (v && !board_si_clk0(true)) { reply("ERR: SI5351 write\r\n"); return; }
            if (!rx_set_ext_ref(v)) { reply("ERR: lrref not stored\r\n"); return; }
        }
        reply("LRREF: %s clk0=%s fallback_to_crystal=%d (applies at the next rx start)\r\n",
              rx_ext_ref()?"EXTERNAL":"CRYSTAL",board_si_clk0_on()?"ON":"OFF",rx_xtal_fallback());
        return;
    }
    if (!strcasecmp(cmd,"gpsgate") && n>=2) {
        bool v; if (!parse_bool(args[1],&v)) goto bad;
        gps_gate=v; reply("OK gpsgate=%s\r\n",v?"ON":"OFF"); return;
    }
    if (!strcasecmp(cmd,"tx") && n>=2) {
        bool v; if (!parse_bool(args[1],&v)) goto bad;
        if (v && si_by_hand) { reply("ERR: SI5351 registers were written by hand (si): reboot first\r\n"); return; }
        tx_enabled=v;   // a running receiver is paused by radio_task when TX is keyed
        if (!v) tx_disarm();
        reply("OK tx=%s\r\n",v?"ON":"OFF"); return;
    }
    if (!strcasecmp(cmd,"mode") && n>=2) {
        unsigned v;
        if (!strcasecmp(args[1],"usb") || !strcasecmp(args[1],"ssb")) v=0;
        else if (!strcasecmp(args[1],"cw")) v=1;
        else goto bad;
        if (settings.mode!=v) {
            settings.mode=v; mode_change_us=esp_timer_get_time();
            tune=soft_key=kt_key=keyer_key=false; mark_dirty();
        }
        reply("OK mode=%s\r\n",v?"CW":"USB"); return;
    }
    if (!strcasecmp(cmd,"cw") || !strcasecmp(cmd,"tune")) {
        bool v=true;
        if (!strcasecmp(cmd,"tune") && (n<2 || !parse_bool(args[1],&v))) goto bad;
        tune=v; reply("OK tune=%s\r\n",v?"ON":"OFF"); return;
    }
    if (!strcasecmp(cmd,"stop")) {                     // everything off, disarmed too (PC audio would key again)
        tx_disarm(); keyer_key=false; reply("OK tune=OFF\r\nOK tx=OFF\r\n"); return;
    }
    if (!strcasecmp(cmd,"cwtext")) {
        // cwtext [@<wpm>] <text> | cwtext stop: sent by the keyer at its speed (mode cw, tx 1); a paddle ends it
        if (n<2) { reply("CWTEXT: %s\r\n",text_busy?"sending":"idle"); return; }
        if (n==2 && !strcasecmp(args[1],"stop")) { text_stop=true; reply("OK cwtext stop\r\n"); return; }
        if (settings.mode!=1) { reply("ERR: mode cw first\r\n"); return; }
        if (!tx_enabled) { reply("ERR: TX not armed (tx 1)\r\n"); return; }
        if (text_busy || text_go) { reply("ERR: cwtext is still sending (cwtext stop)\r\n"); return; }
        size_t k=0;
        text_buf[0]=0; text_wpm=0;
        int i0=1;
        if (args[1][0]=='@') {                         // @<wpm>: speed for this text only
            double v; if (!parse_number(args[1]+1,&v) || v<5 || v>60 || n<3) goto bad;
            text_wpm=(unsigned)v; i0=2;
        }
        for (int i=i0;i<n;i++) {
            if (k+strlen(args[i])+2>sizeof(text_buf)) { reply("ERR: text too long\r\n"); return; }
            k+=snprintf(text_buf+k,sizeof(text_buf)-k,"%s%s",i>i0?" ":"",args[i]);
        }
        text_stop=false; text_busy=true; text_go=true; reply("OK cwtext %u characters\r\n",(unsigned)k); return;
    }
    if (!strcasecmp(cmd,"ui")) { if (!ui_command(args,n,say_str)) goto bad; return; }
    if (!strcasecmp(cmd,"time")) {                     // UTC from GPS and PPS
        int64_t u=board_utc_us();
        reply("TIME: utc=%lld.%06lld valid=%d\r\n",(long long)(u/1000000),(long long)(u%1000000),u!=0); return;
    }
    if (!strcasecmp(cmd,"txtot")) {
        // txtot [10..600 s]: longest continuous transmission (TUNE at most 120 s), not stored
        if (n>=2) { double v; if (!parse_number(args[1],&v) || v<10 || v>600) goto bad; tx_tot_s=(unsigned)v; }
        reply("TXTOT: %u s lock=%s\r\n",tx_tot_s,tx_lock?tx_lock:"-"); return;
    }
    if (!strcasecmp(cmd,"key") && n>=2) {
        bool v; if (!parse_bool(args[1],&v)) goto bad;
        soft_key=v; reply("OK key=%u\r\n",v); return;
    }
    if (!strcasecmp(cmd,"kt") && n>=3) {               // no reply: many per second
        double t; bool v; if (!parse_number(args[1],&t) || !parse_bool(args[2],&v)) goto bad;
        kt_edge(t,v); return;
    }
    if (!strcasecmp(cmd,"cwkey")) {
        settings.mode=1; mode_change_us=esp_timer_get_time(); soft_key=false;
        mark_dirty(); reply("OK cwkey mode=CW\r\n"); return;
    }
    if (!strcasecmp(cmd,"freq") && n>=2) {
        double v;
        if (!parse_number(args[1],&v) || v<2400000000.0 || v>2400500000.0) goto bad;
        portENTER_CRITICAL(&state_lock); settings.frequency_hz=v; portEXIT_CRITICAL(&state_lock);
        mark_dirty(); reply("OK freq=%.1f Hz\r\n",v); return;
    }
    if (!strcasecmp(cmd,"ppm") && n>=2) {
        double v;
        if (!parse_number(args[1],&v) || v< -100 || v>100) goto bad;
        settings.ppm=v; mark_dirty(); reply("OK ppm=%.4f\r\n",v); return;
    }
    if (!strcasecmp(cmd,"txpwr") && n>=2) {
        double v;
        if (!parse_number(args[1],&v) || v<TX_MIN_DBM || v>TX_MAX_DBM) goto bad;
        settings.power_dbm=(int8_t)pwr_limit((int)v); mark_dirty(); reply("OK txpwr=%d dBm\r\n",settings.power_dbm); return;
    }
    if (!strcasecmp(cmd,"src") && n>=2) {
        unsigned source;
        if (!strcasecmp(args[1],"pc") || !strcasecmp(args[1],"usb")) source=0;
        else if (!strcasecmp(args[1],"mic")) source=1;
        else goto bad;
        if (source && !codec_ready) { reply("ERR: ES8311 microphone unavailable\r\n"); return; }
        if (settings.source!=source) {
            settings.source=source; tx_disarm(); mark_dirty();
        }
        reply("OK src=%s; TX disabled on source change\r\n",source?"mic":"pc"); return;
    }
    if (!strcasecmp(cmd,"ptt") && n>=2) {
        bool v; if (!parse_bool(args[1],&v)) goto bad;
        settings.ptt_required=v; mark_dirty(); reply("OK ptt=%u\r\n",v); return;
    }
    if (!strcasecmp(cmd,"mic")) {
        double v;
        if (n>=3) {
            if (!parse_number(args[2],&v)) goto bad;
            if (!strcasecmp(args[1],"gain") && v>=1 && v<=50) settings.mic_gain=v;
            else if (!strcasecmp(args[1],"gate") && v>=0 && v<=.5) settings.mic_gate=v;
            else goto bad;
            mark_dirty();
        } else if (n>1) goto bad;
        reply("OK mic gain=%.1f gate=%.3f (minimum; now %.3f from noise %.4f)\r\n",settings.mic_gain,settings.mic_gate,
              fmaxf(mic_thr,settings.mic_gate),mic_nf);
        return;
    }
    if (!strcasecmp(cmd,"keyer")) {
        double v;
        if (n>=3) {
            if (!strcasecmp(args[1],"mode")) {
                if (!strcasecmp(args[2],"straight") || !strcmp(args[2],"0")) settings.keyer_mode=0;
                else if (!strcasecmp(args[2],"a") || !strcmp(args[2],"1")) settings.keyer_mode=1;
                else if (!strcasecmp(args[2],"b") || !strcmp(args[2],"2")) settings.keyer_mode=2;
                else goto bad;
            } else {
                if (!parse_number(args[2],&v)) goto bad;
                if (!strcasecmp(args[1],"wpm") && v>=5 && v<=60) settings.keyer_wpm=v;
                else if (!strcasecmp(args[1],"ratio") && v>=2 && v<=5) settings.keyer_ratio=v;
                else if (!strcasecmp(args[1],"tone") && v>=300 && v<=1200) settings.sidetone_hz=v;
                else if (!strcasecmp(args[1],"vol") && v>=0 && v<=100) settings.sidetone_vol=v;
                else if (!strcasecmp(args[1],"test") && (v==0 || v==1)) sidetone_test=v;
                else goto bad;
            }
            mark_dirty();
        } else if (n>1) goto bad;
        reply("OK keyer mode=%u wpm=%u ratio=%.1f tone=%u vol=%u\r\n",
              settings.keyer_mode,settings.keyer_wpm,settings.keyer_ratio,
              settings.sidetone_hz,settings.sidetone_vol); return;
    }
    if (!strcasecmp(cmd,"enable") && n>=3) {
        bool v; if (!parse_bool(args[2],&v)) goto bad;
        portENTER_CRITICAL(&state_lock);
        if (!strcasecmp(args[1],"bp")) settings.dsp.bandpass=v;
        else if (!strcasecmp(args[1],"eq")) settings.dsp.eq=v;
        else if (!strcasecmp(args[1],"comp")) settings.dsp.comp=v;
        else { portEXIT_CRITICAL(&state_lock); goto bad; }
        dsp_dirty=true;
        portEXIT_CRITICAL(&state_lock);
        mark_dirty(); reply("OK\r\n"); return;
    }
    if (!strcasecmp(cmd,"set") && n>=3) {
        double v; if (!parse_number(args[2],&v)) goto bad;
        portENTER_CRITICAL(&state_lock);
        tx_dsp_config_t *c=&settings.dsp;
        if (!strcasecmp(args[1],"bp_lo") && v>=50 && v<=1500) c->bp_lo=v;
        else if (!strcasecmp(args[1],"bp_hi") && v>=500 && v<=3600) c->bp_hi=v;
        else if (!strcasecmp(args[1],"bp_stages") && v>=1 && v<=10) c->bp_stages=v;
        else if (!strcasecmp(args[1],"eq_low_hz") && v>=50 && v<=1000) c->eq_low_hz=v;
        else if (!strcasecmp(args[1],"eq_low_db") && v>=-24 && v<=24) c->eq_low_db=v;
        else if (!strcasecmp(args[1],"eq_high_hz") && v>=500 && v<=3500) c->eq_high_hz=v;
        else if (!strcasecmp(args[1],"eq_high_db") && v>=-24 && v<=24) c->eq_high_db=v;
        else if (!strcasecmp(args[1],"comp_thr") && v>=-60 && v<=0) c->comp_thr=v;
        else if (!strcasecmp(args[1],"comp_ratio") && v>=1 && v<=20) c->comp_ratio=v;
        else if (!strcasecmp(args[1],"comp_att") && v>=.1 && v<=200) c->comp_att=v;
        else if (!strcasecmp(args[1],"comp_rel") && v>=10 && v<=2000) c->comp_rel=v;
        else if (!strcasecmp(args[1],"comp_makeup") && v>=0 && v<=40) c->comp_makeup=v;
        else if (!strcasecmp(args[1],"comp_knee") && v>=0 && v<=24) c->comp_knee=v;
        else if (!strcasecmp(args[1],"comp_outlim") && v>=.01 && v<=.999) c->comp_outlim=v;
        else if (!strcasecmp(args[1],"amp_gain") && v>=.01 && v<=5) c->amp_gain=v;
        else if (!strcasecmp(args[1],"amp_min_a") && v>=1e-9 && v<=1) c->amp_min_a=v;
        else { portEXIT_CRITICAL(&state_lock); goto bad; }
        dsp_dirty=true;
        portEXIT_CRITICAL(&state_lock);
        mark_dirty(); reply("OK\r\n"); return;
    }
    reply("ERR: unknown command (help)\r\n"); return;
bad:
    reply("ERR: invalid argument for %s\r\n",cmd);
}

// USB (CH343) and Ethernet carry the same byte stream: text lines and
// FF A6 <n> <PCM16LE> audio frames. Each link has its own parser; commands
// from both are serialised by cmd_lock.
typedef struct {
    char line[256];
    unsigned line_len, audio_len;
    uint8_t audio[510], frame_samples;
    enum {P_TEXT, P_MAGIC, P_COUNT, P_PCM} state;
    int link;
    int64_t last_us;
} host_parser_t;

static SemaphoreHandle_t cmd_lock;

static void parser_feed(host_parser_t *p, const uint8_t *data, int n)
{
    // a frame cut off by the host must not swallow the next command
    int64_t t_in=esp_timer_get_time();
    if (p->state!=P_TEXT && t_in-p->last_us>300000) p->state=P_TEXT;
    p->last_us=t_in;
    for (int i=0;i<n;i++) {
        uint8_t ch=data[i];
        if (p->state==P_MAGIC) {
            if (ch==0xA6) { p->state=P_COUNT; continue; }
            // A stray 0xFF (e.g. a glitch when the host opens the port) must
            // not swallow the first character of the next command.
            p->state=P_TEXT;
        }
        if (p->state==P_COUNT) {
            p->frame_samples=ch;
            p->audio_len=0;
            p->state=p->frame_samples?P_PCM:P_TEXT;
            continue;
        }
        if (p->state==P_PCM) {
            p->audio[p->audio_len++]=ch;
            if (p->audio_len==p->frame_samples*2u) {
                int64_t t=esp_timer_get_time();
                link_seen[p->link]=t;
                int owner=ctl_owner;
                if (owner>=0 && owner!=p->link) {
                    p->state=P_TEXT;   // audio of the non-controlling link is dropped
                    continue;
                }
                portENTER_CRITICAL(&audio_lock);
                for (unsigned j=0;j<p->frame_samples;j++)
                    ring_push(pc_ring,&pc_write,&pc_read,
                              (int16_t)(p->audio[2*j]|(p->audio[2*j+1]<<8)));
                last_pc_us=esp_timer_get_time();
                portEXIT_CRITICAL(&audio_lock);
                last_host_us=last_pc_us;
                p->state=P_TEXT;
            }
            continue;
        }
        if (ch==0xFF) { p->state=P_MAGIC; p->line_len=0; continue; }
        if (ch=='\n') {
            p->line[p->line_len]=0;
            xSemaphoreTake(cmd_lock,portMAX_DELAY);
            cur_link=p->link;
            int before=ctl_owner;
            cmd_link=p->link; cmd_task=xTaskGetCurrentTaskHandle();
            handle_command(p->line);
            cmd_task=NULL;
            if (!tx_enabled) ctl_owner=-1;
            else if (ctl_owner<0) ctl_owner=p->link;
            if (ctl_owner!=before)
                reply("CTL owner=%s\r\n",ctl_owner<0?"-":link_names[ctl_owner]);
            xSemaphoreGive(cmd_lock);
            p->line_len=0;
        } else if (ch!='\r' && ch>=32 && ch<127) {
            if (p->line_len<sizeof(p->line)-1) p->line[p->line_len++]=ch;
            else p->line_len=0;
        }
    }
}

static void serial_task(void *arg)
{
    static host_parser_t parser={.link=LINK_USB};
    uint8_t buffer[128];
    while (true) {
        int n=uart_read_bytes(UART_NUM_0,buffer,sizeof(buffer),pdMS_TO_TICKS(10));
        if (n>0) parser_feed(&parser,buffer,n);
    }
}

static host_parser_t net_parser={.link=LINK_NET};

static void net_rx(const uint8_t *data, int len)
{
    parser_feed(&net_parser,data,len);
}

static void net_disconnected(void)
{
    // Losing the network host disarms like a GUI disconnect does on USB.
    xSemaphoreTake(cmd_lock,portMAX_DELAY);
    // Only disarm if the network link was in control (or nobody was).
    bool was_owner=ctl_owner!=LINK_USB;
    if (was_owner) { tx_disarm(); ctl_owner=-1; }
    memset(&net_parser,0,sizeof(net_parser));
    net_parser.link=LINK_NET;
    link_seen[LINK_NET]=0;
    xSemaphoreGive(cmd_lock);
    if (!was_owner) { reply("NET client disconnected; USB keeps control\r\n"); return; }
    reply("NET client disconnected; TX disabled\r\n");
}

// ---- front panel (ui.c) ----
static void ui_state_get(ui_state *s)
{
    rx_audio_cfg a; rx_audio_get(&a);
    double lo,corr; rx_beacon_get(&lo,&corr);
    s->dl_hz=a.use_dl ? a.dl_hz : rx_freq()+rx_audio_offset()+lo+corr;
    s->mode=a.mode==RX_DSP_CW ? UI_CW : a.mode==RX_DSP_LSB ? UI_LSB : UI_USB;
    s->vol=a.vol; s->nr=a.nr_on;
    s->locked=rx_beacon_quality(&s->snr_db) && rx_active();
    s->pwr_dbm=settings.power_dbm;
    s->gps=board_gps().gps_ready || !gps_gate;
    s->armed=tx_enabled; s->rf=tx_any_active(); s->host=ctl_owner>=0;
    s->blocked=tx_lock || (txdev==1 && sx_missing);
    s->tx_s=tx_req_t0 ? (unsigned)((esp_timer_get_time()-tx_req_t0)/1000000) : 0;
}
static void ui_run(const char *line)
{
    char l[64]; strlcpy(l,line,sizeof(l));
    bool held=cmd_task && cmd_task==xTaskGetCurrentTaskHandle();     // "ui turn" on the console: the lock is ours
    if (!held && xSemaphoreTake(cmd_lock,pdMS_TO_TICKS(300))!=pdTRUE) return;
    cmd_local=true; handle_command(l); cmd_local=false;
    if (!tx_enabled) ctl_owner=-1;
    if (!held) xSemaphoreGive(cmd_lock);
}

static void keyer_event(char kind, char v)
{
    if (kind=='w') reply("!K w\r\n"); else reply("!K %c=%c\r\n",kind,v);
}

// cwtext: sends text_buf with the keyer's speed. Dash and character/word gaps 3/3/7 dots (ratio only for
// the dash, as the paddle). Timing from a running schedule, so no error adds up.
static int64_t text_edge_us;              // planned time of the last change of text_key
static void text_step(int64_t now)
{
    static int pos, el, phase; static int64_t due; static const char *code;
    if (!text_busy) return;
    if (text_go) { text_go=false; pos=el=phase=0; code=NULL; due=now; }
    if (text_stop || settings.mode!=1 || !tx_enabled || paddle_dit || paddle_dah || tx_lock) {
        text_key=false; text_busy=false; text_stop=false; reply("!K t=stop\r\n"); return;
    }
    if (now<due) return;
    if (now-due>5000) due=now;                         // held up: keep the rhythm, do not catch up
    text_edge_us=due;
    int64_t dit=1200000/(text_wpm?text_wpm:settings.keyer_wpm?settings.keyer_wpm:18);
    if (text_key) {                                    // end of an element
        text_key=false; due+=dit;
        if (code && !code[el]) { code=NULL; due+=2*dit; }
        return;
    }
    while (!code) {                                    // next character
        char c=text_buf[pos];
        if (!c) { text_busy=false; reply("!K t=done\r\n"); return; }
        pos++;
        if (c==' ') { due+=4*dit; if (now<due) return; continue; }
        code=morse_code(c);
        el=0;
        if (code) reply("!K x=%d\r\n",pos);
    }
    text_key=true; due+=code[el++]=='-' ? (int64_t)(dit*settings.keyer_ratio) : dit;
}

static void keyer_task(void *arg)
{
    gpio_config_t pins={.pin_bit_mask=(1ULL<<CW_DIT_GPIO)|(1ULL<<CW_DAH_GPIO),
        .mode=GPIO_MODE_INPUT,.pull_up_en=GPIO_PULLUP_ENABLE};
    gpio_config(&pins);
    static keyer_t k={.event=keyer_event};
    // contacts: closing counts after 2 equal readings (2 ms), opening after 5 ms without contact
    int cnt[2]={0};
    volatile bool *const pad[2]={(volatile bool *)&paddle_dit,(volatile bool *)&paddle_dah};
    static const int pin[2]={CW_DIT_GPIO,CW_DAH_GPIO};
    while (true) {
        int64_t now=esp_timer_get_time();
        for (int i=0;i<2;i++) {
            bool c=!gpio_get_level(pin[i]);
            if (c==*pad[i]) cnt[i]=0;
            else if (++cnt[i]>=(c?2:5)) { *pad[i]=c; cnt[i]=0; }
        }
        k.mode=settings.keyer_mode;
        k.dit_us=1200000/(settings.keyer_wpm?settings.keyer_wpm:18);
        k.dah_us=(int64_t)(k.dit_us*settings.keyer_ratio);
        bool was=k.key, twas=text_key;
        if (settings.mode==1) keyer_step(&k,paddle_dit,paddle_dah,now); else keyer_reset(&k);
        keyer_key=k.key;
        text_step(now);
        key_log(now,k.key!=was?k.edge_us:text_key!=twas?text_edge_us:now);
        vTaskDelay(1);
    }
}

void app_main(void)
{
    board_tx_off();                                    // a carrier left over from before the reset ends here at the latest
    lr_ssb_set_audio(lr_audio_pop,lr_audio_level);
    // The board's CH343 uses UART0. The application owns it at 921600 baud.
    esp_log_level_set("*",ESP_LOG_NONE);
    sysinfo_init();
    if (uart_driver_install(UART_NUM_0,8192,8192,0,NULL,0)!=ESP_OK ||
        uart_set_baudrate(UART_NUM_0,P4_CONTROL_BAUD)!=ESP_OK) return;
    reply("BOOT board=esp32p4 fw=" FW_VERSION " baud=921600\r\n");
    esp_err_t nvs=nvs_flash_init();
    if (nvs==ESP_ERR_NVS_NO_FREE_PAGES || nvs==ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase(); nvs=nvs_flash_init();
    }
    if (nvs==ESP_OK) { load_settings(); vox_load(); txdev_load(); paptt_load(); pa_load(); chipcal_load(); }
    tx_enabled=false; tune=soft_key=false;
    last_host_us=0;
    if (!board_init()) { reply("ERR: board init failed\r\n"); return; }
    board_flash_guard(tx_any_active);
    if (!sx_tx_init()) reply("ERR: SX1280 SPI3 init failed\r\n");
    // GPS gate (TX only with GPS): needed for the 25 MHz crystal, not with the OCXO reference
    gps_gate=board_gpsdo_ref()==25;
    tx_dsp_configure(&settings.dsp);
    codec_ready=codec_init();
    reply("BOARD si5351=%u codec=%u; TX disabled at boot\r\n",
          board_gps().clock_ok,codec_ready);
    cmd_lock=xSemaphoreCreateMutex();
    net_load_config(&net_cfg);
    if (!net_start(&net_cfg,net_rx,net_disconnected))
        reply("ERR: Ethernet init failed; USB control only\r\n");
    if (codec_ready && !rx_audio_init()) reply("ERR: rx audio init failed (memory)\r\n");
    ui_start(ui_state_get,ui_run);
    if (codec_ready) rx_ctl_load();                 // saved af/bl settings, autostart
    if (codec_ready) {
        xTaskCreatePinnedToCore(mic_task,"mic",4096,NULL,13,NULL,0);
        xTaskCreatePinnedToCore(sidetone_task,"sidetone",4096,NULL,14,NULL,0);
    }
    xTaskCreatePinnedToCore(serial_task,"serial",6144,NULL,8,NULL,0);
    xTaskCreatePinnedToCore(keyer_task,"keyer",4096,NULL,15,NULL,0);
    xTaskCreatePinnedToCore(radio_task,"radio",8192,NULL,20,NULL,1);
    xTaskCreatePinnedToCore(txrx_task,"txrx",4096,NULL,10,NULL,0);
    int64_t last_status=0,last_gps=0,last_meter=0,last_save_try=0;
    char last_net[160]="";
    unsigned ref_epoch=board_gpsdo_ref_epoch();
    while (true) {
        board_poll();
        int64_t now=esp_timer_get_time();
        if (board_gpsdo_ref_epoch()!=ref_epoch) {
            // new Si5351 reference (gpsref or fallback): the LR2021 calibrated on the old clock.
            // Pause the receiver; the radio task starts it again (fresh calibration).
            ref_epoch=board_gpsdo_ref_epoch();
            gps_gate=board_gpsdo_ref()==25;            // TCXO: TX only with GPS lock
            bool fb=board_gpsdo_fallback();
            static unsigned si_rs;
            if (board_si_restores()!=si_rs) {
                si_rs=board_si_restores();
                reply("SI5351: settings were lost (supply dip?), written again (%u)\r\n",si_rs);
            } else
                reply("GPSREF: now %u MHz (%s)%s\r\n",board_gpsdo_ref(),board_gpsdo_ref()==25?"TCXO":"OCXO",
                      fb?" - FALLBACK, OCXO signal lost":"");
            if (rx_active()) rx_pause();
        }
        {   // a receiver that died (e.g. the OCXO went away under it) starts again once the
            // clock is good: after the fallback, or when the reference is back
            static int64_t last_rec;
            board_gps_t g=board_gps();
            if (rx_dead() && g.clock_ok && !lr_any_active() && now-last_rec>2000000) {
                last_rec=now;
                int e=rx_recover();
                unsigned row=rx_recover_row();
                if (row<=3 || row%10==0)
                    reply("RX: restarted after a stop by itself (%s)%s\r\n",e?"failed, retrying":"ok",
                          row>=10?"; keeps failing, 'reboot' may help":"");
            }
        }
        {
            // Report link, address and client changes so the USB side can
            // learn the IP address without a network scan.
            char l[160]; net_status_line(l,sizeof(l));
            if (strcmp(l,last_net)) { strcpy(last_net,l); reply("%s",l); }
        }
        if (sx_cw_until && gps_gate && !board_gps().gps_ready) { sx_cw_end(); reply("SX: carrier off (no GPS)\r\n"); }
        if (sx_cw_until && now>=sx_cw_until) { sx_tx_reset(true); sx_cw_until=0; reply("SX: carrier off (time up)\r\n"); }
        {   // boot: once the clock runs; later only to find a missing one again. cmd_lock: not next to "sx on"
            static int64_t next_probe=3000000;
            if (txdev==1 && now>next_probe && (next_probe==3000000 || sx_missing)) {
                next_probe=now+60000000;
                if (!tx_enabled && xSemaphoreTake(cmd_lock,0)==pdTRUE) { sx_probe(); xSemaphoreGive(cmd_lock); }
            }
        }
        if (now-last_status>2000000) { last_status=now; print_status(); }
        {   // SSB carrier lamp for the GUI: on every change, and with the status heartbeat
            static int last_car=-1; static int64_t last_car_us;
            int car=lr_ssb_carrier();
            if (car!=last_car || (car && now-last_car_us>1000000)) { last_car=car; last_car_us=now; reply("!V car=%d\r\n",car); }
        }
        static int64_t last_ctl;
        if (codec_ready && now-last_ctl>1000000) { last_ctl=now; rx_ctl_poll(tx_any_active()); }
        static int64_t last_bl;
        if (rx_beacon_enabled() && rx_active() && now-last_bl>1000000) {   // beacon lock for the GUI
            last_bl=now; char b[256]; rx_beacon_status(b,sizeof(b)); reply("%s",b);
        }
        if (now-last_gps>10000000) {
            last_gps=now; char line[448]; board_gps_line(line,sizeof(line)); reply("%s",line);
        }
        if (settings.source && now-last_meter>100000) {
            last_meter=now;
            unsigned peak=(unsigned)(fminf(1,mic_peak)*1000),env=(unsigned)(fminf(1,mic_env)*1000);
            reply("!M pk=%u env=%u thr=%u gate=%u nf=%u min=%u\r\n",peak,env,
                  (unsigned)(fmaxf(mic_thr,settings.mic_gate)*1000),mic_gate_gain>.5f,(unsigned)(fminf(1,mic_nf)*1000),
                  (unsigned)(settings.mic_gate*1000));
            mic_peak=0;
        }
        // autosave 5 s after the last change, 5 s after the last transmission
        if (dirty && now-dirty_us>5000000 && !tx_any_active() && now-last_pc_us>5000000 &&
            now-last_tx_req()>5000000 && now-last_save_try>1000000) { last_save_try=now; save_settings(); }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
