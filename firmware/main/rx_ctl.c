// Stand-alone receiver control, see rx_ctl.h.
#include "rx_ctl.h"
#include "board.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "esp_timer.h"
#include "nvs.h"
#include "rx.h"
#include "rx_audio.h"
#include "rx_beacon.h"

#define NVS_NS "rxctl"
#define VERSION 2                  // 2: + noise blanker / noise reduction
#define SETTLE_US 30000000LL       // a change is saved after 30 s without further changes
#define MIN_GAP_US 60000000LL      // and at most once a minute (a flash write stalls both cores)
#define CORR_SAVE_HZ 20.0          // beacon correction: save on larger moves ...
#define CORR_SAVE_US 600000000LL   // ... at most every 10 min (flash wear)
#define RETRY_US 10000000LL        // autostart retry
#define EDGE_HZ 3000.0             // retune when the dial comes this close to the window edge

typedef struct {
    uint32_t version;
    uint8_t af_on, mode, bl_on, autostart, gain, use_dl, pad[2];
    float lo, hi, pitch, agc_target, gain_db;
    int32_t vol;
    double dl_hz, lo_nom, corr;
    uint8_t nb_on, nr_on, pad2[2];
    float nb_thr, nr_level;
} saved_t;

static saved_t last;               // as in NVS
static bool have_last, auto_on, auto_pending;
static int64_t changed_us, corr_saved_us, last_try_us;
static unsigned auto_tries, retunes;
static int last_err;

static void snapshot(saved_t *s)
{
    rx_audio_cfg a;
    rx_audio_get(&a);
    memset(s, 0, sizeof(*s));
    s->version = VERSION;
    s->af_on = a.on; s->mode = (uint8_t)a.mode; s->use_dl = a.use_dl;
    s->lo = a.lo; s->hi = a.hi; s->pitch = a.pitch; s->agc_target = a.agc_target; s->gain_db = a.gain_db;
    s->vol = a.vol; s->dl_hz = a.dl_hz;
    s->nb_on = a.nb_on; s->nr_on = a.nr_on; s->nb_thr = a.nb_thr; s->nr_level = a.nr_level;
    s->bl_on = rx_beacon_enabled();
    rx_beacon_get(&s->lo_nom, &s->corr);
    s->autostart = auto_on;
    s->gain = (uint8_t)rx_gain();
}

// Same except for the beacon correction (that one changes all the time).
static bool same_but_corr(const saved_t *a, const saved_t *b)
{
    saved_t x = *a, y = *b;
    x.corr = y.corr = 0;
    return !memcmp(&x, &y, sizeof(x));
}

static bool write(const saved_t *s)
{
    if (!board_flash_ok()) return false;               // not while transmitting (flash stops both cores)
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = nvs_set_blob(h, "cfg", s, sizeof(*s)) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    if (ok) { last = *s; have_last = true; corr_saved_us = esp_timer_get_time(); }
    return ok;
}

bool rx_ctl_save(void)
{
    saved_t s;
    snapshot(&s);
    return write(&s);
}

void rx_ctl_load(void)
{
    nvs_handle_t h;
    saved_t s;
    size_t n = sizeof(s);
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    esp_err_t e = nvs_get_blob(h, "cfg", &s, &n);
    nvs_close(h);
    if (e != ESP_OK || n != sizeof(s) || s.version != VERSION) return;
    rx_audio_set_pitch(s.pitch);
    rx_audio_set_mode((rx_dsp_mode)s.mode, s.lo, s.hi);
    rx_audio_set_volume(s.vol);
    rx_audio_set_agc(s.agc_target, s.gain_db);
    rx_audio_set_nb(s.nb_on, s.nb_thr);
    rx_audio_set_nr(s.nr_on, s.nr_level);
    if (s.use_dl && s.dl_hz > 1e9) rx_audio_set_downlink(s.dl_hz);
    rx_beacon_set_lo(s.lo_nom);
    rx_beacon_set_corr(s.corr);
    rx_beacon_enable(s.bl_on);
    rx_set_gain(s.gain);
    rx_audio_enable(s.af_on);
    auto_on = s.autostart;
    auto_pending = auto_on;
    last = s; have_last = true;
    corr_saved_us = esp_timer_get_time();
}

void rx_ctl_set_auto(bool on)
{
    auto_on = on;
    rx_ctl_save();
}
bool rx_ctl_auto(void) { return auto_on; }
static bool hold;                  // the chip calibration has the receiver: no following of the dial, nothing saved
void rx_ctl_manual(void) { auto_pending = hold = false; }
void rx_ctl_hold(bool on)
{
    hold = on;
    auto_pending = !on && auto_on;     // back to the stand-alone receiver
    if (!on) last_try_us = 0;
}

// LR2021 centre for a dial (IF Hz): off DC, on a 25 kHz grid (as the GUI).
static uint32_t centre_for(double if_hz)
{
    return (uint32_t)(llround(if_hz / 25000.0) * 25000 + 12500);
}

void rx_ctl_poll(bool tx_busy)
{
    int64_t now = esp_timer_get_time();
    rx_audio_cfg a;
    if (hold) return;
    rx_audio_get(&a);

    // autostart: once after power-up, until it works or a user command intervenes
    if (auto_pending && !tx_busy && !rx_active() && !rx_paused() && a.use_dl &&
        now > 3000000 && now - last_try_us > RETRY_US) {
        last_try_us = now;
        auto_tries++;
        last_err = rx_start(centre_for(a.dl_hz - rx_beacon_lo()), 0);   // audio only, no PC
        if (!last_err) auto_pending = false;
    }

    // keep the LR2021 window around the dial (stand-alone tuning, GUI or not)
    if (rx_active() && a.use_dl && !rx_streaming()) {         // with a PC attached, the GUI does this
        double off = rx_audio_offset();
        if (fabs(off) > 0.4 * rx_rate() - EDGE_HZ) {
            uint32_t c = centre_for(a.dl_hz - rx_beacon_lo());
            if (c != rx_freq() && !rx_tune(c)) retunes++;
        }
    }

    // save changed settings
    saved_t s;
    snapshot(&s);
    if (!have_last || !same_but_corr(&s, &last)) {
        if (!changed_us) changed_us = now;
        if (now - changed_us > SETTLE_US && now - corr_saved_us > MIN_GAP_US) { write(&s); changed_us = 0; }
    } else {
        changed_us = 0;
        if (fabs(s.corr - last.corr) > CORR_SAVE_HZ && now - corr_saved_us > CORR_SAVE_US) write(&s);
    }
}

void rx_ctl_status(char *out, size_t size)
{
    snprintf(out, size, "RXCTL: auto=%d pending=%d tries=%u last_err=%d retunes=%u saved=%d corr_saved=%.1fHz\r\n",
             auto_on, auto_pending, auto_tries, last_err, retunes, have_last, have_last ? last.corr : 0.0);
}
