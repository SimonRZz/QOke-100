// Hardware side of the front panel, see ui.h. One task on core 0: polls the encoder every ms and sends only the
// changed parts of the picture (32 columns of a page = 0.8 ms on the I2C bus shared with the Si5351).
#include "ui.h"
#include "board.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

#define ENC_A 0
#define ENC_B 1
#define ENC_SW 32
#define LONG_US 800000

static void (*get_state)(ui_state *);
static ui_cmd run_cmd;
static volatile bool on, sh1106, started;
static volatile uint8_t oled_addr;
static i2c_master_dev_handle_t oled;
static ui_ctx ctx;
static SemaphoreHandle_t lock;                  // ctx: task and console
static uint8_t fb[UI_PAGES][UI_W], shown[UI_PAGES][UI_W];
static bool all;                                // whole picture has to be sent
static unsigned turns, presses, errors;

static bool oled_cmd(const uint8_t *c, size_t n)
{
    uint8_t b[32] = {0x00};
    memcpy(b + 1, c, n);
    return i2c_master_transmit(oled, b, n + 1, 20) == ESP_OK;
}
static void oled_close(void) { if (oled) i2c_master_bus_rm_device(oled); oled = NULL; oled_addr = 0; }
static bool oled_open(void)
{
    static const uint8_t init[] = {0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0xA1, 0xC8, 0xDA, 0x12,
                                   0x81, 0x9F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0x20, 0x02, 0xAF};   // page addressing
    for (uint8_t a = 0x3C; a <= 0x3D; a++) {
        if (i2c_master_probe(board_i2c_bus(), a, 20) != ESP_OK) continue;
        i2c_device_config_t d = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = a, .scl_speed_hz = 400000};
        if (i2c_master_bus_add_device(board_i2c_bus(), &d, &oled) != ESP_OK) return false;
        if (oled_cmd(init, sizeof(init))) { oled_addr = a; all = true; return true; }
        oled_close();
    }
    return false;
}
static void oled_send(void)
{
    for (int p = 0; p < UI_PAGES; p++) for (int x = 0; x < UI_W; x += 32) {
        if (!all && !memcmp(&fb[p][x], &shown[p][x], 32)) continue;
        const int c = x + (sh1106 ? 2 : 0);
        const uint8_t pos[] = {(uint8_t)(0xB0 | p), (uint8_t)(c & 15), (uint8_t)(0x10 | c >> 4)};
        uint8_t b[33] = {0x40};
        memcpy(b + 1, &fb[p][x], 32);
        if (!oled_cmd(pos, 3) || i2c_master_transmit(oled, b, 33, 20) != ESP_OK) { errors++; oled_close(); return; }
        memcpy(&shown[p][x], &fb[p][x], 32);
        vTaskDelay(1);                           // the encoder stays responsive, the bus free for the clock
    }
    all = false;
}

static void op(int kind, int n)                  // 0 turn, 1 press, 2 long
{
    ui_state s = {0};
    get_state(&s);
    const int64_t now = esp_timer_get_time();
    xSemaphoreTake(lock, portMAX_DELAY);
    if (kind == 0) { ui_turn(&ctx, &s, n, now, run_cmd); turns++; }
    else if (kind == 1) { ui_press(&ctx, now); presses++; }
    else ui_long(&ctx, &s, now, run_cmd);
    xSemaphoreGive(lock);
}

static void ui_task(void *arg)
{
    (void)arg;
    gpio_config_t in = {.pin_bit_mask = 1ULL << ENC_A | 1ULL << ENC_B | 1ULL << ENC_SW, .mode = GPIO_MODE_INPUT,
                        .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&in);
    ui_quad q = {0};
    int pend = 0;
    bool sw = false, raw = false, longed = true;  // longed: a button held at power-up does nothing
    int64_t sw_us = 0, down_us = 0, draw_us = 0, try_us = 0, turn_us = 0;
    while (true) {
        const int64_t now = esp_timer_get_time();
        if (!on) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }
        pend += ui_quad_step(&q, !gpio_get_level(ENC_A), !gpio_get_level(ENC_B));
        if (pend && now - turn_us > 60000) { turn_us = now; int n = pend; pend = 0; op(0, n); draw_us = 0; }
        const bool r = !gpio_get_level(ENC_SW);
        if (r != raw) { raw = r; sw_us = now; }
        if (raw != sw && now - sw_us > 20000) {
            sw = raw;
            if (sw) { down_us = now; longed = false; }
            else if (!longed) { op(1, 0); draw_us = 0; }
        }
        if (sw && !longed && now - down_us > LONG_US) { longed = true; op(2, 0); draw_us = 0; }
        if (now - draw_us > 200000) {
            draw_us = now;
            if (!oled && now - try_us > 5000000) { try_us = now; oled_open(); }
            if (oled) {
                ui_state s = {0};
                get_state(&s);
                xSemaphoreTake(lock, portMAX_DELAY);
                ui_render(&ctx, &s, now, fb);
                xSemaphoreGive(lock);
                oled_send();
            }
        }
        vTaskDelay(1);
    }
}

static bool store(const char *key, uint8_t v)
{
    nvs_handle_t h;
    if (!board_flash_ok() || nvs_open("qo100tx", NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = nvs_set_u8(h, key, v) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

static void launch(void)
{
    if (!started && on) started = xTaskCreatePinnedToCore(ui_task, "ui", 6144, NULL, 4, NULL, 0) == pdPASS;
}

void ui_start(void (*state)(ui_state *), ui_cmd cmd)
{
    get_state = state; run_cmd = cmd;
    lock = xSemaphoreCreateMutex();
    ui_init(&ctx);
    nvs_handle_t h; uint8_t v = 0, sh = 0, de = 0;
    if (nvs_open("qo100tx", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "ui", &v); nvs_get_u8(h, "ui_sh", &sh); nvs_get_u8(h, "ui_de", &de); nvs_close(h); }
    on = v == 1; sh1106 = sh == 1; ui_german = de == 1;
    launch();
}

// ui | ui on|off | ui sh1106 0|1 | ui lang en|de | ui turn <n> | ui press | ui long | ui show (works without the hardware)
bool ui_command(char **a, int n, void (*say)(const char *))
{
    char s[160];
    if (!lock) { say("ERR: ui not started\r\n"); return true; }
    if (n >= 2) {
        const char *c = a[1];
        if (!strcmp(c, "on") || !strcmp(c, "off")) {
            on = c[1] == 'n';
            if (!store("ui", on)) say("ERR: not stored\r\n");
            launch();
        } else if (!strcmp(c, "sh1106") && n >= 3) {
            sh1106 = a[2][0] == '1'; all = true;
            if (!store("ui_sh", sh1106)) say("ERR: not stored\r\n");
        } else if (!strcmp(c, "lang") && n >= 3 && (!strcmp(a[2], "en") || !strcmp(a[2], "de"))) {
            bool de = a[2][0] == 'd';
            if (de != ui_german && !store("ui_de", de)) say("ERR: not stored\r\n");
            ui_german = de;
        } else if (!strcmp(c, "turn") && n >= 3) {
            int d = atoi(a[2]);
            if (d < -20 || d > 20) return false;
            op(0, d);
        } else if (!strcmp(c, "press")) op(1, 0);
        else if (!strcmp(c, "long")) op(2, 0);
        else if (!strcmp(c, "show")) {
            static uint8_t t[UI_PAGES][UI_W];
            ui_state st = {0};
            get_state(&st);
            xSemaphoreTake(lock, portMAX_DELAY);
            ui_render(&ctx, &st, esp_timer_get_time(), t);
            xSemaphoreGive(lock);
            for (int p = 0; p < UI_PAGES; p++) for (int x = 0; x < UI_W; x += 32) {
                int k = snprintf(s, sizeof(s), "UIFB %d %3d ", p, x);
                for (int i = 0; i < 32; i++) k += snprintf(s + k, sizeof(s) - k, "%02X", t[p][x + i]);
                snprintf(s + k, sizeof(s) - k, "\r\n"); say(s);
            }
            return true;
        } else return false;
    }
    snprintf(s, sizeof(s), "UI: %s oled=%s%02X type=%s lang=%s item=%d step=%d turns=%u presses=%u errors=%u\r\n", on ? "on" : "off",
             oled_addr ? "0x" : "-", oled_addr, sh1106 ? "sh1106" : "ssd1306", ui_german ? "de" : "en", ctx.item, ctx.step, turns, presses, errors);
    say(s);
    return true;
}
