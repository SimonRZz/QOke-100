// System values for the GUI "P4" tab: CPU load per core and per task (from the
// FreeRTOS run-time counters since the previous call), heap, chip temperature.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "driver/temperature_sensor.h"
#include "board.h"
#include "sysinfo.h"

#define MAX_TASKS 40

static temperature_sensor_handle_t tsens;
static bool tsens_ok;

typedef struct { TaskHandle_t h; configRUN_TIME_COUNTER_TYPE t; } prev_t;
static prev_t prev[MAX_TASKS];
static int nprev;
static configRUN_TIME_COUNTER_TYPE prev_total, prev_idle[2];

void sysinfo_init(void)
{
    temperature_sensor_config_t c = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
    if (temperature_sensor_install(&c, &tsens) == ESP_OK && temperature_sensor_enable(tsens) == ESP_OK)
        tsens_ok = true;
}

static configRUN_TIME_COUNTER_TYPE prev_of(TaskHandle_t h)
{
    for (int i = 0; i < nprev; i++) if (prev[i].h == h) return prev[i].t;
    return 0;
}

int sysinfo_line(char *out, size_t size)
{
    static TaskStatus_t st[MAX_TASKS];
    configRUN_TIME_COUNTER_TYPE total;
    UBaseType_t n = uxTaskGetSystemState(st, MAX_TASKS, &total);
    configRUN_TIME_COUNTER_TYPE dt = total - prev_total;
    float load[2];
    for (int c = 0; c < 2; c++) {
        configRUN_TIME_COUNTER_TYPE idle = ulTaskGetIdleRunTimeCounterForCore(c);
        configRUN_TIME_COUNTER_TYPE di = idle - prev_idle[c];
        load[c] = dt ? 100.0f * (1.0f - (float)di / (float)dt) : NAN;
        if (load[c] < 0) load[c] = 0;
        prev_idle[c] = idle;
    }
    float tchip = NAN;
    if (tsens_ok) temperature_sensor_get_celsius(tsens, &tchip);
    int len = snprintf(out, size,
        "SYS: up=%llu cpu0=%.1f cpu1=%.1f heap=%u heap_min=%u int=%u psram=%u tchip=%.1f reset=%d tasks=%u",
        (unsigned long long)(esp_timer_get_time() / 1000000), load[0], load[1],
        (unsigned)esp_get_free_heap_size(), (unsigned)esp_get_minimum_free_heap_size(),
        (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
        tchip, (int)esp_reset_reason(), (unsigned)n);
    // per task: name:core:cpu%:free stack bytes (cpu% of one core over the interval),
    // on "SYST:" lines of at most ~300 characters (reply() takes 384)
    len += snprintf(out + len, size - len, "\r\nSYST:");
    int line0 = len;
    for (UBaseType_t i = 0; i < n && len < (int)size - 64; i++) {
        if (len - line0 > 300) { len += snprintf(out + len, size - len, "\r\nSYST:"); line0 = len; }
        configRUN_TIME_COUNTER_TYPE d = st[i].ulRunTimeCounter - prev_of(st[i].xHandle);
        float pct = dt ? 100.0f * (float)d / (float)dt : 0;
        BaseType_t core = xTaskGetCoreID(st[i].xHandle);
        len += snprintf(out + len, size - len, " %s:%d:%.1f:%u", st[i].pcTaskName,
                        core == tskNO_AFFINITY ? -1 : (int)core, pct,
                        (unsigned)st[i].usStackHighWaterMark);
    }
    if (len < (int)size - 2) len += snprintf(out + len, size - len, "\r\n");
    nprev = 0;
    for (UBaseType_t i = 0; i < n && nprev < MAX_TASKS; i++) prev[nprev++] = (prev_t){st[i].xHandle, st[i].ulRunTimeCounter};
    prev_total = total;
    return len;
}
