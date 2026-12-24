#include "sdkconfig.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "board_config.h"
#include "app_types.h"
#include "app_events.h"
#include "app_services.h"
#include "services/hw_misc.h"

#if CONFIG_REMOTE_ENABLE_IR_NVS_REAL
#include "services/nvs_store.h"
#include "services/ir_service.h"
#endif
#if CONFIG_REMOTE_ENABLE_BLE_REAL
#include "services/ble_service.h"
#endif

#if CONFIG_REMOTE_USE_MOCK_SERVICES
extern void services_mock_init(void);
#if !CONFIG_REMOTE_ENABLE_IR_NVS_REAL
extern bool services_mock_is_buzzer_on(void);
#endif
#endif

#define TAG "HW_MISC"
#define CLOCK_TZ_OFFSET_SEC (7 * 3600) /* Vietnam ICT (UTC+7) */

static esp_timer_handle_t s_tick_timer = NULL;
static esp_timer_handle_t s_bz_timer = NULL;
static uint32_t s_uptime_s = 0;

/* Wall-clock mirror synced from Smart-Air-S3 DS3231/SNTP over BLE */
static portMUX_TYPE s_clock_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_clock_synced = false;
static uint32_t s_clock_base_utc = 0;
static int64_t s_clock_base_us = 0;

/* Non-blocking active buzzer state (GPIO10 -> 1k -> NPN S8050, active-high) */
static uint8_t s_bz_pulses_left = 0;
static uint32_t s_bz_on_us = 0;
static uint32_t s_bz_off_us = 0;
static bool s_bz_level = false;

static void buzzer_timer_cb(void *arg)
{
    (void)arg;
    if (s_bz_level) {
        gpio_set_level(BUZZER_GPIO, 0);
        s_bz_level = false;
        if (s_bz_pulses_left > 1) {
            s_bz_pulses_left--;
            esp_timer_start_once(s_bz_timer, s_bz_off_us);
        } else {
            s_bz_pulses_left = 0;
        }
    } else if (s_bz_pulses_left > 0) {
        gpio_set_level(BUZZER_GPIO, 1);
        s_bz_level = true;
        esp_timer_start_once(s_bz_timer, s_bz_on_us);
    }
}

static void buzzer_start_pattern(uint8_t count, uint32_t on_ms, uint32_t off_ms)
{
    if (s_bz_timer == NULL || count == 0) {
        return;
    }
    esp_timer_stop(s_bz_timer);
    s_bz_pulses_left = count;
    s_bz_on_us = on_ms * 1000U;
    s_bz_off_us = off_ms * 1000U;
    gpio_set_level(BUZZER_GPIO, 1);
    s_bz_level = true;
    esp_timer_start_once(s_bz_timer, s_bz_on_us);
}

static const char *beep_name(beep_type_t type)
{
    switch (type) {
    case BEEP_KEY:         return "KEY";
    case BEEP_OK:          return "OK";
    case BEEP_ERR:         return "ERR";
    case BEEP_LEARN_START: return "LEARN_START";
    case BEEP_LEARN_OK:    return "LEARN_OK";
    case BEEP_LEARN_FAIL:  return "LEARN_FAIL";
    case BEEP_TX:          return "TX";
    default:               return "?";
    }
}

static void tick_timer_cb(void *arg)
{
    (void)arg;
    s_uptime_s++;
    app_event_t evt = {
        .type = EVT_TICK_1S,
        .data.tick.uptime_s = s_uptime_s,
    };
    app_post_event(&evt);
}

uint32_t hw_misc_get_uptime_s(void)
{
    return s_uptime_s;
}

void svc_clock_set_unix_utc(uint32_t unix_utc)
{
    if (unix_utc < 1700000000U) {
        return;
    }
    int64_t now_us = esp_timer_get_time();
    bool first = false;
    portENTER_CRITICAL(&s_clock_lock);
    first = !s_clock_synced;
    s_clock_synced = true;
    s_clock_base_utc = unix_utc;
    s_clock_base_us = now_us;
    portEXIT_CRITICAL(&s_clock_lock);

    if (first) {
        app_clock_t c;
        if (svc_clock_get_local(&c)) {
            ESP_LOGI(TAG, "Clock synced from S3: %02u:%02u:%02u %02u/%02u/%04u (UTC+7)",
                     (unsigned)c.hour, (unsigned)c.min, (unsigned)c.sec,
                     (unsigned)c.day, (unsigned)c.month, (unsigned)c.year);
        }
    }
}

bool svc_clock_get_local(app_clock_t *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));

    bool synced = false;
    uint32_t base_utc = 0;
    int64_t base_us = 0;
    portENTER_CRITICAL(&s_clock_lock);
    synced = s_clock_synced;
    base_utc = s_clock_base_utc;
    base_us = s_clock_base_us;
    portEXIT_CRITICAL(&s_clock_lock);

    if (!synced) {
        return false;
    }

    int64_t elapsed_s = (esp_timer_get_time() - base_us) / 1000000LL;
    if (elapsed_s < 0) {
        elapsed_s = 0;
    }
    time_t local_sec = (time_t)base_utc + (time_t)elapsed_s + (time_t)CLOCK_TZ_OFFSET_SEC;
    struct tm tm_buf;
    if (gmtime_r(&local_sec, &tm_buf) == NULL) {
        return false;
    }

    out->synced = true;
    out->year   = (uint16_t)(tm_buf.tm_year + 1900);
    out->month  = (uint8_t)(tm_buf.tm_mon + 1);
    out->day    = (uint8_t)tm_buf.tm_mday;
    out->hour   = (uint8_t)tm_buf.tm_hour;
    out->min    = (uint8_t)tm_buf.tm_min;
    out->sec    = (uint8_t)tm_buf.tm_sec;
    return true;
}

void svc_buzzer_stop(void)
{
    if (s_bz_timer != NULL) {
        esp_timer_stop(s_bz_timer);
    }
    s_bz_pulses_left = 0;
    s_bz_level = false;
    gpio_set_level(BUZZER_GPIO, 0);
}

void svc_buzzer_beep(beep_type_t type)
{
#if CONFIG_REMOTE_ENABLE_IR_NVS_REAL
    if (!nvs_store_is_buzzer_on()) {
        return;
    }
#elif CONFIG_REMOTE_USE_MOCK_SERVICES
    if (!services_mock_is_buzzer_on()) {
        return;
    }
#endif
    ESP_LOGI(TAG, "BEEP[%s]", beep_name(type));
    switch (type) {
    case BEEP_KEY:         buzzer_start_pattern(1, 25, 0);   break;
    case BEEP_OK:          buzzer_start_pattern(1, 50, 0);   break;
    case BEEP_TX:          buzzer_start_pattern(1, 45, 0);   break;
    case BEEP_LEARN_START: buzzer_start_pattern(1, 200, 0);  break;
    case BEEP_LEARN_OK:    buzzer_start_pattern(2, 80, 60);  break;
    case BEEP_ERR:
    case BEEP_LEARN_FAIL:  buzzer_start_pattern(3, 60, 55);  break;
    default:               buzzer_start_pattern(1, 40, 0);   break;
    }
}

int8_t svc_battery_get_pct(void)
{
    /*
     * Placeholder until LiPo voltage divider is populated on BAT_ADC (GPIO4).
     * Returning -1 tells UI to render "--%" on the top bar.
     */
    return -1;
}

void svc_init(void)
{
    /* 1. Active Buzzer on GPIO10 (force idle LOW at boot) */
    gpio_config_t bz_cfg = {
        .pin_bit_mask = (1ULL << BUZZER_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&bz_cfg));
    ESP_ERROR_CHECK(gpio_set_level(BUZZER_GPIO, 0));

    const esp_timer_create_args_t bz_args = {
        .callback = buzzer_timer_cb,
        .name = "hw_buzzer",
    };
    ESP_ERROR_CHECK(esp_timer_create(&bz_args, &s_bz_timer));

    /* 2. Periodic 1 Hz system tick for UI screen timeout & capture countdown */
    const esp_timer_create_args_t tick_args = {
        .callback = tick_timer_cb,
        .name = "hw_tick1s",
    };
    ESP_ERROR_CHECK(esp_timer_create(&tick_args, &s_tick_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_tick_timer, 1000 * 1000));

    /* 3. Real hardware services */
#if CONFIG_REMOTE_ENABLE_IR_NVS_REAL
    nvs_store_init();
    ir_service_init();
#endif

#if CONFIG_REMOTE_ENABLE_BLE_REAL
    ble_service_init();
#endif

    /* 4. Optional mock fallbacks (only if CONFIG_REMOTE_USE_MOCK_SERVICES=y) */
#if CONFIG_REMOTE_USE_MOCK_SERVICES
    services_mock_init();
#endif

    ESP_LOGI(TAG, "Services ready (IR_REAL=%d, AC_REAL=%d, BLE_REAL=%d, MOCK=%d, Buzzer=GPIO%d)",
#ifdef CONFIG_REMOTE_ENABLE_IR_NVS_REAL
             CONFIG_REMOTE_ENABLE_IR_NVS_REAL,
#else
             0,
#endif
#ifdef CONFIG_REMOTE_ENABLE_IR_AC_REAL
             CONFIG_REMOTE_ENABLE_IR_AC_REAL,
#else
             0,
#endif
#ifdef CONFIG_REMOTE_ENABLE_BLE_REAL
             CONFIG_REMOTE_ENABLE_BLE_REAL,
#else
             0,
#endif
#ifdef CONFIG_REMOTE_USE_MOCK_SERVICES
             CONFIG_REMOTE_USE_MOCK_SERVICES,
#else
             0,
#endif
             BUZZER_GPIO);
}
