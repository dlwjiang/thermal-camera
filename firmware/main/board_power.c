#include "board_power.h"
#include "board_config.h"
#include "st7789_dma.h"

#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "PWR";

// Button debounce & hold state
static bool s_boot_btn_released = false;
static uint8_t s_boot_release_cnt = 0;
static bool s_btn_was_down = false;
static bool s_long_fired = false;
static bool s_force_fired = false;
static uint32_t s_btn_down_ms = 0;

// Independent esp_timer 3-second emergency hardware power-off state
static esp_timer_handle_t s_emerg_timer = NULL;
static bool s_emerg_boot_released = false;
static uint8_t s_emerg_rel_cnt = 0;
static uint8_t s_emerg_wake_cnt = 0;
static int64_t s_emerg_down_us = 0;
static bool s_emerg_powering_off = false;

// Registered TWDT-subscribed task handles so power-off can cleanly unsubscribe them
static TaskHandle_t s_wdt_tasks[4] = { NULL, NULL, NULL, NULL };
static int s_wdt_task_cnt = 0;

// Battery ADC handles
static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static adc_cali_handle_t s_cali_handle = NULL;
static adc_channel_t s_adc_chan = ADC_CHANNEL_3;
static float s_vbat_ema = 0.0f;

// 1S LiPo discharge table (extracted from stock camera curve)
typedef struct {
    float volts;
    int pct;
} batt_pt_t;

static const batt_pt_t s_lipo_curve[] = {
    { 3.28f,   0 },
    { 3.39f,  10 },
    { 3.51f,  20 },
    { 3.62f,  30 },
    { 3.70f,  40 },
    { 3.76f,  50 },
    { 3.83f,  60 },
    { 3.91f,  70 },
    { 3.99f,  80 },
    { 4.07f,  90 },
    { 4.16f, 100 },
};

void board_power_latch_init(void)
{
    // Preload output latch HIGH BEFORE enabling output driver so GPIO36 never glitches LOW!
    gpio_set_level(BOARD_PIN_PWR_HOLD, 1);
    gpio_config_t hold_cfg = {
        .pin_bit_mask = (1ULL << BOARD_PIN_PWR_HOLD),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&hold_cfg);
    gpio_set_level(BOARD_PIN_PWR_HOLD, 1);

    // Configure single physical button (GPIO 37, active LOW, internal pull-up)
    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << BOARD_PIN_BUTTON),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&btn_cfg);

    s_boot_btn_released = false;
    s_boot_release_cnt = 0;
}

void board_power_register_wdt_task(TaskHandle_t handle)
{
    if (!handle) return;
    int idx = __atomic_fetch_add(&s_wdt_task_cnt, 1, __ATOMIC_ACQ_REL);
    if (idx >= 0 && idx < 4) {
        __atomic_store_n(&s_wdt_tasks[idx], handle, __ATOMIC_RELEASE);
    }
}

bool board_power_is_shutting_down(void)
{
    return __atomic_load_n(&s_emerg_powering_off, __ATOMIC_ACQUIRE);
}

static void unsubscribe_registered_wdt_tasks(void)
{
    int cnt = __atomic_load_n(&s_wdt_task_cnt, __ATOMIC_ACQUIRE);
    if (cnt > 4) cnt = 4;
    for (int i = 0; i < cnt; i++) {
        TaskHandle_t h = __atomic_load_n(&s_wdt_tasks[i], __ATOMIC_ACQUIRE);
        if (h && esp_task_wdt_status(h) == ESP_OK) {
            esp_task_wdt_delete(h);
        }
    }
}

static void emergency_power_timer_cb(void *arg)
{
    bool down = (gpio_get_level(BOARD_PIN_BUTTON) == 0);

    if (__atomic_load_n(&s_emerg_powering_off, __ATOMIC_ACQUIRE)) {
        // Already dropped GPIO 36 LOW; if USB VBUS is keeping chip alive, wake cleanly on fresh press
        gpio_set_level(BOARD_PIN_PWR_HOLD, 0);
        if (!s_emerg_boot_released) {
            if (!down && ++s_emerg_rel_cnt >= 4) {
                s_emerg_boot_released = true;
                s_emerg_wake_cnt = 0;
            } else if (down) {
                s_emerg_rel_cnt = 0;
            }
        } else if (down) {
            if (++s_emerg_wake_cnt >= 3) {
                esp_restart();
            }
        } else {
            s_emerg_wake_cnt = 0;
        }
        return;
    }

    if (!s_emerg_boot_released) {
        if (!down) {
            if (++s_emerg_rel_cnt >= 4) {
                s_emerg_boot_released = true;
            }
        } else {
            s_emerg_rel_cnt = 0;
        }
        return;
    }

    if (down) {
        int64_t now_us = esp_timer_get_time();
        if (s_emerg_down_us == 0) {
            s_emerg_down_us = now_us;
        } else if ((now_us - s_emerg_down_us) >= 3000000LL) { // 3.0 s continuous hold
            // FIRST ACTION: immediately drop hardware power latch GPIO 36 LOW!
            // Completely independent of render_task, io_task, I2C0, I2C1, SPI2, and logging.
            gpio_set_level(BOARD_PIN_PWR_HOLD, 0);
            s_emerg_boot_released = false;
            s_emerg_rel_cnt = 0;
            s_emerg_wake_cnt = 0;
            s_emerg_down_us = 0;
            __atomic_store_n(&s_emerg_powering_off, true, __ATOMIC_RELEASE);
            st7789_set_backlight(0);
            unsubscribe_registered_wdt_tasks();
        }
    } else {
        s_emerg_down_us = 0;
    }
}

void board_power_start_emergency_timer(void)
{
    if (s_emerg_timer) return;
    s_emerg_boot_released = false;
    s_emerg_rel_cnt = 0;
    s_emerg_wake_cnt = 0;
    s_emerg_down_us = 0;
    __atomic_store_n(&s_emerg_powering_off, false, __ATOMIC_RELEASE);

    const esp_timer_create_args_t cfg = {
        .callback = emergency_power_timer_cb,
        .name = "pwr_emerg",
    };
    if (esp_timer_create(&cfg, &s_emerg_timer) == ESP_OK) {
        esp_err_t err = esp_timer_start_periodic(s_emerg_timer, 50000); // 50 ms
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Emergency timer start failed: %s", esp_err_to_name(err));
        }
    }
}

void board_power_off(void)
{
    // FIRST ACTION: drop soft-latch LOW immediately (cuts battery power as soon as user releases button)
    gpio_set_level(BOARD_PIN_PWR_HOLD, 0);
    __atomic_store_n(&s_emerg_powering_off, true, __ATOMIC_RELEASE);

    // Stop emergency timer BEFORE waiting for release so the still-held power-off press
    // can NEVER be mistaken for a fresh wakeup press by emergency_power_timer_cb!
    if (s_emerg_timer) {
        esp_timer_stop(s_emerg_timer);
    }

    ESP_LOGI(TAG, "Powering off (released GPIO %d)", BOARD_PIN_PWR_HOLD);

    // Unsubscribe registered app tasks + current task cleanly (keep IDLE0/1 TWDT intact while yielding)
    unsubscribe_registered_wdt_tasks();
    if (esp_task_wdt_status(NULL) == ESP_OK) {
        esp_task_wdt_delete(NULL);
    }

    // If USB VBUS keeps the ESP32-S3 alive even with GPIO 36 LOW,
    // wait for debounced button release first, then wake cleanly via esp_restart() on a fresh press.
    int released_cnt = 0;
    int pressed_cnt = 0;
    while (1) {
        gpio_set_level(BOARD_PIN_PWR_HOLD, 0);
        bool down = (gpio_get_level(BOARD_PIN_BUTTON) == 0);
        if (released_cnt < 5) {
            if (!down) released_cnt++;
            else       released_cnt = 0;
        } else {
            if (down) {
                if (++pressed_cnt >= 3) {
                    ESP_LOGI(TAG, "USB power-off wakeup press detected — restarting");
                    esp_restart();
                }
            } else {
                pressed_cnt = 0;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

board_btn_event_t board_button_poll(uint32_t now_ms)
{
    bool down = (gpio_get_level(BOARD_PIN_BUTTON) == 0);

    // Ignore the initial hold used to power the camera on (require 3 consecutive HIGH samples)
    if (!s_boot_btn_released) {
        if (!down) {
            if (++s_boot_release_cnt >= 3) {
                s_boot_btn_released = true;
            }
        } else {
            s_boot_release_cnt = 0;
        }
        return BTN_EVENT_NONE;
    }

    if (down && !s_btn_was_down) {
        s_btn_was_down = true;
        s_long_fired = false;
        s_force_fired = false;
        s_btn_down_ms = now_ms;
        return BTN_EVENT_NONE;
    }

    if (down && s_btn_was_down) {
        uint32_t held = now_ms - s_btn_down_ms;
        if (!s_force_fired && held >= 3000) {
            s_force_fired = true;
            return BTN_EVENT_FORCE_OFF;
        }
        if (!s_long_fired && held >= 1200) {
            s_long_fired = true;
            return BTN_EVENT_LONG_HOLD_START;
        }
        return BTN_EVENT_NONE;
    }

    if (!down && s_btn_was_down) {
        uint32_t held = now_ms - s_btn_down_ms;
        s_btn_was_down = false;
        if (!s_long_fired && held >= 40 && held < 1000) {
            return BTN_EVENT_SHORT_PRESS;
        }
    }

    return BTN_EVENT_NONE;
}

esp_err_t board_battery_init(void)
{
    adc_unit_t unit = ADC_UNIT_1;
    esp_err_t err = adc_oneshot_io_to_channel(BOARD_PIN_BATT_ADC, &unit, &s_adc_chan);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "adc_oneshot_io_to_channel failed: %s", esp_err_to_name(err));
        return err;
    }

    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = unit,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    err = adc_oneshot_new_unit(&unit_cfg, &s_adc_handle);
    if (err != ESP_OK) return err;

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    err = adc_oneshot_config_channel(s_adc_handle, s_adc_chan, &chan_cfg);
    if (err != ESP_OK) return err;

    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = unit,
        .chan = s_adc_chan,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali_handle) != ESP_OK) {
        s_cali_handle = NULL;
    }

    return ESP_OK;
}

static int volts_to_pct(float v)
{
    const int n = (int)(sizeof(s_lipo_curve) / sizeof(s_lipo_curve[0]));
    if (v <= s_lipo_curve[0].volts) return 0;
    if (v >= s_lipo_curve[n - 1].volts) return 100;
    for (int i = 0; i < n - 1; i++) {
        if (v >= s_lipo_curve[i].volts && v <= s_lipo_curve[i + 1].volts) {
            float t = (v - s_lipo_curve[i].volts) / (s_lipo_curve[i + 1].volts - s_lipo_curve[i].volts);
            return s_lipo_curve[i].pct + (int)(t * (float)(s_lipo_curve[i + 1].pct - s_lipo_curve[i].pct) + 0.5f);
        }
    }
    return 100;
}

bool board_battery_read(int *pct_out, float *volts_out)
{
    if (!s_adc_handle) {
        return false;
    }

    int sum_raw = 0;
    int valid = 0;
    for (int i = 0; i < 8; i++) {
        int raw = 0;
        if (adc_oneshot_read(s_adc_handle, s_adc_chan, &raw) == ESP_OK) {
            sum_raw += raw;
            valid++;
        }
    }
    if (valid == 0) return false;

    int avg_raw = sum_raw / valid;
    float v_adc = 0.0f;
    if (s_cali_handle) {
        int mv = 0;
        if (adc_cali_raw_to_voltage(s_cali_handle, avg_raw, &mv) != ESP_OK) {
            return false;
        }
        v_adc = mv * 0.001f;
    } else {
        v_adc = (avg_raw / 4095.0f) * 3.1f;
    }

    float v_bat = v_adc * BOARD_BATT_DIV_RATIO;
    if (s_vbat_ema < 1.0f) {
        s_vbat_ema = v_bat;
    } else {
        s_vbat_ema = 0.85f * s_vbat_ema + 0.15f * v_bat;
    }

    if (volts_out) *volts_out = s_vbat_ema;
    if (pct_out) *pct_out = volts_to_pct(s_vbat_ema);
    return true;
}
