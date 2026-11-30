#include "cst816s_touch.h"
#include "board_config.h"

#include <stdlib.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

static const char *TAG = "TOUCH";

static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;
static bool s_int_flag = false;
static uint8_t s_i2c_tmo_streak = 0;
static uint32_t s_last_bus_reset_ms = 0;

// Gesture state machine
static bool s_touching = false;
static bool s_long_fired = false;
static bool s_wait_release = false; // Must see finger-up or quiet/sleep after long-press
static uint32_t s_release_seen_ms = 0;
static bool s_dragging_v = false;
static bool s_swiped_h = false;
static uint32_t s_down_ms = 0;
static uint32_t s_last_seen_ms = 0;
static int16_t s_start_x = 0, s_start_y = 0;
static int16_t s_last_x = 0, s_last_y = 0;
static int16_t s_drag_anchor_y = 0;

static void IRAM_ATTR touch_isr_handler(void *arg)
{
    __atomic_store_n(&s_int_flag, true, __ATOMIC_RELEASE);
}

esp_err_t cst816s_touch_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = BOARD_TOUCH_I2C_PORT,
        .sda_io_num = BOARD_PIN_TOUCH_SDA,
        .scl_io_num = BOARD_PIN_TOUCH_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Touch I2C bus init failed: %s", esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BOARD_TOUCH_I2C_ADDR,
        .scl_speed_hz = BOARD_TOUCH_I2C_HZ,
    };
    err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Touch I2C dev add failed: %s", esp_err_to_name(err));
        return err;
    }

    // Configure INT GPIO 8 (active LOW falling edge)
    gpio_config_t int_cfg = {
        .pin_bit_mask = (1ULL << BOARD_PIN_TOUCH_INT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&int_cfg);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(BOARD_PIN_TOUCH_INT, touch_isr_handler, NULL);

    ESP_LOGI(TAG, "CST816S ready on I2C0 (SDA=%d, SCL=%d, INT=%d)",
             BOARD_PIN_TOUCH_SDA, BOARD_PIN_TOUCH_SCL, BOARD_PIN_TOUCH_INT);
    return ESP_OK;
}

// Returns: 1 = finger down (x_out/y_out valid), 0 = finger released, -1 = NACK/sleep or I2C error
static int cst816s_read_raw(int16_t *x_out, int16_t *y_out, uint32_t now_ms)
{
    if (!s_dev) return -1;
    uint8_t reg = 0x02; // FingerNum, XposH, XposL, YposH, YposL
    uint8_t buf[5] = { 0 };
    esp_err_t err = i2c_master_transmit_receive(s_dev, &reg, 1, buf, sizeof(buf), 20);
    if (err != ESP_OK) {
        // CST816S normally NACKs when auto-sleeping between touches — ONLY reset bus on true timeout!
        if (err == ESP_ERR_TIMEOUT) {
            if (++s_i2c_tmo_streak >= 5 && (now_ms - s_last_bus_reset_ms) >= 2000) {
                s_i2c_tmo_streak = 0;
                s_last_bus_reset_ms = now_ms;
                if (s_bus) {
                    i2c_master_bus_reset(s_bus);
                }
            }
        } else {
            s_i2c_tmo_streak = 0;
        }
        return -1;
    }
    s_i2c_tmo_streak = 0;
    uint8_t fingers = buf[0] & 0x0F;
    if (fingers == 0) {
        return 0;
    }
    int16_t raw_x = (int16_t)(((buf[1] & 0x0F) << 8) | buf[2]);
    int16_t raw_y = (int16_t)(((buf[3] & 0x0F) << 8) | buf[4]);
    // Rotate raw portrait touch (240x280) 90 deg CW to match landscape 280x240 LCD (MADCTL=0x60)
    int16_t x = raw_y;
    int16_t y = (BOARD_LCD_HEIGHT - 1) - raw_x;
    if (x < 0) x = 0;
    if (x >= BOARD_LCD_WIDTH) x = BOARD_LCD_WIDTH - 1;
    if (y < 0) y = 0;
    if (y >= BOARD_LCD_HEIGHT) y = BOARD_LCD_HEIGHT - 1;
    *x_out = x;
    *y_out = y;
    return 1;
}

touch_event_t cst816s_touch_poll(uint32_t now_ms)
{
    touch_event_t evt = { .type = TOUCH_EVT_NONE };

    // Atomically consume INT flag BEFORE I2C read so an edge during the transfer is never lost
    bool had_irq = __atomic_exchange_n(&s_int_flag, false, __ATOMIC_ACQ_REL);
    bool int_low = (gpio_get_level(BOARD_PIN_TOUCH_INT) == 0);
    bool should_read = had_irq || s_touching || s_wait_release || int_low;

    int raw_rc = 0;
    int16_t x = s_last_x, y = s_last_y;
    if (should_read) {
        raw_rc = cst816s_read_raw(&x, &y, now_ms);
    }

    if (raw_rc < 0) {
        // CST816S goes to sleep and NACKs once no finger is present!
        // If INT is idle-HIGH and no press was seen for >= 120 ms after long-press, clear WITHOUT tap.
        // If a short tap just ended and the chip slept before fingers==0 was polled, emit TAP cleanly.
        if (s_wait_release) {
            if (!int_low && !had_irq && (now_ms - s_last_seen_ms) >= 120) {
                s_wait_release = false;
                s_touching = false;
                s_long_fired = false;
                s_release_seen_ms = 0;
            }
        } else if (s_touching && !int_low && !had_irq && (now_ms - s_last_seen_ms) >= 75) {
            s_touching = false;
            uint32_t dur = s_last_seen_ms - s_down_ms;
            int16_t adx = abs(s_last_x - s_start_x);
            int16_t ady = abs(s_last_y - s_start_y);
            if (!s_dragging_v && !s_swiped_h && !s_long_fired &&
                dur < 550 && adx < 24 && ady < 24) {
                evt.type = TOUCH_EVT_TAP;
                evt.x = s_start_x;
                evt.y = s_start_y;
            }
        }
        return evt;
    }

    bool pressed = (raw_rc > 0);

    // After a consumed long-press, require a confirmed finger-up (raw_rc == 0 for >= 45 ms)
    // before accepting any new gesture or tap.
    if (s_wait_release) {
        if (pressed) {
            s_release_seen_ms = 0;
            s_last_seen_ms = now_ms;
        } else {
            if (s_release_seen_ms == 0) {
                s_release_seen_ms = now_ms;
            } else if ((now_ms - s_release_seen_ms) >= 45) {
                s_wait_release = false;
                s_touching = false;
                s_long_fired = false;
                s_release_seen_ms = 0;
            }
        }
        return evt;
    }

    if (pressed) {
        s_last_seen_ms = now_ms;
        if (!s_touching) {
            // Finger down
            s_touching = true;
            s_long_fired = false;
            s_dragging_v = false;
            s_swiped_h = false;
            s_down_ms = now_ms;
            s_start_x = s_last_x = x;
            s_start_y = s_last_y = s_drag_anchor_y = y;
            return evt;
        }

        s_last_x = x;
        s_last_y = y;
        int16_t dx = x - s_start_x;
        int16_t dy = y - s_start_y;
        int16_t adx = abs(dx);
        int16_t ady = abs(dy);

        // Live vertical drag for smooth backlight brightness adjustment
        if (!s_swiped_h && !s_long_fired) {
            if (!s_dragging_v && ady >= 22 && ady > (adx * 3) / 2) {
                s_dragging_v = true;
                s_drag_anchor_y = s_start_y;
            }
            if (s_dragging_v) {
                int16_t step_dy = y - s_drag_anchor_y;
                if (abs(step_dy) >= 6) {
                    s_drag_anchor_y = y;
                    evt.type = TOUCH_EVT_DRAG_VERTICAL;
                    evt.x = x;
                    evt.y = y;
                    evt.delta_y = step_dy;
                    return evt;
                }
            }
        }

        // Horizontal swipe (fires immediately once crossed threshold for snappy feel)
        if (!s_dragging_v && !s_swiped_h && !s_long_fired && adx >= 48 && adx > (ady * 3) / 2) {
            s_swiped_h = true;
            evt.type = (dx < 0) ? TOUCH_EVT_SWIPE_LEFT : TOUCH_EVT_SWIPE_RIGHT;
            evt.x = x;
            evt.y = y;
            return evt;
        }

        // Long press (stationary hold >= 600 ms)
        if (!s_dragging_v && !s_swiped_h && !s_long_fired &&
            adx < 18 && ady < 18 && (now_ms - s_down_ms) >= 600) {
            s_long_fired = true;
            s_wait_release = true;
            s_release_seen_ms = 0;
            evt.type = TOUCH_EVT_LONG_PRESS;
            evt.x = s_start_x;
            evt.y = s_start_y;
            return evt;
        }
    } else if (s_touching) {
        // Brief 35 ms release debounce so quick double-taps register cleanly
        if ((now_ms - s_last_seen_ms) >= 35) {
            s_touching = false;
            uint32_t dur = s_last_seen_ms - s_down_ms;
            int16_t adx = abs(s_last_x - s_start_x);
            int16_t ady = abs(s_last_y - s_start_y);
            if (!s_dragging_v && !s_swiped_h && !s_long_fired &&
                dur < 550 && adx < 24 && ady < 24) {
                evt.type = TOUCH_EVT_TAP;
                evt.x = s_start_x;
                evt.y = s_start_y;
            }
        }
    }

    return evt;
}
