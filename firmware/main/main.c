#include "board_config.h"
#include "board_power.h"
#include "cst816s_touch.h"
#include "htpa32x32.h"
#include "hud_render.h"
#include "st7789_dma.h"
#include "thermal_dsp.h"

#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "MAIN";

#define AUTO_SLEEP_MS (10 * 60 * 1000) // 10 minutes idle auto power-off

// User preferences persisted in our own NVS namespace ("mini_ir") — NEVER touches factory "KT"!
typedef struct {
    uint8_t view;
    uint8_t use_f;
    uint8_t rot_90;
    uint8_t mirror_x;
    uint8_t bl_pct;
    uint8_t _reserved;
} app_prefs_t;

static app_prefs_t s_prefs = {
    .view      = THERMAL_VIEW_INSPECT,
    .use_f     = 0,
    .rot_90    = 3,   // rot_90=3 + mirror_x=1 (transpose) aligns rear lens 1:1 with landscape LCD
    .mirror_x  = 1,
    .bl_pct    = 65,
    ._reserved = 0,
};

// UI commands dispatched from Core 0 (io_task) -> Core 1 (render_task)
// Core 1 exclusively owns all DSP, menu, freeze, toast, and prefs state (zero data races).
typedef enum {
    UI_CMD_BTN_SHORT = 1,
    UI_CMD_POWER_OFF,
    UI_CMD_SWIPE_LEFT,
    UI_CMD_SWIPE_RIGHT,
    UI_CMD_DRAG_VERT,
    UI_CMD_LONG_PRESS,
    UI_CMD_TAP,
} ui_cmd_type_t;

typedef struct {
    ui_cmd_type_t type;
    int16_t x;
    int16_t y;
    int16_t delta_y;
} ui_cmd_t;

// Static BSS frame & DSP buffers (internal SRAM — zero task stack pressure!)
static htpa_frame_t s_sensor_local;
static htpa_frame_t s_frame_mailbox;
static htpa_frame_t s_render_frame;
static thermal_dsp_out_t s_dsp_out;

static SemaphoreHandle_t s_frame_mux = NULL;
static QueueHandle_t s_ui_cmd_q = NULL;
static volatile uint32_t s_latest_seq = 0;

// Shared lightweight telemetry (written by Core 0, read by Core 1)
static volatile bool s_shutdown_flag = false;
static volatile int  s_batt_pct = 100;
static volatile float s_batt_volts = 4.0f;

// Task handles for stack telemetry & clean TWDT unsubscribe on power-off
static TaskHandle_t s_sensor_task_h = NULL;
static TaskHandle_t s_io_task_h = NULL;
static TaskHandle_t s_render_task_h = NULL;

// Core 1-exclusive UI state
static bool s_frozen = false;
static bool s_menu_open = false;
static uint32_t s_menu_opened_ms = 0;
static uint32_t s_stock_confirm_until_ms = 0;
static uint32_t s_last_vp_tap_ms = 0;
static bool s_prefs_dirty = false;
static uint32_t s_prefs_dirty_ms = 0;
static char s_toast_buf[24] = { 0 };
static int  s_toast_bar_pct = -1;
static uint32_t s_toast_until_ms = 0;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static inline uint32_t make_deadline(uint32_t now, uint32_t dur_ms)
{
    uint32_t d = now + dur_ms;
    return (d == 0) ? 1U : d;
}

static inline bool deadline_active(uint32_t now, uint32_t deadline)
{
    return (deadline != 0U) && ((int32_t)(deadline - now) > 0);
}

static void show_toast(const char *msg, int bar_pct, uint32_t duration_ms)
{
    snprintf(s_toast_buf, sizeof(s_toast_buf), "%s", msg);
    s_toast_bar_pct = bar_pct;
    s_toast_until_ms = make_deadline(now_ms(), duration_ms);
}

static void mark_prefs_dirty(void)
{
    s_prefs_dirty = true;
    s_prefs_dirty_ms = now_ms();
}

static void prefs_load(void)
{
    nvs_handle_t h;
    if (nvs_open(BOARD_NVS_APP_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t sz = sizeof(s_prefs);
        app_prefs_t tmp;
        if (nvs_get_blob(h, "prefs4", &tmp, &sz) == ESP_OK && sz == sizeof(app_prefs_t)) {
            if (tmp.view < THERMAL_VIEW_COUNT) s_prefs.view = tmp.view;
            s_prefs.use_f    = tmp.use_f ? 1 : 0;
            s_prefs.rot_90   = tmp.rot_90 & 3;
            s_prefs.mirror_x = tmp.mirror_x ? 1 : 0;
            if (tmp.bl_pct >= 1 && tmp.bl_pct <= 100) s_prefs.bl_pct = tmp.bl_pct;
        }
        nvs_close(h);
    }
}

static bool prefs_save(void)
{
    bool ok = false;
    nvs_handle_t h;
    if (nvs_open(BOARD_NVS_APP_NS, NVS_READWRITE, &h) == ESP_OK) {
        if (nvs_set_blob(h, "prefs4", &s_prefs, sizeof(s_prefs)) == ESP_OK &&
            nvs_commit(h) == ESP_OK) {
            ok = true;
        }
        nvs_close(h);
    }
    if (ok) {
        s_prefs_dirty = false;
    } else {
        ESP_LOGW(TAG, "prefs_save failed (will retry later)");
    }
    return ok;
}

static void handle_view_switch(int delta)
{
    int cur = (int)thermal_dsp_get_view();
    int next = (cur + delta + THERMAL_VIEW_COUNT) % THERMAL_VIEW_COUNT;
    s_frozen = false;
    thermal_dsp_set_view((thermal_view_t)next);
    s_prefs.view = (uint8_t)next;
    mark_prefs_dirty();

    const char *names[THERMAL_VIEW_COUNT] = { "INSPECT", "DRAFT", "NIGHT" };
    show_toast(names[next], -1, 900);
}

static void do_boot_stock_firmware(void)
{
    if (s_prefs_dirty) {
        prefs_save();
    }
    const esp_partition_t *ota0 = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, NULL);
    if (!ota0) {
        ESP_LOGE(TAG, "Stock app0 partition not found");
        show_toast("NO STOCK SLOT", -1, 1500);
        return;
    }
    s_shutdown_flag = true;
    ESP_LOGI(TAG, "Switching boot partition back to stock app0 (0x%lx)", (unsigned long)ota0->address);
    esp_err_t err = esp_ota_set_boot_partition(ota0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        s_shutdown_flag = false;
        show_toast("OTA SWITCH ERR", -1, 1500);
        return;
    }
    hud_render_message_screen("STOCK FW", "REBOOTING...", thermal_dsp_get_view() == THERMAL_VIEW_NIGHT);
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_restart();
}

static void do_power_off(void)
{
    s_shutdown_flag = true;
    if (s_prefs_dirty) {
        prefs_save();
    }
    bool night = (thermal_dsp_get_view() == THERMAL_VIEW_NIGHT);
    hud_render_message_screen("POWER OFF", "GOODBYE", night);
    vTaskDelay(pdMS_TO_TICKS(250));
    int bl = st7789_get_backlight();
    for (int i = bl; i >= 0; i -= (bl > 10 ? 5 : 1)) {
        st7789_set_backlight(i);
        vTaskDelay(pdMS_TO_TICKS(15));
    }
    st7789_set_backlight(0);
    board_power_off();
}

static void process_ui_cmd(const ui_cmd_t *cmd, bool first_frame_shown, bool *need_reprocess)
{
    if (!first_frame_shown && cmd->type != UI_CMD_POWER_OFF) {
        return;
    }

    switch (cmd->type) {
        case UI_CMD_BTN_SHORT:
            if (s_menu_open) {
                s_menu_open = false;
            } else {
                s_frozen = !s_frozen;
                show_toast(s_frozen ? "FROZEN" : "LIVE", -1, 900);
            }
            break;

        case UI_CMD_POWER_OFF:
            do_power_off();
            break;

        case UI_CMD_SWIPE_LEFT:
            if (!s_menu_open) {
                handle_view_switch(+1);
                *need_reprocess = true;
            }
            break;

        case UI_CMD_SWIPE_RIGHT:
            if (!s_menu_open) {
                handle_view_switch(-1);
                *need_reprocess = true;
            }
            break;

        case UI_CMD_DRAG_VERT:
            if (!s_menu_open) {
                int cur = st7789_get_backlight();
                // Up (delta_y < 0) = brighter, Down (delta_y > 0) = dimmer (full 1..100% in all modes)
                int step = -cmd->delta_y / 3;
                if (step == 0) step = (cmd->delta_y < 0) ? 1 : -1;
                int next = cur + step;
                if (next < 1) next = 1;
                if (next > 100) next = 100;
                st7789_set_backlight(next);
                s_prefs.bl_pct = (uint8_t)next;
                mark_prefs_dirty();

                char bmsg[16];
                snprintf(bmsg, sizeof(bmsg), "BL %d%%", next);
                show_toast(bmsg, next, 1000);
            }
            break;

        case UI_CMD_LONG_PRESS:
            s_menu_open = !s_menu_open;
            s_stock_confirm_until_ms = 0;
            if (s_menu_open) {
                s_menu_opened_ms = now_ms();
            }
            ESP_LOGI(TAG, "[UI] LONG_PRESS -> menu=%d", (int)s_menu_open);
            break;

        case UI_CMD_TAP:
            if (s_menu_open) {
                uint32_t t_tap = now_ms();
                // Ignore spurious bounce taps within 450 ms of opening the Settings menu
                if ((t_tap - s_menu_opened_ms) < 450) {
                    ESP_LOGI(TAG, "[UI] Menu tap ignored during open guard (%lu ms)",
                             (unsigned long)(t_tap - s_menu_opened_ms));
                    break;
                }
                hud_menu_hit_t hit = hud_menu_hit_test(cmd->x, cmd->y);
                ESP_LOGI(TAG, "[UI] Menu TAP (%d,%d) -> hit=%d", cmd->x, cmd->y, (int)hit);
                switch (hit) {
                    case HUD_MENU_HIT_UNIT:
                        s_stock_confirm_until_ms = 0;
                        s_prefs.use_f = !s_prefs.use_f;
                        mark_prefs_dirty();
                        show_toast(s_prefs.use_f ? "DEG F" : "DEG C", -1, 900);
                        break;
                    case HUD_MENU_HIT_NUC: {
                        s_stock_confirm_until_ms = 0;
                        s_menu_open = false;
                        s_frozen = false;
                        bool capturing = thermal_dsp_nuc_trigger_or_clear();
                        show_toast(capturing ? "HOLD STILL NUC" : "NUC CLEARED", -1, 1400);
                        break;
                    }
                    case HUD_MENU_HIT_STOCK:
                        if (deadline_active(t_tap, s_stock_confirm_until_ms)) {
                            s_menu_open = false;
                            do_boot_stock_firmware();
                        } else {
                            // Keep menu open and prompt for a second tap within 3.5 s
                            s_stock_confirm_until_ms = make_deadline(t_tap, 3500);
                        }
                        break;
                    default:
                        s_stock_confirm_until_ms = 0;
                        s_menu_open = false;
                        break;
                }
            } else if (cmd->x >= BOARD_VIEWPORT_SIZE) {
                // Tap right sidebar / scale bar -> toggle [min, max] range lock
                s_last_vp_tap_ms = 0;
                thermal_dsp_toggle_range_lock();
                thermal_dsp_sync_frozen_meta(&s_dsp_out);
                show_toast(thermal_dsp_is_range_locked() ? "RANGE LOCKED" : "AUTO RANGE", -1, 900);
            } else if (cmd->x >= 0 && cmd->x < BOARD_VIEWPORT_SIZE &&
                       cmd->y >= 0 && cmd->y < BOARD_VIEWPORT_SIZE) {
                // Double-tap thermal viewport -> capture fresh Flat-Field NUC
                uint32_t t_tap = now_ms();
                if (s_last_vp_tap_ms != 0 && (t_tap - s_last_vp_tap_ms) <= 450) {
                    s_last_vp_tap_ms = 0;
                    s_frozen = false;
                    thermal_dsp_nuc_start();
                    show_toast("HOLD STILL NUC", 0, 1200);
                } else {
                    s_last_vp_tap_ms = t_tap;
                }
            }
            break;

        default:
            break;
    }
}

// ---------------------------------------------------------------------------
// Core 0 Task A: Heimann HTPA32x32d Acquisition Loop (Dedicated I2C1 @ 1 MHz)
// ---------------------------------------------------------------------------
static void sensor_task(void *arg)
{
    int err_streak = 0;

    while (1) {
        if (s_shutdown_flag || board_power_is_shutting_down()) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        esp_err_t err = htpa32x32_read_frame(&s_sensor_local);
        if (err == ESP_OK) {
            err_streak = 0;
            if (xSemaphoreTake(s_frame_mux, pdMS_TO_TICKS(20)) == pdTRUE) {
                memcpy(&s_frame_mailbox, &s_sensor_local, sizeof(htpa_frame_t));
                __atomic_store_n(&s_latest_seq, s_sensor_local.frame_seq, __ATOMIC_RELEASE);
                xSemaphoreGive(s_frame_mux);
            }
        } else {
            err_streak++;
            ESP_LOGW(TAG, "Sensor read error #%d: %s", err_streak, esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(30));
        }
    }
}

// ---------------------------------------------------------------------------
// Core 0 Task B: Responsive Touch, Button & Battery Loop (~55 Hz)
// ---------------------------------------------------------------------------
static void io_task(void *arg)
{
    esp_task_wdt_add(NULL);
    board_power_register_wdt_task(xTaskGetCurrentTaskHandle());
    uint32_t last_batt_ms = 0;
    uint32_t last_activity_ms = now_ms();

    while (1) {
        if (board_power_is_shutting_down()) {
            if (esp_task_wdt_status(NULL) == ESP_OK) {
                esp_task_wdt_delete(NULL);
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        esp_task_wdt_reset();
        uint32_t t = now_ms();

        // 1. Poll physical single button (GPIO 37)
        board_btn_event_t bevt = board_button_poll(t);
        if (bevt == BTN_EVENT_FORCE_OFF) {
            // Direct Core-0 emergency hardware power-off (>=3.0s hold) — bypasses render_task!
            ESP_LOGW(TAG, "Emergency 3s button hold — cutting power directly from Core 0");
            s_shutdown_flag = true;
            st7789_set_backlight(0);
            board_power_off();
        } else if (bevt == BTN_EVENT_SHORT_PRESS) {
            last_activity_ms = t;
            ui_cmd_t c = { .type = UI_CMD_BTN_SHORT };
            xQueueSend(s_ui_cmd_q, &c, 0);
        } else if (bevt == BTN_EVENT_LONG_HOLD_START) {
            ui_cmd_t c = { .type = UI_CMD_POWER_OFF };
            if (xQueueSend(s_ui_cmd_q, &c, pdMS_TO_TICKS(50)) != pdTRUE) {
                xQueueReset(s_ui_cmd_q);
                xQueueSend(s_ui_cmd_q, &c, pdMS_TO_TICKS(50));
            }
            // Keep polling (no 1000ms sleep) so continuing to hold reaches BTN_EVENT_FORCE_OFF at 3s
        }

        // 2. Poll CST816S touch gestures
        touch_event_t tevt = cst816s_touch_poll(t);
        if (tevt.type != TOUCH_EVT_NONE) {
            last_activity_ms = t;
            ui_cmd_t c = { .x = tevt.x, .y = tevt.y, .delta_y = tevt.delta_y };
            switch (tevt.type) {
                case TOUCH_EVT_SWIPE_LEFT:    c.type = UI_CMD_SWIPE_LEFT;  break;
                case TOUCH_EVT_SWIPE_RIGHT:   c.type = UI_CMD_SWIPE_RIGHT; break;
                case TOUCH_EVT_DRAG_VERTICAL: c.type = UI_CMD_DRAG_VERT;   break;
                case TOUCH_EVT_LONG_PRESS:    c.type = UI_CMD_LONG_PRESS;  break;
                case TOUCH_EVT_TAP:           c.type = UI_CMD_TAP;         break;
                default:                      c.type = 0;                  break;
            }
            if (c.type != 0) {
                xQueueSend(s_ui_cmd_q, &c, 0);
            }
        }

        // 3. Battery polling every 2 s (ignore failed ADC reads so EMA & UI stay valid)
        if (t - last_batt_ms >= 2000 || last_batt_ms == 0) {
            last_batt_ms = t;
            int pct = s_batt_pct;
            float volts = s_batt_volts;
            if (board_battery_read(&pct, &volts)) {
                s_batt_pct = pct;
                s_batt_volts = volts;
            }
        }

        // 4. Idle auto power-off (10 min)
        if ((t - last_activity_ms) >= AUTO_SLEEP_MS) {
            ESP_LOGI(TAG, "Idle timeout reached, powering off");
            ui_cmd_t c = { .type = UI_CMD_POWER_OFF };
            if (xQueueSend(s_ui_cmd_q, &c, pdMS_TO_TICKS(50)) != pdTRUE) {
                xQueueReset(s_ui_cmd_q);
                xQueueSend(s_ui_cmd_q, &c, pdMS_TO_TICKS(50));
            }
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        vTaskDelay(pdMS_TO_TICKS(18));
    }
}

// ---------------------------------------------------------------------------
// Core 1 Task: Event-Driven Thermal DSP + Direct-to-DMA 40 MHz Rendering
// ---------------------------------------------------------------------------
static void render_task(void *arg)
{
    esp_task_wdt_add(NULL);
    board_power_register_wdt_task(xTaskGetCurrentTaskHandle());
    memset(&s_render_frame, 0, sizeof(s_render_frame));
    memset(&s_dsp_out, 0, sizeof(s_dsp_out));

    uint32_t last_seq = 0;
    uint32_t last_log_ms = 0;
    uint32_t last_frame_rx_ms = 0;
    float fps_ema = 10.0f;
    bool first_frame_shown = false;
    bool stale_shown = false;
    bool last_toast_vis = false;
    bool last_confirm_vis = false;
    int  last_drawn_batt = -1;
    uint32_t last_beacon_phase = 0;

    while (1) {
        if (board_power_is_shutting_down()) {
            if (esp_task_wdt_status(NULL) == ESP_OK) {
                esp_task_wdt_delete(NULL);
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        esp_task_wdt_reset();

        // 1. Drain all queued UI commands from Core 0 (zero cross-core race conditions)
        ui_cmd_t cmd;
        bool need_reprocess = false;
        bool got_ui = false;
        while (xQueueReceive(s_ui_cmd_q, &cmd, 0) == pdTRUE) {
            got_ui = true;
            process_ui_cmd(&cmd, first_frame_shown, &need_reprocess);
        }

        // Debounced NVS save (1.5 s after last view/unit/rotate/backlight change)
        uint32_t t_now = now_ms();
        if (s_prefs_dirty && (t_now - s_prefs_dirty_ms) >= 1500) {
            if (!prefs_save()) {
                s_prefs_dirty_ms = t_now; // backoff before retrying
            }
        }

        // 2. Atomically fetch newest calibrated thermal frame from mailbox
        bool accepted_new_frame = false;
        uint32_t cur_seq = __atomic_load_n(&s_latest_seq, __ATOMIC_ACQUIRE);
        if (!s_frozen && cur_seq != last_seq && cur_seq > 0) {
            if (xSemaphoreTake(s_frame_mux, pdMS_TO_TICKS(20)) == pdTRUE) {
                if (s_frame_mailbox.frame_seq != last_seq && s_frame_mailbox.frame_seq > 0) {
                    memcpy(&s_render_frame, &s_frame_mailbox, sizeof(htpa_frame_t));
                    last_seq = s_render_frame.frame_seq;
                    accepted_new_frame = true;
                }
                xSemaphoreGive(s_frame_mux);
            }
        }

        if (accepted_new_frame) {
            last_frame_rx_ms = t_now;
            stale_shown = false;
            if (s_render_frame.frame_dt_ms > 5 && s_render_frame.frame_dt_ms < 2000) {
                float inst_fps = 1000.0f / (float)s_render_frame.frame_dt_ms;
                fps_ema = 0.80f * fps_ema + 0.20f * inst_fps;
            }
            thermal_dsp_process(&s_render_frame, &s_dsp_out);

            if (s_dsp_out.nuc_capturing) {
                char nbuf[16];
                snprintf(nbuf, sizeof(nbuf), "NUC %u/8", s_dsp_out.nuc_progress);
                show_toast(nbuf, (int)s_dsp_out.nuc_progress * 100 / 8, 500);
            } else if (s_dsp_out.nuc_just_done) {
                char nbuf[24];
                float rms = s_prefs.use_f ? (s_dsp_out.nuc_rms_c * 1.8f) : s_dsp_out.nuc_rms_c;
                snprintf(nbuf, sizeof(nbuf), "NUC OK %.2f%c", rms, s_prefs.use_f ? 'F' : 'C');
                show_toast(nbuf, -1, 1400);
            }
        } else if (need_reprocess && first_frame_shown) {
            // Re-run AGC/palette/upscaler on existing filtered grid without advancing IIR/NUC
            thermal_dsp_remap(&s_dsp_out);
        } else if (!first_frame_shown) {
            // Wait briefly for either a UI command (e.g. power off) or the first sensor frame
            xQueuePeek(s_ui_cmd_q, &cmd, pdMS_TO_TICKS(15));
            continue;
        }

        // Detect stalled sensor while live
        bool stale_changed = false;
        if (!s_frozen && last_frame_rx_ms > 0 && (t_now - last_frame_rx_ms) > 1500) {
            if (!stale_shown) {
                stale_shown = true;
                fps_ema = 0.0f;
                stale_changed = true;
            }
            if (!deadline_active(t_now, s_toast_until_ms)) {
                show_toast("SENSOR STALE", -1, 1000);
                stale_changed = true;
            }
        }

        // Light 1 Hz serial telemetry (includes free stack watermarks in bytes)
        if (first_frame_shown && (t_now - last_log_ms) >= 1000) {
            last_log_ms = t_now;
            unsigned r_stk = s_render_task_h ? (unsigned)uxTaskGetStackHighWaterMark(s_render_task_h) : 0;
            unsigned i_stk = s_io_task_h     ? (unsigned)uxTaskGetStackHighWaterMark(s_io_task_h)     : 0;
            unsigned s_stk = s_sensor_task_h ? (unsigned)uxTaskGetStackHighWaterMark(s_sensor_task_h) : 0;
            ESP_LOGI(TAG, "[MINI] v=%d frz=%d menu=%d fps=%.1f min=%.1f max=%.1f ta=%.1f vbat=%.2fV(%d%%) stk=%u/%u/%u",
                     (int)s_dsp_out.view, (int)s_frozen, (int)s_menu_open, fps_ema,
                     s_dsp_out.raw_min_c, s_dsp_out.raw_max_c,
                     s_render_frame.ta_c, s_batt_volts, s_batt_pct, r_stk, i_stk, s_stk);
        }

        // 3. Strictly event-driven display refresh: only push SPI frames when pixels actually change!
        //    Eliminates frozen-mode Core 1 busy-spin (WDT reboot) and cuts live SPI/CPU power ~5x.
        bool toast_now   = deadline_active(t_now, s_toast_until_ms);
        bool confirm_now = deadline_active(t_now, s_stock_confirm_until_ms);
        int  batt_now    = s_batt_pct;
        uint32_t beacon_phase = (s_dsp_out.view == THERMAL_VIEW_NIGHT && s_dsp_out.beacon_active)
                              ? (t_now / 250U) : 0U;

        bool need_redraw = accepted_new_frame || need_reprocess || got_ui || stale_changed ||
                           !first_frame_shown ||
                           (toast_now != last_toast_vis) ||
                           (confirm_now != last_confirm_vis) ||
                           (batt_now != last_drawn_batt) ||
                           (beacon_phase != last_beacon_phase);

        if (!need_redraw) {
            xQueuePeek(s_ui_cmd_q, &cmd, pdMS_TO_TICKS(s_frozen ? 25 : 10));
            continue;
        }

        // 4. Stream all 6 strips (40 px tall, 280 px wide) through pipelined double-buffered DMA
        hud_state_t hud = {
            .frozen         = s_frozen,
            .use_fahrenheit = s_prefs.use_f != 0,
            .menu_open      = s_menu_open,
            .stock_confirm  = confirm_now,
            .battery_pct    = batt_now,
            .fps            = fps_ema,
            .backlight_pct  = st7789_get_backlight(),
            .now_ms         = t_now,
            .toast_text     = toast_now ? s_toast_buf : NULL,
            .toast_bar_pct  = toast_now ? s_toast_bar_pct : -1,
        };

        bool strips_ok = true;
        for (int s = 0; s < LCD_NUM_STRIPS; s++) {
            uint16_t *buf = st7789_acquire_strip(s);
            if (!buf) {
                strips_ok = false;
                break;
            }
            hud_render_strip(&s_dsp_out, &hud, buf, s * LCD_STRIP_HEIGHT, LCD_STRIP_HEIGHT);
            if (st7789_flush_strip(s, buf) != ESP_OK) {
                strips_ok = false;
                break;
            }
        }
        bool dma_ok = st7789_wait_done();

        if (strips_ok && dma_ok) {
            last_toast_vis    = toast_now;
            last_confirm_vis  = confirm_now;
            last_drawn_batt   = batt_now;
            last_beacon_phase = beacon_phase;

            if (!first_frame_shown) {
                first_frame_shown = true;
                // Mark OTA image valid ONLY after first real frame actually flushed cleanly!
                esp_ota_mark_app_valid_cancel_rollback();
                st7789_set_backlight(s_prefs.bl_pct);
                ESP_LOGI(TAG, "First frame displayed (DevID=0x%08lx, Ta=%.1fC, rot=%u mir=%u, BL=%d%%)",
                         (unsigned long)htpa32x32_get_dev_id(), s_render_frame.ta_c,
                         s_prefs.rot_90, s_prefs.mirror_x, st7789_get_backlight());
            }
        } else {
            ESP_LOGW(TAG, "Frame flush incomplete (strips_ok=%d dma_ok=%d)", (int)strips_ok, (int)dma_ok);
        }
    }
}

void app_main(void)
{
    // 1. CRITICAL: Assert GPIO 36 HIGH before anything else to keep soft-latch alive,
    //    and start independent 3s hardware power-off timer failsafe!
    board_power_latch_init();
    board_power_start_emergency_timer();

    const esp_partition_t *running = esp_ota_get_running_partition();
    ESP_LOGI(TAG, "=== thermal_cam_mini booting from %s (0x%lx) @ 240 MHz ===",
             running ? running->label : "?", running ? (unsigned long)running->address : 0UL);

    // 2. Initialize NVS (NEVER call nvs_flash_erase() so factory "KT" calibration is 100% preserved!)
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_flash_init returned %s (preserving NVS untouched)", esp_err_to_name(nvs_err));
    }
    prefs_load();

    // 3. Init Display (starts pure black with PWM=0% — zero blinding boot flash!)
    ESP_ERROR_CHECK(st7789_dma_init());

    // 4. Init Battery ADC & CST816S Touch
    board_battery_init();
    cst816s_touch_init();

    // 5. Init DSP engine & restore preferred view/orientation
    thermal_dsp_init();
    thermal_dsp_set_view((thermal_view_t)s_prefs.view);
    htpa32x32_set_orientation(s_prefs.rot_90, s_prefs.mirror_x != 0);

    // 6. Init Heimann HTPA32x32d on dedicated I2C1 @ 1 MHz
    esp_err_t herr = htpa32x32_init();
    if (herr != ESP_OK) {
        const char *reason = htpa32x32_last_error();
        ESP_LOGE(TAG, "HTPA32x32d init failed: %s (%s)", reason, esp_err_to_name(herr));
        hud_render_message_screen("SENSOR ERR", reason, false);
        st7789_set_backlight(70);
        // Require 3 quick button presses (within 2 s) to roll back to stock so an accidental
        // press never silently switches slots; long hold powers off cleanly.
        int press_cnt = 0;
        uint32_t first_press_ms = 0;
        uint32_t last_log_ms = 0;
        while (1) {
            uint32_t t = now_ms();
            if (t - last_log_ms >= 1000) {
                last_log_ms = t;
                ESP_LOGE(TAG, "[ERR] HTPA init failed: %s (%s) — 3x press=stock, hold=off",
                         reason, esp_err_to_name(herr));
            }
            board_btn_event_t b = board_button_poll(t);
            if (b == BTN_EVENT_LONG_HOLD_START) {
                do_power_off();
            } else if (b == BTN_EVENT_SHORT_PRESS) {
                if (press_cnt == 0 || (t - first_press_ms) > 2000) {
                    press_cnt = 1;
                    first_press_ms = t;
                } else {
                    press_cnt++;
                }
                if (press_cnt >= 3) {
                    do_boot_stock_firmware();
                }
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

    s_frame_mux = xSemaphoreCreateMutex();
    s_ui_cmd_q  = xQueueCreate(16, sizeof(ui_cmd_t));
    if (!s_frame_mux || !s_ui_cmd_q) {
        ESP_LOGE(TAG, "Failed to allocate RTOS sync primitives");
        esp_restart();
    }

    // 7. Launch dual-core pipeline:
    //    Core 0: Heimann I2C1 acquisition + 55 Hz touch/button/battery
    //    Core 1: Event-driven Thermal DSP + 40 MHz SPI2 DMA strip renderer
    BaseType_t ok_s = xTaskCreatePinnedToCore(sensor_task, "htpa_acq", 6144, NULL, 5, &s_sensor_task_h, 0);
    BaseType_t ok_i = xTaskCreatePinnedToCore(io_task,     "ui_io",    4608, NULL, 4, &s_io_task_h,     0);
    BaseType_t ok_r = xTaskCreatePinnedToCore(render_task, "dsp_lcd",  6144, NULL, 5, &s_render_task_h, 1);
    if (ok_s != pdPASS || ok_i != pdPASS || ok_r != pdPASS) {
        ESP_LOGE(TAG, "Task creation failed (s=%ld i=%ld r=%ld)", (long)ok_s, (long)ok_i, (long)ok_r);
        esp_restart();
    }
}
