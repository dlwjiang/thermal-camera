#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

typedef enum {
    BTN_EVENT_NONE = 0,
    BTN_EVENT_SHORT_PRESS,      // Released after 40..900 ms (Freeze / Unfreeze)
    BTN_EVENT_LONG_HOLD_START,  // Held >= 1200 ms (Graceful Power Off)
    BTN_EVENT_FORCE_OFF,        // Held >= 3000 ms (Direct Emergency Hardware Power Off)
} board_btn_event_t;

// MUST be called as the very first statement in app_main() to keep soft-latch alive.
void board_power_latch_init(void);

// Start independent 50 ms esp_timer hardware failsafe: if GPIO 37 is held continuously
// for >= 3.0 s (after boot release), drops GPIO 36 LOW immediately even if all app tasks hung.
void board_power_start_emergency_timer(void);

// Register TWDT-subscribed task handles so board_power_off() can cleanly unsubscribe them.
void board_power_register_wdt_task(TaskHandle_t handle);

// Returns true once graceful or emergency power-off has been triggered.
bool board_power_is_shutting_down(void);

// Drops GPIO 36 LOW to power down the board (blocks until power rails collapse, or wakes on button if on USB).
void board_power_off(void);

// Poll single physical button (GPIO 37, active LOW). Ignores initial power-on hold.
board_btn_event_t board_button_poll(uint32_t now_ms);

// Initialize battery voltage ADC on GPIO 4.
esp_err_t board_battery_init(void);

// Sample battery voltage and estimated capacity percentage (0..100). Returns true on valid read.
bool board_battery_read(int *pct_out, float *volts_out);
