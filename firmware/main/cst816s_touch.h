#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef enum {
    TOUCH_EVT_NONE = 0,
    TOUCH_EVT_TAP,
    TOUCH_EVT_LONG_PRESS,
    TOUCH_EVT_SWIPE_LEFT,
    TOUCH_EVT_SWIPE_RIGHT,
    TOUCH_EVT_DRAG_VERTICAL, // Continuous live vertical drag (delta_y in pixels)
} touch_evt_type_t;

typedef struct {
    touch_evt_type_t type;
    int16_t x;       // Tap/press X (0..239)
    int16_t y;       // Tap/press Y (0..279)
    int16_t delta_y; // For TOUCH_EVT_DRAG_VERTICAL: negative = up (brighter), positive = down (dimmer)
} touch_event_t;

// Initialize CST816S on I2C_NUM_0 (SDA 10, SCL 11, INT 8).
esp_err_t cst816s_touch_init(void);

// Poll touch state & gesture state machine (call ~every 15-20 ms from Core 0).
touch_event_t cst816s_touch_poll(uint32_t now_ms);
