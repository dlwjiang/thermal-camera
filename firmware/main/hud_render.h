#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "thermal_dsp.h"

typedef struct {
    bool frozen;
    bool use_fahrenheit;
    bool menu_open;
    bool stock_confirm;
    int  battery_pct;
    float fps;
    int  backlight_pct;
    uint32_t now_ms;
    // Transient toast message (e.g., "BL 65%", "LOCKED", "NUC 3/8")
    const char *toast_text;
    int toast_bar_pct; // >= 0 draws slim progress bar inside toast
} hud_state_t;

// Menu item hit-testing for long-press overlay
typedef enum {
    HUD_MENU_HIT_OUTSIDE = -1,
    HUD_MENU_HIT_UNIT    = 0,
    HUD_MENU_HIT_NUC     = 1,
    HUD_MENU_HIT_STOCK   = 2,
} hud_menu_hit_t;

// Test which menu row a tap at (x, y) hits when menu_open is true.
hud_menu_hit_t hud_menu_hit_test(int16_t x, int16_t y);

// Render one complete strip (y = strip_y0 .. strip_y0 + strip_h - 1):
// top bar, thermal viewport + markers, bottom gradient scale bar, toasts, and optional menu overlay.
void hud_render_strip(const thermal_dsp_out_t *dsp,
                      const hud_state_t *hud,
                      uint16_t *strip_buf,
                      int strip_y0,
                      int strip_h);

// Render a minimal dark status screen (e.g. startup or power-off) with zero bright flash.
void hud_render_message_screen(const char *title, const char *subtitle, bool night_red);
