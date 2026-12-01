#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "thermal_dsp.h"

typedef struct {
    bool frozen;
    bool use_fahrenheit;
    int  battery_pct;
    float fps;
    int  backlight_pct;
    uint32_t now_ms;
    // Transient toast message (e.g., "BL 65%", "EXP 24-29C", "DEG F")
    const char *toast_text;
    int toast_bar_pct; // >= 0 draws slim progress bar inside toast
} hud_state_t;

// Render one complete strip (y = strip_y0 .. strip_y0 + strip_h - 1):
// thermal viewport + crosshair/beacon + right sidebar + scale bar + transient toast.
void hud_render_strip(const thermal_dsp_out_t *dsp,
                      const hud_state_t *hud,
                      uint16_t *strip_buf,
                      int strip_y0,
                      int strip_h);

// Render a minimal dark status screen (e.g. startup or power-off) with zero bright flash.
void hud_render_message_screen(const char *title, const char *subtitle, bool night_red);
