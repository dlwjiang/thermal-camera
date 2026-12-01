#include "hud_render.h"
#include "board_config.h"
#include "st7789_dma.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define VIEWPORT_Y0    0
#define VIEWPORT_SIZE  BOARD_VIEWPORT_SIZE
#define SIDEBAR_X0     BOARD_VIEWPORT_SIZE
#define SIDEBAR_W      (BOARD_LCD_WIDTH - SIDEBAR_X0)

// Overlay card geometry (centered on 280x240 landscape, hairline border, no colored left-border stripes)
#define MENU_X0        42
#define MENU_X1        238
#define MENU_Y0        45
#define MENU_Y1        195
#define MENU_ROW_Y0    73
#define MENU_ROW_H     38

// Compact 5x7 uppercase + digits + punctuation bitmap font (column-major, 5 bytes per char)
// Covers ASCII 32 (' ') through 95 ('_')
static const uint8_t s_font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, // ' ' 32
    {0x00,0x00,0x5F,0x00,0x00}, // '!' 33
    {0x00,0x07,0x00,0x07,0x00}, // '"' 34
    {0x14,0x7F,0x14,0x7F,0x14}, // '#' 35
    {0x24,0x2A,0x7F,0x2A,0x12}, // '$' 36
    {0x23,0x13,0x08,0x64,0x62}, // '%' 37
    {0x36,0x49,0x55,0x22,0x50}, // '&' 38
    {0x00,0x05,0x03,0x00,0x00}, // ''' 39
    {0x00,0x1C,0x22,0x41,0x00}, // '(' 40
    {0x00,0x41,0x22,0x1C,0x00}, // ')' 41
    {0x14,0x08,0x3E,0x08,0x14}, // '*' 42
    {0x08,0x08,0x3E,0x08,0x08}, // '+' 43
    {0x00,0x50,0x30,0x00,0x00}, // ',' 44
    {0x08,0x08,0x08,0x08,0x08}, // '-' 45
    {0x00,0x60,0x60,0x00,0x00}, // '.' 46
    {0x20,0x10,0x08,0x04,0x02}, // '/' 47
    {0x3E,0x51,0x49,0x45,0x3E}, // '0' 48
    {0x00,0x42,0x7F,0x40,0x00}, // '1' 49
    {0x42,0x61,0x51,0x49,0x46}, // '2' 50
    {0x21,0x41,0x45,0x4B,0x31}, // '3' 51
    {0x18,0x14,0x12,0x7F,0x10}, // '4' 52
    {0x27,0x45,0x45,0x45,0x39}, // '5' 53
    {0x3C,0x4A,0x49,0x49,0x30}, // '6' 54
    {0x01,0x71,0x09,0x05,0x03}, // '7' 55
    {0x36,0x49,0x49,0x49,0x36}, // '8' 56
    {0x06,0x49,0x49,0x29,0x1E}, // '9' 57
    {0x00,0x36,0x36,0x00,0x00}, // ':' 58
    {0x00,0x56,0x36,0x00,0x00}, // ';' 59
    {0x08,0x14,0x22,0x41,0x00}, // '<' 60
    {0x14,0x14,0x14,0x14,0x14}, // '=' 61
    {0x00,0x41,0x22,0x14,0x08}, // '>' 62
    {0x02,0x01,0x51,0x09,0x06}, // '?' 63
    {0x32,0x49,0x79,0x41,0x3E}, // '@' 64
    {0x7E,0x11,0x11,0x11,0x7E}, // 'A' 65
    {0x7F,0x49,0x49,0x49,0x36}, // 'B' 66
    {0x3E,0x41,0x41,0x41,0x22}, // 'C' 67
    {0x7F,0x41,0x41,0x22,0x1C}, // 'D' 68
    {0x7F,0x49,0x49,0x49,0x41}, // 'E' 69
    {0x7F,0x09,0x09,0x09,0x01}, // 'F' 70
    {0x3E,0x41,0x49,0x49,0x7A}, // 'G' 71
    {0x7F,0x08,0x08,0x08,0x7F}, // 'H' 72
    {0x00,0x41,0x7F,0x41,0x00}, // 'I' 73
    {0x20,0x40,0x41,0x3F,0x01}, // 'J' 74
    {0x7F,0x08,0x14,0x22,0x41}, // 'K' 75
    {0x7F,0x40,0x40,0x40,0x40}, // 'L' 76
    {0x7F,0x02,0x0C,0x02,0x7F}, // 'M' 77
    {0x7F,0x04,0x08,0x10,0x7F}, // 'N' 78
    {0x3E,0x41,0x41,0x41,0x3E}, // 'O' 79
    {0x7F,0x09,0x09,0x09,0x06}, // 'P' 80
    {0x3E,0x41,0x51,0x21,0x5E}, // 'Q' 81
    {0x7F,0x09,0x19,0x29,0x46}, // 'R' 82
    {0x46,0x49,0x49,0x49,0x31}, // 'S' 83
    {0x01,0x01,0x7F,0x01,0x01}, // 'T' 84
    {0x3F,0x40,0x40,0x40,0x3F}, // 'U' 85
    {0x1F,0x20,0x40,0x20,0x1F}, // 'V' 86
    {0x3F,0x40,0x38,0x40,0x3F}, // 'W' 87
    {0x63,0x14,0x08,0x14,0x63}, // 'X' 88
    {0x07,0x08,0x70,0x08,0x07}, // 'Y' 89
    {0x61,0x51,0x49,0x45,0x43}, // 'Z' 90
    {0x00,0x7F,0x41,0x41,0x00}, // '[' 91
    {0x02,0x04,0x08,0x10,0x20}, // '\' 92
    {0x00,0x41,0x41,0x7F,0x00}, // ']' 93
    {0x04,0x02,0x01,0x02,0x04}, // '^' 94
    {0x40,0x40,0x40,0x40,0x40}, // '_' 95
};

// Strip-clipped drawing primitives
typedef struct {
    uint16_t *buf;
    int y0;
    int y1; // exclusive
} strip_ctx_t;

static inline void put_px(const strip_ctx_t *ctx, int x, int y, uint16_t col)
{
    if (x < 0 || x >= BOARD_LCD_WIDTH || y < ctx->y0 || y >= ctx->y1) return;
    ctx->buf[(y - ctx->y0) * BOARD_LCD_WIDTH + x] = col;
}

static void fill_rect(const strip_ctx_t *ctx, int x0, int y0, int w, int h, uint16_t col)
{
    int x1 = x0 + w;
    int y1 = y0 + h;
    if (x0 < 0) x0 = 0;
    if (x1 > BOARD_LCD_WIDTH) x1 = BOARD_LCD_WIDTH;
    if (y0 < ctx->y0) y0 = ctx->y0;
    if (y1 > ctx->y1) y1 = ctx->y1;
    if (x0 >= x1 || y0 >= y1) return;

    for (int y = y0; y < y1; y++) {
        uint16_t *row = ctx->buf + (y - ctx->y0) * BOARD_LCD_WIDTH;
        for (int x = x0; x < x1; x++) {
            row[x] = col;
        }
    }
}

static void draw_rect_outline(const strip_ctx_t *ctx, int x0, int y0, int w, int h, uint16_t col)
{
    fill_rect(ctx, x0, y0, w, 1, col);
    fill_rect(ctx, x0, y0 + h - 1, w, 1, col);
    fill_rect(ctx, x0, y0, 1, h, col);
    fill_rect(ctx, x0 + w - 1, y0, 1, h, col);
}

static void draw_char(const strip_ctx_t *ctx, int x, int y, char c, uint16_t col, int scale)
{
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    if (c < 32 || c > 95) c = '?';
    const uint8_t *glyph = s_font5x7[c - 32];

    for (int col_i = 0; col_i < 5; col_i++) {
        uint8_t bits = glyph[col_i];
        if (!bits) continue;
        for (int row_i = 0; row_i < 7; row_i++) {
            if (bits & (1U << row_i)) {
                if (scale == 1) {
                    put_px(ctx, x + col_i, y + row_i, col);
                } else {
                    fill_rect(ctx, x + col_i * scale, y + row_i * scale, scale, scale, col);
                }
            }
        }
    }
}

static void draw_text(const strip_ctx_t *ctx, int x, int y, const char *s, uint16_t col, int scale)
{
    if (y + 7 * scale <= ctx->y0 || y >= ctx->y1) return;
    int step = 6 * scale;
    while (*s) {
        draw_char(ctx, x, y, *s, col, scale);
        x += step;
        s++;
    }
}

static void draw_text_shadow(const strip_ctx_t *ctx, int x, int y, const char *s,
                             uint16_t col, uint16_t shadow, int scale)
{
    if (y + 7 * scale + 1 <= ctx->y0 || y >= ctx->y1) return;
    draw_text(ctx, x + 1, y + 1, s, shadow, scale);
    draw_text(ctx, x, y, s, col, scale);
}

static int text_width(const char *s, int scale)
{
    int n = (int)strlen(s);
    return (n > 0) ? (n * 6 * scale - scale) : 0;
}

static float to_disp_temp(float c, bool use_f)
{
    return use_f ? (c * 1.8f + 32.0f) : c;
}

static float to_disp_delta(float dc, bool use_f)
{
    return use_f ? (dc * 1.8f) : dc;
}

static inline int native_to_screen_x(uint8_t nx)
{
    return ((int)nx * 2 + 1) * VIEWPORT_SIZE / (HTPA_WIDTH * 2);
}

static inline int native_to_screen_y(uint8_t ny)
{
    return VIEWPORT_Y0 + ((int)ny * 2 + 1) * VIEWPORT_SIZE / (HTPA_HEIGHT * 2);
}

static void draw_crosshair(const strip_ctx_t *ctx, int cx, int cy, int arm, int gap,
                           uint16_t col, uint16_t outline)
{
    if (cy + arm + 2 <= ctx->y0 || cy - arm - 1 >= ctx->y1) return;
    // Subtle dark backing for readability on bright areas
    fill_rect(ctx, cx - arm - 1, cy - 1, arm - gap + 2, 3, outline);
    fill_rect(ctx, cx + gap,     cy - 1, arm - gap + 2, 3, outline);
    fill_rect(ctx, cx - 1, cy - arm - 1, 3, arm - gap + 2, outline);
    fill_rect(ctx, cx - 1, cy + gap,     3, arm - gap + 2, outline);

    fill_rect(ctx, cx - arm, cy, arm - gap + 1, 1, col);
    fill_rect(ctx, cx + gap, cy, arm - gap + 1, 1, col);
    fill_rect(ctx, cx, cy - arm, 1, arm - gap + 1, col);
    fill_rect(ctx, cx, cy + gap, 1, arm - gap + 1, col);
    put_px(ctx, cx, cy, col);
}

static void draw_target_brackets(const strip_ctx_t *ctx, int cx, int cy, int r, uint16_t col)
{
    if (cy + r + 1 <= ctx->y0 || cy - r >= ctx->y1) return;
    int len = 4;
    // Top-left
    fill_rect(ctx, cx - r, cy - r, len, 1, col);
    fill_rect(ctx, cx - r, cy - r, 1, len, col);
    // Top-right
    fill_rect(ctx, cx + r - len + 1, cy - r, len, 1, col);
    fill_rect(ctx, cx + r, cy - r, 1, len, col);
    // Bottom-left
    fill_rect(ctx, cx - r, cy + r, len, 1, col);
    fill_rect(ctx, cx - r, cy + r - len + 1, 1, len, col);
    // Bottom-right
    fill_rect(ctx, cx + r - len + 1, cy + r, len, 1, col);
    fill_rect(ctx, cx + r, cy + r - len + 1, 1, len, col);
}

static void draw_chip(const strip_ctx_t *ctx, int x, int y, const char *txt,
                      uint16_t bg, uint16_t border, uint16_t fg)
{
    int h = 13;
    if (y < VIEWPORT_Y0 + 4) y = VIEWPORT_Y0 + 4;
    if (y + h > VIEWPORT_Y0 + VIEWPORT_SIZE - 4) y = VIEWPORT_Y0 + VIEWPORT_SIZE - 4 - h;
    if (y + h <= ctx->y0 || y >= ctx->y1) return;

    int tw = text_width(txt, 1);
    int w = tw + 8;
    int x_pad = (y < 24 || y + h > VIEWPORT_SIZE - 24) ? 26 : 4;
    if (x < x_pad) x = x_pad;
    if (x + w > VIEWPORT_SIZE - x_pad) x = VIEWPORT_SIZE - x_pad - w;

    fill_rect(ctx, x, y, w, h, bg);
    draw_rect_outline(ctx, x, y, w, h, border);
    draw_text(ctx, x + 4, y + 3, txt, fg, 1);
}

static void draw_top_centered_chip(const strip_ctx_t *ctx, const char *txt,
                                   uint16_t bg, uint16_t border, uint16_t fg)
{
    int w = text_width(txt, 1) + 8;
    int tx = (VIEWPORT_SIZE - w) / 2;
    draw_chip(ctx, tx, VIEWPORT_Y0 + 6, txt, bg, border, fg);
}

hud_menu_hit_t hud_menu_hit_test(int16_t x, int16_t y)
{
    if (x < MENU_X0 || x > MENU_X1 || y < MENU_Y0 || y > MENU_Y1) {
        return HUD_MENU_HIT_OUTSIDE;
    }
    if (y < MENU_ROW_Y0) {
        return HUD_MENU_HIT_OUTSIDE;
    }
    int row = (y - MENU_ROW_Y0) / MENU_ROW_H;
    if (row >= 0 && row <= 2) {
        return (hud_menu_hit_t)row;
    }
    return HUD_MENU_HIT_OUTSIDE;
}

void hud_render_strip(const thermal_dsp_out_t *dsp,
                      const hud_state_t *hud,
                      uint16_t *strip_buf,
                      int strip_y0,
                      int strip_h)
{
    strip_ctx_t ctx = {
        .buf = strip_buf,
        .y0 = strip_y0,
        .y1 = strip_y0 + strip_h,
    };

    const bool night = (dsp->view == THERMAL_VIEW_NIGHT);
    const bool draft = (dsp->view == THERMAL_VIEW_DRAFT);

    // Night-vision adaptive UI palette (pure black + muted red in Night mode!)
    const uint16_t c_bar_bg   = night ? rgb565_be(0, 0, 0)       : rgb565_be(9, 11, 15);
    const uint16_t c_hairline = night ? rgb565_be(56, 8, 6)      : rgb565_be(36, 42, 54);
    const uint16_t c_text     = night ? rgb565_be(185, 34, 18)   : rgb565_be(232, 237, 245);
    const uint16_t c_muted    = night ? rgb565_be(110, 20, 12)   : rgb565_be(128, 138, 154);
    const uint16_t c_accent   = night ? rgb565_be(235, 62, 16)
                              : draft ? rgb565_be(34, 211, 238)
                                      : rgb565_be(248, 178, 56);
    const uint16_t c_shadow   = rgb565_be(0, 0, 0);
    const uint16_t c_chip_bg  = night ? rgb565_be(14, 2, 2)      : rgb565_be(12, 15, 20);
    const uint16_t c_chip_bd  = night ? rgb565_be(84, 14, 10)    : rgb565_be(52, 62, 78);

    // -----------------------------------------------------------------------
    // 1. THERMAL VIEWPORT (left 240x240: x = 0..239, y = 0..239)
    // -----------------------------------------------------------------------
    thermal_dsp_render_strip(dsp, strip_buf, strip_y0, strip_h);

    char tbuf[24];
    const char u_ch = hud->use_fahrenheit ? 'F' : 'C';
    const int cx = VIEWPORT_SIZE / 2;
    const int cy = VIEWPORT_Y0 + VIEWPORT_SIZE / 2;

    if (dsp->view == THERMAL_VIEW_DRAFT) {
        // Fixed center crosshair — steady aim at window seams / cold leaks (no jumping)
        draw_crosshair(&ctx, cx, cy, 7, 2, rgb565_be(0, 240, 255), c_shadow);

        // Top-centered chip: center temp + signed delta vs room median
        float dt = to_disp_delta(dsp->center_c - dsp->tref_c, hud->use_fahrenheit);
        snprintf(tbuf, sizeof(tbuf), "%.1f%c  DT %+.1f",
                 to_disp_temp(dsp->center_c, hud->use_fahrenheit), u_ch, dt);
        draw_top_centered_chip(&ctx, tbuf, c_chip_bg, c_accent, c_text);
    } else if (dsp->view == THERMAL_VIEW_NIGHT) {
        // Fixed subtle dim-red center crosshair + center readout
        draw_crosshair(&ctx, cx, cy, 6, 2, rgb565_be(200, 40, 14), c_shadow);
        snprintf(tbuf, sizeof(tbuf), "%.1f%c",
                 to_disp_temp(dsp->center_c, hud->use_fahrenheit), u_ch);
        draw_top_centered_chip(&ctx, tbuf, c_chip_bg, c_chip_bd, c_text);

        // Pre-AGC DoG warm-speck beacon for distant 1-2 px park cats
        if (dsp->beacon_active) {
            int bx = native_to_screen_x(dsp->beacon_x);
            int by = native_to_screen_y(dsp->beacon_y);
            // Gentle pulse between radius 8 and 10
            int pulse = ((hud->now_ms / 250) & 1) ? 10 : 8;
            draw_target_brackets(&ctx, bx, by, pulse, rgb565_be(255, 76, 16));
            snprintf(tbuf, sizeof(tbuf), "%.1f%c", to_disp_temp(dsp->beacon_c, hud->use_fahrenheit), u_ch);
            int bw = text_width(tbuf, 1);
            int lx = (bx + 11 + bw <= VIEWPORT_SIZE - 6) ? (bx + 11) : (bx - 11 - bw);
            int ly = by - 3;
            if (ly < 22) ly = 22;
            if (ly > VIEWPORT_SIZE - 22) ly = VIEWPORT_SIZE - 22;
            if (lx < 16) lx = 16;
            if (lx + bw > VIEWPORT_SIZE - 6) lx = VIEWPORT_SIZE - 6 - bw;
            draw_text_shadow(&ctx, lx, ly, tbuf, rgb565_be(235, 62, 16), c_shadow, 1);
        }
    } else {
        // INSPECT view: fixed center crosshair + steady center & scene MAX readout
        draw_crosshair(&ctx, cx, cy, 7, 2, rgb565_be(255, 232, 120), c_shadow);
        snprintf(tbuf, sizeof(tbuf), "%.1f%c  HI %.1f",
                 to_disp_temp(dsp->center_c, hud->use_fahrenheit), u_ch,
                 to_disp_temp(dsp->raw_max_c, hud->use_fahrenheit));
        draw_top_centered_chip(&ctx, tbuf, c_chip_bg, c_chip_bd, c_text);
    }

    // Transient toast (brightness drag, NUC progress, lock, freeze)
    if (hud->toast_text && hud->toast_text[0] && !hud->menu_open) {
        int tw = text_width(hud->toast_text, 1);
        int w = (tw + 16 > 92) ? (tw + 16) : 92;
        int h = (hud->toast_bar_pct >= 0) ? 22 : 16;
        int tx = (VIEWPORT_SIZE - w) / 2;
        int ty = VIEWPORT_SIZE - h - 8;
        fill_rect(&ctx, tx, ty, w, h, c_chip_bg);
        draw_rect_outline(&ctx, tx, ty, w, h, c_accent);
        draw_text(&ctx, tx + (w - tw) / 2, ty + 4, hud->toast_text, c_text, 1);
        if (hud->toast_bar_pct >= 0) {
            int bw = w - 16;
            int filled = (hud->toast_bar_pct * bw) / 100;
            if (filled > bw) filled = bw;
            fill_rect(&ctx, tx + 8, ty + 15, bw, 3, c_hairline);
            if (filled > 0) {
                fill_rect(&ctx, tx + 8, ty + 15, filled, 3, c_accent);
            }
        }
    }

    // -----------------------------------------------------------------------
    // 2. RIGHT TELEMETRY & SCALE SIDEBAR (x = 240..279, y = 0..239)
    //    Inset vertically to y = 26..210 and slightly left-biased (x = 242..274)
    //    to stay 100% clear of the 1.69" panel's ~40px rounded black corners.
    //    Tap anywhere in sidebar to lock/unlock temperature range.
    // -----------------------------------------------------------------------
    fill_rect(&ctx, SIDEBAR_X0, ctx.y0, SIDEBAR_W, strip_h, c_bar_bg);
    fill_rect(&ctx, SIDEBAR_X0, ctx.y0, 1, strip_h, c_hairline);

    const int sb_safe_x0 = SIDEBAR_X0 + 2; // x = 242
    const int sb_safe_w  = 32;             // x = 242..273 (leaves 6px clear of curved right bezel)

    // Top telemetry block (y = 26..78)
    if (ctx.y0 < 80 && ctx.y1 > 24) {
        const char *mode_tag = (dsp->view == THERMAL_VIEW_DRAFT) ? "DRFT"
                             : (dsp->view == THERMAL_VIEW_NIGHT) ? "NGHT"
                                                                 : "INSP";
        // Subtle 4x4 mode accent dot + 4-char uppercase tag (x = 243..272, y = 26..33)
        fill_rect(&ctx, SIDEBAR_X0 + 3, 27, 4, 4, c_accent);
        draw_text(&ctx, SIDEBAR_X0 + 9, 26, mode_tag, c_text, 1);

        // Battery % + slim horizontal battery gauge
        char bbuf[16];
        int bpct = hud->battery_pct;
        if (bpct < 0) bpct = 0;
        if (bpct > 100) bpct = 100;
        snprintf(bbuf, sizeof(bbuf), "%d%%", bpct);
        int bw = text_width(bbuf, 1);
        uint16_t bat_col = (bpct <= 15) ? rgb565_be(220, 48, 36) : c_muted;
        draw_text(&ctx, sb_safe_x0 + (sb_safe_w - bw) / 2, 37, bbuf,
                  (bpct <= 15) ? bat_col : c_text, 1);

        int bx = sb_safe_x0 + 3;
        draw_rect_outline(&ctx, bx, 47, 24, 6, bat_col);
        fill_rect(&ctx, bx + 24, 49, 2, 2, bat_col);
        int fill_w = (bpct * 20 + 50) / 100;
        if (fill_w > 20) fill_w = 20;
        if (fill_w > 0) {
            fill_rect(&ctx, bx + 2, 49, fill_w, 2,
                      (bpct <= 15) ? bat_col : c_text);
        }

        // Live FPS
        char fbuf[16];
        int fps_i = (int)(hud->fps + 0.5f);
        if (fps_i < 0) fps_i = 0;
        if (fps_i > 99) fps_i = 99;
        snprintf(fbuf, sizeof(fbuf), "%dHZ", fps_i);
        int fw = text_width(fbuf, 1);
        draw_text(&ctx, sb_safe_x0 + (sb_safe_w - fw) / 2, 57, fbuf, c_muted, 1);

        // Active status badge (FRZ / LCK / SEN / NUC)
        const char *badge = NULL;
        uint16_t badge_col = c_accent;
        if (hud->frozen) {
            badge = "FRZ";
        } else if (dsp->range_locked) {
            badge = "LCK";
        } else if (dsp->mog_calibrated) {
            badge = "SEN";
        } else if (dsp->nuc_active) {
            badge = "NUC";
            badge_col = c_muted;
        }
        if (badge) {
            int gw_b = text_width(badge, 1);
            draw_text(&ctx, sb_safe_x0 + (sb_safe_w - gw_b) / 2, 67, badge, badge_col, 1);
        }

        // Hairline horizontal separator above scale bar
        fill_rect(&ctx, sb_safe_x0 + 2, 77, sb_safe_w - 4, 1, c_hairline);
    }

    // Vertical scale bar block (y = 82..211, clear of bottom-right rounded corner)
    if (ctx.y1 > 80 && ctx.y0 < 214) {
        char max_s[12], min_s[12];
        snprintf(max_s, sizeof(max_s), "%.1f", to_disp_temp(dsp->disp_max_c, hud->use_fahrenheit));
        snprintf(min_s, sizeof(min_s), "%.1f", to_disp_temp(dsp->disp_min_c, hud->use_fahrenheit));

        int max_w = text_width(max_s, 1);
        draw_text(&ctx, sb_safe_x0 + (sb_safe_w - max_w) / 2, 82, max_s, c_text, 1);

        // Vertical gradient bar (x = 251..264, y = 93..197; hot at top, cold at bottom)
        const int gx0 = sb_safe_x0 + 9;
        const int gw  = 14;
        const int gy0 = 93;
        const int gh  = 104;

        draw_rect_outline(&ctx, gx0 - 1, gy0 - 1, gw + 2, gh + 2,
                          dsp->range_locked ? c_accent : c_hairline);

        int y_lo = (gy0 > ctx.y0) ? gy0 : ctx.y0;
        int y_hi = (gy0 + gh < ctx.y1) ? (gy0 + gh) : ctx.y1;
        for (int y = y_lo; y < y_hi; y++) {
            int lut_idx;
            if (dsp->tone_cdf != NULL) {
                float t_frac = 1.0f - (float)(y - gy0) / (float)(gh - 1);
                float u = t_frac * (float)THERMAL_PHE_BINS;
                if (u < 0.0f) u = 0.0f;
                if (u > (float)THERMAL_PHE_BINS) u = (float)THERMAL_PHE_BINS;
                int idx = (int)u;
                if (idx >= THERMAL_PHE_BINS) idx = THERMAL_PHE_BINS - 1;
                float frac = u - (float)idx;
                float cdf_val = dsp->tone_cdf[idx] * (1.0f - frac) + dsp->tone_cdf[idx + 1] * frac;
                lut_idx = (int)(cdf_val * 255.0f + 0.5f);
                if (lut_idx < 0) lut_idx = 0;
                if (lut_idx > 255) lut_idx = 255;
            } else {
                lut_idx = 255 - ((y - gy0) * 255) / (gh - 1);
            }
            uint16_t col = dsp->palette_lut[lut_idx];
            uint16_t *row = ctx.buf + (y - ctx.y0) * BOARD_LCD_WIDTH;
            for (int i = 0; i < gw; i++) {
                row[gx0 + i] = col;
            }
        }

        int min_w = text_width(min_s, 1);
        draw_text(&ctx, sb_safe_x0 + (sb_safe_w - min_w) / 2, 203, min_s, c_text, 1);
    }

    // -----------------------------------------------------------------------
    // 4. LONG-PRESS MINIMAL MENU OVERLAY (clean hairline rows, zero bloat)
    // -----------------------------------------------------------------------
    if (hud->menu_open && ctx.y1 > MENU_Y0 && ctx.y0 < MENU_Y1) {
        const uint16_t m_bg  = night ? rgb565_be(8, 1, 1)   : rgb565_be(14, 17, 23);
        const uint16_t m_bd  = night ? rgb565_be(90, 14, 10): rgb565_be(62, 74, 92);
        const uint16_t m_div = night ? rgb565_be(42, 6, 4)  : rgb565_be(34, 40, 52);

        fill_rect(&ctx, MENU_X0, MENU_Y0, MENU_X1 - MENU_X0, MENU_Y1 - MENU_Y0, m_bg);
        draw_rect_outline(&ctx, MENU_X0, MENU_Y0, MENU_X1 - MENU_X0, MENU_Y1 - MENU_Y0, m_bd);

        draw_text(&ctx, MENU_X0 + 12, MENU_Y0 + 10, "SETTINGS", c_muted, 1);
        draw_text(&ctx, MENU_X1 - 36, MENU_Y0 + 10, "TAP", c_muted, 1);
        fill_rect(&ctx, MENU_X0 + 1, MENU_ROW_Y0 - 2, (MENU_X1 - MENU_X0) - 2, 1, m_div);

        const char *labels[3] = {
            "TEMP UNIT",
            "FLAT-FIELD NUC",
            "BOOT STOCK FW",
        };
        const char *vals[3] = {
            hud->use_fahrenheit ? "DEG F" : "DEG C",
            dsp->nuc_active ? "CLEAR" : "CAPTURE",
            hud->stock_confirm ? "CONFIRM?" : "REBOOT",
        };

        for (int i = 0; i < 3; i++) {
            int ry = MENU_ROW_Y0 + i * MENU_ROW_H;
            if (i > 0) {
                fill_rect(&ctx, MENU_X0 + 10, ry, (MENU_X1 - MENU_X0) - 20, 1, m_div);
            }
            draw_text(&ctx, MENU_X0 + 12, ry + 15, labels[i], c_text, 1);
            int vw = text_width(vals[i], 1);
            uint16_t val_col = (i == 2) ? (hud->stock_confirm ? c_accent : c_muted) : c_accent;
            draw_text(&ctx, MENU_X1 - 12 - vw, ry + 15, vals[i], val_col, 1);
        }
    }
}

void hud_render_message_screen(const char *title, const char *subtitle, bool night_red)
{
    uint16_t bg = rgb565_be(0, 0, 0);
    uint16_t fg = night_red ? rgb565_be(180, 32, 16) : rgb565_be(210, 218, 228);
    uint16_t sub = night_red ? rgb565_be(100, 18, 10) : rgb565_be(110, 122, 138);

    for (int s = 0; s < LCD_NUM_STRIPS; s++) {
        uint16_t *buf = st7789_acquire_strip(s);
        if (!buf) break;
        strip_ctx_t ctx = {
            .buf = buf,
            .y0 = s * LCD_STRIP_HEIGHT,
            .y1 = (s + 1) * LCD_STRIP_HEIGHT,
        };
        fill_rect(&ctx, 0, ctx.y0, BOARD_LCD_WIDTH, LCD_STRIP_HEIGHT, bg);
        if (title) {
            int tw = text_width(title, 2);
            draw_text(&ctx, (BOARD_LCD_WIDTH - tw) / 2, 98, title, fg, 2);
        }
        if (subtitle) {
            int sw = text_width(subtitle, 1);
            draw_text(&ctx, (BOARD_LCD_WIDTH - sw) / 2, 126, subtitle, sub, 1);
        }
        if (st7789_flush_strip(s, buf) != ESP_OK) break;
    }
    st7789_wait_done();
}
