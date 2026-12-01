#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "board_config.h"
#include "hud_render.h"
#include "st7789_dma.h"
#include "thermal_dsp.h"

// ---------------------------------------------------------------------------
// Minimal host DMA display stubs so hud_render.c links unmodified on desktop
// ---------------------------------------------------------------------------
static uint16_t s_stub_strip[BOARD_LCD_WIDTH * LCD_STRIP_HEIGHT];
static int s_stub_bl = 50;

uint16_t *st7789_acquire_strip(int strip_idx)
{
    (void)strip_idx;
    return s_stub_strip;
}

esp_err_t st7789_flush_strip(int strip_idx, uint16_t *buf)
{
    (void)strip_idx;
    (void)buf;
    return ESP_OK;
}

bool st7789_wait_done(void)
{
    return true;
}

void st7789_set_backlight(int percent)
{
    s_stub_bl = percent;
}

int st7789_get_backlight(void)
{
    return s_stub_bl;
}

// ---------------------------------------------------------------------------
// Deterministic PRNG (xorshift64* + Box-Muller Gaussian)
// ---------------------------------------------------------------------------
static uint64_t s_rng_state = 0x9E3779B97F4A7C15ULL;

static void rng_seed(uint64_t seed)
{
    s_rng_state = seed ? seed : 0x9E3779B97F4A7C15ULL;
}

static double rng_uniform(void)
{
    uint64_t x = s_rng_state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    s_rng_state = x;
    uint64_t r = x * 0x2545F4914F6CDD1DULL;
    return ((double)(r >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}

static float rng_gauss(float sigma)
{
    double u1 = rng_uniform();
    double u2 = rng_uniform();
    if (u1 < 1e-12) u1 = 1e-12;
    double z = sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
    return (float)(z * (double)sigma);
}

// ---------------------------------------------------------------------------
// Assertion helper
// ---------------------------------------------------------------------------
static int s_failures = 0;

#define CHECK(cond, fmt, ...)                                                      \
    do {                                                                           \
        if (!(cond)) {                                                             \
            fprintf(stderr, "  [FAIL] %s:%d: " fmt "\n", __FILE__, __LINE__,       \
                    ##__VA_ARGS__);                                                \
            s_failures++;                                                          \
        }                                                                          \
    } while (0)

static void make_frame(htpa_frame_t *f, uint32_t seq, float fill_c)
{
    memset(f, 0, sizeof(*f));
    f->ta_c = 25.0f;
    f->vdd_raw = 3300;
    f->frame_seq = seq;
    f->frame_dt_ms = 74;
    for (int i = 0; i < HTPA_PIXELS; i++) {
        f->temp_c[i] = fill_c;
    }
}

static void fill_box(float *grid, int x0, int y0, int w, int h, float val)
{
    for (int y = y0; y < y0 + h; y++) {
        for (int x = x0; x < x0 + w; x++) {
            if (x >= 0 && x < HTPA_WIDTH && y >= 0 && y < HTPA_HEIGHT) {
                grid[y * HTPA_WIDTH + x] = val;
            }
        }
    }
}

static float box_mean(const float *grid, int x0, int y0, int w, int h)
{
    double sum = 0.0;
    int cnt = 0;
    for (int y = y0; y < y0 + h; y++) {
        for (int x = x0; x < x0 + w; x++) {
            sum += (double)grid[y * HTPA_WIDTH + x];
            cnt++;
        }
    }
    return (cnt > 0) ? (float)(sum / (double)cnt) : 0.0f;
}

static float box_max(const float *grid, int x0, int y0, int w, int h)
{
    float m = -1e30f;
    for (int y = y0; y < y0 + h; y++) {
        for (int x = x0; x < x0 + w; x++) {
            float v = grid[y * HTPA_WIDTH + x];
            if (v > m) m = v;
        }
    }
    return m;
}

// ---------------------------------------------------------------------------
// Test 1: Solar Crossover & Outlier Separation (Moving Local + Stationary MoG)
// ---------------------------------------------------------------------------
static void build_solar_crossover_scene(htpa_frame_t *f, uint32_t seq, bool with_human)
{
    make_frame(f, seq, 22.5f);                     // 22.5 C grass background
    fill_box(f->temp_c, 0, 0, 32, 6, 4.0f);        // 4.0 C cold sky (192 px)
    fill_box(f->temp_c, 2, 8, 14, 10, 33.6f);      // 33.6 C sunlit foliage canopy (140 px)
    fill_box(f->temp_c, 28, 27, 2, 2, 55.0f);      // 55.0 C sun-baked rock outlier (4 px)
    if (with_human) {
        fill_box(f->temp_c, 21, 14, 4, 4, 34.0f);  // 34.0 C human torso (16 px)
        fill_box(f->temp_c, 22, 12, 2, 2, 35.3f);  // 35.3 C human head (4 px -> 20 px total)
    }
}

static void test_solar_crossover_and_outlier(void)
{
    printf("[Test 1] Solar Crossover & Outlier Separation...\n");

    const float naive_min = 4.0f;
    const float naive_max = 55.0f;
    const float naive_canopy = (33.6f - naive_min) / (naive_max - naive_min);
    const float naive_head   = (35.3f - naive_min) / (naive_max - naive_min);
    const float naive_sep_255 = (naive_head - naive_canopy) * 255.0f;

    // 1A. Single-frame Moving-Local salience spotlight
    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_NIGHT);
    thermal_dsp_set_temporal_iir_enabled(false);
    thermal_dsp_set_salience_mode(THERMAL_SALIENCE_MOVING_LOCAL);

    htpa_frame_t f;
    thermal_dsp_out_t out;
    build_solar_crossover_scene(&f, 1, true);
    thermal_dsp_process(&f, &out);

    float mov_canopy = box_mean(out.saliency_32, 2, 8, 14, 10);
    float mov_head   = box_mean(out.saliency_32, 22, 12, 2, 2);
    float mov_rock   = box_max(out.saliency_32, 28, 27, 2, 2);
    float mov_sep_255 = (mov_head - mov_canopy) * 255.0f;
    float mov_ratio   = mov_sep_255 / naive_sep_255;

    printf("  Naive linear head-canopy sep : %.2f levels\n", naive_sep_255);
    printf("  Moving-local head-canopy sep : %.2f levels (%.2fx naive), rock=%.3f\n",
           mov_sep_255, mov_ratio, mov_rock);

    CHECK(mov_sep_255 >= 2.5f * naive_sep_255,
          "Expected moving_local separation >= 2.5x naive (got %.2fx)", mov_ratio);
    CHECK(mov_rock > mov_head,
          "Expected 55C rock outlier (%.3f) to remain brighter than 35.3C head (%.3f)",
          mov_rock, mov_head);

    // 1B. Stationary MoG calibration (35 empty frames + human enters on frame 36)
    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_NIGHT);
    thermal_dsp_set_temporal_iir_enabled(false);
    thermal_dsp_set_salience_mode(THERMAL_SALIENCE_STATIONARY_MOG);

    for (uint32_t seq = 1; seq <= 35; seq++) {
        build_solar_crossover_scene(&f, seq, false);
        thermal_dsp_process(&f, &out);
    }
    build_solar_crossover_scene(&f, 36, true);
    thermal_dsp_process(&f, &out);

    float mog_canopy = box_mean(out.saliency_32, 2, 8, 14, 10);
    float mog_torso  = box_mean(out.saliency_32, 21, 14, 4, 4);
    float mog_head   = box_mean(out.saliency_32, 22, 12, 2, 2);
    float mog_human  = (16.0f * mog_torso + 4.0f * mog_head) / 20.0f;
    float mog_max_h  = fmaxf(box_max(out.saliency_32, 21, 14, 4, 4),
                             box_max(out.saliency_32, 22, 12, 2, 2));
    float mog_sep_255 = (mog_human - mog_canopy) * 255.0f;

    printf("  Stationary MoG f36 sep       : %.2f levels (human=%.3f, canopy=%.3f, head=%.3f, torso=%.3f, max=%.3f)\n",
           mog_sep_255, mog_human, mog_canopy, mog_head, mog_torso, mog_max_h);

    CHECK(mog_sep_255 >= 50.0f,
          "Expected stationary_mog human-canopy sep >= 50.0 levels (got %.2f)", mog_sep_255);
    CHECK(mog_max_h < 1.0f,
          "Expected monotonic non-clipping human max < 1.0 (got %.4f)", mog_max_h);
    CHECK(mog_head > mog_torso,
          "Expected head (%.4f) > torso (%.4f) anatomical detail preserved", mog_head, mog_torso);
}

// ---------------------------------------------------------------------------
// Test 2: Empty-Room Anti-Boiling Guard
// ---------------------------------------------------------------------------
static float array_std_255(const float *a, int n)
{
    double sum = 0.0;
    for (int i = 0; i < n; i++) sum += (double)a[i] * 255.0;
    double mean = sum / (double)n;
    double var = 0.0;
    for (int i = 0; i < n; i++) {
        double d = (double)a[i] * 255.0 - mean;
        var += d * d;
    }
    return (float)sqrt(var / (double)n);
}

static void test_empty_room_anti_boiling(void)
{
    printf("[Test 2] Empty-Room Anti-Boiling Guard...\n");

    for (int iir_mode = 0; iir_mode <= 1; iir_mode++) {
        rng_seed(20260401ULL + (uint64_t)iir_mode);
        thermal_dsp_init();
        thermal_dsp_set_view(THERMAL_VIEW_INSPECT);
        thermal_dsp_set_temporal_iir_enabled(iir_mode != 0);

        htpa_frame_t f;
        thermal_dsp_out_t out;
        float max_std = 0.0f;

        for (uint32_t seq = 1; seq <= 20; seq++) {
            make_frame(&f, seq, 24.0f);
            for (int i = 0; i < HTPA_PIXELS; i++) {
                f.temp_c[i] += rng_gauss(0.12f);
            }
            thermal_dsp_process(&f, &out);
            float std_255 = array_std_255(out.saliency_32, HTPA_PIXELS);
            if (std_255 > max_std) max_std = std_255;
        }

        printf("  Uniform 24C wall (IIR=%s) max spatial std : %.2f / 255 levels (limit <= 12.0)\n",
               iir_mode ? "ON " : "OFF", max_std);
        CHECK(max_std <= 12.0f,
              "Empty-room boiling noise std %.2f exceeded 12.0 levels (IIR=%d)", max_std, iir_mode);
    }
}

// ---------------------------------------------------------------------------
// Test 3: Bimodal Swaying Foliage & K=3 Non-Eviction Regression
// ---------------------------------------------------------------------------
static void test_bimodal_swaying_foliage(void)
{
    printf("[Test 3] Bimodal Swaying Foliage (K=3 MoG + Non-Eviction)...\n");

    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_NIGHT);
    thermal_dsp_set_temporal_iir_enabled(false);
    thermal_dsp_set_salience_mode(THERMAL_SALIENCE_STATIONARY_MOG);

    static const float pattern[5] = { 23.0f, 23.0f, 33.8f, 23.0f, 33.8f };
    htpa_frame_t f;
    thermal_dsp_out_t out;

    for (uint32_t seq = 1; seq <= 60; seq++) {
        make_frame(&f, seq, 23.0f);
        fill_box(f.temp_c, 12, 12, 4, 4, pattern[(seq - 1) % 5]);
        thermal_dsp_process(&f, &out);
    }

    // Frame 61: 23.0 C shade/grass
    make_frame(&f, 61, 23.0f);
    fill_box(f.temp_c, 12, 12, 4, 4, 23.0f);
    thermal_dsp_process(&f, &out);
    float a61 = box_mean(out.anomaly_32, 12, 12, 4, 4);

    // Frame 62: 33.8 C sunlit leaf returns
    make_frame(&f, 62, 23.0f);
    fill_box(f.temp_c, 12, 12, 4, 4, 33.8f);
    thermal_dsp_process(&f, &out);
    float a62 = box_mean(out.anomaly_32, 12, 12, 4, 4);

    // Frame 63: 35.4 C warm mammal steps behind swaying branch
    make_frame(&f, 63, 23.0f);
    fill_box(f.temp_c, 12, 12, 4, 4, 35.4f);
    thermal_dsp_process(&f, &out);
    float a63 = box_mean(out.anomaly_32, 12, 12, 4, 4);

    // Frame 64 (K=3 non-eviction regression): 33.8 C leaf swings back after passerby!
    make_frame(&f, 64, 23.0f);
    fill_box(f.temp_c, 12, 12, 4, 4, 33.8f);
    thermal_dsp_process(&f, &out);
    float a64 = box_mean(out.anomaly_32, 12, 12, 4, 4);

    printf("  Anomaly f61(23.0C)=%.4f, f62(33.8C)=%.4f, f63(35.4C target)=%.4f, f64(33.8C leaf return)=%.4f\n",
           a61, a62, a63, a64);

    CHECK(a61 < 0.05f, "Expected f61 grass anomaly < 0.05 (got %.4f)", a61);
    CHECK(a62 < 0.05f, "Expected f62 sunlit leaf anomaly < 0.05 (got %.4f)", a62);
    CHECK(a63 > 0.65f, "Expected f63 warm target anomaly > 0.65 (got %.4f)", a63);
    CHECK(a64 < 0.05f, "Expected f64 post-passerby leaf return anomaly < 0.05 (got %.4f)", a64);
}

// ---------------------------------------------------------------------------
// Test 4: Lingering Target Persistence & Zero Ghost-Hole Departure
// ---------------------------------------------------------------------------
static void test_lingering_and_zero_ghost_hole(void)
{
    printf("[Test 4] Lingering Target Persistence & Zero Ghost-Hole...\n");

    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_NIGHT);
    thermal_dsp_set_temporal_iir_enabled(false);
    thermal_dsp_set_salience_mode(THERMAL_SALIENCE_STATIONARY_MOG);

    htpa_frame_t f;
    thermal_dsp_out_t out;
    uint32_t seq = 1;

    // 35 frames uniform 23.0 C calibration
    for (int i = 0; i < 35; i++, seq++) {
        make_frame(&f, seq, 23.0f);
        thermal_dsp_process(&f, &out);
    }

    // Stationary 35.0 C 3x5 human stands still for 120 frames (~9s @ 13.5 Hz)
    float a_hold_60 = 0.0f;
    float a_hold_120 = 0.0f;
    for (int k = 1; k <= 120; k++, seq++) {
        make_frame(&f, seq, 23.0f);
        fill_box(f.temp_c, 14, 13, 3, 5, 35.0f);
        thermal_dsp_process(&f, &out);
        if (k == 60)  a_hold_60  = box_mean(out.anomaly_32, 14, 13, 3, 5);
        if (k == 120) a_hold_120 = box_mean(out.anomaly_32, 14, 13, 3, 5);
    }

    // Revert immediately to 23.0 C background
    make_frame(&f, seq++, 23.0f);
    thermal_dsp_process(&f, &out);
    float a_revert = box_mean(out.anomaly_32, 14, 13, 3, 5);

    printf("  Anomaly @+60f=%.4f, @+120f=%.4f, 1st revert frame=%.4f\n",
           a_hold_60, a_hold_120, a_revert);

    CHECK(a_hold_60 > 0.50f,  "Expected lingering target @60f > 0.50 (got %.4f)", a_hold_60);
    CHECK(a_hold_120 > 0.50f, "Expected lingering target @120f > 0.50 (got %.4f)", a_hold_120);
    CHECK(a_revert < 0.05f,   "Expected zero ghost-hole on departure (< 0.05, got %.4f)", a_revert);
}

// ---------------------------------------------------------------------------
// Test 5: Dead-Pixel Sanitization, Flat-Field NUC & Camera-Bump Resilience
// ---------------------------------------------------------------------------
static void test_dead_pixel_nuc_and_bump(void)
{
    printf("[Test 5] Dead-Pixel Sanitization, NUC & Camera-Bump Reset...\n");

    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_NIGHT);
    thermal_dsp_set_temporal_iir_enabled(false);
    thermal_dsp_set_salience_mode(THERMAL_SALIENCE_STATIONARY_MOG);

    // 5A. Flat-Field NUC calibration check
    float nuc_frames[16 * HTPA_PIXELS];
    rng_seed(9001ULL);
    for (int m = 0; m < 16; m++) {
        for (int y = 0; y < HTPA_HEIGHT; y++) {
            for (int x = 0; x < HTPA_WIDTH; x++) {
                float fpn = ((y % 4 == 0) ? 0.45f : -0.15f) + (((x + y) & 1) ? 0.25f : -0.25f);
                nuc_frames[m * HTPA_PIXELS + y * HTPA_WIDTH + x] =
                    25.0f + fpn + rng_gauss(0.05f);
            }
        }
    }
    thermal_dsp_calibrate_flat_field(nuc_frames, 16);
    CHECK(thermal_dsp_is_nuc_active(), "Expected NUC active after calibrate_flat_field");

    htpa_frame_t f;
    thermal_dsp_out_t out;
    make_frame(&f, 1, 25.0f);
    for (int y = 0; y < HTPA_HEIGHT; y++) {
        for (int x = 0; x < HTPA_WIDTH; x++) {
            float fpn = ((y % 4 == 0) ? 0.45f : -0.15f) + (((x + y) & 1) ? 0.25f : -0.25f);
            f.temp_c[y * HTPA_WIDTH + x] = 25.0f + fpn;
        }
    }
    // Inject corrupt sensor readings (interior, border, corner)
    f.temp_c[0] = NAN;
    f.temp_c[31] = INFINITY;
    f.temp_c[15 * 32 + 16] = -273.15f;
    f.temp_c[31 * 32 + 0] = -INFINITY;
    f.temp_c[10 * 32 + 10] = 999.0f;

    thermal_dsp_process(&f, &out);

    int bad_floats = 0;
    double sq_err_all = 0.0;
    double sq_err_valid = 0.0;
    int valid_cnt = 0;
    for (int i = 0; i < HTPA_PIXELS; i++) {
        if (!isfinite(out.filtered_c[i]) || !isfinite(out.saliency_32[i]) ||
            !isfinite(out.anomaly_32[i]) ||
            out.saliency_32[i] < 0.0f || out.saliency_32[i] > 1.0f) {
            bad_floats++;
        }
        double d = (double)out.filtered_c[i] - (double)out.median_c;
        sq_err_all += d * d;
        if (i != 0 && i != 31 && i != (15 * 32 + 16) && i != (31 * 32 + 0) && i != (10 * 32 + 10)) {
            sq_err_valid += d * d;
            valid_cnt++;
        }
    }
    float residual_rms_all   = (float)sqrt(sq_err_all / (double)HTPA_PIXELS);
    float residual_rms_valid = (float)sqrt(sq_err_valid / (double)valid_cnt);

    // Render full 280x240 display via strip renderer + HUD renderer
    uint16_t strip[BOARD_LCD_WIDTH * LCD_STRIP_HEIGHT];
    hud_state_t hud = {
        .frozen = false,
        .use_fahrenheit = false,
        .menu_open = false,
        .stock_confirm = false,
        .battery_pct = 84,
        .fps = 13.5f,
        .backlight_pct = 60,
        .now_ms = 1000,
        .toast_text = NULL,
        .toast_bar_pct = -1,
    };
    for (int s = 0; s < LCD_NUM_STRIPS; s++) {
        int y0 = s * LCD_STRIP_HEIGHT;
        thermal_dsp_render_strip(&out, strip, y0, LCD_STRIP_HEIGHT);
        hud_render_strip(&out, &hud, strip, y0, LCD_STRIP_HEIGHT);
    }

    printf("  Sanitized bad floats=%d, post-NUC RMS valid=%.4f C (all w/ 5 dead px=%.4f C, from ~0.36 C FPN)\n",
           bad_floats, residual_rms_valid, residual_rms_all);
    CHECK(bad_floats == 0, "Expected 0 NaN/Inf/out-of-range values (got %d)", bad_floats);
    CHECK(residual_rms_valid < 0.02f, "Expected valid post-NUC RMS < 0.02 C (got %.4f)", residual_rms_valid);
    CHECK(residual_rms_all < 0.04f, "Expected all-pixel post-NUC RMS < 0.04 C (got %.4f)", residual_rms_all);

    // 5B. Calibrate 35 frames, then bump camera (+12 C shift on 60% of pixels)
    thermal_dsp_clear_nuc();
    thermal_dsp_reset_scene_calibration();
    for (uint32_t seq = 2; seq <= 36; seq++) {
        make_frame(&f, seq, 22.0f);
        thermal_dsp_process(&f, &out);
    }
    make_frame(&f, 37, 22.0f);
    for (int i = 0; i < (HTPA_PIXELS * 60) / 100; i++) {
        f.temp_c[i] += 12.0f;
    }
    thermal_dsp_process(&f, &out);

    float max_anom_bump = 0.0f;
    for (int i = 0; i < HTPA_PIXELS; i++) {
        if (out.anomaly_32[i] > max_anom_bump) max_anom_bump = out.anomaly_32[i];
    }
    printf("  Camera bump (60%% +12C): scene_reset_triggered=%d, max_anomaly=%.4f\n",
           out.scene_reset_triggered ? 1 : 0, max_anom_bump);

    CHECK(out.scene_reset_triggered, "Expected scene_reset_triggered == true on 60%% scene shift");
    CHECK(max_anom_bump == 0.0f, "Expected max(anomaly_32) == 0.0 on reset frame (got %.4f)", max_anom_bump);
}

// ---------------------------------------------------------------------------
// Test 6: Hardware Regressions (1-px Speck, Unclipped 85C PCB Short, Auto MoG, Perf)
// ---------------------------------------------------------------------------
static void test_hardware_edge_regressions(void)
{
    printf("[Test 6] Hardware Edge Regressions & Throughput...\n");

    // 6A. 1-pixel +2.0 C distant warm speck in moving_local
    rng_seed(4242ULL);
    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_NIGHT);
    thermal_dsp_set_temporal_iir_enabled(false);
    thermal_dsp_set_salience_mode(THERMAL_SALIENCE_MOVING_LOCAL);

    htpa_frame_t f;
    thermal_dsp_out_t out;
    make_frame(&f, 1, 20.0f);
    for (int i = 0; i < HTPA_PIXELS; i++) f.temp_c[i] += rng_gauss(0.06f);
    f.temp_c[16 * 32 + 16] = 22.1f; // Single-pixel +2.1 C distant mammal
    thermal_dsp_process(&f, &out);

    float speck_anom = out.anomaly_32[16 * 32 + 16];
    printf("  1-px (+2.1C) speck anomaly   : %.3f (scene_salience=%.3f)\n",
           speck_anom, out.scene_salience);
    CHECK(speck_anom > 0.50f, "Expected 1-px +2.1C speck anomaly > 0.50 (got %.3f)", speck_anom);
    CHECK(out.scene_salience > 0.35f, "Expected 1-px speck scene_salience > 0.35 (got %.3f)", out.scene_salience);

    // 6B. 1-pixel 85 C PCB short vs 20-px 35 C IC in Inspect mode (unclipped top end!)
    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_INSPECT);
    thermal_dsp_set_temporal_iir_enabled(false);

    make_frame(&f, 1, 28.0f);
    fill_box(f.temp_c, 6, 10, 5, 4, 35.0f);  // 20-px 35 C regulator/heatsink
    f.temp_c[20 * 32 + 22] = 85.0f;          // 1-px 85 C shorted 0402 capacitor
    thermal_dsp_process(&f, &out);

    float sal_ic    = box_mean(out.saliency_32, 6, 10, 5, 4);
    float sal_short = out.saliency_32[20 * 32 + 22];
    printf("  PCB Inspect 35C IC=%.3f vs 1-px 85C short=%.3f (tone_cdf=%s)\n",
           sal_ic, sal_short, out.tone_cdf ? "present" : "NULL");
    CHECK(sal_short > sal_ic + 0.12f,
          "Expected 1-px 85C short (%.3f) distinctly brighter than 35C IC (%.3f)", sal_short, sal_ic);
    CHECK(out.tone_cdf != NULL, "Expected non-NULL tone_cdf in Inspect view");

    // Verify tone_cdf monotonicity
    for (int k = 0; k < THERMAL_PHE_BINS; k++) {
        CHECK(out.tone_cdf[k + 1] >= out.tone_cdf[k] - 1e-6f,
              "Expected monotonic tone_cdf at knot %d", k);
    }

    // 6C. THERMAL_SALIENCE_AUTO handheld -> stationary sentinel auto-engagement
    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_NIGHT);
    thermal_dsp_set_temporal_iir_enabled(true);
    thermal_dsp_set_salience_mode(THERMAL_SALIENCE_AUTO);

    for (uint32_t seq = 1; seq <= 55; seq++) {
        make_frame(&f, seq, 22.0f);
        for (int i = 0; i < HTPA_PIXELS; i++) f.temp_c[i] += rng_gauss(0.07f);
        thermal_dsp_process(&f, &out);
    }
    printf("  AUTO mode after 55 quiet frames: mog_active=%d, mog_calibrated=%d\n",
           out.mog_active ? 1 : 0, out.mog_calibrated ? 1 : 0);
    CHECK(out.mog_active && out.mog_calibrated,
          "Expected AUTO mode to engage and calibrate stationary K=3 MoG when propped still");

    // 6D. Per-frame micro-benchmark (1000 frames)
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (uint32_t seq = 100; seq < 1100; seq++) {
        f.frame_seq = seq;
        thermal_dsp_process(&f, &out);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double elapsed_ms = ((double)(t1.tv_sec - t0.tv_sec) * 1000.0) +
                        ((double)(t1.tv_nsec - t0.tv_nsec) / 1.0e6);
    printf("  Throughput (1000 frames)     : %.4f ms / frame (%.1f kFPS host)\n",
           elapsed_ms / 1000.0, 1000000.0 / elapsed_ms);
}

int main(void)
{
    printf("=== RT-Thermal 32x32 Salient Contrast & Scene Calibration Test Suite ===\n");
    test_solar_crossover_and_outlier();
    test_empty_room_anti_boiling();
    test_bimodal_swaying_foliage();
    test_lingering_and_zero_ghost_hole();
    test_dead_pixel_nuc_and_bump();
    test_hardware_edge_regressions();

    if (s_failures == 0) {
        printf("=== ALL TESTS PASSED (0 failures) ===\n");
        return 0;
    } else {
        fprintf(stderr, "=== FAILED (%d check(s) failed) ===\n", s_failures);
        return 1;
    }
}
