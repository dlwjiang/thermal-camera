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
// Assertion & geometry helpers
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

static float array_max(const float *a, int n)
{
    float m = -1e30f;
    for (int i = 0; i < n; i++) {
        if (a[i] > m) m = a[i];
    }
    return m;
}

// ---------------------------------------------------------------------------
// Test 1: Narrow-Span 20 / 23 / 25 C Scene (INSPECT contrast + SPOT color pop)
// ---------------------------------------------------------------------------
static void build_park_20_23_25_scene(htpa_frame_t *f, uint32_t seq)
{
    make_frame(f, seq, 23.0f);               // 23.0 C ambient background
    fill_box(f->temp_c, 0, 0, 12, 22, 20.0f); // 20.0 C cool tree canopy (264 px)
    fill_box(f->temp_c, 20, 14, 4, 4, 25.0f); // 25.0 C warm animal (16 px)
}

static void test_narrow_span_inspect_and_spot(void)
{
    printf("[Test 1] Narrow-Span 20 / 23 / 25 C Scene (INSPECT & SPOT)...\n");

    htpa_frame_t f;
    thermal_dsp_out_t out;
    build_park_20_23_25_scene(&f, 1);

    // 1A. INSPECT mode: narrow 5 C span must reach bright upper Inferno (no washed-out mid-orange cap)
    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_INSPECT);
    thermal_dsp_set_temporal_iir_enabled(false);
    thermal_dsp_process(&f, &out);

    float insp_tree   = box_mean(out.saliency_32, 1, 2, 10, 18);
    float insp_bg     = box_mean(out.saliency_32, 14, 2, 6, 8);
    float insp_animal = box_mean(out.saliency_32, 20, 14, 4, 4);
    float insp_sep    = (insp_animal - insp_bg) * 255.0f;

    printf("  INSPECT (20/23/25C): tree=%.3f, bg=%.3f, animal=%.3f (animal-bg sep=%.1f levels)\n",
           insp_tree, insp_bg, insp_animal, insp_sep);

    CHECK(insp_animal >= 0.72f,
          "Expected INSPECT 25C animal >= 0.72 (got %.3f)", insp_animal);
    CHECK(insp_sep >= 50.0f,
          "Expected INSPECT animal-bg separation >= 50 levels (got %.1f)", insp_sep);
    CHECK(insp_bg > insp_tree + 0.20f,
          "Expected INSPECT clear separation between 23C bg (%.3f) and 20C trees (%.3f)",
          insp_bg, insp_tree);

    // 1B. SPOT mode: 20C trees & 23C bg stay pure grayscale (<= 0.68), 25C animal pops orange (>= 0.75)
    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_SPOT);
    thermal_dsp_set_temporal_iir_enabled(false);
    thermal_dsp_process(&f, &out);

    float spot_tree   = box_max(out.saliency_32, 1, 2, 10, 18);
    float spot_bg     = box_max(out.saliency_32, 14, 2, 6, 8);
    float spot_animal = box_mean(out.saliency_32, 20, 14, 4, 4);

    printf("  SPOT    (20/23/25C): tree_max=%.3f, bg_max=%.3f, animal=%.3f (gray<=0.68, orange>=0.73)\n",
           spot_tree, spot_bg, spot_animal);

    CHECK(spot_tree <= 0.68f,
          "Expected SPOT 20C trees purely grayscale <= 0.68 (got %.3f)", spot_tree);
    CHECK(spot_bg <= 0.68f,
          "Expected SPOT 23C bg purely grayscale <= 0.68 (got %.3f)", spot_bg);
    CHECK(spot_animal >= 0.75f,
          "Expected SPOT 25C animal to pop vivid orange >= 0.75 (got %.3f)", spot_animal);
}

// ---------------------------------------------------------------------------
// Test 2: Solar Crossover & Outlier Separation (SPOT & NIGHT)
// ---------------------------------------------------------------------------
static void build_solar_crossover_scene(htpa_frame_t *f, uint32_t seq)
{
    make_frame(f, seq, 22.5f);                 // 22.5 C grass background
    fill_box(f->temp_c, 0, 0, 32, 6, 4.0f);    // 4.0 C cold sky (192 px)
    fill_box(f->temp_c, 2, 8, 14, 10, 33.6f);  // 33.6 C broad sunlit canopy (140 px)
    fill_box(f->temp_c, 28, 27, 2, 2, 55.0f);  // 55.0 C sun-baked rock outlier (4 px)
    fill_box(f->temp_c, 21, 14, 4, 4, 34.0f);  // 34.0 C human torso (16 px)
    fill_box(f->temp_c, 22, 12, 2, 2, 35.3f);  // 35.3 C human head (4 px)
}

static void test_solar_crossover_and_outlier(void)
{
    printf("[Test 2] Solar Crossover & Outlier Separation (SPOT & NIGHT)...\n");

    const float naive_min = 4.0f;
    const float naive_max = 55.0f;
    const float naive_canopy = (33.6f - naive_min) / (naive_max - naive_min);
    const float naive_head   = (35.3f - naive_min) / (naive_max - naive_min);
    const float naive_sep_255 = (naive_head - naive_canopy) * 255.0f;

    htpa_frame_t f;
    thermal_dsp_out_t out;
    build_solar_crossover_scene(&f, 1);

    // 2A. SPOT mode: broad 33.6 C canopy stays grayscale while human pops orange
    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_SPOT);
    thermal_dsp_set_temporal_iir_enabled(false);
    thermal_dsp_process(&f, &out);

    float spot_canopy     = box_mean(out.saliency_32, 4, 10, 10, 6);
    float spot_canopy_max = box_max(out.saliency_32, 2, 8, 14, 10); // entire canopy incl. edges & corners
    float spot_horizon    = box_max(out.saliency_32, 0, 6, 32, 1);  // sky/grass horizon edge
    float spot_head       = box_mean(out.saliency_32, 22, 12, 2, 2);
    float spot_rock       = box_max(out.saliency_32, 28, 27, 2, 2);

    printf("  SPOT  solar crossover : canopy=%.3f (full_max=%.3f), horizon_max=%.3f, head=%.3f, rock=%.3f\n",
           spot_canopy, spot_canopy_max, spot_horizon, spot_head, spot_rock);

    CHECK(spot_canopy <= 0.68f,
          "Expected SPOT broad 33.6C canopy interior <= 0.68 grayscale (got %.3f)", spot_canopy);
    CHECK(spot_canopy_max <= 0.68f,
          "Expected SPOT entire 33.6C canopy (incl. edges/corners) <= 0.68 grayscale (got %.3f)", spot_canopy_max);
    CHECK(spot_horizon <= 0.68f,
          "Expected SPOT sky-grass horizon zero orange halo <= 0.68 (got %.3f)", spot_horizon);
    CHECK(spot_head >= 0.75f,
          "Expected SPOT 35.3C human head >= 0.75 orange pop (got %.3f)", spot_head);
    CHECK(spot_rock > spot_head,
          "Expected 55C rock (%.3f) hotter than 35.3C head (%.3f)", spot_rock, spot_head);

    // 2B. NIGHT mode: >= 2.5x naive linear separation + monotonic non-clipping order
    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_NIGHT);
    thermal_dsp_set_temporal_iir_enabled(false);
    thermal_dsp_process(&f, &out);

    float ng_canopy = box_mean(out.saliency_32, 2, 8, 14, 10);
    float ng_head   = box_mean(out.saliency_32, 22, 12, 2, 2);
    float ng_rock   = box_max(out.saliency_32, 28, 27, 2, 2);
    float ng_sep_255 = (ng_head - ng_canopy) * 255.0f;
    float ng_ratio   = ng_sep_255 / naive_sep_255;

    printf("  NIGHT solar crossover : head-canopy sep=%.2f levels (%.2fx naive), rock=%.3f\n",
           ng_sep_255, ng_ratio, ng_rock);

    CHECK(ng_sep_255 >= 2.5f * naive_sep_255,
          "Expected NIGHT separation >= 2.5x naive (got %.2fx)", ng_ratio);
    CHECK(ng_rock > ng_head,
          "Expected 55C rock (%.3f) > 35.3C head (%.3f)", ng_rock, ng_head);
}

// ---------------------------------------------------------------------------
// Test 3: Empty-Room Anti-Boiling Guard (INSPECT & SPOT, IIR OFF & ON)
// ---------------------------------------------------------------------------
static void test_empty_room_anti_boiling(void)
{
    printf("[Test 3] Empty-Room Anti-Boiling Guard (INSPECT & SPOT)...\n");

    const thermal_view_t views[2] = { THERMAL_VIEW_INSPECT, THERMAL_VIEW_SPOT };
    const char *vnames[2] = { "INSP", "SPOT" };

    for (int v = 0; v < 2; v++) {
        for (int iir_mode = 0; iir_mode <= 1; iir_mode++) {
            rng_seed(20260401ULL + (uint64_t)(v * 10 + iir_mode));
            thermal_dsp_init();
            thermal_dsp_set_view(views[v]);
            thermal_dsp_set_temporal_iir_enabled(iir_mode != 0);

            htpa_frame_t f;
            thermal_dsp_out_t out;
            float max_std = 0.0f;
            float max_val = 0.0f;

            for (uint32_t seq = 1; seq <= 20; seq++) {
                make_frame(&f, seq, 24.0f);
                for (int i = 0; i < HTPA_PIXELS; i++) {
                    f.temp_c[i] += rng_gauss(0.12f);
                }
                thermal_dsp_process(&f, &out);
                float std_255 = array_std_255(out.saliency_32, HTPA_PIXELS);
                float mv = array_max(out.saliency_32, HTPA_PIXELS);
                if (std_255 > max_std) max_std = std_255;
                if (mv > max_val) max_val = mv;
            }

            printf("  %s uniform 24C wall (IIR=%s) : max_std=%.2f levels, max_sal=%.3f\n",
                   vnames[v], iir_mode ? "ON " : "OFF", max_std, max_val);
            CHECK(max_std <= 12.0f,
                  "%s empty-room boiling std %.2f exceeded 12.0 (IIR=%d)", vnames[v], max_std, iir_mode);
            if (views[v] == THERMAL_VIEW_SPOT) {
                CHECK(max_val <= 0.68f,
                      "SPOT uniform wall triggered false orange noise (max_sal=%.3f > 0.68)", max_val);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Test 4: Universal Tap-to-Expose (EXP) ROI Isolation
// ---------------------------------------------------------------------------
static void build_hot_distractor_scene(htpa_frame_t *f, uint32_t seq)
{
    make_frame(f, seq, 22.0f);
    // Subject ROI centered at (16, 16): subtle 25.0..29.0 C gradient (left half 25.5 C, right half 28.5 C)
    fill_box(f->temp_c, 11, 11, 5, 10, 25.5f);
    fill_box(f->temp_c, 16, 11, 5, 10, 28.5f);
    // Hot 75.0 C distractor in top-left corner (6x6 = 36 px -> pulls auto AGC max way up!)
    fill_box(f->temp_c, 1, 1, 6, 6, 75.0f);
}

static void test_tap_to_expose_roi(void)
{
    printf("[Test 4] Universal Tap-to-Expose (EXP) ROI Isolation...\n");

    htpa_frame_t f;
    thermal_dsp_out_t out;
    build_hot_distractor_scene(&f, 1);

    // 4A. INSPECT mode: auto vs Tap-to-Expose on the 25.5/28.5 C subject ignoring 75 C pipe
    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_INSPECT);
    thermal_dsp_set_temporal_iir_enabled(false);
    thermal_dsp_process(&f, &out);

    float auto_lo = box_mean(out.saliency_32, 12, 12, 3, 8);
    float auto_hi = box_mean(out.saliency_32, 17, 12, 3, 8);
    float auto_contrast = (auto_hi - auto_lo) * 255.0f;
    float auto_max_c = out.disp_max_c;

    // Double-tap center of subject (16, 16)
    bool locked = thermal_dsp_toggle_expose(16, 16);
    thermal_dsp_remap(&out);

    float exp_lo = box_mean(out.saliency_32, 12, 12, 3, 8);
    float exp_hi = box_mean(out.saliency_32, 17, 12, 3, 8);
    float exp_contrast = (exp_hi - exp_lo) * 255.0f;

    printf("  INSPECT Auto : disp=[%.1f..%.1f C], subject contrast=%.1f levels\n",
           out.raw_min_c, auto_max_c, auto_contrast);
    printf("  INSPECT EXP  : disp=[%.1f..%.1f C], subject contrast=%.1f levels (%.2fx boost)\n",
           out.disp_min_c, out.disp_max_c, exp_contrast,
           exp_contrast / fmaxf(auto_contrast, 1.0f));

    CHECK(locked && out.expose_locked && thermal_dsp_is_expose_locked(),
          "Expected Tap-to-Expose locked after double-tap");
    CHECK(out.disp_max_c < 33.0f,
          "Expected EXP disp_max_c < 33.0 C ignoring 75 C distractor (got %.1f C)", out.disp_max_c);
    CHECK(exp_contrast >= 1.8f * auto_contrast && exp_contrast >= 70.0f,
          "Expected EXP subject contrast boost >= 1.8x and >= 70 levels (got %.1f vs %.1f)",
          exp_contrast, auto_contrast);

    // Second double-tap cleanly releases back to AUTO RANGE
    bool unlocked = thermal_dsp_toggle_expose(16, 16);
    thermal_dsp_remap(&out);
    CHECK(!unlocked && !out.expose_locked && !thermal_dsp_is_range_locked(),
          "Expected second double-tap to unlock EXP and return to AUTO RANGE");

    // 4B. DRAFT mode: Tap-to-Expose anchors T_ref to tapped ROI median
    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_DRAFT);
    thermal_dsp_set_temporal_iir_enabled(false);
    build_hot_distractor_scene(&f, 2);
    thermal_dsp_process(&f, &out);

    bool d_locked = thermal_dsp_toggle_expose(17, 16);
    thermal_dsp_remap(&out);
    printf("  DRAFT   EXP  : tref_c=%.1f C (expected ~27..28.5 C), disp=[%.1f..%.1f C]\n",
           out.tref_c, out.disp_min_c, out.disp_max_c);
    CHECK(d_locked && out.expose_locked && out.has_tref,
          "Expected DRAFT Tap-to-Expose to lock T_ref");
    CHECK(out.tref_c >= 25.0f && out.tref_c <= 29.5f,
          "Expected DRAFT EXP tref_c in [25.0..29.5 C] (got %.2f C)", out.tref_c);
}

// ---------------------------------------------------------------------------
// Test 5: 1-px Speck Beacon, 1-px 85 C PCB Short & Dead-Pixel Sanitization
// ---------------------------------------------------------------------------
static void test_specks_and_dead_pixels(void)
{
    printf("[Test 5] 1-px Speck Beacon, 1-px PCB Short & Dead-Pixel Sanitization...\n");

    htpa_frame_t f;
    thermal_dsp_out_t out;

    // 5A. Night mode: distant 1-px +2.1 C cat speck must trigger beacon cleanly
    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_NIGHT);
    thermal_dsp_set_temporal_iir_enabled(false);

    make_frame(&f, 1, 18.0f);
    f.temp_c[10 * HTPA_WIDTH + 20] = 20.1f; // single pixel +2.1 C above ambient
    thermal_dsp_process(&f, &out);

    printf("  Night 1-px +2.1C speck : beacon=%d @ (%u,%u) %.1fC (SNR=%.2f)\n",
           (int)out.beacon_active, out.beacon_x, out.beacon_y, out.beacon_c, out.beacon_snr);
    CHECK(out.beacon_active && out.beacon_x == 20 && out.beacon_y == 10,
          "Expected NIGHT beacon on 1-px +2.1C speck at (20,10)");

    // 5B. Inspect mode: 1-px 85 C PCB short must NOT be erased by percentile/bilateral filter
    thermal_dsp_init();
    thermal_dsp_set_view(THERMAL_VIEW_INSPECT);
    thermal_dsp_set_temporal_iir_enabled(false);

    make_frame(&f, 2, 26.0f);
    f.temp_c[16 * HTPA_WIDTH + 16] = 85.0f;
    thermal_dsp_process(&f, &out);
    float short_sal = out.saliency_32[16 * HTPA_WIDTH + 16];
    printf("  Inspect 1-px 85C short : sal=%.3f, raw_max=%.1fC @ (%u,%u)\n",
           short_sal, out.raw_max_c, out.raw_max_x, out.raw_max_y);
    CHECK(short_sal >= 0.90f,
          "Expected 1-px 85C PCB short saliency >= 0.90 (got %.3f)", short_sal);
    CHECK(fabsf(out.raw_max_c - 85.0f) < 0.01f && out.raw_max_x == 16 && out.raw_max_y == 16,
          "Expected exact raw_max_c=85.0 at (16,16)");

    // 5C. Dead-pixel NaN / Inf / -273 C sanitization
    make_frame(&f, 3, 24.5f);
    f.temp_c[5 * HTPA_WIDTH + 5]   = NAN;
    f.temp_c[10 * HTPA_WIDTH + 10] = INFINITY;
    f.temp_c[20 * HTPA_WIDTH + 20] = -273.15f;
    thermal_dsp_process(&f, &out);

    CHECK(isfinite(out.filtered_c[5 * HTPA_WIDTH + 5]) &&
          fabsf(out.filtered_c[5 * HTPA_WIDTH + 5] - 24.5f) < 0.1f,
          "Expected NaN dead pixel sanitized to neighbor median 24.5C");
    CHECK(isfinite(out.filtered_c[10 * HTPA_WIDTH + 10]) &&
          fabsf(out.filtered_c[10 * HTPA_WIDTH + 10] - 24.5f) < 0.1f,
          "Expected Inf dead pixel sanitized to neighbor median 24.5C");
    CHECK(fabsf(out.filtered_c[20 * HTPA_WIDTH + 20] - 24.5f) < 0.1f,
          "Expected -273C dead pixel sanitized to neighbor median 24.5C");
}

// ---------------------------------------------------------------------------
// Test 6: 1000-Frame Host Throughput & Full-Pipeline Invariants (All 4 Views)
// ---------------------------------------------------------------------------
static void test_performance_and_invariants(void)
{
    printf("[Test 6] 1000-Frame Host Throughput & 4-View HUD Invariants...\n");

    thermal_dsp_init();
    thermal_dsp_set_temporal_iir_enabled(true);

    htpa_frame_t f;
    thermal_dsp_out_t out;
    rng_seed(777ULL);

    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    bool all_valid = true;
    for (uint32_t seq = 1; seq <= 1000; seq++) {
        if ((seq % 250) == 1) {
            thermal_dsp_set_view((thermal_view_t)(((seq - 1) / 250) % THERMAL_VIEW_COUNT));
        }
        build_solar_crossover_scene(&f, seq);
        f.temp_c[(seq & 31) * HTPA_WIDTH + ((seq * 7) & 31)] += rng_gauss(0.15f);
        thermal_dsp_process(&f, &out);

        if (seq == 125) {
            thermal_dsp_toggle_expose(22, 14);
            thermal_dsp_remap(&out);
        } else if (seq == 130) {
            thermal_dsp_toggle_expose(22, 14);
        }

        for (int i = 0; i < HTPA_PIXELS; i++) {
            float s = out.saliency_32[i];
            if (!isfinite(s) || s < 0.0f || s > 1.0f) {
                all_valid = false;
                break;
            }
        }
        if (!all_valid) break;
    }

    clock_gettime(CLOCK_MONOTONIC, &t1);
    double elapsed_ms = (double)(t1.tv_sec - t0.tv_sec) * 1000.0
                      + (double)(t1.tv_nsec - t0.tv_nsec) / 1e6;
    double per_frame_ms = elapsed_ms / 1000.0;

    // Exercise full 6-strip HUD renderer across all 4 views (with EXP reticle + toast)
    hud_state_t hud = {
        .frozen = false,
        .use_fahrenheit = false,
        .battery_pct = 84,
        .fps = 13.5f,
        .backlight_pct = 65,
        .now_ms = 5000,
        .toast_text = "EXP 24-29C",
        .toast_bar_pct = -1,
    };
    for (int v = 0; v < THERMAL_VIEW_COUNT; v++) {
        thermal_dsp_set_view((thermal_view_t)v);
        thermal_dsp_process(&f, &out);
        thermal_dsp_toggle_expose(16, 16);
        thermal_dsp_remap(&out);
        for (int s = 0; s < LCD_NUM_STRIPS; s++) {
            hud_render_strip(&out, &hud, s_stub_strip, s * LCD_STRIP_HEIGHT, LCD_STRIP_HEIGHT);
        }
    }

    printf("  1000 frames processed in %.2f ms (%.4f ms/frame, %.0f host FPS)\n",
           elapsed_ms, per_frame_ms, 1000.0 / per_frame_ms);

    CHECK(all_valid, "Expected all 1000 frames strictly finite and in [0, 1]");
    CHECK(per_frame_ms < 0.5, "Expected host DSP < 0.5 ms/frame (got %.4f ms)", per_frame_ms);
}

int main(void)
{
    printf("=== Pocket RT-Thermal Handheld DSP Verification Suite ===\n");
    test_narrow_span_inspect_and_spot();
    test_solar_crossover_and_outlier();
    test_empty_room_anti_boiling();
    test_tap_to_expose_roi();
    test_specks_and_dead_pixels();
    test_performance_and_invariants();

    if (s_failures == 0) {
        printf("\nALL TESTS PASSED (0 failures).\n");
        return 0;
    } else {
        fprintf(stderr, "\nFAILED: %d assertion(s) failed.\n", s_failures);
        return 1;
    }
}
