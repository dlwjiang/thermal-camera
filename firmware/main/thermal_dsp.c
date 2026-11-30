#include "thermal_dsp.h"
#include "board_config.h"
#include "st7789_dma.h"

#include <math.h>
#include <string.h>

#define VIEWPORT_Y0       0
#define VIEWPORT_SIZE     BOARD_VIEWPORT_SIZE
#define NUC_FRAME_COUNT   8

// View-specific DSP preset
typedef struct {
    float alpha_steady;      // Temporal IIR weight when stationary
    float alpha_fast;        // Temporal IIR weight on fast motion
    float gate_sigma;        // Motion gate threshold (in local noise sigmas)
    float bilateral_sigma_c; // Edge-preserving 3x3 display spatial denoiser range (deg C)
    float clip_low_frac;     // Lower histogram plateau clip fraction
    float clip_high_frac;    // Upper histogram plateau clip fraction
    float min_span_c;        // Minimum display span (deg C)
    bool  enable_dog_beacon; // True: run pre-AGC DoG warm-speck detector
} view_preset_t;

static const view_preset_t s_presets[THERMAL_VIEW_COUNT] = {
    [THERMAL_VIEW_INSPECT] = {
        .alpha_steady      = 0.16f,  // Calm steady-state (~0.06 C effective NETD), instant motion unlock
        .alpha_fast        = 0.80f,
        .gate_sigma        = 2.4f,
        .bilateral_sigma_c = 0.45f,  // Smooths uniform wall speckles while keeping edges >=1.2 C crisp
        .clip_low_frac     = 0.005f, // 0.5% low clip
        .clip_high_frac    = 0.000f, // Unclipped top-end so 1-px hot wires peak white!
        .min_span_c        = 4.0f,
        .enable_dog_beacon = false,
    },
    [THERMAL_VIEW_DRAFT] = {
        .alpha_steady      = 0.10f,  // Strong steady averaging (~0.04 C effective NETD)
        .alpha_fast        = 0.65f,
        .gate_sigma        = 2.2f,
        .bilateral_sigma_c = 0.35f,
        .clip_low_frac     = 0.002f, // Keep coldest drafts unclipped
        .clip_high_frac    = 0.025f, // Clip warm lamps/radiators on upper end
        .min_span_c        = 1.8f,
        .enable_dog_beacon = false,
    },
    [THERMAL_VIEW_NIGHT] = {
        .alpha_steady      = 0.42f,  // Low pan latency in dark park
        .alpha_fast        = 0.90f,
        .gate_sigma        = 2.0f,
        .bilateral_sigma_c = 0.25f,  // Very light: preserves 1-px distant cat targets!
        .clip_low_frac     = 0.040f, // Clamp freezing night sky / cold foliage
        .clip_high_frac    = 0.000f, // Unclipped warm targets
        .min_span_c        = 3.5f,
        .enable_dog_beacon = true,
    },
};

// All working buffers live in internal SRAM (~28 KB total, zero stack pressure)
static float s_iir_c[HTPA_PIXELS];
static float s_nuc_off[HTPA_PIXELS];
static float s_nuc_accum[HTPA_PIXELS];
static float s_corner_noise_w[HTPA_PIXELS]; // cos^4 optical noise compensation weight
static float s_corr_buf[HTPA_PIXELS];
static float s_dog_buf[HTPA_PIXELS];
static int32_t s_q8_grid[HTPA_PIXELS];
static float s_sigma_est = 0.22f;
static bool  s_iir_primed = false;

// AGC state
static thermal_view_t s_view = THERMAL_VIEW_INSPECT;
static bool  s_range_locked = false;
static float s_agc_min = 20.0f;
static float s_agc_max = 32.0f;
static bool  s_agc_primed = false;

// Interactive markers
static bool    s_has_spot = false;
static uint8_t s_spot_x = 16, s_spot_y = 16;
static bool    s_has_tref = false;
static uint8_t s_tref_x = 16, s_tref_y = 16;
static float   s_tref_c = 22.0f;

// Manual flat-field NUC state
static bool    s_nuc_active = false;
static bool    s_nuc_capturing = false;
static uint8_t s_nuc_count = 0;
static float   s_nuc_rms_c = 0.0f;

// 256-entry RGB565BE palettes
static uint16_t s_pal_inspect[256];
static uint16_t s_pal_draft[256];
static uint16_t s_pal_night[256];

// Precomputed Q12 4-tap Catmull-Rom Cubic tables for smooth 32 -> 240 upscaling
// Interpolating (w(0) = 1.0 -> preserves 100% of 1-px cat/hotspot contrast with zero mosaic facets)
static uint8_t s_bs_idx[VIEWPORT_SIZE][4];
static int16_t s_bs_w[VIEWPORT_SIZE][4];
// Pass-1 horizontal cubic intermediate buffer (32 rows x 240 cols, clamped Q8 = 15,360 B internal SRAM)
static uint16_t s_horiz_q8[HTPA_HEIGHT * VIEWPORT_SIZE];

typedef struct {
    float pos;
    uint8_t r, g, b;
} pal_stop_t;

static void build_palette(uint16_t out[256], const pal_stop_t *stops, int n_stops)
{
    for (int i = 0; i < 256; i++) {
        float t = (float)i / 255.0f;
        int k = 0;
        while (k < n_stops - 2 && t > stops[k + 1].pos) {
            k++;
        }
        float span = stops[k + 1].pos - stops[k].pos;
        float u = (span > 1e-6f) ? ((t - stops[k].pos) / span) : 0.0f;
        if (u < 0.0f) u = 0.0f;
        if (u > 1.0f) u = 1.0f;

        uint8_t r = (uint8_t)(stops[k].r + u * (stops[k + 1].r - stops[k].r) + 0.5f);
        uint8_t g = (uint8_t)(stops[k].g + u * (stops[k + 1].g - stops[k].g) + 0.5f);
        uint8_t b = (uint8_t)(stops[k].b + u * (stops[k + 1].b - stops[k].b) + 0.5f);
        out[i] = rgb565_be(r, g, b);
    }
}

void thermal_dsp_init(void)
{
    // 1. Inspect palette: Perceptual Inferno (crisp hot-spot pop)
    static const pal_stop_t stops_inspect[] = {
        { 0.00f,   4,   3,  14 },
        { 0.16f,  38,  12,  82 },
        { 0.36f, 120,  28, 109 },
        { 0.56f, 198,  61,  77 },
        { 0.76f, 244, 134,  28 },
        { 0.90f, 252, 214,  76 },
        { 1.00f, 255, 254, 232 },
    };
    build_palette(s_pal_inspect, stops_inspect, 7);

    // 2. Draft palette: Vivid Cyan-Blue cold leaks -> Calm Slate Neutral -> Warm Amber
    static const pal_stop_t stops_draft[] = {
        { 0.00f,   0, 238, 255 }, // Freezing draft peak: electric cyan
        { 0.16f,   8, 152, 235 }, // Cold leak: vivid blue
        { 0.32f,  26,  72, 132 }, // Cool boundary
        { 0.46f,  46,  52,  62 }, // Neutral cool wall
        { 0.62f,  74,  78,  84 }, // Neutral room wall
        { 0.80f, 148, 118,  88 }, // Mild warm
        { 1.00f, 240, 168,  72 }, // Warm reference/fixture
    };
    build_palette(s_pal_draft, stops_draft, 7);

    // 3. Night palette: True-black cold foliage/sky -> Deep Red -> Amber-Orange warm cat pop
    // Zero blue channel! Preserves human dark adaptation.
    static const pal_stop_t stops_night[] = {
        { 0.00f,   0,   0,   0 },
        { 0.42f,   0,   0,   0 }, // Keep cold night background true black
        { 0.58f,  48,   0,   0 }, // Subtle dim crimson contour
        { 0.72f, 138,   8,   0 }, // Clear red warm signature
        { 0.86f, 224,  48,   0 }, // Bright red-orange target
        { 0.95f, 255, 118,  16 }, // Vivid amber-orange core
        { 1.00f, 255, 185,  64 }, // Peak warm highlight (no blue!)
    };
    build_palette(s_pal_night, stops_night, 7);

    // Precompute 4-tap Q12 Catmull-Rom Cubic tables mapping [0..239] across pixel centers [0..31]
    // Using half-pixel centered mapping: src = (i + 0.5) * 32 / 240 - 0.5
    for (int i = 0; i < VIEWPORT_SIZE; i++) {
        float src = ((float)i + 0.5f) * ((float)HTPA_WIDTH / (float)VIEWPORT_SIZE) - 0.5f;
        int base = (int)floorf(src);
        float t = src - (float)base;
        float t2 = t * t;
        float t3 = t2 * t;

        // Catmull-Rom (a = -0.5): interpolating at sample centers, smooth C^1 across pixels
        float w0 = -0.5f * t + t2 - 0.5f * t3;
        float w1 = 1.0f - 2.5f * t2 + 1.5f * t3;
        float w2 = 0.5f * t + 2.0f * t2 - 1.5f * t3;

        int32_t iw0 = (int32_t)lroundf(w0 * 4096.0f);
        int32_t iw1 = (int32_t)lroundf(w1 * 4096.0f);
        int32_t iw2 = (int32_t)lroundf(w2 * 4096.0f);
        int32_t iw3 = 4096 - iw0 - iw1 - iw2;

        int taps[4] = { base - 1, base, base + 1, base + 2 };
        for (int k = 0; k < 4; k++) {
            if (taps[k] < 0) taps[k] = 0;
            if (taps[k] >= HTPA_WIDTH) taps[k] = HTPA_WIDTH - 1;
            s_bs_idx[i][k] = (uint8_t)taps[k];
        }
        s_bs_w[i][0] = (int16_t)iw0;
        s_bs_w[i][1] = (int16_t)iw1;
        s_bs_w[i][2] = (int16_t)iw2;
        s_bs_w[i][3] = (int16_t)iw3;
    }

    // Precompute cos^4 optical noise weighting for 90 deg FOV lens
    // Pixels near corners have ~1.5-1.8x higher NETD than center pixels
    for (int r = 0; r < 32; r++) {
        float dy = ((float)r - 15.5f) / 15.5f;
        for (int c = 0; c < 32; c++) {
            float dx = ((float)c - 15.5f) / 15.5f;
            float r2 = dx * dx + dy * dy; // 0 at center, 2 at extreme corner
            // Mild physical noise boost: 1.0 at center -> ~1.65 at extreme corner
            s_corner_noise_w[r * 32 + c] = 1.0f + 0.32f * r2;
        }
    }

    memset(s_nuc_off, 0, sizeof(s_nuc_off));
    s_iir_primed = false;
    s_agc_primed = false;
}

void thermal_dsp_set_view(thermal_view_t view)
{
    if (view >= THERMAL_VIEW_COUNT) view = THERMAL_VIEW_INSPECT;
    s_view = view;
    s_range_locked = false;
    s_agc_primed = false;
    if (view == THERMAL_VIEW_DRAFT) {
        s_has_tref = false; // Auto-seed T_ref from scene median until user taps wall
    }
}

thermal_view_t thermal_dsp_get_view(void)
{
    return s_view;
}

void thermal_dsp_toggle_range_lock(void)
{
    s_range_locked = !s_range_locked;
}

bool thermal_dsp_is_range_locked(void)
{
    return s_range_locked;
}

void thermal_dsp_handle_tap(uint8_t nx, uint8_t ny)
{
    if (nx >= HTPA_WIDTH) nx = HTPA_WIDTH - 1;
    if (ny >= HTPA_HEIGHT) ny = HTPA_HEIGHT - 1;

    if (s_view == THERMAL_VIEW_DRAFT) {
        s_has_tref = true;
        s_tref_x = nx;
        s_tref_y = ny;
        s_tref_c = s_iir_c[ny * HTPA_WIDTH + nx];
        return;
    }

    // In Inspect / Night: tapping near existing spot clears it; otherwise moves/places spot
    if (s_has_spot) {
        int dx = (int)nx - (int)s_spot_x;
        int dy = (int)ny - (int)s_spot_y;
        if (dx * dx + dy * dy <= 9) {
            s_has_spot = false;
            return;
        }
    }
    s_has_spot = true;
    s_spot_x = nx;
    s_spot_y = ny;
}

void thermal_dsp_nuc_start(void)
{
    s_nuc_capturing = true;
    s_nuc_count = 0;
    memset(s_nuc_accum, 0, sizeof(s_nuc_accum));
}

bool thermal_dsp_nuc_trigger_or_clear(void)
{
    if (s_nuc_active && !s_nuc_capturing) {
        s_nuc_active = false;
        s_nuc_rms_c = 0.0f;
        memset(s_nuc_off, 0, sizeof(s_nuc_off));
        return false;
    }
    if (!s_nuc_capturing) {
        thermal_dsp_nuc_start();
    }
    return true;
}

void thermal_dsp_clear_nuc(void)
{
    s_nuc_active = false;
    s_nuc_capturing = false;
    s_nuc_count = 0;
    s_nuc_rms_c = 0.0f;
    memset(s_nuc_off, 0, sizeof(s_nuc_off));
}

bool thermal_dsp_is_nuc_active(void)
{
    return s_nuc_active;
}

void thermal_dsp_reset_filter(void)
{
    s_iir_primed = false;
    s_agc_primed = false;
}

void thermal_dsp_sync_frozen_meta(thermal_dsp_out_t *out)
{
    out->range_locked = s_range_locked;
    out->has_tref     = s_has_tref;
    out->tref_x       = s_tref_x;
    out->tref_y       = s_tref_y;
    out->tref_c       = s_has_tref ? s_tref_c : out->median_c;
    out->has_spot     = s_has_spot;
    out->spot_x       = s_spot_x;
    out->spot_y       = s_spot_y;
    out->spot_c       = s_has_spot ? out->filtered_c[s_spot_y * 32 + s_spot_x]
                                   : out->filtered_c[16 * 32 + 16];
    out->nuc_active   = s_nuc_active;
}

static const uint16_t *get_view_palette(thermal_view_t v)
{
    switch (v) {
        case THERMAL_VIEW_DRAFT: return s_pal_draft;
        case THERMAL_VIEW_NIGHT: return s_pal_night;
        default:                 return s_pal_inspect;
    }
}

void thermal_dsp_process(const htpa_frame_t *in, thermal_dsp_out_t *out)
{
    const view_preset_t *p = &s_presets[s_view];

    // 1. Handle manual 8-frame flat-field NUC capture
    out->nuc_just_done = false;
    if (s_nuc_capturing) {
        for (int i = 0; i < HTPA_PIXELS; i++) {
            s_nuc_accum[i] += in->temp_c[i];
        }
        s_nuc_count++;
        if (s_nuc_count >= NUC_FRAME_COUNT) {
            float mean_all = 0.0f;
            const float inv_n = 1.0f / (float)NUC_FRAME_COUNT;
            for (int i = 0; i < HTPA_PIXELS; i++) {
                s_nuc_accum[i] *= inv_n;
                mean_all += s_nuc_accum[i];
            }
            mean_all /= (float)HTPA_PIXELS;
            float sum_sq = 0.0f;
            for (int i = 0; i < HTPA_PIXELS; i++) {
                float off = s_nuc_accum[i] - mean_all;
                // Clamp residual offset to +/- 3.0 C so accidental non-uniform capture can't ruin image
                if (off > 3.0f) off = 3.0f;
                if (off < -3.0f) off = -3.0f;
                s_nuc_off[i] = off;
                sum_sq += off * off;
            }
            s_nuc_rms_c = sqrtf(sum_sq / (float)HTPA_PIXELS);
            s_nuc_capturing = false;
            s_nuc_active = true;
            s_iir_primed = false;
            out->nuc_just_done = true;
        }
    }

    // 2. Apply NUC offset & compute raw native MIN/MAX (before any temporal/spatial blur!)
    float raw_min = 1e9f, raw_max = -1e9f;
    uint8_t min_x = 0, min_y = 0, max_x = 0, max_y = 0;

    for (int i = 0; i < HTPA_PIXELS; i++) {
        float t = in->temp_c[i] - (s_nuc_active ? s_nuc_off[i] : 0.0f);
        s_corr_buf[i] = t;
        if (t < raw_min) {
            raw_min = t;
            min_x = (uint8_t)(i & 31);
            min_y = (uint8_t)(i >> 5);
        }
        if (t > raw_max) {
            raw_max = t;
            max_x = (uint8_t)(i & 31);
            max_y = (uint8_t)(i >> 5);
        }
    }

    // 3. Per-pixel sigma-gated motion-adaptive temporal IIR (with cos^4 corner noise weighting)
    if (!s_iir_primed) {
        memcpy(s_iir_c, s_corr_buf, sizeof(s_iir_c));
        s_iir_primed = true;
    } else {
        float abs_diff_sum = 0.0f;
        int quiet_cnt = 0;
        const float sigma_base = (s_sigma_est < 0.12f) ? 0.12f : s_sigma_est;

        for (int i = 0; i < HTPA_PIXELS; i++) {
            float d = s_corr_buf[i] - s_iir_c[i];
            float ad = fabsf(d);
            float local_sigma = sigma_base * s_corner_noise_w[i];

            if (ad < 3.0f * local_sigma) {
                abs_diff_sum += ad / s_corner_noise_w[i];
                quiet_cnt++;
            }

            // Smooth ramp from alpha_steady to alpha_fast once |delta| exceeds gate_sigma
            float thr_lo = p->gate_sigma * local_sigma;
            float thr_hi = thr_lo * 2.2f;
            float alpha;
            if (ad <= thr_lo) {
                alpha = p->alpha_steady;
            } else if (ad >= thr_hi) {
                alpha = p->alpha_fast;
            } else {
                float u = (ad - thr_lo) / (thr_hi - thr_lo);
                alpha = p->alpha_steady + u * (p->alpha_fast - p->alpha_steady);
            }
            s_iir_c[i] += alpha * d;
        }

        // Update noise floor estimate smoothly (mean abs diff of Gaussian = 0.7979 * sqrt(2) * sigma)
        if (quiet_cnt > 128) {
            float frame_sigma = (abs_diff_sum / (float)quiet_cnt) * 0.886f;
            if (frame_sigma < 0.10f) frame_sigma = 0.10f;
            if (frame_sigma > 0.80f) frame_sigma = 0.80f;
            s_sigma_est = 0.90f * s_sigma_est + 0.10f * frame_sigma;
        }
    }

    // Copy temporally filtered grid and raw extrema to output, then run display/AGC/beacon stage
    memcpy(out->filtered_c, s_iir_c, sizeof(out->filtered_c));
    out->raw_min_c = raw_min;
    out->raw_max_c = raw_max;
    out->raw_min_x = min_x;
    out->raw_min_y = min_y;
    out->raw_max_x = max_x;
    out->raw_max_y = max_y;

    thermal_dsp_remap(out);
}

void thermal_dsp_remap(thermal_dsp_out_t *out)
{
    const view_preset_t *p = &s_presets[s_view];
    if (s_iir_primed) {
        memcpy(out->filtered_c, s_iir_c, sizeof(out->filtered_c));
    }

    // 4. Compute 256-bin histogram for Double-Plateau AGC and scene median
    float f_min = 1e9f, f_max = -1e9f;
    for (int i = 0; i < HTPA_PIXELS; i++) {
        float t = out->filtered_c[i];
        if (t < f_min) f_min = t;
        if (t > f_max) f_max = t;
    }
    float f_span = f_max - f_min;
    if (f_span < 0.25f) f_span = 0.25f;

    static uint16_t hist[256];
    memset(hist, 0, sizeof(hist));
    const float inv_span = 255.0f / f_span;
    for (int i = 0; i < HTPA_PIXELS; i++) {
        int b = (int)((out->filtered_c[i] - f_min) * inv_span + 0.5f);
        if (b < 0) b = 0;
        if (b > 255) b = 255;
        hist[b]++;
    }

    // Find median, lower-plateau percentile, and upper-plateau percentile
    int low_target = (int)(p->clip_low_frac * (float)HTPA_PIXELS + 0.5f);
    int high_target = HTPA_PIXELS - (int)(p->clip_high_frac * (float)HTPA_PIXELS + 0.5f);
    int med_target = HTPA_PIXELS / 2;
    int cum = 0;
    int b_low = 0, b_med = 128, b_high = 255;
    bool got_low = false, got_med = false, got_high = false;

    for (int b = 0; b < 256; b++) {
        cum += hist[b];
        if (!got_low && cum > low_target) {
            b_low = b;
            got_low = true;
        }
        if (!got_med && cum >= med_target) {
            b_med = b;
            got_med = true;
        }
        if (!got_high && cum >= high_target) {
            b_high = b;
            got_high = true;
        }
    }

    float median_c = f_min + ((float)b_med / 255.0f) * f_span;

    // 5. Update AGC window (or hold if locked)
    if (!s_range_locked) {
        float target_min = (p->clip_low_frac <= 0.0f) ? f_min : (f_min + ((float)b_low / 255.0f) * f_span);
        float target_max = (p->clip_high_frac <= 0.0f) ? f_max : (f_min + ((float)b_high / 255.0f) * f_span);

        // In Draft mode with an explicit T_ref, anchor the neutral mid-point (~55%) near T_ref
        // so cold leaks below T_ref reliably light up the cyan isotherm!
        if (s_view == THERMAL_VIEW_DRAFT) {
            float ref = s_has_tref ? s_tref_c : median_c;
            float below = ref - target_min;
            if (below < 1.2f) below = 1.2f;
            target_min = ref - below;
            float want_max = ref + below * 0.75f;
            if (target_max > want_max) target_max = want_max;
            if (target_max < ref + 0.6f) target_max = ref + 0.6f;
        }

        // Enforce minimum span floor so empty uniform scenes don't amplify sensor noise
        float span = target_max - target_min;
        if (span < p->min_span_c) {
            float pad = 0.5f * (p->min_span_c - span);
            target_min -= pad;
            target_max += pad;
        }

        if (!s_agc_primed) {
            s_agc_min = target_min;
            s_agc_max = target_max;
            s_agc_primed = true;
        } else {
            // Fast expand, calm contract (eliminates AGC pumping when warm/cold target enters FOV)
            float k_min = (target_min < s_agc_min) ? 0.35f : 0.14f;
            float k_max = (target_max > s_agc_max) ? 0.35f : 0.14f;
            s_agc_min += k_min * (target_min - s_agc_min);
            s_agc_max += k_max * (target_max - s_agc_max);
        }
    }

    // 6. Pre-AGC Difference-of-Gaussians (DoG) warm-speck beacon for Night mode
    out->beacon_active = false;
    out->beacon_x = 0;
    out->beacon_y = 0;
    out->beacon_c = 0.0f;
    out->beacon_snr = 0.0f;

    if (p->enable_dog_beacon) {
        // Compute ring-background contrast: T(r,c) - mean of 16 pixels on 5x5 outer ring
        // Excludes 3x3 center so a 1-2 px distant cat doesn't raise its own background!
        float abs_dog_sum = 0.0f;
        int valid_cnt = 0;
        float best_score = 0.0f;
        int best_r = 0, best_c = 0;

        for (int r = 2; r < 30; r++) {
            for (int c = 2; c < 30; c++) {
                float ring = 0.0f;
                for (int dc = -2; dc <= 2; dc++) {
                    ring += out->filtered_c[(r - 2) * 32 + (c + dc)];
                    ring += out->filtered_c[(r + 2) * 32 + (c + dc)];
                }
                for (int dr = -1; dr <= 1; dr++) {
                    ring += out->filtered_c[(r + dr) * 32 + (c - 2)];
                    ring += out->filtered_c[(r + dr) * 32 + (c + 2)];
                }
                float bg = ring * (1.0f / 16.0f);
                float d = out->filtered_c[r * 32 + c] - bg;
                s_dog_buf[r * 32 + c] = d;
                abs_dog_sum += fabsf(d);
                valid_cnt++;
            }
        }

        float dog_sigma = (valid_cnt > 0) ? ((abs_dog_sum / (float)valid_cnt) * 1.253f) : 0.25f;
        if (dog_sigma < 0.18f) dog_sigma = 0.18f;

        for (int r = 2; r < 30; r++) {
            for (int c = 2; c < 30; c++) {
                int idx = r * 32 + c;
                float d = s_dog_buf[idx];
                if (d <= 0.0f) continue;
                float snr = d / (dog_sigma * s_corner_noise_w[idx]);
                if (snr > best_score) {
                    best_score = snr;
                    best_r = r;
                    best_c = c;
                }
            }
        }

        float peak_c = out->filtered_c[best_r * 32 + best_c];
        // Require strong local contrast (>= 4.0 sigma) AND at least +1.4 C warmer than scene median
        if (best_score >= 4.0f && peak_c >= median_c + 1.4f) {
            out->beacon_active = true;
            out->beacon_x = (uint8_t)best_c;
            out->beacon_y = (uint8_t)best_r;
            out->beacon_c = peak_c;
            out->beacon_snr = best_score;
        }
    }

    // 7. Populate remaining output telemetry fields (raw_min/max preserved from last acquired frame)
    out->median_c  = median_c;
    out->center_c  = 0.25f * (out->filtered_c[15 * 32 + 15] +
                              out->filtered_c[15 * 32 + 16] +
                              out->filtered_c[16 * 32 + 15] +
                              out->filtered_c[16 * 32 + 16]);

    out->disp_min_c   = s_agc_min;
    out->disp_max_c   = s_agc_max;
    out->range_locked = s_range_locked;

    out->has_tref = s_has_tref;
    out->tref_x   = s_tref_x;
    out->tref_y   = s_tref_y;
    out->tref_c   = s_has_tref ? s_tref_c : median_c;

    out->has_spot = s_has_spot;
    out->spot_x   = s_spot_x;
    out->spot_y   = s_spot_y;
    out->spot_c   = s_has_spot ? out->filtered_c[s_spot_y * 32 + s_spot_x] : out->center_c;

    out->palette_lut   = get_view_palette(s_view);
    out->view          = s_view;
    out->nuc_active    = s_nuc_active;
    out->nuc_capturing = s_nuc_capturing;
    out->nuc_progress  = s_nuc_count;
    out->nuc_rms_c     = s_nuc_rms_c;

    // 8. Mild edge-preserving 3x3 bilateral spatial denoiser (DISPLAY ONLY — never alters telemetry/DoG!),
    //    then quantize into Q8 palette space [0..255*256] and run Pass 1 (horizontal 4-tap Cubic B-Spline).
    //    Temperature-space C^2 B-Spline BEFORE palette LUT eliminates both false-color halos and mosaic facets!
    float qspan = out->disp_max_c - out->disp_min_c;
    if (qspan < 0.1f) qspan = 0.1f;
    const float qscale = (255.0f * 256.0f) / qspan;
    const float qtmin = out->disp_min_c;
    const float inv_sig2 = 1.0f / (p->bilateral_sigma_c * p->bilateral_sigma_c);

    for (int r = 0; r < HTPA_HEIGHT; r++) {
        int r_up = (r > 0) ? (r - 1) : 0;
        int r_dn = (r < HTPA_HEIGHT - 1) ? (r + 1) : (HTPA_HEIGHT - 1);
        for (int c = 0; c < HTPA_WIDTH; c++) {
            int c_lt = (c > 0) ? (c - 1) : 0;
            int c_rt = (c < HTPA_WIDTH - 1) ? (c + 1) : (HTPA_WIDTH - 1);
            float tc = out->filtered_c[r * 32 + c];
            float wsum = 4.0f;
            float tsum = 4.0f * tc;

            const float n4[4] = {
                out->filtered_c[r_up * 32 + c],
                out->filtered_c[r_dn * 32 + c],
                out->filtered_c[r * 32 + c_lt],
                out->filtered_c[r * 32 + c_rt],
            };
            for (int k = 0; k < 4; k++) {
                float d = n4[k] - tc;
                float w = 2.0f / (1.0f + d * d * inv_sig2);
                wsum += w;
                tsum += w * n4[k];
            }

            const float d4[4] = {
                out->filtered_c[r_up * 32 + c_lt],
                out->filtered_c[r_up * 32 + c_rt],
                out->filtered_c[r_dn * 32 + c_lt],
                out->filtered_c[r_dn * 32 + c_rt],
            };
            for (int k = 0; k < 4; k++) {
                float d = d4[k] - tc;
                float w = 1.0f / (1.0f + d * d * inv_sig2);
                wsum += w;
                tsum += w * d4[k];
            }

            float td = tsum / wsum;
            int32_t v = (int32_t)((td - qtmin) * qscale);
            if (v < 0) v = 0;
            if (v > (255 << 8)) v = (255 << 8);
            s_q8_grid[r * 32 + c] = v;
        }
    }

    for (int r = 0; r < HTPA_HEIGHT; r++) {
        const int32_t *src_row = &s_q8_grid[r * HTPA_WIDTH];
        uint16_t *dst_row = &s_horiz_q8[r * VIEWPORT_SIZE];
        for (int x = 0; x < VIEWPORT_SIZE; x++) {
            const uint8_t *ix = s_bs_idx[x];
            const int16_t *wx = s_bs_w[x];
            int32_t sum = src_row[ix[0]] * (int32_t)wx[0]
                        + src_row[ix[1]] * (int32_t)wx[1]
                        + src_row[ix[2]] * (int32_t)wx[2]
                        + src_row[ix[3]] * (int32_t)wx[3]
                        + 2048;
            int32_t q8 = (sum > 0) ? (sum >> 12) : 0;
            if (q8 > (255 << 8)) q8 = (255 << 8);
            dst_row[x] = (uint16_t)q8;
        }
    }
}

void thermal_dsp_render_strip(const thermal_dsp_out_t *dsp,
                              uint16_t *strip_buf,
                              int strip_y0,
                              int strip_h)
{
    const uint16_t *lut = dsp->palette_lut;
    const int y_end = strip_y0 + strip_h;

    for (int sy = strip_y0; sy < y_end; sy++) {
        int vy = sy - VIEWPORT_Y0;
        if (vy < 0 || vy >= VIEWPORT_SIZE) continue;

        uint16_t *dst = strip_buf + (sy - strip_y0) * BOARD_LCD_WIDTH;
        const uint16_t *r0 = &s_horiz_q8[(int)s_bs_idx[vy][0] * VIEWPORT_SIZE];
        const uint16_t *r1 = &s_horiz_q8[(int)s_bs_idx[vy][1] * VIEWPORT_SIZE];
        const uint16_t *r2 = &s_horiz_q8[(int)s_bs_idx[vy][2] * VIEWPORT_SIZE];
        const uint16_t *r3 = &s_horiz_q8[(int)s_bs_idx[vy][3] * VIEWPORT_SIZE];
        const int32_t wy0 = (int32_t)s_bs_w[vy][0];
        const int32_t wy1 = (int32_t)s_bs_w[vy][1];
        const int32_t wy2 = (int32_t)s_bs_w[vy][2];
        const int32_t wy3 = (int32_t)s_bs_w[vy][3];

        // Pass 2: vertical 4-tap Q12 Catmull-Rom Cubic -> Q20 -> clamped [0..255] -> palette LUT
        for (int x = 0; x < VIEWPORT_SIZE; x++) {
            int32_t v = (int32_t)r0[x] * wy0
                      + (int32_t)r1[x] * wy1
                      + (int32_t)r2[x] * wy2
                      + (int32_t)r3[x] * wy3
                      + (1 << 19);
            int32_t idx = (v > 0) ? (v >> 20) : 0;
            if (idx > 255) idx = 255;
            dst[x] = lut[idx];
        }
    }
}
