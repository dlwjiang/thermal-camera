#include "thermal_dsp.h"
#include "board_config.h"
#include "st7789_dma.h"

#include <math.h>
#include <string.h>

#define VIEWPORT_Y0       0
#define VIEWPORT_SIZE     BOARD_VIEWPORT_SIZE

// Calibrated HTPA32x32d single-frame center NETD floor (deg C) and p=0.001 Gaussian reset gate (3.291^2)
#define SIGMA_BASE_C      0.15f
#define IIR_RESET_Z2      10.830681f

// Morphological warm-confidence thresholds (99.9th percentiles on stationary Gaussian noise)
#define MORPH_KU          4.13f
#define MORPH_KV          4.17f

#define PHE_LUT_ALPHA     0.18f
#define SPOT_CONF_LEVELS  16

// View-specific handheld DSP preset
typedef struct {
    float alpha_steady;      // Temporal IIR weight below innovation reset gate
    bool  use_phe;           // True: Unified slope-limited PHE; False: Bidirectional unclipped Draft isotherm
    int   phe_low_idx;       // Sorted index (0..1023) for lower temperature anchor
    float max_gain_per_c;    // Max normalized tone slope per 1 deg C (noise budget ceiling)
    float floor_resting;     // Resting floor fraction when narrow scene uses < 100% of palette span
    float min_span_c;        // Minimum display temperature span (deg C)
    bool  spot_color_pop;    // True: dual-channel iso-luminant grayscale + warm-target orange chroma
    bool  night_spotlight;   // True: strictly monotonic non-suppressing warm lift in zero-blue Night palette
    bool  enable_beacon;     // True: run hysteresis-stabilized warm-target HUD beacon
} view_preset_t;

static const view_preset_t s_presets[THERMAL_VIEW_COUNT] = {
    [THERMAL_VIEW_INSPECT] = {
        .alpha_steady    = 0.12f, // Steady sigma_out = 0.15 * sqrt(0.12/1.88) = 0.038 C; instant a=1 on motion
        .use_phe         = true,
        .phe_low_idx     = 10,    // p01 low anchor; hot top-end stays 100% unclipped
        .max_gain_per_c  = 0.25f, // ~2.4 palette codes per 0.038 C steady noise sigma (silky flat walls)
        .floor_resting   = 0.22f, // Calm dark-plum resting tone on uniform indoor walls
        .min_span_c      = 3.0f,
        .spot_color_pop  = false,
        .night_spotlight = false,
        .enable_beacon   = false,
    },
    [THERMAL_VIEW_SPOT] = {
        .alpha_steady    = 0.12f, // Deep stationary denoising + instant 1-frame unlock on moving fingers/targets
        .use_phe         = true,
        .phe_low_idx     = 10,
        .max_gain_per_c  = 0.25f,
        .floor_resting   = 0.20f, // Calm dark-slate resting tone on uniform walls
        .min_span_c      = 3.0f,
        .spot_color_pop  = true,  // Non-dimming 2D LUT: neutral monochrome L*=[6..76] + vivid amber-gold chroma
        .night_spotlight = false,
        .enable_beacon   = false,
    },
    [THERMAL_VIEW_DRAFT] = {
        .alpha_steady    = 0.12f, // Deep steady averaging (~0.038 C) for subtle cold air leaks
        .use_phe         = false, // Decoupled cold/warm bidirectional linear isotherm anchored at T_ref / median
        .phe_low_idx     = 2,
        .max_gain_per_c  = 0.55f,
        .floor_resting   = 0.50f,
        .min_span_c      = 1.8f,
        .spot_color_pop  = false,
        .night_spotlight = false,
        .enable_beacon   = false,
    },
    [THERMAL_VIEW_NIGHT] = {
        .alpha_steady    = 0.22f, // Snappy trail scanning + calm stationary background
        .use_phe         = true,
        .phe_low_idx     = 307,   // p30 ambient anchor parks cold sky & ambient ground in true #000000 black
        .max_gain_per_c  = 0.28f,
        .floor_resting   = 0.04f, // Uniform flat night scenes rest inside #000000 black plateau
        .min_span_c      = 3.0f,
        .spot_color_pop  = false,
        .night_spotlight = true,  // Monotonic b' = b + 0.5*A*b*(1-b) (zero suppression, zero powf)
        .enable_beacon   = true,
    },
};

// Static internal-SRAM working buffers (zero heap churn, zero stack pressure)
static float s_iir_c[HTPA_PIXELS];
static float s_iir_var[HTPA_PIXELS];        // Per-pixel recursive filtered variance P[i] (deg C^2)
static float s_meas_var[HTPA_PIXELS];       // Calibrated radial measurement variance R[i] (deg C^2)
static float s_corner_noise_w[HTPA_PIXELS]; // cos^4 optical noise compensation weight
static float s_corr_buf[HTPA_PIXELS];
static float s_sort_scratch[HTPA_PIXELS];
static float s_morph_a[HTPA_PIXELS];        // Morphological scratch buffer A
static float s_morph_b[HTPA_PIXELS];        // Morphological scratch buffer B
static float s_morph_u[HTPA_PIXELS];        // Diamond-opening residual u = max(0, x - dilate11(erode_d3(x)))
static float s_local_snr[HTPA_PIXELS];
static float s_sat[(HTPA_HEIGHT + 1) * (HTPA_WIDTH + 1)]; // 33x33 integral image for O(1) beacon ring
static int32_t s_q8_grid[HTPA_PIXELS];

// PHE & Salience state
static uint16_t s_phe_hist[THERMAL_PHE_BINS];
static float    s_phe_edge_cdf[THERMAL_PHE_KNOTS];
static float    s_phe_smooth_cdf[THERMAL_PHE_KNOTS];
static bool     s_phe_primed = false;
static bool     s_salience_primed = false;
static float    s_scene_salience = 0.0f;

// Temporal IIR state
static bool s_iir_primed = false;
static bool s_iir_enabled = true;

// AGC window & Tap-to-Expose state
static thermal_view_t s_view = THERMAL_VIEW_INSPECT;
static bool    s_range_locked = false;
static bool    s_expose_locked = false;
static uint8_t s_expose_x = 16, s_expose_y = 16;
static float   s_agc_min = 20.0f;
static float   s_agc_max = 32.0f;
static bool    s_agc_primed = false;

// Beacon hysteresis state
static bool    s_prev_beacon = false;
static uint8_t s_prev_bx = 16, s_prev_by = 16;

// Draft reference temperature
static bool    s_has_tref = false;
static uint8_t s_tref_x = 16, s_tref_y = 16;
static float   s_tref_c = 22.0f;

// 256-entry RGB565BE palettes + 8 KiB 2D iso-luminant SPOT palette [brightness][confidence]
static uint16_t s_pal_inspect[256];
static uint16_t s_pal_spot[256];
static uint16_t s_pal_spot_2d[256][SPOT_CONF_LEVELS];
static uint16_t s_pal_draft[256];
static uint16_t s_pal_night[256];

// Precomputed Q12 4-tap Catmull-Rom Cubic tables for brightness 32 -> 240 upscaling
static uint8_t s_bs_idx[VIEWPORT_SIZE][4];
static int16_t s_bs_w[VIEWPORT_SIZE][4];
// Precomputed Q8 2-tap Bilinear tables for SPOT confidence 32 -> 240 upscaling (zero cubic color fringe)
static uint8_t s_lin_i0[VIEWPORT_SIZE];
static uint8_t s_lin_i1[VIEWPORT_SIZE];
static uint8_t s_lin_w1[VIEWPORT_SIZE]; // 0..255 weight for i1 (w0 = 256 - w1)

// Pass-1 horizontal intermediate buffers (internal SRAM)
static uint16_t s_horiz_q8[HTPA_HEIGHT * VIEWPORT_SIZE];      // 15,360 B: Q8 clamped brightness
static uint8_t  s_horiz_conf_q8[HTPA_HEIGHT * VIEWPORT_SIZE]; //  7,680 B: Q8 bilinear SPOT confidence

typedef struct {
    float pos;
    uint8_t r, g, b;
} pal_stop_t;

static inline float clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

// Fast in-place Ciura-gap Shellsort for <= 1024 floats (~9k comparisons, zero recursion/stack)
static void sort_floats(float *a, int n)
{
    static const int gaps[8] = { 701, 301, 132, 57, 23, 10, 4, 1 };
    for (int gi = 0; gi < 8; gi++) {
        int gap = gaps[gi];
        for (int i = gap; i < n; i++) {
            float tmp = a[i];
            int j = i;
            while (j >= gap && a[j - gap] > tmp) {
                a[j] = a[j - gap];
                j -= gap;
            }
            a[j] = tmp;
        }
    }
}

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
        u = clampf(u, 0.0f, 1.0f);

        uint8_t r = (uint8_t)(stops[k].r + u * (stops[k + 1].r - stops[k].r) + 0.5f);
        uint8_t g = (uint8_t)(stops[k].g + u * (stops[k + 1].g - stops[k].g) + 0.5f);
        uint8_t b = (uint8_t)(stops[k].b + u * (stops[k + 1].b - stops[k].b) + 0.5f);
        out[i] = rgb565_be(r, g, b);
    }
}

static inline uint8_t linear_to_srgb_u8(float c)
{
    c = clampf(c, 0.0f, 1.0f);
    float s = (c <= 0.0031308f) ? (12.92f * c) : (1.055f * powf(c, 1.0f / 2.4f) - 0.055f);
    int v = (int)(clampf(s, 0.0f, 1.0f) * 255.0f + 0.5f);
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    return (uint8_t)v;
}

static inline float lstar_to_y(float lstar)
{
    if (lstar > 8.0f) {
        float f = (lstar + 16.0f) / 116.0f;
        return clampf(f * f * f, 0.0f, 1.0f);
    }
    return clampf(lstar / 903.3f, 0.0f, 1.0f);
}

// Build 256x16 non-dimming dual-channel SPOT palette:
// - Neutral monochrome channel (ci = 0) spans calm cool-slate L* = 6 -> crisp silver L* = 76
//   so broad uncolored palms, faces, and sunlit canopies retain full smooth contrast without glare.
// - Warm-confidence accent channel (ci = 15) spans L* = 6 -> 92 along the saturated tangerine-orange
//   -> fiery amber-gold locus (Y_acc >= Y_bg everywhere: strictly monotonic, NEVER dims, NEVER washes
//   hot 2x2 targets out to white).
static void build_spot_iso_luminant_tables(void)
{
    // Vivid tangerine-orange and fiery amber-gold endpoints in linear RGB
    const float or_r = 1.00f, or_g = 0.28f, or_b = 0.00f;
    const float y_orange = 0.2126f * or_r + 0.7152f * or_g + 0.0722f * or_b; // 0.412856
    const float gd_r = 1.00f, gd_g = 0.84f, gd_b = 0.06f;
    const float y_gold   = 0.2126f * gd_r + 0.7152f * gd_g + 0.0722f * gd_b; // 0.817700

    for (int bi = 0; bi < 256; bi++) {
        float b = (float)bi / 255.0f;

        // Calm neutral-cool slate background: L* in [6, 76] (Y in [0.0066, 0.499])
        float y_bg = lstar_to_y(6.0f + 70.0f * b);
        float nr = clampf(y_bg * 0.94f, 0.0f, 1.0f);
        float ng = clampf(y_bg * 0.98f, 0.0f, 1.0f);
        float nb = clampf(y_bg * 1.05f, 0.0f, 1.0f);

        // Luminous warm-target accent: L* in [6, 92] (Y in [0.0066, 0.807], always >= Y_bg)
        float y_acc = lstar_to_y(6.0f + 86.0f * b);
        float cr, cg, cb;
        if (y_acc <= y_orange) {
            float s = y_acc / y_orange;
            cr = or_r * s;
            cg = or_g * s;
            cb = or_b * s;
        } else {
            float t = clampf((y_acc - y_orange) / (y_gold - y_orange), 0.0f, 1.0f);
            cr = or_r + (gd_r - or_r) * t;
            cg = or_g + (gd_g - or_g) * t;
            cb = or_b + (gd_b - or_b) * t;
        }

        for (int ci = 0; ci < SPOT_CONF_LEVELS; ci++) {
            float a = (float)ci / (float)(SPOT_CONF_LEVELS - 1);
            float lr = nr + a * (cr - nr);
            float lg = ng + a * (cg - ng);
            float lb = nb + a * (cb - nb);
            s_pal_spot_2d[bi][ci] = rgb565_be(linear_to_srgb_u8(lr),
                                              linear_to_srgb_u8(lg),
                                              linear_to_srgb_u8(lb));
        }

        // 1D sidebar colorbar preview: neutral slate ramp transitioning to vivid amber-gold at upper end
        float sb_a = clampf((b - 0.68f) * (1.0f / 0.16f), 0.0f, 1.0f);
        int sb_ci = (int)(sb_a * (float)(SPOT_CONF_LEVELS - 1) + 0.5f);
        s_pal_spot[bi] = s_pal_spot_2d[bi][sb_ci];
    }
}

static void reset_tone_state(void)
{
    s_phe_primed      = false;
    s_agc_primed      = false;
    s_salience_primed = false;
    s_scene_salience  = 0.0f;
    s_prev_beacon     = false;
    memset(s_phe_smooth_cdf, 0, sizeof(s_phe_smooth_cdf));
}

void thermal_dsp_init(void)
{
    // 1. Inspect palette: Perceptually monotonic 9-stop Inferno
    static const pal_stop_t stops_inspect[] = {
        { 0.000f,   0,   0,   4 },
        { 0.125f,  22,  11,  57 },
        { 0.250f,  66,  10, 104 },
        { 0.375f, 106,  23, 110 },
        { 0.500f, 147,  38, 103 },
        { 0.625f, 188,  55,  84 },
        { 0.750f, 221,  81,  58 },
        { 0.875f, 243, 120,  25 },
        { 1.000f, 252, 255, 164 },
    };
    build_palette(s_pal_inspect, stops_inspect, 9);

    // 2. Spotter palette: 256x16 iso-luminant 2D LUT + 1D sidebar preview
    build_spot_iso_luminant_tables();

    // 3. Draft palette: Vivid Cyan-Blue cold leaks -> Calm Slate Neutral (0.50) -> Warm Amber
    static const pal_stop_t stops_draft[] = {
        { 0.00f,   0, 238, 255 }, // Freezing draft peak: electric cyan
        { 0.16f,   8, 152, 235 }, // Cold leak: vivid blue
        { 0.32f,  26,  72, 132 }, // Cool boundary
        { 0.46f,  46,  52,  62 }, // Neutral cool wall
        { 0.58f,  74,  78,  84 }, // Neutral room wall
        { 0.78f, 168, 122,  82 }, // Mild warm
        { 1.00f, 252, 188,  84 }, // Warm reference/fixture
    };
    build_palette(s_pal_draft, stops_draft, 7);

    // 4. Night palette: True-black noise plateau -> Deep Red -> Amber-Yellow (strictly zero blue!)
    //    Black plateau ends at 0.180 so uniform night scenes stay #000000 while fingers & targets stay visible.
    static const pal_stop_t stops_night[] = {
        { 0.000f,   0,   0,   0 },
        { 0.180f,   0,   0,   0 }, // Flat night background & cold sky stay true black
        { 0.360f,  52,   0,   0 }, // Subtle dim crimson contour
        { 0.540f, 138,   8,   0 }, // Clear red warm signature
        { 0.720f, 224,  48,   0 }, // Bright red-orange target
        { 0.880f, 255, 128,   0 }, // Vivid amber-orange core
        { 1.000f, 255, 210,   0 }, // Peak warm highlight (B = 0 preserves scotopic dark adaptation)
    };
    build_palette(s_pal_night, stops_night, 7);

    // Precompute 4-tap Q12 Catmull-Rom Cubic tables + 2-tap Q8 Bilinear tables (32 -> 240)
    for (int i = 0; i < VIEWPORT_SIZE; i++) {
        float src = ((float)i + 0.5f) * ((float)HTPA_WIDTH / (float)VIEWPORT_SIZE) - 0.5f;
        int base = (int)floorf(src);
        float t = src - (float)base;
        float t2 = t * t;
        float t3 = t2 * t;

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

        int li0 = base;
        int li1 = base + 1;
        float lt = t;
        if (li0 < 0) {
            li0 = 0;
            li1 = 0;
            lt = 0.0f;
        } else if (li1 >= HTPA_WIDTH) {
            li0 = HTPA_WIDTH - 1;
            li1 = HTPA_WIDTH - 1;
            lt = 0.0f;
        }
        s_lin_i0[i] = (uint8_t)li0;
        s_lin_i1[i] = (uint8_t)li1;
        int lw1 = (int)lroundf(lt * 256.0f);
        if (lw1 < 0) lw1 = 0;
        if (lw1 > 255) lw1 = 255;
        s_lin_w1[i] = (uint8_t)lw1;
    }

    // Precompute cos^4 optical noise weighting & calibrated radial measurement variance R[i]
    for (int r = 0; r < HTPA_HEIGHT; r++) {
        float dy = ((float)r - 15.5f) / 15.5f;
        for (int c = 0; c < HTPA_WIDTH; c++) {
            float dx = ((float)c - 15.5f) / 15.5f;
            float r2 = dx * dx + dy * dy;
            float cw = 1.0f + 0.32f * r2;
            int idx = r * HTPA_WIDTH + c;
            s_corner_noise_w[idx] = cw;
            float sig = SIGMA_BASE_C * cw;
            s_meas_var[idx] = sig * sig;
            s_iir_var[idx]  = sig * sig;
        }
    }

    s_iir_primed    = false;
    s_iir_enabled   = true;
    s_range_locked  = false;
    s_expose_locked = false;
    s_has_tref      = false;
    reset_tone_state();
}

void thermal_dsp_set_view(thermal_view_t view)
{
    if (view >= THERMAL_VIEW_COUNT) view = THERMAL_VIEW_INSPECT;
    s_view          = view;
    s_range_locked  = false;
    s_expose_locked = false;
    s_has_tref      = false;
    reset_tone_state();
}

thermal_view_t thermal_dsp_get_view(void)
{
    return s_view;
}

void thermal_dsp_set_temporal_iir_enabled(bool enabled)
{
    s_iir_enabled = enabled;
    if (!enabled) {
        s_iir_primed = false;
    }
}

bool thermal_dsp_is_temporal_iir_enabled(void)
{
    return s_iir_enabled;
}

void thermal_dsp_toggle_range_lock(void)
{
    if (s_expose_locked || s_range_locked) {
        s_expose_locked = false;
        s_range_locked  = false;
        s_has_tref      = false;
        s_phe_primed    = false;
    } else {
        s_range_locked = true;
    }
}

bool thermal_dsp_is_range_locked(void)
{
    return s_range_locked;
}

bool thermal_dsp_is_expose_locked(void)
{
    return s_expose_locked;
}

// Unified physically slope-limited PHE curve constructor (used identically for Frame 1, Frame 2+, and EXP ROI).
// Every bin increment satisfies 0 <= step[b] <= max_gain_per_c * bin_w strictly, never scaled back up.
// Because both target and previous resampled curves satisfy this invariant, their convex EWMA blend does too.
static void build_phe_curve_from_samples(const float *samples,
                                         int n_samples,
                                         float lo,
                                         float hi,
                                         float max_gain_per_c,
                                         float floor_resting,
                                         float *out_cdf)
{
    const float span = fmaxf(hi - lo, 0.5f);
    const float bin_w = span / (float)THERMAL_PHE_BINS;
    const float inv_bin_w = 1.0f / bin_w;
    const float max_step = max_gain_per_c * bin_w;

    memset(s_phe_hist, 0, sizeof(s_phe_hist));
    int b_first = THERMAL_PHE_BINS - 1;
    int b_last  = 0;
    for (int i = 0; i < n_samples; i++) {
        int b = (int)floorf((samples[i] - lo) * inv_bin_w);
        if (b < 0) b = 0;
        if (b >= THERMAL_PHE_BINS) b = THERMAL_PHE_BINS - 1;
        s_phe_hist[b]++;
        if (b < b_first) b_first = b;
        if (b > b_last)  b_last  = b;
    }

    if (b_first > b_last) {
        b_first = 0;
        b_last = 0;
    }

    const int n_active = b_last - b_first + 1;
    const float m = (float)n_samples / (float)n_active;

    float weights[THERMAL_PHE_BINS];
    float sum_w = 0.0f;
    for (int b = 0; b < THERMAL_PHE_BINS; b++) {
        if (b >= b_first && b <= b_last) {
            float hc = ((float)s_phe_hist[b] < m) ? (float)s_phe_hist[b] : m;
            float wb = m + hc;
            weights[b] = wb;
            sum_w += wb;
        } else {
            weights[b] = 0.0f;
        }
    }

    const float inv_sum_w = (sum_w > 1e-6f) ? (1.0f / sum_w) : 0.0f;
    float step[THERMAL_PHE_BINS];
    float total_span = 0.0f;
    for (int b = 0; b < THERMAL_PHE_BINS; b++) {
        float st = weights[b] * inv_sum_w;
        if (st > max_step) st = max_step;
        step[b] = st;
        total_span += st;
    }
    if (total_span > 1.0f) {
        float inv_tot = 1.0f / total_span;
        for (int b = 0; b < THERMAL_PHE_BINS; b++) {
            step[b] *= inv_tot;
        }
        total_span = 1.0f;
    }

    float floor_off = floor_resting * (1.0f - total_span);
    out_cdf[0] = floor_off;
    for (int b = 0; b < THERMAL_PHE_BINS; b++) {
        out_cdf[b + 1] = out_cdf[b] + step[b];
    }
}

bool thermal_dsp_toggle_expose(uint8_t nx, uint8_t ny)
{
    if (s_expose_locked || s_range_locked) {
        s_expose_locked = false;
        s_range_locked  = false;
        s_has_tref      = false;
        s_phe_primed    = false;
        return false;
    }

    if (!s_iir_primed) {
        return false;
    }

    if (nx >= HTPA_WIDTH)  nx = HTPA_WIDTH - 1;
    if (ny >= HTPA_HEIGHT) ny = HTPA_HEIGHT - 1;

    const view_preset_t *p = &s_presets[s_view];

    // Collect 9x9 clamped ROI around tapped pixel (nx, ny)
    float roi[81];
    int n = 0;
    int r0 = (int)ny - 4;
    int r1 = (int)ny + 4;
    int c0 = (int)nx - 4;
    int c1 = (int)nx + 4;
    if (r0 < 0) r0 = 0;
    if (c0 < 0) c0 = 0;
    if (r1 >= HTPA_HEIGHT) r1 = HTPA_HEIGHT - 1;
    if (c1 >= HTPA_WIDTH)  c1 = HTPA_WIDTH - 1;

    for (int r = r0; r <= r1; r++) {
        for (int c = c0; c <= c1; c++) {
            roi[n++] = s_iir_c[r * HTPA_WIDTH + c];
        }
    }
    if (n <= 0) return false;

    sort_floats(roi, n);
    float lo  = (n >= 16) ? roi[1]     : roi[0];
    float hi  = (n >= 16) ? roi[n - 2] : roi[n - 1];
    float med = roi[n >> 1];
    float actual_roi_span = fmaxf(hi - lo, 0.0f);

    if (!p->use_phe) {
        // Draft mode: anchor T_ref to tapped ROI median with decoupled cold/warm spans
        s_has_tref = true;
        s_tref_x   = nx;
        s_tref_y   = ny;
        s_tref_c   = med;
        float below = fmaxf(med - lo, 1.2f);
        float above = fmaxf(hi - med, 0.6f);
        s_agc_min = med - below;
        s_agc_max = med + above;
    } else {
        float pad = 0.12f * actual_roi_span;
        float lo_w = lo - pad;
        float hi_w = hi + pad;
        if ((hi_w - lo_w) < p->min_span_c) {
            hi_w = lo_w + p->min_span_c;
        }
        s_agc_min = lo_w;
        s_agc_max = hi_w;

        // Same unified slope-limited PHE constructor on ROI samples
        build_phe_curve_from_samples(roi, n, s_agc_min, s_agc_max,
                                     p->max_gain_per_c, p->floor_resting,
                                     s_phe_smooth_cdf);
        s_phe_primed = true;
    }

    s_agc_primed    = true;
    s_range_locked  = true;
    s_expose_locked = true;
    s_expose_x      = nx;
    s_expose_y      = ny;
    return true;
}

void thermal_dsp_reset_filter(void)
{
    s_iir_primed = false;
    reset_tone_state();
}

void thermal_dsp_sync_frozen_meta(thermal_dsp_out_t *out)
{
    out->range_locked  = s_range_locked;
    out->expose_locked = s_expose_locked;
    out->expose_x      = s_expose_x;
    out->expose_y      = s_expose_y;
    out->has_tref      = s_has_tref;
    out->tref_x        = s_tref_x;
    out->tref_y        = s_tref_y;
    out->tref_c        = s_has_tref ? s_tref_c : out->median_c;
}

static const uint16_t *get_view_palette(thermal_view_t v)
{
    switch (v) {
        case THERMAL_VIEW_SPOT:  return s_pal_spot;
        case THERMAL_VIEW_DRAFT: return s_pal_draft;
        case THERMAL_VIEW_NIGHT: return s_pal_night;
        default:                 return s_pal_inspect;
    }
}

static inline bool is_valid_temp_c(float t)
{
    return isfinite(t) && (t >= -40.0f) && (t <= 300.0f);
}

// Stage 0: Sanitize invalid/dead pixels via order-independent 3x3 valid neighbor median
static void sanitize_frame(const float *raw_in, float *clean_out)
{
    bool any_bad = false;
    for (int i = 0; i < HTPA_PIXELS; i++) {
        if (!is_valid_temp_c(raw_in[i])) {
            any_bad = true;
            break;
        }
    }

    if (!any_bad) {
        memcpy(clean_out, raw_in, HTPA_PIXELS * sizeof(float));
        return;
    }

    int valid_cnt = 0;
    for (int i = 0; i < HTPA_PIXELS; i++) {
        if (is_valid_temp_c(raw_in[i])) {
            s_sort_scratch[valid_cnt++] = raw_in[i];
        }
    }
    float fallback_med = 25.0f;
    if (valid_cnt > 0) {
        sort_floats(s_sort_scratch, valid_cnt);
        fallback_med = s_sort_scratch[valid_cnt >> 1];
    }

    for (int r = 0; r < HTPA_HEIGHT; r++) {
        for (int c = 0; c < HTPA_WIDTH; c++) {
            int idx = r * HTPA_WIDTH + c;
            float val = raw_in[idx];
            if (!is_valid_temp_c(val)) {
                float nb[9];
                int nb_cnt = 0;
                for (int dr = -1; dr <= 1; dr++) {
                    int nr = r + dr;
                    if (nr < 0 || nr >= HTPA_HEIGHT) continue;
                    for (int dc = -1; dc <= 1; dc++) {
                        int nc = c + dc;
                        if (nc < 0 || nc >= HTPA_WIDTH) continue;
                        float cand = raw_in[nr * HTPA_WIDTH + nc];
                        if (is_valid_temp_c(cand)) {
                            nb[nb_cnt++] = cand;
                        }
                    }
                }
                if (nb_cnt > 0) {
                    sort_floats(nb, nb_cnt);
                    val = nb[nb_cnt >> 1];
                } else {
                    val = fallback_med;
                }
            }
            clean_out[idx] = val;
        }
    }
}

// ---------------------------------------------------------------------------
// Morphological Primitives (nearest-edge extension, zero heap, <60 us on S3)
// ---------------------------------------------------------------------------

// Single 5-neighbor Manhattan cross (+) erosion pass
static void morph_erode_cross1(const float *src, float *dst)
{
    for (int r = 0; r < HTPA_HEIGHT; r++) {
        int rm = (r > 0) ? (r - 1) : 0;
        int rp = (r < HTPA_HEIGHT - 1) ? (r + 1) : (HTPA_HEIGHT - 1);
        const float *row_m = &src[rm * HTPA_WIDTH];
        const float *row_c = &src[r  * HTPA_WIDTH];
        const float *row_p = &src[rp * HTPA_WIDTH];
        float *out_row = &dst[r * HTPA_WIDTH];

        for (int c = 0; c < HTPA_WIDTH; c++) {
            int cm = (c > 0) ? (c - 1) : 0;
            int cp = (c < HTPA_WIDTH - 1) ? (c + 1) : (HTPA_WIDTH - 1);
            float m = row_c[c];
            if (row_m[c] < m) m = row_m[c];
            if (row_p[c] < m) m = row_p[c];
            if (row_c[cm] < m) m = row_c[cm];
            if (row_c[cp] < m) m = row_c[cp];
            out_row[c] = m;
        }
    }
}

// Separable (2*rad + 1) x (2*rad + 1) box dilation (max)
static void morph_dilate_box(const float *src, float *tmp, float *dst, int rad)
{
    for (int r = 0; r < HTPA_HEIGHT; r++) {
        const float *in_row = &src[r * HTPA_WIDTH];
        float *t_row = &tmp[r * HTPA_WIDTH];
        for (int c = 0; c < HTPA_WIDTH; c++) {
            int c0 = c - rad;
            int c1 = c + rad;
            if (c0 < 0) c0 = 0;
            if (c1 >= HTPA_WIDTH) c1 = HTPA_WIDTH - 1;
            float m = in_row[c0];
            for (int x = c0 + 1; x <= c1; x++) {
                if (in_row[x] > m) m = in_row[x];
            }
            t_row[c] = m;
        }
    }
    for (int r = 0; r < HTPA_HEIGHT; r++) {
        int r0 = r - rad;
        int r1 = r + rad;
        if (r0 < 0) r0 = 0;
        if (r1 >= HTPA_HEIGHT) r1 = HTPA_HEIGHT - 1;
        float *out_row = &dst[r * HTPA_WIDTH];
        for (int c = 0; c < HTPA_WIDTH; c++) {
            float m = tmp[r0 * HTPA_WIDTH + c];
            for (int y = r0 + 1; y <= r1; y++) {
                float v = tmp[y * HTPA_WIDTH + c];
                if (v > m) m = v;
            }
            out_row[c] = m;
        }
    }
}

// Separable (2*rad + 1) x (2*rad + 1) box erosion (min)
static void morph_erode_box(const float *src, float *tmp, float *dst, int rad)
{
    for (int r = 0; r < HTPA_HEIGHT; r++) {
        const float *in_row = &src[r * HTPA_WIDTH];
        float *t_row = &tmp[r * HTPA_WIDTH];
        for (int c = 0; c < HTPA_WIDTH; c++) {
            int c0 = c - rad;
            int c1 = c + rad;
            if (c0 < 0) c0 = 0;
            if (c1 >= HTPA_WIDTH) c1 = HTPA_WIDTH - 1;
            float m = in_row[c0];
            for (int x = c0 + 1; x <= c1; x++) {
                if (in_row[x] < m) m = in_row[x];
            }
            t_row[c] = m;
        }
    }
    for (int r = 0; r < HTPA_HEIGHT; r++) {
        int r0 = r - rad;
        int r1 = r + rad;
        if (r0 < 0) r0 = 0;
        if (r1 >= HTPA_HEIGHT) r1 = HTPA_HEIGHT - 1;
        float *out_row = &dst[r * HTPA_WIDTH];
        for (int c = 0; c < HTPA_WIDTH; c++) {
            float m = tmp[r0 * HTPA_WIDTH + c];
            for (int y = r0 + 1; y <= r1; y++) {
                float v = tmp[y * HTPA_WIDTH + c];
                if (v < m) m = v;
            }
            out_row[c] = m;
        }
    }
}

static inline void sat_box_sum(int y0, int x0, int y1, int x1, float *out_sum, int *out_area)
{
    if (y0 < 0) y0 = 0;
    if (x0 < 0) x0 = 0;
    if (y1 > HTPA_HEIGHT) y1 = HTPA_HEIGHT;
    if (x1 > HTPA_WIDTH)  x1 = HTPA_WIDTH;
    const int stride = HTPA_WIDTH + 1;
    *out_sum = s_sat[y1 * stride + x1]
             - s_sat[y0 * stride + x1]
             - s_sat[y1 * stride + x0]
             + s_sat[y0 * stride + x0];
    *out_area = (y1 - y0) * (x1 - x0);
}

static inline float sat_ring_mean(int r, int c, int r_in, int r_out)
{
    float so, si;
    int ao, ai;
    sat_box_sum(r - r_out, c - r_out, r + r_out + 1, c + r_out + 1, &so, &ao);
    sat_box_sum(r - r_in,  c - r_in,  r + r_in + 1,  c + r_in + 1,  &si, &ai);
    int cnt = ao - ai;
    return (cnt > 0) ? ((so - si) / (float)cnt) : 0.0f;
}

// Stage 3: Rotational-Invariant Morphological Warm Confidence + Valley Guard (SPOT & NGHT)
// - e = erode_diamond_r3(x): tests whether a broad >=7 px warm interior fits at ANY orientation (0/22.5/45/90 deg)
// - u = max(0, x - dilate_11x11(e)): suppresses broad sunlit canopies & their blurred/oblique edges completely,
//   while retaining 100% response on 1-2 px fingers, compact animals, human heads/torsos, and 1-px specks.
// - v = max(0, close_3x3(x) - x): identifies cool 1-px air valleys between fingers so chroma never bridges gaps.
// - A = ramp(u / (ku * sigma) - 1) * (1 - ramp(v / (kv * sigma) - 1)), calibrated to 99.9th noise percentiles.
static void compute_warm_confidence(const float *src, float *conf_out, bool compute_beacon_snr)
{
    // 1. Radius-3 Manhattan diamond erosion via 3 sequential 5-neighbor cross passes: src -> a -> b -> a
    morph_erode_cross1(src, s_morph_a);
    morph_erode_cross1(s_morph_a, s_morph_b);
    morph_erode_cross1(s_morph_b, s_morph_a);

    // 2. Separable 11x11 dilation (rad=5) of e -> s_morph_u
    morph_dilate_box(s_morph_a, s_morph_b, s_morph_u, 5);
    for (int i = 0; i < HTPA_PIXELS; i++) {
        float u = src[i] - s_morph_u[i];
        s_morph_u[i] = (u > 0.0f) ? u : 0.0f;
    }

    // 3. 3x3 morphological closing (dilate3 -> erode3) for 1-px cool-valley suppression -> s_morph_a
    morph_dilate_box(src, s_morph_b, s_morph_a, 1);
    morph_erode_box(s_morph_a, s_morph_b, s_morph_a, 1);

    // 4. Calibrated per-pixel confidence A[i] in [0, 1]
    for (int i = 0; i < HTPA_PIXELS; i++) {
        float sig = SIGMA_BASE_C * s_corner_noise_w[i];
        float u = s_morph_u[i];
        float v = s_morph_a[i] - src[i];
        if (v < 0.0f) v = 0.0f;

        float ru = clampf(u / (MORPH_KU * sig) - 1.0f, 0.0f, 1.0f);
        float rv = clampf(v / (MORPH_KV * sig) - 1.0f, 0.0f, 1.0f);
        conf_out[i] = ru * (1.0f - rv);
    }

    if (compute_beacon_snr) {
        const int stride = HTPA_WIDTH + 1;
        for (int i = 0; i < stride; i++) {
            s_sat[i] = 0.0f;
            s_sat[i * stride] = 0.0f;
        }
        for (int r = 0; r < HTPA_HEIGHT; r++) {
            float row_acc = 0.0f;
            for (int c = 0; c < HTPA_WIDTH; c++) {
                row_acc += src[r * HTPA_WIDTH + c];
                s_sat[(r + 1) * stride + (c + 1)] = s_sat[r * stride + (c + 1)] + row_acc;
            }
        }
        for (int r = 0; r < HTPA_HEIGHT; r++) {
            for (int c = 0; c < HTPA_WIDTH; c++) {
                int idx = r * HTPA_WIDTH + c;
                float bg_ring = sat_ring_mean(r, c, 1, 2);
                float d_fine = src[idx] - bg_ring;
                float sig = SIGMA_BASE_C * s_corner_noise_w[idx];
                // Gate speck SNR by morphological confidence so broad canopy corners never false-trigger
                s_local_snr[idx] = (conf_out[idx] >= 0.45f) ? (d_fine / sig) : 0.0f;
            }
        }
    }
}

static void run_salient_pipeline(thermal_dsp_out_t *out, bool advance_state)
{
    const view_preset_t *p = &s_presets[s_view];
    if (s_iir_primed) {
        memcpy(out->filtered_c, s_iir_c, sizeof(out->filtered_c));
    }

    // 1. Sort filtered temperatures directly (no Nyquist-destroying bilateral blur)
    memcpy(s_sort_scratch, out->filtered_c, sizeof(s_sort_scratch));
    sort_floats(s_sort_scratch, HTPA_PIXELS);
    float median_c = 0.5f * (s_sort_scratch[511] + s_sort_scratch[512]);
    float f_max    = s_sort_scratch[HTPA_PIXELS - 1];

    // 2. Tone-mapping curve: Unified Slope-Limited PHE (INSP/SPOT/NGHT) or Decoupled Isotherm (DRFT)
    if (p->use_phe) {
        float lo_raw = s_sort_scratch[p->phe_low_idx];
        float hi_raw = f_max; // Hot top-end stays 100% unclipped for 1-px PCB shorts & specks

        float lo_target = lo_raw;
        float hi_target = fmaxf(hi_raw, lo_raw + p->min_span_c);

        float prev_lo = s_agc_min;
        float prev_hi = s_agc_max;

        if (!s_range_locked) {
            if (!s_agc_primed) {
                s_agc_min = lo_target;
                s_agc_max = hi_target;
                s_agc_primed = true;
            } else if (advance_state) {
                // Expand immediately to include new extrema; contract smoothly at PHE_LUT_ALPHA
                s_agc_min = (lo_target < s_agc_min)
                          ? lo_target
                          : (s_agc_min + PHE_LUT_ALPHA * (lo_target - s_agc_min));
                s_agc_max = (hi_target > s_agc_max)
                          ? hi_target
                          : (s_agc_max + PHE_LUT_ALPHA * (hi_target - s_agc_max));
                if (s_agc_max < s_agc_min + p->min_span_c) {
                    s_agc_max = s_agc_min + p->min_span_c;
                }
            }
        }

        const float span = fmaxf(s_agc_max - s_agc_min, p->min_span_c);
        const float bin_w = span / (float)THERMAL_PHE_BINS;
        const float inv_bin_w = 1.0f / bin_w;

        if (!s_range_locked && (!s_phe_primed || advance_state)) {
            build_phe_curve_from_samples(out->filtered_c, HTPA_PIXELS, s_agc_min, s_agc_max,
                                         p->max_gain_per_c, p->floor_resting,
                                         s_phe_edge_cdf);

            if (!s_phe_primed) {
                memcpy(s_phe_smooth_cdf, s_phe_edge_cdf, sizeof(s_phe_smooth_cdf));
                s_phe_primed = true;
            } else {
                // Resample previous smooth CDF in deg C with constant endpoint extension,
                // then take a pure convex blend (preserves 0 <= slope <= G identically with zero re-clamping!)
                float prev_bw = fmaxf((prev_hi - prev_lo) / (float)THERMAL_PHE_BINS, 1e-5f);
                float inv_prev_bw = 1.0f / prev_bw;
                float resampled[THERMAL_PHE_KNOTS];
                for (int k = 0; k < THERMAL_PHE_KNOTS; k++) {
                    float tk = s_agc_min + (float)k * bin_w;
                    float uo = clampf((tk - prev_lo) * inv_prev_bw, 0.0f, (float)THERMAL_PHE_BINS);
                    int idx_o = (int)floorf(uo);
                    if (idx_o >= THERMAL_PHE_BINS) idx_o = THERMAL_PHE_BINS - 1;
                    float fr_o = uo - (float)idx_o;
                    resampled[k] = s_phe_smooth_cdf[idx_o] * (1.0f - fr_o)
                                 + s_phe_smooth_cdf[idx_o + 1] * fr_o;
                }
                for (int k = 0; k < THERMAL_PHE_KNOTS; k++) {
                    s_phe_smooth_cdf[k] = resampled[k]
                                        + PHE_LUT_ALPHA * (s_phe_edge_cdf[k] - resampled[k]);
                }
            }
        }

        // Map filtered temperatures directly via O(1) piecewise-linear PHE lookup
        for (int i = 0; i < HTPA_PIXELS; i++) {
            float u = clampf((out->filtered_c[i] - s_agc_min) * inv_bin_w, 0.0f, (float)THERMAL_PHE_BINS);
            int idx = (int)floorf(u);
            if (idx >= THERMAL_PHE_BINS) idx = THERMAL_PHE_BINS - 1;
            float frac = u - (float)idx;
            out->saliency_32[i] = s_phe_smooth_cdf[idx] * (1.0f - frac)
                                + s_phe_smooth_cdf[idx + 1] * frac;
        }
        out->tone_cdf = s_phe_smooth_cdf;
    } else {
        // Draft mode: T_ref / room-median anchored decoupled cold/warm linear isotherm
        // Cold half [0.0..0.5] preserves full draft sensitivity even when a warm hand enters;
        // Warm half [0.5..1.0] scales cleanly to T_max so warm anatomy never clips into a flat orange stub.
        float ref = s_has_tref ? s_tref_c : median_c;
        if (!s_range_locked) {
            float target_L = fmaxf(1.2f, ref - s_sort_scratch[2]);
            float target_H = fmaxf(0.6f, f_max - ref);
            float target_min = ref - target_L;
            float target_max = ref + target_H;

            if (!s_agc_primed) {
                s_agc_min = target_min;
                s_agc_max = target_max;
                s_agc_primed = true;
            } else if (advance_state) {
                s_agc_min = (target_min < s_agc_min)
                          ? target_min
                          : (s_agc_min + 0.14f * (target_min - s_agc_min));
                s_agc_max = (target_max > s_agc_max)
                          ? target_max
                          : (s_agc_max + 0.14f * (target_max - s_agc_max));
            }
        }

        float L = fmaxf(ref - s_agc_min, 0.6f);
        float H = fmaxf(s_agc_max - ref, 0.6f);
        float inv_L = 0.5f / L;
        float inv_H = 0.5f / H;
        for (int i = 0; i < HTPA_PIXELS; i++) {
            float d = out->filtered_c[i] - ref;
            float b = 0.5f + ((d < 0.0f) ? (d * inv_L) : (d * inv_H));
            out->saliency_32[i] = clampf(b, 0.0f, 1.0f);
        }
        out->tone_cdf = NULL;
    }

    // 3. Rotational-Invariant Morphological Warm Confidence (only computed when needed by SPOT/NGHT)
    if (p->spot_color_pop || p->night_spotlight || p->enable_beacon) {
        compute_warm_confidence(out->filtered_c, out->anomaly_32, p->enable_beacon);

        memcpy(s_sort_scratch, out->anomaly_32, sizeof(s_sort_scratch));
        sort_floats(s_sort_scratch, HTPA_PIXELS);
        float a_top = fmaxf(s_sort_scratch[HTPA_PIXELS - 3], 0.75f * s_sort_scratch[HTPA_PIXELS - 1]);
        if (!s_salience_primed) {
            s_scene_salience = a_top;
            s_salience_primed = true;
        } else if (advance_state) {
            s_scene_salience += 0.22f * (a_top - s_scene_salience);
        }
        out->scene_salience = s_scene_salience;
    } else {
        memset(out->anomaly_32, 0, sizeof(out->anomaly_32));
        out->scene_salience = 0.0f;
    }

    // 4. Night mode strictly-monotonic non-suppressing spotlight: b' = b + 0.5*A*b*(1-b)
    //    (SPOT keeps pure PHE brightness in out->saliency_32 and applies chroma via 2D LUT at render time)
    if (p->night_spotlight) {
        for (int i = 0; i < HTPA_PIXELS; i++) {
            float b = out->saliency_32[i];
            float a = out->anomaly_32[i];
            out->saliency_32[i] = clampf(b + 0.5f * a * b * (1.0f - b), 0.0f, 1.0f);
        }
    }

    // 5. Hysteresis-stabilized warm-target HUD beacon for Night mode
    out->beacon_active = false;
    out->beacon_x = 0;
    out->beacon_y = 0;
    out->beacon_c = 0.0f;
    out->beacon_snr = 0.0f;

    if (p->enable_beacon) {
        float best_snr = 0.0f;
        int best_r = 16, best_c = 16;
        for (int r = 1; r < HTPA_HEIGHT - 1; r++) {
            for (int c = 1; c < HTPA_WIDTH - 1; c++) {
                int idx = r * HTPA_WIDTH + c;
                float snr = s_local_snr[idx];
                if (s_prev_beacon && snr > 0.0f) {
                    int dr = r - (int)s_prev_by;
                    int dc = c - (int)s_prev_bx;
                    if (dr * dr + dc * dc <= 4) {
                        snr += 0.65f;
                    }
                }
                if (snr > best_snr) {
                    best_snr = snr;
                    best_r = r;
                    best_c = c;
                }
            }
        }
        float raw_best_snr = s_local_snr[best_r * HTPA_WIDTH + best_c];
        float raw_best_c   = out->filtered_c[best_r * HTPA_WIDTH + best_c];
        float snr_thresh   = s_prev_beacon ? 3.2f : 4.2f;
        float dt_thresh    = s_prev_beacon ? 1.0f : 1.4f;
        if (raw_best_snr >= snr_thresh && (raw_best_c - median_c) >= dt_thresh) {
            out->beacon_active = true;
            out->beacon_x      = (uint8_t)best_c;
            out->beacon_y      = (uint8_t)best_r;
            out->beacon_c      = raw_best_c;
            out->beacon_snr    = raw_best_snr;
            if (advance_state) {
                s_prev_beacon = true;
                s_prev_bx     = (uint8_t)best_c;
                s_prev_by     = (uint8_t)best_r;
            }
        } else if (advance_state) {
            s_prev_beacon = false;
        }
    }

    // 6. Populate output metadata
    out->median_c = median_c;
    out->center_c = 0.25f * (out->filtered_c[15 * 32 + 15] + out->filtered_c[15 * 32 + 16]
                           + out->filtered_c[16 * 32 + 15] + out->filtered_c[16 * 32 + 16]);
    out->disp_min_c    = s_agc_min;
    out->disp_max_c    = s_agc_max;
    out->range_locked  = s_range_locked;
    out->expose_locked = s_expose_locked;
    out->expose_x      = s_expose_x;
    out->expose_y      = s_expose_y;
    out->has_tref      = s_has_tref;
    out->tref_x        = s_tref_x;
    out->tref_y        = s_tref_y;
    out->tref_c        = s_has_tref ? s_tref_c : median_c;
    out->palette_lut   = get_view_palette(s_view);
    out->view          = s_view;

    // 7. Pass 1 horizontal upscaling (32x32 -> 32x240)
    //    Brightness uses 4-tap Q12 Clamped Catmull-Rom Cubic; SPOT confidence uses 2-tap Q8 Bilinear.
    const float q8_scale = 255.0f * 256.0f;
    for (int i = 0; i < HTPA_PIXELS; i++) {
        int32_t v = (int32_t)(out->saliency_32[i] * q8_scale + 0.5f);
        if (v < 0) v = 0;
        if (v > (255 << 8)) v = (255 << 8);
        s_q8_grid[i] = v;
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

    if (p->spot_color_pop) {
        uint8_t conf_row[HTPA_WIDTH];
        for (int r = 0; r < HTPA_HEIGHT; r++) {
            const float *ar = &out->anomaly_32[r * HTPA_WIDTH];
            for (int c = 0; c < HTPA_WIDTH; c++) {
                int v = (int)(clampf(ar[c], 0.0f, 1.0f) * 255.0f + 0.5f);
                conf_row[c] = (uint8_t)v;
            }
            uint8_t *dst_c = &s_horiz_conf_q8[r * VIEWPORT_SIZE];
            for (int x = 0; x < VIEWPORT_SIZE; x++) {
                int w1 = (int)s_lin_w1[x];
                int w0 = 256 - w1;
                int v = (int)conf_row[s_lin_i0[x]] * w0 + (int)conf_row[s_lin_i1[x]] * w1 + 128;
                dst_c[x] = (uint8_t)(v >> 8);
            }
        }
    }
}

void thermal_dsp_process(const htpa_frame_t *in, thermal_dsp_out_t *out)
{
    const view_preset_t *p = &s_presets[s_view];

    // 1. Sanitize dead/corrupt pixels and extract raw native MIN/MAX
    sanitize_frame(in->temp_c, s_corr_buf);

    float raw_min = 1e9f, raw_max = -1e9f;
    uint8_t min_x = 0, min_y = 0, max_x = 0, max_y = 0;
    for (int i = 0; i < HTPA_PIXELS; i++) {
        float t = s_corr_buf[i];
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

    // 2. Exact Variance-Tracked Temporal IIR with p=0.001 Gaussian Innovation Reset Gate
    //    - Stationary pixels settle to P_inf = (a/(2-a))*R (e.g. 0.05 C center sigma in INSPECT).
    //    - Moving 1-px fingers exceed d^2 > 3.291^2*(R+P) and reset instantly (a = 1.0, zero smear!).
    if (!s_iir_enabled || !s_iir_primed) {
        memcpy(s_iir_c, s_corr_buf, sizeof(s_iir_c));
        memcpy(s_iir_var, s_meas_var, sizeof(s_iir_var));
        s_iir_primed = true;
    } else {
        const float a_s = p->alpha_steady;
        const float oma = 1.0f - a_s;
        const float oma2 = oma * oma;
        const float a2   = a_s * a_s;
        for (int i = 0; i < HTPA_PIXELS; i++) {
            float raw = s_corr_buf[i];
            float d = raw - s_iir_c[i];
            float r_var = s_meas_var[i];
            float p_var = s_iir_var[i];
            if ((d * d) > IIR_RESET_Z2 * (r_var + p_var)) {
                s_iir_c[i]   = raw;
                s_iir_var[i] = r_var;
            } else {
                s_iir_c[i]  += a_s * d;
                s_iir_var[i] = oma2 * p_var + a2 * r_var;
            }
        }
    }

    memcpy(out->filtered_c, s_iir_c, sizeof(out->filtered_c));
    out->raw_min_c = raw_min;
    out->raw_max_c = raw_max;
    out->raw_min_x = min_x;
    out->raw_min_y = min_y;
    out->raw_max_x = max_x;
    out->raw_max_y = max_y;

    run_salient_pipeline(out, true);
}

void thermal_dsp_remap(thermal_dsp_out_t *out)
{
    run_salient_pipeline(out, false);
}

void thermal_dsp_render_strip(const thermal_dsp_out_t *dsp,
                              uint16_t *strip_buf,
                              int strip_y0,
                              int strip_h)
{
    const uint16_t *lut = dsp->palette_lut;
    const bool is_spot = (dsp->view == THERMAL_VIEW_SPOT);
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

        if (is_spot) {
            const uint8_t *c0 = &s_horiz_conf_q8[(int)s_lin_i0[vy] * VIEWPORT_SIZE];
            const uint8_t *c1 = &s_horiz_conf_q8[(int)s_lin_i1[vy] * VIEWPORT_SIZE];
            const int cw1 = (int)s_lin_w1[vy];
            const int cw0 = 256 - cw1;

            for (int x = 0; x < VIEWPORT_SIZE; x++) {
                int32_t v = (int32_t)r0[x] * wy0
                          + (int32_t)r1[x] * wy1
                          + (int32_t)r2[x] * wy2
                          + (int32_t)r3[x] * wy3
                          + (1 << 19);
                int32_t bi = (v > 0) ? (v >> 20) : 0;
                if (bi > 255) bi = 255;

                int cv = ((int)c0[x] * cw0 + (int)c1[x] * cw1 + 128) >> 8;
                int ci = (cv * (SPOT_CONF_LEVELS - 1) + 127) / 255;
                if (ci < 0) ci = 0;
                if (ci >= SPOT_CONF_LEVELS) ci = SPOT_CONF_LEVELS - 1;
                dst[x] = s_pal_spot_2d[bi][ci];
            }
        } else {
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
}
