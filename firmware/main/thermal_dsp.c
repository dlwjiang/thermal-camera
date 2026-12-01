#include "thermal_dsp.h"
#include "board_config.h"
#include "st7789_dma.h"

#include <math.h>
#include <string.h>

#define VIEWPORT_Y0       0
#define VIEWPORT_SIZE     BOARD_VIEWPORT_SIZE
#define NUC_FRAME_COUNT   8
#define MOG_K             3

// View-specific DSP & Salient Contrast preset
typedef struct {
    float alpha_steady;          // Temporal IIR weight when stationary
    float alpha_fast;            // Temporal IIR weight on fast motion
    float gate_sigma;            // Motion gate threshold (in local noise sigmas)
    float bilateral_sigma_c;     // Edge-preserving 3x3 Padé bilateral range sigma (deg C)
    float detail_gain_per_c;     // Noise-gated Digital Detail Enhancement boost ([0,1] / deg C)
    float detail_deadzone_sigma; // Soft noise shrinkage threshold in local sigmas
    bool  use_phe;               // True: Gain-Capped PHE; False: Draft T_ref linear isotherm
    int   phe_low_idx;           // Sorted index (0..1023) for lower temperature anchor
    uint16_t plateau_count;      // Max histogram votes per bin (prevents background hogging)
    float max_gain_per_c;        // Max normalized base contrast per 1 deg C (kills empty-wall static)
    float floor_resting;         // Resting floor factor when uniform wall shrinks total PHE span
    float min_span_c;            // Minimum temperature window (deg C)
    bool  auto_spotlight;        // True: apply monotonic salience spotlight in THERMAL_SALIENCE_AUTO
    bool  enable_beacon;         // True: run hysteresis-stabilized warm-target HUD beacon
} view_preset_t;

static const view_preset_t s_presets[THERMAL_VIEW_COUNT] = {
    [THERMAL_VIEW_INSPECT] = {
        .alpha_steady          = 0.16f,  // Calm steady-state (~0.06 C effective NETD), instant motion unlock
        .alpha_fast            = 0.80f,
        .gate_sigma            = 2.4f,
        .bilateral_sigma_c     = 0.85f,  // Separates smooth thermal base from crisp fine detail
        .detail_gain_per_c     = 0.14f,  // Sharpens PCB traces, studs, veins & silhouettes
        .detail_deadzone_sigma = 1.35f,  // Keeps uniform flat walls free of high-freq speckle
        .use_phe               = true,
        .phe_low_idx           = 10,     // p01 low clip; hot top-end stays 100% unclipped!
        .plateau_count         = 18,     // ~1.75% of 1024 px
        .max_gain_per_c        = 0.35f,  // ~89 palette levels / deg C ceiling
        .floor_resting         = 0.28f,  // Calm dark-plum resting tone on uniform indoor walls
        .min_span_c            = 3.0f,
        .auto_spotlight        = false,  // Keep Inspect strictly monotonic/quantitative by default
        .enable_beacon         = false,
    },
    [THERMAL_VIEW_DRAFT] = {
        .alpha_steady          = 0.10f,  // Deep steady averaging (~0.04 C effective NETD)
        .alpha_fast            = 0.65f,
        .gate_sigma            = 2.2f,
        .bilateral_sigma_c     = 0.45f,
        .detail_gain_per_c     = 0.08f,  // Crisp cold air-leak seams without wall grain
        .detail_deadzone_sigma = 1.50f,
        .use_phe               = false,  // Bidirectional linear delta-T anchored at T_ref / median
        .phe_low_idx           = 2,
        .plateau_count         = 24,
        .max_gain_per_c        = 0.55f,
        .floor_resting         = 0.50f,
        .min_span_c            = 1.8f,
        .auto_spotlight        = false,
        .enable_beacon         = false,
    },
    [THERMAL_VIEW_NIGHT] = {
        .alpha_steady          = 0.42f,  // Low pan latency in dark park / trail
        .alpha_fast            = 0.90f,
        .gate_sigma            = 2.0f,
        .bilateral_sigma_c     = 0.80f,
        .detail_gain_per_c     = 0.14f,
        .detail_deadzone_sigma = 1.30f,
        .use_phe               = true,
        .phe_low_idx           = 40,     // p04 low clip parks cold sky & foliage in true #000000 black
        .plateau_count         = 18,
        .max_gain_per_c        = 0.35f,
        .floor_resting         = 0.12f,  // Empty uniform night scenes rest inside #000000 black plateau
        .min_span_c            = 3.0f,
        .auto_spotlight        = true,   // Full salient target spotlight (handheld DoG + auto-still MoG)
        .enable_beacon         = true,
    },
};

// MoG & Salience constants
#define PHE_LUT_ALPHA          0.18f
#define MOG_WARMUP_FRAMES      30U
#define MOG_ALPHA_WARMUP       0.08f
#define MOG_ALPHA_BG_CRUISE    0.0020f
#define MOG_ALPHA_FG_CRUISE    0.0004f
#define MOG_BG_WEIGHT_THRESH   0.20f
#define MOG_Z_MATCH            2.5f
#define MOG_Z_ONSET            2.5f
#define MOG_Z_FULL             6.5f
#define MOG_MIN_VAR_C2         0.04f
#define MOG_MAX_VAR_C2         9.0f
#define WARM_POLARITY_SCALE    1.0f
#define COLD_POLARITY_SCALE    0.35f
#define BG_SUPPRESS_GAMMA      0.35f
#define SALIENCY_LIFT_GAIN     0.65f

// Static internal-SRAM working buffers (zero heap churn, zero stack pressure)
static float s_iir_c[HTPA_PIXELS];
static float s_nuc_off[HTPA_PIXELS];
static float s_nuc_accum[HTPA_PIXELS];
static float s_corner_noise_w[HTPA_PIXELS]; // cos^4 optical noise compensation weight
static float s_corr_buf[HTPA_PIXELS];
static float s_base_c[HTPA_PIXELS];
static float s_detail_c[HTPA_PIXELS];
static float s_sort_scratch[HTPA_PIXELS];
static float s_local_snr[HTPA_PIXELS];
static float s_sat[(HTPA_HEIGHT + 1) * (HTPA_WIDTH + 1)]; // 33x33 integral image (4.3 KB)
static int32_t s_q8_grid[HTPA_PIXELS];

// Per-pixel K=3 Online EM Mixture-of-Gaussians background model (36 KB internal SRAM)
static float s_mog_w[MOG_K][HTPA_PIXELS];
static float s_mog_mu[MOG_K][HTPA_PIXELS];
static float s_mog_var[MOG_K][HTPA_PIXELS];
static uint32_t s_mog_frame_cnt = 0;
static uint32_t s_still_frames  = 0;
static float    s_quiet_frac    = 1.0f;

// PHE & Salience state
static uint16_t s_phe_hist[THERMAL_PHE_BINS];
static float    s_phe_edge_cdf[THERMAL_PHE_KNOTS];
static float    s_phe_smooth_cdf[THERMAL_PHE_KNOTS];
static bool     s_phe_primed = false;
static bool     s_salience_primed = false;
static float    s_scene_salience = 0.0f;

// Temporal IIR & mode flags
static float s_sigma_est = 0.18f;
static bool  s_iir_primed = false;
static bool  s_iir_enabled = true;
static thermal_salience_mode_t s_salience_mode = THERMAL_SALIENCE_AUTO;

// AGC window state
static thermal_view_t s_view = THERMAL_VIEW_INSPECT;
static bool  s_range_locked = false;
static float s_agc_min = 20.0f;
static float s_agc_max = 32.0f;
static bool  s_agc_primed = false;

// Beacon hysteresis state
static bool    s_prev_beacon = false;
static uint8_t s_prev_bx = 16, s_prev_by = 16;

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
static uint8_t s_bs_idx[VIEWPORT_SIZE][4];
static int16_t s_bs_w[VIEWPORT_SIZE][4];
// Pass-1 horizontal cubic intermediate buffer (32 rows x 240 cols, clamped Q8 = 15,360 B internal SRAM)
static uint16_t s_horiz_q8[HTPA_HEIGHT * VIEWPORT_SIZE];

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

void thermal_dsp_reset_scene_calibration(void)
{
    s_mog_frame_cnt   = 0;
    s_still_frames    = 0;
    s_phe_primed      = false;
    s_agc_primed      = false;
    s_salience_primed = false;
    s_scene_salience  = 0.0f;
    s_prev_beacon     = false;
    memset(s_mog_w, 0, sizeof(s_mog_w));
    memset(s_mog_mu, 0, sizeof(s_mog_mu));
    memset(s_mog_var, 0, sizeof(s_mog_var));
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

    // 3. Night palette: True-black cold foliage/sky -> Deep Red -> Amber-Orange warm pop
    // Zero blue channel! Preserves human scotopic dark adaptation.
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
    for (int r = 0; r < 32; r++) {
        float dy = ((float)r - 15.5f) / 15.5f;
        for (int c = 0; c < 32; c++) {
            float dx = ((float)c - 15.5f) / 15.5f;
            float r2 = dx * dx + dy * dy;
            s_corner_noise_w[r * 32 + c] = 1.0f + 0.32f * r2;
        }
    }

    memset(s_nuc_off, 0, sizeof(s_nuc_off));
    s_nuc_active = false;
    s_nuc_capturing = false;
    s_nuc_count = 0;
    s_nuc_rms_c = 0.0f;
    s_iir_primed = false;
    s_iir_enabled = true;
    s_salience_mode = THERMAL_SALIENCE_AUTO;
    s_range_locked = false;
    s_sigma_est = 0.18f;
    thermal_dsp_reset_scene_calibration();
}

void thermal_dsp_set_view(thermal_view_t view)
{
    if (view >= THERMAL_VIEW_COUNT) view = THERMAL_VIEW_INSPECT;
    s_view = view;
    s_range_locked = false;
    s_agc_primed = false;
    s_phe_primed = false;
    s_salience_primed = false;
    s_scene_salience = 0.0f;
    s_prev_beacon = false;
    if (view == THERMAL_VIEW_DRAFT) {
        s_has_tref = false; // Auto-seed T_ref from scene median until user taps wall
    }
}

thermal_view_t thermal_dsp_get_view(void)
{
    return s_view;
}

void thermal_dsp_set_salience_mode(thermal_salience_mode_t mode)
{
    if (mode > THERMAL_SALIENCE_STATIONARY_MOG) mode = THERMAL_SALIENCE_AUTO;
    if (s_salience_mode != mode) {
        s_salience_mode = mode;
        s_salience_primed = false;
        s_scene_salience = 0.0f;
        if (mode == THERMAL_SALIENCE_STATIONARY_MOG) {
            s_mog_frame_cnt = 0;
        }
    }
}

thermal_salience_mode_t thermal_dsp_get_salience_mode(void)
{
    return s_salience_mode;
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

static void apply_nuc_from_mean_grid(const float *mean_grid)
{
    memcpy(s_sort_scratch, mean_grid, sizeof(s_sort_scratch));
    sort_floats(s_sort_scratch, HTPA_PIXELS);
    float med_all = 0.5f * (s_sort_scratch[511] + s_sort_scratch[512]);

    float sum_sq = 0.0f;
    for (int i = 0; i < HTPA_PIXELS; i++) {
        float off = clampf(mean_grid[i] - med_all, -3.0f, 3.0f);
        s_nuc_off[i] = off;
        sum_sq += off * off;
    }
    s_nuc_rms_c = sqrtf(sum_sq * (1.0f / (float)HTPA_PIXELS));
    s_nuc_capturing = false;
    s_nuc_active = true;
    s_iir_primed = false;
    thermal_dsp_reset_scene_calibration();
}

void thermal_dsp_calibrate_flat_field(const float *frames_c, int num_frames)
{
    if (!frames_c || num_frames <= 0) return;
    memset(s_nuc_accum, 0, sizeof(s_nuc_accum));
    for (int f = 0; f < num_frames; f++) {
        const float *fr = frames_c + (size_t)f * HTPA_PIXELS;
        for (int i = 0; i < HTPA_PIXELS; i++) {
            float v = fr[i];
            if (isfinite(v) && v >= -40.0f && v <= 300.0f) {
                s_nuc_accum[i] += v;
            }
        }
    }
    float inv_m = 1.0f / (float)num_frames;
    for (int i = 0; i < HTPA_PIXELS; i++) {
        s_nuc_accum[i] *= inv_m;
    }
    apply_nuc_from_mean_grid(s_nuc_accum);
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
        thermal_dsp_clear_nuc();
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
    s_iir_primed = false;
    thermal_dsp_reset_scene_calibration();
}

bool thermal_dsp_is_nuc_active(void)
{
    return s_nuc_active;
}

void thermal_dsp_reset_filter(void)
{
    s_iir_primed = false;
    thermal_dsp_reset_scene_calibration();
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
                                   : out->center_c;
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

static inline bool is_valid_temp_c(float t)
{
    return isfinite(t) && (t >= -40.0f) && (t <= 300.0f);
}

// Stage 0: Sanitize invalid/dead pixels via order-independent 3x3 valid neighbor median, then subtract NUC
static void sanitize_and_apply_nuc(const float *raw_in, float *clean_out)
{
    bool any_bad = false;
    for (int i = 0; i < HTPA_PIXELS; i++) {
        if (!is_valid_temp_c(raw_in[i])) {
            any_bad = true;
            break;
        }
    }

    if (!any_bad) {
        for (int i = 0; i < HTPA_PIXELS; i++) {
            clean_out[i] = raw_in[i] - (s_nuc_active ? s_nuc_off[i] : 0.0f);
        }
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
            clean_out[idx] = val - (s_nuc_active ? s_nuc_off[idx] : 0.0f);
        }
    }
}

// Stage 1: Exact 3x3 spatial Gaussian + 2nd-order Padé Gaussian range bilateral base/detail split
static void compute_bilateral_base_detail(const float *src, float sigma_range_c)
{
    static const float ws[3][3] = {
        { 0.36787944f, 0.60653066f, 0.36787944f },
        { 0.60653066f, 1.00000000f, 0.60653066f },
        { 0.36787944f, 0.60653066f, 0.36787944f },
    };
    const float inv_2sr2 = 1.0f / (2.0f * sigma_range_c * sigma_range_c);

    for (int r = 0; r < HTPA_HEIGHT; r++) {
        int ys[3] = { (r > 0) ? (r - 1) : 0, r, (r < HTPA_HEIGHT - 1) ? (r + 1) : (HTPA_HEIGHT - 1) };
        for (int c = 0; c < HTPA_WIDTH; c++) {
            int xs[3] = { (c > 0) ? (c - 1) : 0, c, (c < HTPA_WIDTH - 1) ? (c + 1) : (HTPA_WIDTH - 1) };
            float tc = src[r * HTPA_WIDTH + c];
            float sw = 0.0f;
            float swt = 0.0f;

            for (int ky = 0; ky < 3; ky++) {
                const float *row_p = &src[ys[ky] * HTPA_WIDTH];
                for (int kx = 0; kx < 3; kx++) {
                    float tn = row_p[xs[kx]];
                    float d = tn - tc;
                    float u = d * d * inv_2sr2;
                    // 2nd-order Padé reciprocal exp(-u) ~= 1 / (1 + u + 0.5*u^2): steep O(1/d^4) stop, zero expf()
                    float wr = 1.0f / (1.0f + u + 0.5f * u * u);
                    float w = ws[ky][kx] * wr;
                    sw += w;
                    swt += w * tn;
                }
            }
            float base = swt / sw;
            s_base_c[r * HTPA_WIDTH + c] = base;
            s_detail_c[r * HTPA_WIDTH + c] = tc - base;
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

// Stage 3 Mode B: 3-Scale Integral Hollow-Ring Center-Surround DoG (preserves 100% of 1-px specks + non-hollowing)
static void compute_moving_local_anomaly(const float *src, float *anomaly_out)
{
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
            float tc = src[idx];
            float c3_sum;
            int c3_area;
            sat_box_sum(r - 1, c - 1, r + 2, c + 2, &c3_sum, &c3_area);
            float c3 = c3_sum / (float)c3_area;

            float core_fine = (tc > c3) ? tc : c3;
            float bg_fine   = sat_ring_mean(r, c, 1, 2); // 5x5 \ 3x3 ring (1-2 px distant specks)
            float bg_mid    = sat_ring_mean(r, c, 3, 5); // 11x11 \ 7x7 ring (human head/torso)
            float bg_wide   = sat_ring_mean(r, c, 5, 9); // 19x19 \ 11x11 ring (prevents close-up hollowing)

            float d_fine = core_fine - bg_fine;
            float d_mid  = c3 - bg_mid;
            float d_wide = 0.45f * (c3 - bg_wide);

            s_sort_scratch[idx] = fabsf(tc - bg_fine) / s_corner_noise_w[idx];

            float best = 0.0f;
            if (d_fine > best) best = d_fine;
            if (d_mid  > best) best = d_mid;
            if (d_wide > best) best = d_wide;
            anomaly_out[idx] = best;
            s_local_snr[idx] = d_fine;
        }
    }

    // Robust MAD background contrast floor (immune to bright targets in scene)
    sort_floats(s_sort_scratch, HTPA_PIXELS);
    float mad_sigma = s_sort_scratch[512] * 1.4826f;
    if (mad_sigma < 0.14f) mad_sigma = 0.14f;

    float onset_base = fmaxf(0.55f, 3.0f * mad_sigma);
    float span_base  = fmaxf(2.20f, 5.0f * mad_sigma);

    for (int i = 0; i < HTPA_PIXELS; i++) {
        float cw = 0.65f + 0.35f * s_corner_noise_w[i];
        float d_best = anomaly_out[i];
        s_local_snr[i] = s_local_snr[i] / (mad_sigma * s_corner_noise_w[i]);
        anomaly_out[i] = clampf((d_best - onset_base * cw) / (span_base * cw), 0.0f, 1.0f);
    }
}

// Stage 3 Mode A: Protected K=3 Per-Pixel Online EM Mixture of Gaussians
static bool compute_stationary_mog_anomaly(const float *src, float *anomaly_out, bool advance_state)
{
    bool reset_triggered = false;

    if (s_mog_frame_cnt == 0) {
        for (int i = 0; i < HTPA_PIXELS; i++) {
            s_mog_w[0][i]   = 1.0f;
            s_mog_mu[0][i]  = src[i];
            s_mog_var[0][i] = 0.25f;
            for (int k = 1; k < MOG_K; k++) {
                s_mog_w[k][i]   = 0.0f;
                s_mog_mu[k][i]  = src[i];
                s_mog_var[k][i] = 0.25f;
            }
            anomaly_out[i] = 0.0f;
            s_local_snr[i] = 0.0f;
        }
        if (advance_state) {
            s_mog_frame_cnt = 1;
        }
        return false;
    }

    // Step 3A.1: Evaluate Z-scores BEFORE parameter update across established background modes (w >= 0.20)
    int shifted_cnt = 0;
    float warmup_gate = clampf(((float)s_mog_frame_cnt - 5.0f) * 0.1f, 0.0f, 1.0f);

    for (int i = 0; i < HTPA_PIXELS; i++) {
        float min_z_raw = 1e9f;
        float min_z_pol = 1e9f;
        float best_signed_z = 0.0f;

        for (int k = 0; k < MOG_K; k++) {
            if (s_mog_w[k][i] >= MOG_BG_WEIGHT_THRESH) {
                float delta = src[i] - s_mog_mu[k][i];
                float inv_sig = 1.0f / sqrtf(s_mog_var[k][i]);
                float z_raw = fabsf(delta) * inv_sig;
                float pol = (delta >= 0.0f) ? WARM_POLARITY_SCALE : COLD_POLARITY_SCALE;
                float z_pol = pol * z_raw;
                if (z_raw < min_z_raw) {
                    min_z_raw = z_raw;
                    best_signed_z = delta * inv_sig;
                }
                if (z_pol < min_z_pol) {
                    min_z_pol = z_pol;
                }
            }
        }

        if (min_z_raw > 3.5f) {
            shifted_cnt++;
        }
        s_local_snr[i] = best_signed_z;
        anomaly_out[i] = warmup_gate * clampf((min_z_pol - MOG_Z_ONSET) * (1.0f / (MOG_Z_FULL - MOG_Z_ONSET)),
                                              0.0f, 1.0f);
    }

    // Step 3A.2: Global camera-bump / scene-shift detector (> 40% shifted pixels)
    if (shifted_cnt > (int)(0.40f * (float)HTPA_PIXELS)) {
        reset_triggered = true;
        for (int i = 0; i < HTPA_PIXELS; i++) {
            anomaly_out[i] = 0.0f;
            s_local_snr[i] = 0.0f;
            if (advance_state) {
                s_mog_w[0][i]   = 1.0f;
                s_mog_mu[0][i]  = src[i];
                s_mog_var[0][i] = 0.25f;
                for (int k = 1; k < MOG_K; k++) {
                    s_mog_w[k][i]   = 0.0f;
                    s_mog_mu[k][i]  = src[i];
                    s_mog_var[k][i] = 0.25f;
                }
            }
        }
        if (advance_state) {
            s_mog_frame_cnt = 1; // Set to 1 since state was just initialized to current frame
        }
        return reset_triggered;
    }

    if (!advance_state) {
        return false;
    }

    // Step 3A.3: Protected K=3 Online EM Update
    const bool is_warmup = (s_mog_frame_cnt < MOG_WARMUP_FRAMES);
    for (int i = 0; i < HTPA_PIXELS; i++) {
        // Order modes k0, k1, k2 by descending weight
        int ord[3] = { 0, 1, 2 };
        if (s_mog_w[ord[1]][i] > s_mog_w[ord[0]][i]) { int t = ord[0]; ord[0] = ord[1]; ord[1] = t; }
        if (s_mog_w[ord[2]][i] > s_mog_w[ord[1]][i]) { int t = ord[1]; ord[1] = ord[2]; ord[2] = t; }
        if (s_mog_w[ord[1]][i] > s_mog_w[ord[0]][i]) { int t = ord[0]; ord[0] = ord[1]; ord[1] = t; }

        int m = -1;
        for (int idx_k = 0; idx_k < MOG_K; idx_k++) {
            int k = ord[idx_k];
            if (s_mog_w[k][i] > 0.0f) {
                float z = fabsf(src[i] - s_mog_mu[k][i]) / sqrtf(s_mog_var[k][i]);
                if (z <= MOG_Z_MATCH) {
                    m = k;
                    break;
                }
            }
        }

        if (m != -1) {
            float lr = is_warmup ? MOG_ALPHA_WARMUP
                     : ((s_mog_w[m][i] >= MOG_BG_WEIGHT_THRESH) ? MOG_ALPHA_BG_CRUISE : MOG_ALPHA_FG_CRUISE);
            float w_sum = 0.0f;
            for (int k = 0; k < MOG_K; k++) {
                s_mog_w[k][i] = (1.0f - lr) * s_mog_w[k][i] + ((k == m) ? lr : 0.0f);
                w_sum += s_mog_w[k][i];
            }
            float inv_w = (w_sum > 1e-6f) ? (1.0f / w_sum) : 1.0f;
            for (int k = 0; k < MOG_K; k++) {
                s_mog_w[k][i] *= inv_w;
            }
            float diff = src[i] - s_mog_mu[m][i];
            s_mog_mu[m][i] += lr * diff;
            s_mog_var[m][i] = clampf((1.0f - lr) * s_mog_var[m][i] + lr * diff * diff,
                                     MOG_MIN_VAR_C2, MOG_MAX_VAR_C2);
        } else {
            // Seed weakest slot ord[2] so bimodal background slots ord[0] & ord[1] remain intact!
            int u = ord[2];
            s_mog_mu[u][i]  = src[i];
            s_mog_var[u][i] = 0.25f;
            const float seed_w = 0.05f;
            float keep_sum = s_mog_w[ord[0]][i] + s_mog_w[ord[1]][i];
            float scale = (keep_sum > 1e-6f) ? ((1.0f - seed_w) / keep_sum) : 0.475f;
            s_mog_w[ord[0]][i] *= scale;
            s_mog_w[ord[1]][i] *= scale;
            s_mog_w[u][i]       = seed_w;
        }
    }

    s_mog_frame_cnt++;
    return false;
}

static void run_salient_pipeline(thermal_dsp_out_t *out, bool advance_state)
{
    const view_preset_t *p = &s_presets[s_view];
    if (s_iir_primed) {
        memcpy(out->filtered_c, s_iir_c, sizeof(out->filtered_c));
    }

    // 1. Edge-preserving 3x3 Padé bilateral base/detail split on float32 Celsius grid
    compute_bilateral_base_detail(out->filtered_c, p->bilateral_sigma_c);

    // Estimate spatial high-frequency noise sigma via MAD of |T_detail|
    for (int i = 0; i < HTPA_PIXELS; i++) {
        s_sort_scratch[i] = fabsf(s_detail_c[i]) / s_corner_noise_w[i];
    }
    sort_floats(s_sort_scratch, HTPA_PIXELS);
    float det_sigma = s_sort_scratch[512] * 1.4826f;
    float base_noise_gate = fmaxf(0.03f, p->detail_deadzone_sigma * det_sigma);

    // Sort T_base to extract robust percentiles & scene median
    memcpy(s_sort_scratch, s_base_c, sizeof(s_sort_scratch));
    sort_floats(s_sort_scratch, HTPA_PIXELS);
    float median_c = 0.5f * (s_sort_scratch[511] + s_sort_scratch[512]);

    float f_min = out->filtered_c[0], f_max = out->filtered_c[0];
    for (int i = 1; i < HTPA_PIXELS; i++) {
        float v = out->filtered_c[i];
        if (v < f_min) f_min = v;
        if (v > f_max) f_max = v;
    }

    // 2. Tone-mapping curve: Gain-Capped PHE (Inspect/Night) or T_ref Linear Isotherm (Draft)
    if (p->use_phe) {
        float lo_raw = s_sort_scratch[p->phe_low_idx];
        // Keep hot top-end unclipped so 1-px hot wires, PCB shorts & distant warm specks stay distinct
        float hi_raw = fmaxf(s_sort_scratch[HTPA_PIXELS - 1], f_max);

        float lo_target = lo_raw;
        float hi_target = hi_raw;
        if ((hi_target - lo_target) < p->min_span_c) {
            float mid = 0.5f * (lo_target + hi_target);
            lo_target = mid - 0.5f * p->min_span_c;
            hi_target = mid + 0.5f * p->min_span_c;
        }

        float prev_lo = s_agc_min;
        float prev_hi = s_agc_max;

        if (!s_range_locked) {
            if (!s_agc_primed) {
                s_agc_min = lo_target;
                s_agc_max = hi_target;
                s_agc_primed = true;
            } else if (advance_state) {
                float k_lo = (lo_target < s_agc_min) ? 0.40f : PHE_LUT_ALPHA;
                float k_hi = (hi_target > s_agc_max) ? 0.55f : PHE_LUT_ALPHA;
                s_agc_min += k_lo * (lo_target - s_agc_min);
                s_agc_max += k_hi * (hi_target - s_agc_max);
                if (s_agc_max < s_agc_min + p->min_span_c) {
                    s_agc_max = s_agc_min + p->min_span_c;
                }
            }
        }

        const float span = fmaxf(s_agc_max - s_agc_min, p->min_span_c);
        const float bin_w = span / (float)THERMAL_PHE_BINS;
        const float inv_bin_w = 1.0f / bin_w;

        if (!s_range_locked && (!s_phe_primed || advance_state)) {
            memset(s_phe_hist, 0, sizeof(s_phe_hist));
            for (int i = 0; i < HTPA_PIXELS; i++) {
                int b = (int)floorf((s_base_c[i] - s_agc_min) * inv_bin_w);
                if (b < 0) b = 0;
                if (b >= THERMAL_PHE_BINS) b = THERMAL_PHE_BINS - 1;
                s_phe_hist[b]++;
            }

            uint32_t raw_sum_i = 0;
            uint16_t h_clip[THERMAL_PHE_BINS];
            for (int b = 0; b < THERMAL_PHE_BINS; b++) {
                uint16_t hc = (s_phe_hist[b] < p->plateau_count) ? s_phe_hist[b] : p->plateau_count;
                h_clip[b] = hc;
                raw_sum_i += hc;
            }

            const float inv_raw_sum = 1.0f / fmaxf((float)raw_sum_i, 1.0f);
            const float max_step = p->max_gain_per_c * bin_w;
            // On wide-span scenes (span > min_span_c), preserve physical gap across empty bins
            // while keeping lin_blend == 0.0 on uniform indoor walls (span == min_span_c).
            const float lin_blend = 0.30f * clampf((span - p->min_span_c) * 0.08f, 0.0f, 1.0f);
            const float lin_step  = lin_blend * (1.0f / (float)THERMAL_PHE_BINS);
            const float phe_scale = 1.0f - lin_blend;
            float step[THERMAL_PHE_BINS];
            float total_span = 0.0f;

            for (int b = 0; b < THERMAL_PHE_BINS; b++) {
                float st = lin_step;
                if (h_clip[b] > 0) {
                    // Give sparse 1-2 px hotspot bins a visible step (bounded by max_step)
                    float min_occ = (s_phe_hist[b] <= 2) ? fminf(0.06f, max_step) : 0.0f;
                    float hist_st = fmaxf(phe_scale * (float)h_clip[b] * inv_raw_sum, min_occ);
                    st += hist_st;
                }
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

            float floor_off = p->floor_resting * (1.0f - total_span);
            s_phe_edge_cdf[0] = floor_off;
            for (int b = 0; b < THERMAL_PHE_BINS; b++) {
                s_phe_edge_cdf[b + 1] = s_phe_edge_cdf[b] + step[b];
            }

            if (!s_phe_primed) {
                memcpy(s_phe_smooth_cdf, s_phe_edge_cdf, sizeof(s_phe_smooth_cdf));
                s_phe_primed = true;
            } else {
                // Resample previous smoothCdf by temperature before EWMA so span changes never warp slopes
                float prev_bw = fmaxf((prev_hi - prev_lo) / (float)THERMAL_PHE_BINS, 1e-5f);
                float inv_prev_bw = 1.0f / prev_bw;
                float resampled[THERMAL_PHE_KNOTS];
                for (int k = 0; k < THERMAL_PHE_KNOTS; k++) {
                    float tk = s_agc_min + (float)k * bin_w;
                    float uo = clampf((tk - prev_lo) * inv_prev_bw, 0.0f, (float)THERMAL_PHE_BINS);
                    int idx_o = (int)floorf(uo);
                    if (idx_o >= THERMAL_PHE_BINS) idx_o = THERMAL_PHE_BINS - 1;
                    float fr_o = uo - (float)idx_o;
                    resampled[k] = s_phe_smooth_cdf[idx_o] * (1.0f - fr_o) + s_phe_smooth_cdf[idx_o + 1] * fr_o;
                }

                s_phe_smooth_cdf[0] = resampled[0] + PHE_LUT_ALPHA * (s_phe_edge_cdf[0] - resampled[0]);
                for (int b = 0; b < THERMAL_PHE_BINS; b++) {
                    float v = resampled[b + 1] + PHE_LUT_ALPHA * (s_phe_edge_cdf[b + 1] - resampled[b + 1]);
                    float lo_v = s_phe_smooth_cdf[b];
                    float hi_v = fminf(1.0f, lo_v + max_step);
                    s_phe_smooth_cdf[b + 1] = clampf(v, lo_v, hi_v);
                }
            }
        }

        // Map T_base via O(1) piecewise-linear PHE lookup
        for (int i = 0; i < HTPA_PIXELS; i++) {
            float u = clampf((s_base_c[i] - s_agc_min) * inv_bin_w, 0.0f, (float)THERMAL_PHE_BINS);
            int idx = (int)floorf(u);
            if (idx >= THERMAL_PHE_BINS) idx = THERMAL_PHE_BINS - 1;
            float frac = u - (float)idx;
            out->saliency_32[i] = s_phe_smooth_cdf[idx] * (1.0f - frac) + s_phe_smooth_cdf[idx + 1] * frac;
        }
        out->tone_cdf = s_phe_smooth_cdf;
    } else {
        // Draft mode: T_ref / room-median anchored bidirectional linear isotherm
        if (!s_range_locked) {
            float target_min = s_sort_scratch[2];
            float target_max = s_sort_scratch[HTPA_PIXELS - 26]; // clip warm lamps/radiators (~2.5%)
            float ref = s_has_tref ? s_tref_c : median_c;
            float below = fmaxf(ref - target_min, 1.2f);
            target_min = ref - below;
            float want_max = ref + below * 0.75f;
            if (target_max > want_max) target_max = want_max;
            if (target_max < ref + 0.6f) target_max = ref + 0.6f;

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
            } else if (advance_state) {
                float k_min = (target_min < s_agc_min) ? 0.35f : 0.14f;
                float k_max = (target_max > s_agc_max) ? 0.35f : 0.14f;
                s_agc_min += k_min * (target_min - s_agc_min);
                s_agc_max += k_max * (target_max - s_agc_max);
            }
        }

        float inv_span = 1.0f / fmaxf(s_agc_max - s_agc_min, 0.1f);
        for (int i = 0; i < HTPA_PIXELS; i++) {
            out->saliency_32[i] = clampf((s_base_c[i] - s_agc_min) * inv_span, 0.0f, 1.0f);
        }
        out->tone_cdf = NULL;
    }

    // 3. Noise-Gated Detail Re-Injection (Digital Detail Enhancement)
    for (int i = 0; i < HTPA_PIXELS; i++) {
        float d = s_detail_c[i];
        float ad = fabsf(d);
        float gate = base_noise_gate * s_corner_noise_w[i];
        float d_clean = (ad > gate) ? copysignf(ad - gate, d) : 0.0f;
        out->saliency_32[i] = clampf(out->saliency_32[i] + p->detail_gain_per_c * d_clean, 0.0f, 1.0f);
    }

    // 4. Dual-Mode Scene Calibration & Salient Anomaly Engine
    bool use_mog = false;
    if (s_salience_mode == THERMAL_SALIENCE_STATIONARY_MOG) {
        use_mog = true;
    } else if (s_salience_mode == THERMAL_SALIENCE_MOVING_LOCAL) {
        use_mog = false;
    } else {
        // THERMAL_SALIENCE_AUTO: engage K=3 MoG automatically when camera is propped still
        if (s_quiet_frac < 0.88f) {
            s_mog_frame_cnt = 0;
        }
        use_mog = (s_still_frames >= 15U);
    }

    bool reset_trig = false;
    if (use_mog) {
        reset_trig = compute_stationary_mog_anomaly(out->filtered_c, out->anomaly_32, advance_state);
        if (reset_trig && s_salience_mode == THERMAL_SALIENCE_AUTO) {
            s_still_frames = 0;
            compute_moving_local_anomaly(out->filtered_c, out->anomaly_32);
            use_mog = false;
        }
    } else {
        compute_moving_local_anomaly(out->filtered_c, out->anomaly_32);
    }

    out->mog_active            = use_mog;
    out->mog_calibrated        = use_mog && (s_mog_frame_cnt >= 15U);
    out->scene_reset_triggered = reset_trig;

    // Update smooth sceneSalience (supports both >=3 px targets and noise-gated 1-px warm specks)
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

    // Apply monotonic non-clipping Spotlight fusion in Night view (or when explicit salience mode is requested)
    bool apply_spotlight = p->auto_spotlight ||
                           (s_salience_mode != THERMAL_SALIENCE_AUTO && s_view != THERMAL_VIEW_DRAFT);
    if (apply_spotlight) {
        for (int i = 0; i < HTPA_PIXELS; i++) {
            float a = out->anomaly_32[i];
            float gamma_bg = 1.0f + BG_SUPPRESS_GAMMA * s_scene_salience * (1.0f - a);
            float b_val = out->saliency_32[i];
            float b_adj = (b_val > 1e-6f) ? powf(b_val, gamma_bg) : 0.0f;
            out->saliency_32[i] = clampf(b_adj + SALIENCY_LIFT_GAIN * a * (1.0f - b_adj), 0.0f, 1.0f);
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
                // Mild spatial continuity bonus near previous lock prevents bracket jitter
                if (s_prev_beacon) {
                    int dr = r - (int)s_prev_by;
                    int dc = c - (int)s_prev_bx;
                    if (dr * dr + dc * dc <= 4) {
                        snr *= 1.15f;
                    }
                }
                if (snr > best_snr) {
                    best_snr = snr;
                    best_r = r;
                    best_c = c;
                }
            }
        }

        float peak_c = out->filtered_c[best_r * HTPA_WIDTH + best_c];
        float snr_gate = s_prev_beacon ? 3.3f : 4.1f;
        if (best_snr >= snr_gate && peak_c >= median_c + 1.3f) {
            out->beacon_active = true;
            out->beacon_x = (uint8_t)best_c;
            out->beacon_y = (uint8_t)best_r;
            out->beacon_c = peak_c;
            out->beacon_snr = best_snr;
            s_prev_beacon = true;
            s_prev_bx = (uint8_t)best_c;
            s_prev_by = (uint8_t)best_r;
        } else {
            s_prev_beacon = false;
        }
    }

    // 6. Populate output telemetry fields
    out->median_c = median_c;
    out->center_c = 0.25f * (out->filtered_c[15 * 32 + 15] +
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

    // 7. Quantize float32 saliency_32 [0, 1] into Q8 [0..255*256] and run Pass 1 horizontal Q12 Catmull-Rom cubic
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
}

void thermal_dsp_process(const htpa_frame_t *in, thermal_dsp_out_t *out)
{
    const view_preset_t *p = &s_presets[s_view];

    // 1. Handle manual 8-frame median-referenced flat-field NUC capture
    out->nuc_just_done = false;
    if (s_nuc_capturing) {
        for (int i = 0; i < HTPA_PIXELS; i++) {
            float v = in->temp_c[i];
            if (is_valid_temp_c(v)) {
                s_nuc_accum[i] += v;
            }
        }
        s_nuc_count++;
        if (s_nuc_count >= NUC_FRAME_COUNT) {
            const float inv_n = 1.0f / (float)NUC_FRAME_COUNT;
            for (int i = 0; i < HTPA_PIXELS; i++) {
                s_nuc_accum[i] *= inv_n;
            }
            apply_nuc_from_mean_grid(s_nuc_accum);
            out->nuc_just_done = true;
        }
    }

    // 2. Sanitize dead/corrupt pixels, subtract NUC offset, and extract raw native MIN/MAX
    sanitize_and_apply_nuc(in->temp_c, s_corr_buf);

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

    // 3. Per-pixel sigma-gated motion-adaptive temporal IIR (with cos^4 corner noise weighting)
    if (!s_iir_enabled || !s_iir_primed) {
        memcpy(s_iir_c, s_corr_buf, sizeof(s_iir_c));
        s_iir_primed = true;
        s_quiet_frac = 1.0f;
        s_still_frames++;
    } else {
        float abs_diff_sum = 0.0f;
        int quiet_cnt = 0;
        int jump_cnt = 0;
        const float sigma_base = (s_sigma_est < 0.12f) ? 0.12f : s_sigma_est;

        for (int i = 0; i < HTPA_PIXELS; i++) {
            float ad = fabsf(s_corr_buf[i] - s_iir_c[i]);
            if (ad > 3.5f) {
                jump_cnt++;
            }
        }

        // Snap immediately on global camera pan / bump (> 40% jumped pixels) so zero IIR trail lingers
        if (jump_cnt > (int)(0.40f * (float)HTPA_PIXELS)) {
            memcpy(s_iir_c, s_corr_buf, sizeof(s_iir_c));
            s_quiet_frac = 0.0f;
            s_still_frames = 0;
        } else {
            for (int i = 0; i < HTPA_PIXELS; i++) {
                float d = s_corr_buf[i] - s_iir_c[i];
                float ad = fabsf(d);
                float local_sigma = sigma_base * s_corner_noise_w[i];

                if (ad < 3.0f * local_sigma) {
                    abs_diff_sum += ad / s_corner_noise_w[i];
                    quiet_cnt++;
                }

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

            s_quiet_frac = (float)quiet_cnt * (1.0f / (float)HTPA_PIXELS);
            if (s_quiet_frac >= 0.92f) {
                s_still_frames++;
            } else {
                s_still_frames = 0;
            }

            if (quiet_cnt > 128) {
                float frame_sigma = clampf((abs_diff_sum / (float)quiet_cnt) * 0.886f, 0.10f, 0.80f);
                s_sigma_est = 0.90f * s_sigma_est + 0.10f * frame_sigma;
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
