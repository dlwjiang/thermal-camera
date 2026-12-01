#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "htpa32x32.h"

#define THERMAL_PHE_BINS   128
#define THERMAL_PHE_KNOTS  (THERMAL_PHE_BINS + 1)

typedef enum {
    THERMAL_VIEW_INSPECT = 0, // Inferno palette, unified slope-limited PHE, unclipped hot top-end
    THERMAL_VIEW_SPOT    = 1, // Iso-luminant grayscale brightness + morphological warm-target orange chroma
    THERMAL_VIEW_DRAFT   = 2, // Bidirectional unclipped cold-draft isotherm anchored at T_ref / median
    THERMAL_VIEW_NIGHT   = 3, // True zero-blue night palette + monotonic spotlight + pulsing target beacon
    THERMAL_VIEW_COUNT   = 4,
} thermal_view_t;

typedef struct {
    // Filtered 32x32 calibrated temperature grid (deg C)
    float filtered_c[HTPA_PIXELS];
    // Normalized 32x32 thermal brightness [0.0, 1.0] before Q12 Catmull-Rom upscaling
    float saliency_32[HTPA_PIXELS];
    // Morphological diamond-opening warm-target confidence [0.0, 1.0] (drives SPOT chroma & NGHT lift)
    float anomaly_32[HTPA_PIXELS];

    // Raw (unfiltered, sanitized) native extrema
    float raw_min_c;
    float raw_max_c;
    uint8_t raw_min_x, raw_min_y;
    uint8_t raw_max_x, raw_max_y;
    float median_c;
    float center_c; // Stable 2x2 center crosshair average (exact screen center 120,120)

    // Active display mapping window [disp_min_c, disp_max_c]
    float disp_min_c;
    float disp_max_c;
    bool  range_locked;
    bool  expose_locked;
    uint8_t expose_x, expose_y;

    // Optional 129-point monotonic PHE tone curve [0.0, 1.0] across [disp_min_c, disp_max_c]
    // (Non-NULL in Inspect/Spot/Night so the HUD scale bar renders the exact active tone curve; NULL in linear Draft)
    const float *tone_cdf;

    // Salience diagnostic [0.0, 1.0]
    float scene_salience;

    // Draft mode reference temperature
    bool  has_tref;
    float tref_c;
    uint8_t tref_x, tref_y;

    // Pre-AGC warm-target beacon (Night mode, hysteresis-stabilized)
    bool  beacon_active;
    uint8_t beacon_x, beacon_y;
    float beacon_c;
    float beacon_snr;

    // Active palette LUT (256 entries, byte-swapped RGB565 ready for ST7789 DMA)
    const uint16_t *palette_lut;
    thermal_view_t view;
} thermal_dsp_out_t;

// Initialize DSP buffers, cos^4 corner noise weights, Q12 Catmull-Rom tables, and 256-entry RGB565BE palettes.
void thermal_dsp_init(void);

// Switch active view preset (resets AGC/PHE hysteresis and unlocks EXP/LCK cleanly).
void thermal_dsp_set_view(thermal_view_t view);
thermal_view_t thermal_dsp_get_view(void);

// Enable or disable temporal IIR (used by deterministic host verification tests).
void thermal_dsp_set_temporal_iir_enabled(bool enabled);
bool thermal_dsp_is_temporal_iir_enabled(void);

// Lock or unlock the full-frame display temperature span [disp_min_c, disp_max_c] (sidebar tap).
void thermal_dsp_toggle_range_lock(void);
bool thermal_dsp_is_range_locked(void);

// Universal double-tap Tap-to-Expose (ROI local contrast lock) centered at native 32x32 pixel (nx, ny).
// If EXP or Range Lock is already active, releases back to full Auto and returns false.
// Otherwise samples the 9x9 region around (nx, ny), locks the contrast window strictly to that ROI, and returns true.
bool thermal_dsp_toggle_expose(uint8_t nx, uint8_t ny);
bool thermal_dsp_is_expose_locked(void);

// Reset temporal filter and tone-curve state.
void thermal_dsp_reset_filter(void);

// Refresh interactive metadata (T_ref, range_locked, expose_locked) on a frozen output frame.
void thermal_dsp_sync_frozen_meta(thermal_dsp_out_t *out);

// Process one calibrated 32x32 frame into thermal_dsp_out_t (advances temporal IIR & PHE).
void thermal_dsp_process(const htpa_frame_t *in, thermal_dsp_out_t *out);

// Re-run tone-mapping, salience, beacon, and horizontal upscaler on the current
// filtered frame WITHOUT advancing temporal IIR (for instant view/EXP/lock changes).
void thermal_dsp_remap(thermal_dsp_out_t *out);

// Render one horizontal RGB565BE strip (y_start..y_start+height-1) of the 240x240
// thermal viewport (screen x = 0..239, y = 0..239) using 2D separable Q12 clamped
// Catmull-Rom cubic interpolation in scalar intensity space followed by palette LUT lookup.
void thermal_dsp_render_strip(const thermal_dsp_out_t *dsp,
                              uint16_t *strip_buf,
                              int strip_y0,
                              int strip_h);
