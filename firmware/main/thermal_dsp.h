#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "htpa32x32.h"

typedef enum {
    THERMAL_VIEW_INSPECT = 0, // Inferno palette, balanced IIR, unclipped hot top-end
    THERMAL_VIEW_DRAFT   = 1, // Neutral + cyan cold isotherm, strong IIR, T_ref delta-T
    THERMAL_VIEW_NIGHT   = 2, // True-black + red/amber warm pop, fast IIR, DoG cat beacon
    THERMAL_VIEW_COUNT   = 3,
} thermal_view_t;

typedef struct {
    // Filtered 32x32 calibrated temperature grid (deg C)
    float filtered_c[HTPA_PIXELS];
    // Raw (unfiltered, NUC-corrected) native extrema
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

    // Draft mode reference temperature
    bool  has_tref;
    float tref_c;
    uint8_t tref_x, tref_y;

    // User tap spot probe (active in Inspect / Night)
    bool  has_spot;
    uint8_t spot_x, spot_y;
    float spot_c;

    // Pre-AGC DoG warm-speck beacon (Night mode)
    bool  beacon_active;
    uint8_t beacon_x, beacon_y;
    float beacon_c;
    float beacon_snr;

    // Active palette LUT (256 entries, byte-swapped RGB565 ready for ST7789 DMA)
    const uint16_t *palette_lut;
    thermal_view_t view;

    // Manual 1-tap flat-field NUC status
    bool nuc_active;
    bool nuc_capturing;
    bool nuc_just_done;
    uint8_t nuc_progress; // 0..8
    float nuc_rms_c;      // RMS pixel offset flattened on last NUC capture
} thermal_dsp_out_t;

// Initialize DSP buffers, cos^4 corner noise weights, and 256-entry RGB565BE palettes.
void thermal_dsp_init(void);

// Switch active view preset (resets AGC hysteresis cleanly).
void thermal_dsp_set_view(thermal_view_t view);
thermal_view_t thermal_dsp_get_view(void);

// Lock or unlock the display temperature span [disp_min_c, disp_max_c].
void thermal_dsp_toggle_range_lock(void);
bool thermal_dsp_is_range_locked(void);

// Handle tap on thermal image in native 32x32 coordinates (0..31, 0..31).
// In Draft: sets T_ref at (x, y). In Inspect/Night: places/moves/clears spot probe.
void thermal_dsp_handle_tap(uint8_t nx, uint8_t ny);

// Start a fresh 8-frame uniform flat-field NUC capture (used by double-tap).
void thermal_dsp_nuc_start(void);

// Start or clear manual 8-frame uniform flat-field NUC (used by Settings menu).
// Returns true if capture just started (or is in progress), false if existing NUC was cleared.
bool thermal_dsp_nuc_trigger_or_clear(void);
void thermal_dsp_clear_nuc(void);
bool thermal_dsp_is_nuc_active(void);

// Reset temporal filter (e.g. on orientation change or unfreeze).
void thermal_dsp_reset_filter(void);

// Refresh interactive metadata (spot probe, T_ref, range_locked) on a frozen output frame.
void thermal_dsp_sync_frozen_meta(thermal_dsp_out_t *out);

// Process one calibrated 32x32 frame into thermal_dsp_out_t (advances NUC & temporal IIR).
void thermal_dsp_process(const htpa_frame_t *in, thermal_dsp_out_t *out);

// Re-run AGC, DoG beacon, bilateral denoiser, and horizontal upscaler on the current
// filtered frame WITHOUT advancing temporal IIR or NUC capture (for instant view/T_ref changes).
void thermal_dsp_remap(thermal_dsp_out_t *out);

// Render one horizontal RGB565BE strip (y_start..y_start+height-1) of the 240x240
// thermal viewport (screen x = 0..239, y = 0..239) using 2D separable Q12 clamped
// Catmull-Rom cubic interpolation in temperature space followed by palette LUT lookup.
void thermal_dsp_render_strip(const thermal_dsp_out_t *dsp,
                              uint16_t *strip_buf,
                              int strip_y0,
                              int strip_h);
