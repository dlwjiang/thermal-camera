#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define HTPA_WIDTH   32
#define HTPA_HEIGHT  32
#define HTPA_PIXELS  (HTPA_WIDTH * HTPA_HEIGHT)

typedef struct {
    float temp_c[HTPA_PIXELS]; // Calibrated pixel temperatures in deg C (row-major 32x32)
    float ta_c;                // Ambient sensor temperature (PTAT) in deg C
    uint16_t vdd_raw;          // Latest raw VDD reading
    uint32_t frame_seq;        // Monotonic frame counter
    uint32_t frame_dt_ms;      // Measured acquisition interval in ms
} htpa_frame_t;

// Initialize I2C1, read full 8 KB Heimann EEPROM, load factory NVS calia/calib,
// program factory trims to ASIC, and capture initial BLIND + VDD baseline.
esp_err_t htpa32x32_init(void);

// Acquire one complete 32x32 calibrated frame (blocking on I2C1, ~55-90 ms).
// Automatically interleaves BLIND + VDD refresh every 10 frames.
esp_err_t htpa32x32_read_frame(htpa_frame_t *out);

// Get sensor device ID read from EEPROM (for diagnostics).
uint32_t htpa32x32_get_dev_id(void);

// Get crisp human-readable description of last init/read error (for on-screen diagnostics).
const char *htpa32x32_last_error(void);

// Get/set sensor display orientation (0..3 = 0/90/180/270 deg CW, mirror_x).
void htpa32x32_set_orientation(uint8_t rot_90, bool mirror_x);
uint8_t htpa32x32_get_rot(void);
bool htpa32x32_get_mirror_x(void);
