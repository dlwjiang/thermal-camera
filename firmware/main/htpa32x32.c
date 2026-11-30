#include "htpa32x32.h"
#include "board_config.h"
#include "htpa_table119.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "driver/i2c_master.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"

static const char *TAG = "HTPA";

// Heimann HTPA32x32d ASIC registers
#define HTPA_REG_CONFIG     0x01
#define HTPA_REG_STATUS     0x02
#define HTPA_REG_TRIM1      0x03 // MBIT
#define HTPA_REG_TRIM2      0x04 // BIAS_TOP
#define HTPA_REG_TRIM3      0x05 // BIAS_BOT
#define HTPA_REG_TRIM4      0x06 // CLK
#define HTPA_REG_TRIM5      0x07 // BPA_TOP
#define HTPA_REG_TRIM6      0x08 // BPA_BOT
#define HTPA_REG_TRIM7      0x09 // PU
#define HTPA_REG_DATA_TOP   0x0A // 258 bytes (2B PTAT/VDD + 128 x uint16BE)
#define HTPA_REG_DATA_BOT   0x0B // 258 bytes (2B PTAT/VDD + 128 x uint16BE)

#define HTPA_PCSCALEVAL     100000000LL
#define HTPA_NROFBLOCKS     4
#define HTPA_ELOFF_SIZE     256
#define HTPA_MAX_DEFPIX     24

// I2C handles
static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_eeprom_dev = NULL;
static i2c_master_dev_handle_t s_sensor_dev = NULL;

// All calibration arrays stored in internal SRAM (~16 KB total)
static int16_t  s_th_grad[HTPA_PIXELS];
static int16_t  s_th_off[HTPA_PIXELS];
static float    s_inv_pixc[HTPA_PIXELS]; // Precomputed 1e8 / PixC[i] (eliminates 1024x 64-bit sw divides/frame!)
static int16_t  s_vdd_comp_grad[HTPA_ELOFF_SIZE];
static int16_t  s_vdd_comp_off[HTPA_ELOFF_SIZE];
static uint16_t s_eloffset[HTPA_ELOFF_SIZE];
static int32_t  s_vdd_comp_group[HTPA_ELOFF_SIZE]; // Precomputed per-frame for 256 groups (not 1024 px)

static uint8_t  s_nr_defpix = 0;
static uint16_t s_defpix_adr[HTPA_MAX_DEFPIX];
static uint8_t  s_defpix_mask[HTPA_MAX_DEFPIX];
static uint8_t  s_defpix_map[HTPA_PIXELS];

// Scalar calibration parameters from EEPROM
static uint32_t s_dev_id = 0;
static uint8_t  s_mbit_calib = 0x2C;
static uint8_t  s_bias_calib = 0x05;
static uint8_t  s_clk_calib  = 0x15;
static uint8_t  s_bpa_calib  = 0x0C;
static uint8_t  s_pu_calib   = 0x88;
static uint16_t s_vdd_th1 = 0, s_vdd_th2 = 0;
static uint16_t s_ptat_th1 = 0, s_ptat_th2 = 0;
static float    s_ptat_grad = 0.0f, s_ptat_off = 0.0f;
static int32_t  s_gradscale_div = 1;
static int32_t  s_vddscgrad_div = 1;
static int32_t  s_vddscoff_div  = 1;
static int8_t   s_global_off = 0;
static uint8_t  s_epsilon = 95;
static uint16_t s_global_gain = 10000;

// Factory NVS blackbody calibration (namespace "KT", read-only)
static float s_nvs_calia = 1.0f;
static float s_nvs_calib = 0.0f;

// Runtime acquisition state (static BSS — zero task stack pressure!)
static uint8_t  s_i2c_top_buf[258];
static uint8_t  s_i2c_bot_buf[258];
static uint16_t s_raw_pixel[HTPA_PIXELS];
static float    s_native_c[HTPA_PIXELS];
static uint16_t s_vdd_av = 0;
static int32_t  s_ptat_hist[8];
static uint8_t  s_ptat_hist_idx = 0;
static uint8_t  s_ptat_hist_cnt = 0;
static uint32_t s_conv_us = 18000;
static uint32_t s_frame_seq = 0;
static int64_t  s_last_frame_us = 0;
static bool     s_eloffset_ready = false;

// Display orientation (default rot=3, mirror_x=true -> transpose aligns rear lens 1:1 with landscape LCD)
static uint8_t s_rot_90 = 3;
static bool    s_mirror_x = true;
static char    s_last_err[32] = "OK";

// Helpers to parse little-endian EEPROM bytes
static inline uint16_t rd_u16_le(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline int16_t rd_i16_le(const uint8_t *p)
{
    return (int16_t)rd_u16_le(p);
}

static inline uint32_t rd_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline float rd_f32_le(const uint8_t *p)
{
    uint32_t u = rd_u32_le(p);
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

static esp_err_t htpa_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_sensor_dev, buf, sizeof(buf), 50);
}

static esp_err_t htpa_read_reg(uint8_t reg, uint8_t *out, size_t len)
{
    return i2c_master_transmit_receive(s_sensor_dev, &reg, 1, out, len, 50);
}

static esp_err_t htpa_wait_eoc(void)
{
    int64_t start_us = esp_timer_get_time();
    int64_t deadline_us = start_us + (int64_t)s_conv_us + 80000LL;

    // Sleep for most of the conversion window so Core 0 yields cleanly, then poll with 1 ms yields
    // (never busy-spins Core 0 or starves IDLE0 / io_task!)
    uint32_t sleep_ms = (s_conv_us > 3000) ? ((s_conv_us - 2000) / 1000) : 1;
    if (sleep_ms > 0) {
        vTaskDelay(pdMS_TO_TICKS(sleep_ms));
    }

    uint8_t status = 0;
    while (esp_timer_get_time() < deadline_us) {
        esp_err_t err = htpa_read_reg(HTPA_REG_STATUS, &status, 1);
        if (err != ESP_OK) return err;
        if (status & 0x01) return ESP_OK;
        vTaskDelay(1);
    }
    ESP_LOGW(TAG, "EOC timeout (status=0x%02x)", status);
    return ESP_ERR_TIMEOUT;
}

static esp_err_t htpa_read_eeprom_all(void)
{
    const size_t EE_SIZE = 0x2000; // 8 KB (0x0000..0x1FFF)
    uint8_t *ee = heap_caps_malloc(EE_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!ee) {
        snprintf(s_last_err, sizeof(s_last_err), "EE NO MEM");
        return ESP_ERR_NO_MEM;
    }

    // Read in 32-byte page chunks (standard M24C64 page size); if any chunk NACKs,
    // transparently fall back to 1-byte reads (matching stock firmware's exact I2C pattern).
    bool byte_mode = false;
    for (uint32_t addr = 0; addr < EE_SIZE; ) {
        if (!byte_mode) {
            uint8_t addr_be[2] = { (uint8_t)(addr >> 8), (uint8_t)(addr & 0xFF) };
            esp_err_t err = i2c_master_transmit_receive(s_eeprom_dev, addr_be, 2, ee + addr, 32, 200);
            if (err == ESP_OK) {
                addr += 32;
                continue;
            }
            ESP_LOGW(TAG, "EEPROM 32B read failed at 0x%04lx (%s), falling back to 1B mode",
                     (unsigned long)addr, esp_err_to_name(err));
            byte_mode = true;
        }
        uint8_t addr_be[2] = { (uint8_t)(addr >> 8), (uint8_t)(addr & 0xFF) };
        esp_err_t err = i2c_master_transmit_receive(s_eeprom_dev, addr_be, 2, ee + addr, 1, 200);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "EEPROM read failed at 0x%04lx: %s", (unsigned long)addr, esp_err_to_name(err));
            snprintf(s_last_err, sizeof(s_last_err), "EE 0x%04lX", (unsigned long)addr);
            free(ee);
            return err;
        }
        addr += 1;
    }

    float pixc_min = rd_f32_le(ee + 0x0000);
    float pixc_max = rd_f32_le(ee + 0x0004);
    uint8_t grad_scale = ee[0x0008];
    uint16_t table_num = rd_u16_le(ee + 0x000B);
    s_epsilon          = ee[0x000D];
    if (s_epsilon == 0 || s_epsilon > 100) s_epsilon = 95;

    s_mbit_calib = ee[0x001A];
    s_bias_calib = ee[0x001B];
    s_clk_calib  = ee[0x001C];
    s_bpa_calib  = ee[0x001D];
    s_pu_calib   = ee[0x001E];

    s_vdd_th1    = rd_u16_le(ee + 0x0026);
    s_vdd_th2    = rd_u16_le(ee + 0x0028);
    s_ptat_grad  = rd_f32_le(ee + 0x0034);
    s_ptat_off   = rd_f32_le(ee + 0x0038);
    s_ptat_th1   = rd_u16_le(ee + 0x003C);
    s_ptat_th2   = rd_u16_le(ee + 0x003E);

    if (table_num != 119) {
        // Stock firmware does not reject non-119 table numbers; log prominently and continue
        ESP_LOGW(TAG, "EEPROM table_num=%u (expected 119; continuing with Table 119 + NVS cal)", table_num);
    }
    if (!isfinite(pixc_min) || !isfinite(pixc_max) || !(pixc_max > pixc_min) ||
        !isfinite(s_ptat_grad) || !isfinite(s_ptat_off)) {
        ESP_LOGE(TAG, "Invalid EEPROM calibration: table=%u pixc=[%.2f,%.2f] ptat=[%.4f,%.2f]",
                 table_num, pixc_min, pixc_max, s_ptat_grad, s_ptat_off);
        snprintf(s_last_err, sizeof(s_last_err), "BAD CAL T%u", table_num);
        free(ee);
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint8_t vdd_sc_grad = ee[0x004E];
    uint8_t vdd_sc_off  = ee[0x004F];
    s_global_off        = (int8_t)ee[0x0054];
    s_global_gain       = rd_u16_le(ee + 0x0055);
    if (s_global_gain == 0) s_global_gain = 10000;

    s_dev_id = rd_u32_le(ee + 0x0074);

    s_gradscale_div = (grad_scale < 31) ? (1 << grad_scale) : 1;
    s_vddscgrad_div = (vdd_sc_grad < 31) ? (1 << vdd_sc_grad) : 1;
    s_vddscoff_div  = (vdd_sc_off < 31) ? (1 << vdd_sc_off) : 1;

    // Dead pixel list + bitmap for order-independent repair
    memset(s_defpix_map, 0, sizeof(s_defpix_map));
    s_nr_defpix = ee[0x007F];
    if (s_nr_defpix > HTPA_MAX_DEFPIX) s_nr_defpix = HTPA_MAX_DEFPIX;
    for (int i = 0; i < s_nr_defpix; i++) {
        uint16_t adr = rd_u16_le(ee + 0x0080 + i * 2);
        // Heimann dead pixel addresses in bottom half (>= 512) are mirrored by row
        if (adr >= 512 && adr < 1024) {
            int rem = adr - 512;
            int row = 31 - (rem / 32);
            int col = rem % 32;
            adr = (uint16_t)(row * 32 + col);
        }
        s_defpix_adr[i]  = adr;
        s_defpix_mask[i] = ee[0x00B0 + i];
        if (adr < HTPA_PIXELS) {
            s_defpix_map[adr] = 1;
        }
    }

    // VddCompGrad (0x0340) and VddCompOff (0x0540): 128 top + 128 bottom (mirrored rows 7..4)
    for (int r = 0; r < 4; r++) {
        for (int c = 0; c < 32; c++) {
            int idx_top = r * 32 + c;
            int idx_ee_bot = (4 + r) * 32 + c;
            int idx_bot = (7 - r) * 32 + c;
            s_vdd_comp_grad[idx_top] = rd_i16_le(ee + 0x0340 + idx_top * 2);
            s_vdd_comp_off[idx_top]  = rd_i16_le(ee + 0x0540 + idx_top * 2);
            s_vdd_comp_grad[idx_bot] = rd_i16_le(ee + 0x0340 + idx_ee_bot * 2);
            s_vdd_comp_off[idx_bot]  = rd_i16_le(ee + 0x0540 + idx_ee_bot * 2);
        }
    }

    // ThGrad (0x0740), ThOff (0x0F40), Pij (0x1740):
    // Top half rows 0..15 stored sequentially; bottom half rows 31..16 stored mirrored!
    const double pixc_span = (double)(pixc_max - pixc_min) / 65535.0;
    const double eps_gain_scale = ((double)s_epsilon / 100.0) * ((double)s_global_gain / 10000.0);

    for (int r = 0; r < 16; r++) {
        for (int c = 0; c < 32; c++) {
            int top_idx = r * 32 + c;
            int bot_ee  = (16 + r) * 32 + c;
            int bot_idx = (31 - r) * 32 + c;

            s_th_grad[top_idx] = rd_i16_le(ee + 0x0740 + top_idx * 2);
            s_th_off[top_idx]  = rd_i16_le(ee + 0x0F40 + top_idx * 2);
            uint16_t pij_top   = rd_u16_le(ee + 0x1740 + top_idx * 2);
            double pc_top      = (pixc_span * (double)pij_top + (double)pixc_min) * eps_gain_scale;
            if (!(pc_top >= 1.0)) pc_top = 1.0;
            s_inv_pixc[top_idx] = (float)((double)HTPA_PCSCALEVAL / pc_top);

            s_th_grad[bot_idx] = rd_i16_le(ee + 0x0740 + bot_ee * 2);
            s_th_off[bot_idx]  = rd_i16_le(ee + 0x0F40 + bot_ee * 2);
            uint16_t pij_bot   = rd_u16_le(ee + 0x1740 + bot_ee * 2);
            double pc_bot      = (pixc_span * (double)pij_bot + (double)pixc_min) * eps_gain_scale;
            if (!(pc_bot >= 1.0)) pc_bot = 1.0;
            s_inv_pixc[bot_idx] = (float)((double)HTPA_PCSCALEVAL / pc_bot);
        }
    }

    // Compute per-block conversion time from factory MBIT + CLK trims (Heimann formula)
    float mclk_hz = 1000000.0f + 190500.0f * (float)s_clk_calib;
    float adc_res = (float)(1U << (s_mbit_calib & 0x0F));
    float t_conv_s = (32.0f * (adc_res + 4.0f)) / mclk_hz;
    s_conv_us = (uint32_t)(t_conv_s * 1000000.0f);
    if (s_conv_us < 4000) s_conv_us = 4000;
    if (s_conv_us > 50000) s_conv_us = 50000;

    ESP_LOGI(TAG, "EEPROM OK: DevID=0x%08lx Table=%u Eps=%u%% DefPix=%u Conv=%luus",
             (unsigned long)s_dev_id, table_num, s_epsilon, s_nr_defpix, (unsigned long)s_conv_us);
    ESP_LOGI(TAG, "Trims: MBIT=0x%02x BIAS=0x%02x CLK=0x%02x BPA=0x%02x PU=0x%02x",
             s_mbit_calib, s_bias_calib, s_clk_calib, s_bpa_calib, s_pu_calib);

    free(ee);
    return ESP_OK;
}

static void htpa_load_nvs_factory_cal(void)
{
    nvs_handle_t h;
    if (nvs_open(BOARD_NVS_FACTORY_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t sza = sizeof(float), szb = sizeof(float);
        float a = 1.0f, b = 0.0f;
        bool ok_a = (nvs_get_blob(h, "calia", &a, &sza) == ESP_OK && sza == sizeof(float) && isfinite(a) && a > 0.5f && a < 1.5f);
        bool ok_b = (nvs_get_blob(h, "calib", &b, &szb) == ESP_OK && szb == sizeof(float) && isfinite(b) && fabsf(b) < 200.0f);
        nvs_close(h);
        if (ok_a && ok_b) {
            s_nvs_calia = a;
            s_nvs_calib = b;
            ESP_LOGI(TAG, "Factory NVS cal: calia=%.6f calib=%.4f", s_nvs_calia, s_nvs_calib);
        } else {
            s_nvs_calia = 1.0f;
            s_nvs_calib = 0.0f;
            ESP_LOGW(TAG, "Factory NVS cal incomplete (ok_a=%d ok_b=%d), using unity cal", ok_a, ok_b);
        }
    } else {
        ESP_LOGW(TAG, "Factory NVS namespace '%s' not found, using unity cal", BOARD_NVS_FACTORY_NS);
    }
}

static esp_err_t htpa_read_blind_and_vdd(void)
{
    // Command 0x0F = WAKEUP(0x01) | BLIND(0x02) | VDD_MEAS(0x04) | START(0x08)
    // Captures all 256 electrical offsets AND fresh VDD in a single conversion cycle!
    esp_err_t err = htpa_write_reg(HTPA_REG_CONFIG, 0x0F);
    if (err != ESP_OK) return err;

    err = htpa_wait_eoc();
    if (err != ESP_OK) return err;

    err = htpa_read_reg(HTPA_REG_DATA_TOP, s_i2c_top_buf, sizeof(s_i2c_top_buf));
    if (err != ESP_OK) return err;
    err = htpa_read_reg(HTPA_REG_DATA_BOT, s_i2c_bot_buf, sizeof(s_i2c_bot_buf));
    if (err != ESP_OK) return err;

    // Header 2 bytes of top & bot contain VDD counts when VDD_MEAS=1
    uint16_t vdd_top = ((uint16_t)s_i2c_top_buf[0] << 8) | s_i2c_top_buf[1];
    uint16_t vdd_bot = ((uint16_t)s_i2c_bot_buf[0] << 8) | s_i2c_bot_buf[1];
    uint16_t vdd_now = (uint16_t)(((uint32_t)vdd_top + (uint32_t)vdd_bot) >> 1);
    if (!s_eloffset_ready || s_vdd_av == 0) {
        s_vdd_av = vdd_now;
    } else {
        s_vdd_av = (uint16_t)(((uint32_t)s_vdd_av * 7U + vdd_now + 4U) >> 3);
    }

    // Unpack 128 top + 128 bottom (mirrored rows 7..4) electrical offsets
    // Smooth EMA after initial baseline to prevent step-flicker on refresh
    for (int r = 0; r < 4; r++) {
        for (int c = 0; c < 32; c++) {
            int pos = 2 + (r * 32 + c) * 2;
            uint16_t e_top = ((uint16_t)s_i2c_top_buf[pos] << 8) | s_i2c_top_buf[pos + 1];
            uint16_t e_bot = ((uint16_t)s_i2c_bot_buf[pos] << 8) | s_i2c_bot_buf[pos + 1];
            int idx_top = r * 32 + c;
            int idx_bot = (7 - r) * 32 + c;

            if (!s_eloffset_ready) {
                s_eloffset[idx_top] = e_top;
                s_eloffset[idx_bot] = e_bot;
            } else {
                s_eloffset[idx_top] = (uint16_t)(((uint32_t)s_eloffset[idx_top] * 7U + e_top + 4U) >> 3);
                s_eloffset[idx_bot] = (uint16_t)(((uint32_t)s_eloffset[idx_bot] * 7U + e_bot + 4U) >> 3);
            }
        }
    }
    s_eloffset_ready = true;
    return ESP_OK;
}

esp_err_t htpa32x32_init(void)
{
    snprintf(s_last_err, sizeof(s_last_err), "OK");

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = BOARD_HTPA_I2C_PORT,
        .sda_io_num = BOARD_PIN_HTPA_SDA,
        .scl_io_num = BOARD_PIN_HTPA_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C1 bus init failed: %s", esp_err_to_name(err));
        snprintf(s_last_err, sizeof(s_last_err), "I2C1 BUS");
        return err;
    }

    i2c_device_config_t ee_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BOARD_HTPA_EEPROM_ADDR,
        .scl_speed_hz = BOARD_HTPA_EEPROM_HZ,
        .scl_wait_us = BOARD_HTPA_SCL_WAIT_US,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_bus, &ee_cfg, &s_eeprom_dev));

    i2c_device_config_t sen_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BOARD_HTPA_SENSOR_ADDR,
        .scl_speed_hz = BOARD_HTPA_SENSOR_HZ,
        .scl_wait_us = BOARD_HTPA_SCL_WAIT_US,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_bus, &sen_cfg, &s_sensor_dev));

    // Probe sensor ASIC (up to 20 x 100 ms = 2.0 s, matching stock's generous cold-boot settle)
    err = ESP_FAIL;
    for (int i = 0; i < 20; i++) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (i2c_master_probe(s_bus, BOARD_HTPA_SENSOR_ADDR, 200) == ESP_OK) {
            err = ESP_OK;
            ESP_LOGI(TAG, "HTPAd probed OK on attempt %d", i + 1);
            break;
        }
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "HTPAd sensor not found at 0x%02x", BOARD_HTPA_SENSOR_ADDR);
        snprintf(s_last_err, sizeof(s_last_err), "PROBE 0x1A");
        return err;
    }

    htpa_load_nvs_factory_cal();

    err = htpa_read_eeprom_all();
    if (err != ESP_OK) return err;

    // Wake sensor & program factory calibration trims (matching stock's exact sequence)
    const struct { uint8_t reg; uint8_t val; uint8_t delay_ms; } trims[] = {
        { HTPA_REG_CONFIG, 0x01,         10 }, // WAKEUP
        { HTPA_REG_TRIM1,  s_mbit_calib,  5 },
        { HTPA_REG_TRIM2,  s_bias_calib,  5 },
        { HTPA_REG_TRIM3,  s_bias_calib,  5 },
        { HTPA_REG_TRIM4,  s_clk_calib,   5 },
        { HTPA_REG_TRIM5,  s_bpa_calib,   5 },
        { HTPA_REG_TRIM6,  s_bpa_calib,   5 },
        { HTPA_REG_TRIM7,  s_pu_calib,   10 },
    };
    for (size_t i = 0; i < sizeof(trims) / sizeof(trims[0]); i++) {
        err = htpa_write_reg(trims[i].reg, trims[i].val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "HTPA trim write reg 0x%02x failed: %s", trims[i].reg, esp_err_to_name(err));
            snprintf(s_last_err, sizeof(s_last_err), "TRIM 0x%02X", trims[i].reg);
            return err;
        }
        vTaskDelay(pdMS_TO_TICKS(trims[i].delay_ms));
    }

    // Initial electrical-offset + VDD baseline
    err = htpa_read_blind_and_vdd();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Initial BLIND+VDD read failed: %s", esp_err_to_name(err));
        snprintf(s_last_err, sizeof(s_last_err), "BLIND %s",
                 (err == ESP_ERR_TIMEOUT) ? "TMO" : "ERR");
        return err;
    }

    s_last_frame_us = esp_timer_get_time();
    ESP_LOGI(TAG, "HTPA32x32d ready (initial VDD=%u)", s_vdd_av);
    return ESP_OK;
}

static void htpa_fix_dead_pixels(float *temps)
{
    // Bitmask order per Heimann datasheet:
    // bit0=top(-32), bit1=top-right(-31), bit2=right(+1), bit3=bot-right(+33),
    // bit4=bot(+32), bit5=bot-left(+31), bit6=left(-1), bit7=top-left(-33)
    static const int8_t dr[8] = { -1, -1,  0,  1,  1,  1,  0, -1 };
    static const int8_t dc[8] = {  0,  1,  1,  1,  0, -1, -1, -1 };
    float repaired[HTPA_MAX_DEFPIX];
    bool  has_val[HTPA_MAX_DEFPIX];

    for (int i = 0; i < s_nr_defpix; i++) {
        has_val[i] = false;
        uint16_t adr = s_defpix_adr[i];
        if (adr >= HTPA_PIXELS) continue;
        int r = adr / 32;
        int c = adr % 32;
        int rsign = (r >= 16) ? -1 : 1;
        uint8_t mask = s_defpix_mask[i];
        float sum = 0.0f;
        int cnt = 0;
        for (int b = 0; b < 8; b++) {
            if (mask & (1U << b)) {
                int nr = r + rsign * dr[b];
                int nc = c + dc[b];
                if (nr >= 0 && nr < 32 && nc >= 0 && nc < 32) {
                    int nidx = nr * 32 + nc;
                    if (!s_defpix_map[nidx]) {
                        sum += temps[nidx];
                        cnt++;
                    }
                }
            }
        }
        // Fallback: if EEPROM mask had no usable non-defective neighbors, average all valid 8-neighbors
        if (cnt == 0) {
            for (int b = 0; b < 8; b++) {
                int nr = r + dr[b];
                int nc = c + dc[b];
                if (nr >= 0 && nr < 32 && nc >= 0 && nc < 32) {
                    int nidx = nr * 32 + nc;
                    if (!s_defpix_map[nidx]) {
                        sum += temps[nidx];
                        cnt++;
                    }
                }
            }
        }
        if (cnt > 0) {
            repaired[i] = sum / (float)cnt;
            has_val[i] = true;
        }
    }
    for (int i = 0; i < s_nr_defpix; i++) {
        if (has_val[i] && s_defpix_adr[i] < HTPA_PIXELS) {
            temps[s_defpix_adr[i]] = repaired[i];
        }
    }
}

esp_err_t htpa32x32_read_frame(htpa_frame_t *out)
{
    uint32_t ptat_sum = 0;

    // Interleave BLIND + VDD update every 10 frames (keeps eloffset & VDD fresh with ~2% duty cost)
    if (s_frame_seq > 0 && (s_frame_seq % 10) == 0) {
        esp_err_t berr = htpa_read_blind_and_vdd();
        if (berr != ESP_OK) return berr;
    }

    // Capture all 4 blocks (top rows 0..15 + bottom rows 31..16) with VDD_MEAS=0 (gives PTAT every block)
    for (int b = 0; b < HTPA_NROFBLOCKS; b++) {
        uint8_t cmd = (uint8_t)(0x09U | ((uint8_t)b << 4)); // WAKEUP | START | BLOCK
        esp_err_t err = htpa_write_reg(HTPA_REG_CONFIG, cmd);
        if (err != ESP_OK) return err;

        err = htpa_wait_eoc();
        if (err != ESP_OK) return err;

        err = htpa_read_reg(HTPA_REG_DATA_TOP, s_i2c_top_buf, sizeof(s_i2c_top_buf));
        if (err != ESP_OK) return err;
        err = htpa_read_reg(HTPA_REG_DATA_BOT, s_i2c_bot_buf, sizeof(s_i2c_bot_buf));
        if (err != ESP_OK) return err;

        ptat_sum += ((uint16_t)s_i2c_top_buf[0] << 8) | s_i2c_top_buf[1];
        ptat_sum += ((uint16_t)s_i2c_bot_buf[0] << 8) | s_i2c_bot_buf[1];

        for (int r = 0; r < 4; r++) {
            int top_row = b * 4 + r;
            int bot_row = 31 - (b * 4 + r);
            uint16_t *dst_top = &s_raw_pixel[top_row * 32];
            uint16_t *dst_bot = &s_raw_pixel[bot_row * 32];
            const uint8_t *src_top = &s_i2c_top_buf[2 + r * 64];
            const uint8_t *src_bot = &s_i2c_bot_buf[2 + r * 64];

            for (int c = 0; c < 32; c++) {
                dst_top[c] = ((uint16_t)src_top[c * 2] << 8) | src_top[c * 2 + 1];
                dst_bot[c] = ((uint16_t)src_bot[c * 2] << 8) | src_bot[c * 2 + 1];
            }
        }
    }

    // Compute PTAT average with 8-frame rolling average (matches stock's PTAT smoothing)
    int32_t ptat_now = (int32_t)((ptat_sum + 4U) >> 3);
    s_ptat_hist[s_ptat_hist_idx] = ptat_now;
    s_ptat_hist_idx = (uint8_t)((s_ptat_hist_idx + 1U) & 7U);
    if (s_ptat_hist_cnt < 8U) s_ptat_hist_cnt++;
    int32_t ptat_acc = 0;
    for (uint8_t i = 0; i < s_ptat_hist_cnt; i++) ptat_acc += s_ptat_hist[i];
    int32_t ptat_av = (ptat_acc + (int32_t)(s_ptat_hist_cnt >> 1)) / (int32_t)s_ptat_hist_cnt;
    float ta_dk_f = (float)ptat_av * s_ptat_grad + s_ptat_off;
    int32_t ta_dk = (int32_t)(ta_dk_f + 0.5f);

    // Clamp Ta index to [0, HTPA_NR_TA_ELEMENTS - 2]
    int ta_col = 0;
    for (int i = 0; i < HTPA_NR_TA_ELEMENTS - 1; i++) {
        if (ta_dk >= (int32_t)HTPA_XTA_TEMPS[i]) {
            ta_col = i;
        }
    }
    int32_t dt_ta = ta_dk - (int32_t)HTPA_XTA_TEMPS[ta_col];
    if (dt_ta < 0) dt_ta = 0;
    if (dt_ta > HTPA_TA_EQUIDISTANCE) dt_ta = HTPA_TA_EQUIDISTANCE;

    // Precompute VDD delta term (exact Heimann formula, 64-bit intermediate to prevent overflow)
    int32_t ptat_span = (int32_t)s_ptat_th2 - (int32_t)s_ptat_th1;
    int32_t vdd_term = 0;
    if (ptat_span != 0) {
        int64_t vdd_slope = ((int64_t)((int32_t)s_vdd_th2 - (int32_t)s_vdd_th1) *
                             (int64_t)(ptat_av - (int32_t)s_ptat_th1)) / (int64_t)ptat_span;
        vdd_term = (int32_t)((int64_t)s_vdd_av - (int64_t)s_vdd_th1 - vdd_slope);
    }

    // Precompute VDD compensation once per electrical-offset group (256 entries, not 1024)
    for (int g = 0; g < HTPA_ELOFF_SIZE; g++) {
        int64_t vdd_comp = (int64_t)(((int32_t)s_vdd_comp_grad[g] * ptat_av) / s_vddscgrad_div
                           + (int32_t)s_vdd_comp_off[g]) * (int64_t)vdd_term / (int64_t)s_vddscoff_div;
        s_vdd_comp_group[g] = (int32_t)vdd_comp;
    }

    // Full Heimann pixel compensation + Table 119 bilinear lookup + NVS calia/calib
    for (int m = 0; m < 32; m++) {
        int el_row = (m < 16) ? (m & 3) : (4 + (m & 3));
        int el_base = el_row * 32;
        int row_base = m * 32;

        for (int n = 0; n < 32; n++) {
            int idx = row_base + n;
            int el_idx = el_base + n;

            // 1. Thermal offset + electrical offset + precomputed VDD compensation
            int32_t vij = (int32_t)s_raw_pixel[idx]
                        - ((int32_t)s_th_grad[idx] * ptat_av) / s_gradscale_div
                        - (int32_t)s_th_off[idx]
                        - (int32_t)s_eloffset[el_idx]
                        - s_vdd_comp_group[el_idx];

            // 2. Sensitivity scaling via precomputed FPU reciprocal (eliminates 1024x 64-bit sw divides)
            float vij_f = (float)vij * s_inv_pixc[idx];
            if (vij_f < -1.0e8f) vij_f = -1.0e8f;
            if (vij_f >  1.0e8f) vij_f =  1.0e8f;
            int32_t vij_scaled = (int32_t)vij_f;

            // 3. Table 119 bilinear lookup (clamped safely to [0, HTPA_NR_AD_ELEMENTS - 2])
            int32_t ad_shifted = vij_scaled - HTPA_AD_MIN_VAL;
            int32_t ad_row = ad_shifted >> HTPA_AD_EXP_BITS;
            int32_t ad_rem = ad_shifted & (HTPA_AD_EQUIDISTANCE - 1);
            if (ad_row < 0) {
                ad_row = 0;
                ad_rem = 0;
            } else if (ad_row >= HTPA_NR_AD_ELEMENTS - 1) {
                ad_row = HTPA_NR_AD_ELEMENTS - 2;
                ad_rem = HTPA_AD_EQUIDISTANCE;
            }

            int32_t t00 = HTPA_TEMP_TABLE[ad_row][ta_col];
            int32_t t01 = HTPA_TEMP_TABLE[ad_row][ta_col + 1];
            int32_t t10 = HTPA_TEMP_TABLE[ad_row + 1][ta_col];
            int32_t t11 = HTPA_TEMP_TABLE[ad_row + 1][ta_col + 1];

            int32_t vx = t00 + ((t01 - t00) * dt_ta) / HTPA_TA_EQUIDISTANCE;
            int32_t vy = t10 + ((t11 - t10) * dt_ta) / HTPA_TA_EQUIDISTANCE;
            int32_t t_dk = vx + ((vy - vx) * ad_rem) / HTPA_AD_EQUIDISTANCE + (int32_t)s_global_off;

            // 4. Apply factory NVS blackbody calibration (calia * T_raw_dK + calib) -> deg C
            //    Clamp to physical HTPA32x32d range [-40 C, 300 C] so cold 0 dK table edges never poison AGC
            float t_cal_c = (s_nvs_calia * (float)t_dk + s_nvs_calib) * 0.1f - 273.15f;
            if (t_cal_c < -40.0f) t_cal_c = -40.0f;
            if (t_cal_c > 300.0f) t_cal_c = 300.0f;
            s_native_c[idx] = t_cal_c;
        }
    }

    // Interpolate dead pixels in native sensor coordinates before applying display rotation
    htpa_fix_dead_pixels(s_native_c);

    // Snapshot orientation atomically once per frame
    uint8_t rot = __atomic_load_n(&s_rot_90, __ATOMIC_RELAXED) & 3;
    bool mir = __atomic_load_n(&s_mirror_x, __ATOMIC_RELAXED);

    // Apply orientation transform into out->temp_c
    for (int r = 0; r < 32; r++) {
        for (int c = 0; c < 32; c++) {
            int sr = r, sc = c;
            switch (rot) {
                case 0: sr = r;      sc = c;      break;
                case 1: sr = 31 - c; sc = r;      break;
                case 2: sr = 31 - r; sc = 31 - c; break;
                case 3: sr = c;      sc = 31 - r; break;
            }
            if (mir) {
                sc = 31 - sc;
            }
            out->temp_c[r * 32 + c] = s_native_c[sr * 32 + sc];
        }
    }

    int64_t now_us = esp_timer_get_time();
    out->ta_c = ta_dk_f * 0.1f - 273.15f;
    out->vdd_raw = s_vdd_av;
    out->frame_seq = ++s_frame_seq;
    out->frame_dt_ms = (uint32_t)((now_us - s_last_frame_us) / 1000);
    s_last_frame_us = now_us;

    // 1-time post-warmup sensor integrity diagnostic (frame #15)
    if (s_frame_seq == 15) {
        double sum = 0.0, sum2 = 0.0;
        double top_sum = 0.0, bot_sum = 0.0;
        double mod4_sum[4] = { 0, 0, 0, 0 };
        float mn = 1e9f, mx = -1e9f;
        for (int r = 0; r < 32; r++) {
            for (int c = 0; c < 32; c++) {
                float v = s_native_c[r * 32 + c];
                sum += v;
                sum2 += (double)v * (double)v;
                if (r < 16) top_sum += v; else bot_sum += v;
                mod4_sum[r & 3] += v;
                if (v < mn) mn = v;
                if (v > mx) mx = v;
            }
        }
        double mean = sum / 1024.0;
        double var = (sum2 / 1024.0) - mean * mean;
        double std_c = (var > 0.0) ? sqrt(var) : 0.0;
        ESP_LOGI(TAG, "DIAG#15 ptat=%ld vdd=%u vdd_term=%ld ta=%.2fC min=%.2f max=%.2f mean=%.2f std=%.2f",
                 (long)ptat_av, s_vdd_av, (long)vdd_term, out->ta_c, mn, mx, mean, std_c);
        ESP_LOGI(TAG, "DIAG#15 top=%.2f bot=%.2f rmod4=[%.2f,%.2f,%.2f,%.2f]",
                 top_sum / 512.0, bot_sum / 512.0,
                 mod4_sum[0] / 256.0, mod4_sum[1] / 256.0, mod4_sum[2] / 256.0, mod4_sum[3] / 256.0);
    }

    return ESP_OK;
}

uint32_t htpa32x32_get_dev_id(void)
{
    return s_dev_id;
}

const char *htpa32x32_last_error(void)
{
    return s_last_err;
}

void htpa32x32_set_orientation(uint8_t rot_90, bool mirror_x)
{
    __atomic_store_n(&s_rot_90, (uint8_t)(rot_90 & 3), __ATOMIC_RELAXED);
    __atomic_store_n(&s_mirror_x, mirror_x, __ATOMIC_RELAXED);
}

uint8_t htpa32x32_get_rot(void)
{
    return __atomic_load_n(&s_rot_90, __ATOMIC_RELAXED);
}

bool htpa32x32_get_mirror_x(void)
{
    return __atomic_load_n(&s_mirror_x, __ATOMIC_RELAXED);
}
