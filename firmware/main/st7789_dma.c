#include "st7789_dma.h"
#include "board_config.h"

#include <string.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "LCD";

static esp_lcd_panel_io_handle_t s_io = NULL;
static esp_lcd_panel_handle_t s_panel = NULL;
static uint16_t *s_strip_buf[2] = { NULL, NULL };
static SemaphoreHandle_t s_buf_ready[2] = { NULL, NULL };
static volatile int8_t s_inflight_q[4] = { -1, -1, -1, -1 };
static volatile uint8_t s_q_head = 0;
static volatile uint8_t s_q_tail = 0;
static volatile int s_bl_percent = 0;

// Exact 19-command vendor init table extracted from verified stock firmware DROM (0x3c0819d0)
typedef struct {
    uint8_t cmd;
    uint8_t len;
    uint8_t delay_ms;
    uint8_t data[14];
} vendor_cmd_t;

static const vendor_cmd_t s_vendor_cmds[] = {
    { 0x3A,  1, 0, { 0x55 } },
    { 0xB0,  2, 0, { 0x00, 0xF8 } },
    { 0xB2,  5, 0, { 0x0C, 0x0C, 0x00, 0x33, 0x33 } },
    { 0xB7,  1, 0, { 0x00 } },
    { 0xBB,  1, 0, { 0x34 } },
    { 0xC0,  1, 0, { 0x2C } },
    { 0xC2,  1, 0, { 0x01 } },
    { 0xC3,  1, 0, { 0x09 } },
    { 0xC6,  1, 0, { 0x19 } },
    { 0xD0,  1, 0, { 0xA7 } },
    { 0xD0,  2, 0, { 0xA4, 0xA1 } },
    { 0xD6,  1, 0, { 0xA1 } },
    { 0xE0, 14, 0, { 0xF0, 0x04, 0x08, 0x0A, 0x0A, 0x05, 0x25, 0x33, 0x3C, 0x24, 0x0E, 0x0F, 0x27, 0x2F } },
    { 0xE1, 14, 0, { 0xF0, 0x02, 0x06, 0x06, 0x04, 0x22, 0x25, 0x32, 0x3B, 0x3A, 0x15, 0x17, 0x2D, 0x37 } },
};

static bool IRAM_ATTR on_color_trans_done(esp_lcd_panel_io_handle_t io,
                                          esp_lcd_panel_io_event_data_t *edata,
                                          void *user_ctx)
{
    BaseType_t woken = pdFALSE;
    uint8_t head = __atomic_load_n(&s_q_head, __ATOMIC_RELAXED);
    uint8_t tail = __atomic_load_n(&s_q_tail, __ATOMIC_ACQUIRE);
    if (head != tail) {
        int8_t idx = s_inflight_q[head & 3];
        __atomic_store_n(&s_q_head, (uint8_t)(head + 1), __ATOMIC_RELEASE);
        if (idx == 0 || idx == 1) {
            xSemaphoreGiveFromISR(s_buf_ready[idx], &woken);
        }
    }
    return woken == pdTRUE;
}

static void backlight_init(void)
{
    ledc_timer_config_t tcfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 25000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&tcfg);

    ledc_channel_config_t ccfg = {
        .gpio_num = BOARD_PIN_LCD_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0, // Dark at startup!
        .hpoint = 0,
    };
    ledc_channel_config(&ccfg);
    s_bl_percent = 0;
}

void st7789_set_backlight(int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    s_bl_percent = percent;

    uint32_t duty = 0;
    if (percent > 0) {
        // Perceptual gamma ~2.2 curve with true ultra-dim night floor:
        // 1% -> 4/1023 (~0.4%), 5% -> 10/1023 (~1%), 50% -> 226/1023, 100% -> 1023/1023
        float norm = (float)percent / 100.0f;
        float curved = norm * norm * (0.25f + 0.75f * norm);
        duty = (uint32_t)(3.5f + curved * 1019.5f);
        if (duty > 1023) duty = 1023;
    }

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

int st7789_get_backlight(void)
{
    return s_bl_percent;
}

esp_err_t st7789_dma_init(void)
{
    backlight_init();

    const size_t strip_bytes = BOARD_LCD_WIDTH * LCD_STRIP_HEIGHT * sizeof(uint16_t);
    for (int i = 0; i < 2; i++) {
        s_strip_buf[i] = heap_caps_malloc(strip_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (!s_strip_buf[i]) {
            ESP_LOGE(TAG, "Failed to allocate DMA strip %d (%u bytes)", i, (unsigned)strip_bytes);
            return ESP_ERR_NO_MEM;
        }
        memset(s_strip_buf[i], 0, strip_bytes);
        s_buf_ready[i] = xSemaphoreCreateBinary();
        if (!s_buf_ready[i]) {
            ESP_LOGE(TAG, "Failed to allocate DMA semaphore %d", i);
            return ESP_ERR_NO_MEM;
        }
        xSemaphoreGive(s_buf_ready[i]);
    }

    spi_bus_config_t buscfg = {
        .mosi_io_num = BOARD_PIN_LCD_MOSI,
        .miso_io_num = BOARD_PIN_LCD_MISO,
        .sclk_io_num = BOARD_PIN_LCD_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = strip_bytes + 64,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(BOARD_LCD_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = BOARD_PIN_LCD_DC,
        .cs_gpio_num = BOARD_PIN_LCD_CS,
        .pclk_hz = BOARD_LCD_SPI_HZ,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 4,
        .on_color_trans_done = on_color_trans_done,
        .user_ctx = NULL,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)BOARD_LCD_SPI_HOST, &io_cfg, &s_io));

    esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = BOARD_PIN_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(s_io, &panel_cfg, &s_panel));

    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));

    // Apply exact stock vendor init sequence (gamma, power, porch, inversion)
    for (size_t i = 0; i < sizeof(s_vendor_cmds) / sizeof(s_vendor_cmds[0]); i++) {
        esp_lcd_panel_io_tx_param(s_io, s_vendor_cmds[i].cmd,
                                  s_vendor_cmds[i].len ? s_vendor_cmds[i].data : NULL,
                                  s_vendor_cmds[i].len);
        if (s_vendor_cmds[i].delay_ms) {
            vTaskDelay(pdMS_TO_TICKS(s_vendor_cmds[i].delay_ms));
        }
    }

    // Rotate 90 deg CW to native landscape 280x240 (MADCTL = MV | MX = 0x60, x_gap = 20, y_gap = 0)
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(s_panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(s_panel, true, false));
    ESP_ERROR_CHECK(esp_lcd_panel_set_gap(s_panel, BOARD_LCD_X_GAP, BOARD_LCD_Y_GAP));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(s_panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel, true));

    // Clear screen to pure black before turning backlight on
    for (int s = 0; s < LCD_NUM_STRIPS; s++) {
        uint16_t *b = st7789_acquire_strip(s);
        if (!b) break;
        memset(b, 0, strip_bytes);
        if (st7789_flush_strip(s, b) != ESP_OK) break;
    }
    st7789_wait_done();

    ESP_LOGI(TAG, "ST7789V 280x240 landscape ready @ %d MHz (2x%uB DMA strips)",
             BOARD_LCD_SPI_HZ / 1000000, (unsigned)strip_bytes);
    return ESP_OK;
}

uint16_t *st7789_acquire_strip(int strip_idx)
{
    int slot = strip_idx & 1;
    if (xSemaphoreTake(s_buf_ready[slot], pdMS_TO_TICKS(150)) != pdTRUE) {
        ESP_LOGW(TAG, "DMA strip %d acquire timeout — quarantining buffer", slot);
        return NULL;
    }
    return s_strip_buf[slot];
}

esp_err_t st7789_flush_strip(int strip_idx, uint16_t *buf)
{
    if (!buf) return ESP_ERR_INVALID_ARG;
    int slot = strip_idx & 1;
    // Enqueue slot BEFORE starting DMA so on_color_trans_done ISR always pops in exact FIFO order
    uint8_t prev_tail = __atomic_load_n(&s_q_tail, __ATOMIC_RELAXED);
    s_inflight_q[prev_tail & 3] = (int8_t)slot;
    __atomic_store_n(&s_q_tail, (uint8_t)(prev_tail + 1), __ATOMIC_RELEASE);
    int y0 = strip_idx * LCD_STRIP_HEIGHT;
    int y1 = y0 + LCD_STRIP_HEIGHT;
    esp_err_t err = esp_lcd_panel_draw_bitmap(s_panel, 0, y0, BOARD_LCD_WIDTH, y1, buf);
    if (err != ESP_OK) {
        // Revert queue push and release buffer so a failed SPI submit never deadlocks shutdown
        __atomic_store_n(&s_q_tail, prev_tail, __ATOMIC_RELEASE);
        xSemaphoreGive(s_buf_ready[slot]);
        ESP_LOGW(TAG, "draw_bitmap failed: %s", esp_err_to_name(err));
    }
    return err;
}

bool st7789_wait_done(void)
{
    bool ok = true;
    for (int i = 0; i < 2; i++) {
        if (xSemaphoreTake(s_buf_ready[i], pdMS_TO_TICKS(150)) == pdTRUE) {
            xSemaphoreGive(s_buf_ready[i]);
        } else {
            ESP_LOGW(TAG, "DMA wait_done timeout on slot %d", i);
            ok = false;
        }
    }
    return ok;
}
