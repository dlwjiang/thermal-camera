#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

// Display strip height for double-buffered internal-SRAM DMA transfers.
// 280 * 40 * 2 = 22,400 bytes per buffer (2 buffers = 44.8 KB internal DMA SRAM).
// 240 / 40 = 6 strips exactly!
#define LCD_STRIP_HEIGHT 40
#define LCD_NUM_STRIPS   (240 / LCD_STRIP_HEIGHT)

// Initialize ST7789V @ 80 MHz SPI2 DMA and 25 kHz LEDC PWM backlight (starts dark!).
esp_err_t st7789_dma_init(void);

// Set physical backlight brightness (0..100).
// 0 = completely off, 1..5 = ultra-dim night-vision preserving floor (PWM duty 4..18 / 1023).
void st7789_set_backlight(int percent);
int st7789_get_backlight(void);

// Acquire the next free internal-SRAM DMA strip buffer (280 x LCD_STRIP_HEIGHT RGB565BE).
// Blocks only if the previous DMA transfer into this buffer is still in flight.
// Returns NULL on timeout so callers never overwrite a buffer still owned by DMA!
uint16_t *st7789_acquire_strip(int strip_idx);

// Submit strip_idx (0..LCD_NUM_STRIPS-1) asynchronously to SPI2 DMA.
esp_err_t st7789_flush_strip(int strip_idx, uint16_t *buf);

// Wait for all in-flight DMA transfers to finish. Returns true if all completed cleanly.
bool st7789_wait_done(void);

// Utility: convert 8-bit R,G,B to big-endian RGB565 (MSB byte first in memory for 4-wire SPI).
// Verified against stock firmware disp_flush (0x4200aeb0), which byte-swaps every pixel before
// esp_lcd_panel_draw_bitmap even with vendor command 0xB0 0x00 0xF8 active.
static inline uint16_t rgb565_be(uint8_t r, uint8_t g, uint8_t b)
{
    uint16_t c = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
    return (uint16_t)((c << 8) | (c >> 8));
}
