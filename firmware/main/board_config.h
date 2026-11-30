#pragma once

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_adc/adc_oneshot.h"

// ---------------------------------------------------------------------------
// Power Soft-Latch & Physical Single Button
// ---------------------------------------------------------------------------
// CRITICAL: GPIO 36 MUST be driven HIGH immediately at the start of app_main()
// so the soft-latch stays on once the user releases the power button.
#define BOARD_PIN_PWR_HOLD      GPIO_NUM_36
#define BOARD_PIN_BUTTON        GPIO_NUM_37  // Active LOW, internal pull-up

// ---------------------------------------------------------------------------
// Battery Voltage ADC (1S LiPo via 56k upper / 150k lower divider)
// Verified from stock firmware disassembly: Vbat = Vadc * (56k + 150k) / 150k
// ---------------------------------------------------------------------------
#define BOARD_PIN_BATT_ADC      GPIO_NUM_4   // ADC1_CHANNEL_3 on ESP32-S3
#define BOARD_BATT_R_UPPER_OHM  56000.0f
#define BOARD_BATT_R_LOWER_OHM  150000.0f
#define BOARD_BATT_DIV_RATIO    ((BOARD_BATT_R_UPPER_OHM + BOARD_BATT_R_LOWER_OHM) / BOARD_BATT_R_LOWER_OHM)

// ---------------------------------------------------------------------------
// Display: 1.69" ST7789V (280x240 landscape 90 deg CW, x_gap=20) on SPI2 @ 80 MHz
// ---------------------------------------------------------------------------
#define BOARD_LCD_SPI_HOST      SPI2_HOST
#define BOARD_PIN_LCD_MOSI      GPIO_NUM_12
#define BOARD_PIN_LCD_SCLK      GPIO_NUM_13
#define BOARD_PIN_LCD_MISO      GPIO_NUM_NC
#define BOARD_PIN_LCD_CS        GPIO_NUM_14
#define BOARD_PIN_LCD_DC        GPIO_NUM_17
#define BOARD_PIN_LCD_RST       GPIO_NUM_9
#define BOARD_PIN_LCD_BL        GPIO_NUM_18  // LEDC 25 kHz, 10-bit PWM

#define BOARD_LCD_WIDTH         280
#define BOARD_LCD_HEIGHT        240
#define BOARD_VIEWPORT_SIZE     240
#define BOARD_LCD_X_GAP         20
#define BOARD_LCD_Y_GAP         0
// 40 MHz is ESP32-S3's max documented GPIO-Matrix SPI speed (pins 12/13/14 are non-IOMUX).
// Full 280x240 frame takes 26.9 ms (~37 FPS max — >3x faster than 10-12 Hz thermal sensor).
#define BOARD_LCD_SPI_HZ        (40 * 1000 * 1000)

// ---------------------------------------------------------------------------
// Touchscreen: CST816S on I2C0
// ---------------------------------------------------------------------------
#define BOARD_TOUCH_I2C_PORT    I2C_NUM_0
#define BOARD_PIN_TOUCH_SDA     GPIO_NUM_10
#define BOARD_PIN_TOUCH_SCL     GPIO_NUM_11
#define BOARD_PIN_TOUCH_INT     GPIO_NUM_8   // Active LOW
#define BOARD_PIN_TOUCH_RST     GPIO_NUM_NC
#define BOARD_TOUCH_I2C_ADDR    0x15
#define BOARD_TOUCH_I2C_HZ      100000

// ---------------------------------------------------------------------------
// Thermal Sensor: Heimann HTPA32x32d on Dedicated I2C1
// ---------------------------------------------------------------------------
#define BOARD_HTPA_I2C_PORT     I2C_NUM_1
#define BOARD_PIN_HTPA_SDA      GPIO_NUM_6
#define BOARD_PIN_HTPA_SCL      GPIO_NUM_7
#define BOARD_HTPA_EEPROM_ADDR  0x50
#define BOARD_HTPA_EEPROM_HZ    400000
#define BOARD_HTPA_SENSOR_ADDR  0x1A
#define BOARD_HTPA_SENSOR_HZ    1000000
#define BOARD_HTPA_SCL_WAIT_US  10000

// ---------------------------------------------------------------------------
// NVS Calibration Namespace (Factory Stock — Read-Only!)
// ---------------------------------------------------------------------------
#define BOARD_NVS_FACTORY_NS    "KT"
#define BOARD_NVS_APP_NS        "mini_ir"
