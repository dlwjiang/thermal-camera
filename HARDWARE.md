# RT-Thermal / Q3 Hardware Map

Extracted directly from the verified 4 MB stock flash backup (`backups/stock_flash_4mb.bin`, ESP-IDF `v5.5.3`).

## SoC & Memory
- **MCU:** `ESP32-S3FH4R2` (QFN56, rev `v0.2`, Dual-Core Xtensa LX7 @ 240 MHz)
- **Flash:** 4 MB embedded Quad Flash (XMC)
- **PSRAM:** 2 MB embedded Quad PSRAM (AP_3v3) — avoid in pixel inner loops; keep all 32×32 DSP buffers & SPI DMA strips in internal SRAM.
- **Security:** Secure Boot Disabled, Flash Encryption Disabled (`0x00000000`).

## Power, Button & Battery
| Function | GPIO | Details |
| :--- | :--- | :--- |
| **Power Soft-Latch Hold** | **GPIO 36** | `OUTPUT`, assert `HIGH` immediately at start of `app_main()`. Setting `LOW` cuts board power. |
| **Physical Single Button** | **GPIO 37** | `INPUT`, internal pull-up enabled, active `LOW`. |
| **Battery Voltage ADC** | **GPIO 4** | `ADC1_CHANNEL_3`, `ADC_ATTEN_DB_12`, 12-bit. Divider: `150 kΩ` upper, `56 kΩ` lower (`V_batt = V_adc * 206 / 56`). |

## Thermal Sensor — Heimann HTPA32x32d (Dedicated I²C Bus 1)
| Function | GPIO / Value | Details |
| :--- | :--- | :--- |
| **I²C Port** | `I2C_NUM_1` | Internal pull-ups enabled, glitch filter = 7 |
| **SDA / SCL** | **GPIO 6 / GPIO 7** | Dedicated bus (isolated from touch) |
| **Calibration EEPROM** | `0x50` @ **400 kHz** | `scl_wait_us = 10000` |
| **Sensor ASIC** | `0x1A` @ **1 MHz** | `scl_wait_us = 10000`, 4 top blocks (`0x0A`) + 4 bottom blocks (`0x0B`), 258 bytes each |
| **Lookup Table** | `TABLE 119` | `7` ambient temps (`2782..3382 dK`, step `100`) × `1595` AD steps (`-1024..102016`, step `64`, `V=0` at row `16`) |
| **Factory NVS Cal** | Namespace `KT` | `calia` (float), `calib` (float): `T_cal_dK = calia * T_raw_dK + calib` |

## Display — 1.69" ST7789V (240×280)
| Function | GPIO / Value | Details |
| :--- | :--- | :--- |
| **SPI Host** | `SPI2_HOST` | DMA auto channel, **80 MHz**, Mode 0, RGB565 (byte-swapped) |
| **MOSI / SCLK / MISO** | **GPIO 12 / GPIO 13 / -1** | |
| **CS / DC / RST** | **GPIO 14 / GPIO 17 / GPIO 9** | |
| **Geometry** | `240 × 280` | `esp_lcd_panel_set_gap(panel, 0, 20)`, `invert_color = true` |
| **Backlight PWM** | **GPIO 18** | `LEDC` Low-Speed Timer 0 / Ch 0, **25 kHz**, 10-bit (`0..1023`) |

## Touchscreen — CST816S (I²C Bus 0)
| Function | GPIO / Value | Details |
| :--- | :--- | :--- |
| **I²C Port** | `I2C_NUM_0` | Internal pull-ups enabled, `400 kHz` bus / `100 kHz` device |
| **SDA / SCL** | **GPIO 10 / GPIO 11** | |
| **I²C Address** | `0x15` | |
| **INT / RST** | **GPIO 8 / -1** | `INT` active `LOW`, no hardware reset pin |
| **Coordinates** | `240 × 280` | `swap_xy=0, mirror_x=0, mirror_y=0` |

## Flash Partition Table (Stock Layout — Preserved)
| Name | Type | SubType | Offset | Size | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `nvs` | data | nvs | `0x9000` | `0x5000` (20 KB) | **NEVER ERASE** — holds `KT` (`ACTKEY`, `calia`, `calib`) |
| `otadata` | data | ota | `0xe000` | `0x2000` (8 KB) | Selects active OTA slot (`app0` or `app1`) |
| `app0` | app | ota_0 | `0x10000` | `0x140000` (1280 KB) | Stock firmware (`IR_CAM`) — can remain intact! |
| `app1` | app | ota_1 | `0x150000` | `0x140000` (1280 KB) | Custom firmware slot (dual-boot safe!) |
| `spiffs` | data | spiffs | `0x290000` | `0x160000` (1408 KB) | Unused |
| `coredump` | data | coredump | `0x3f0000` | `0x10000` (64 KB) | Crash dump |
