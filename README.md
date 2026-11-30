# RT-Thermal / Q3 — Open Custom Firmware

**Reverse-engineered hardware documentation and ground-up ESP-IDF (`v5.5`) custom firmware for the pocket RT-Thermal / Q3 ESP32-S3 thermal camera (`Heimann HTPA32x32d` + `1.69" ST7789V` + `CST816S`).**

Built to turn a low-resolution `32×32` pocket imager into a fast, calm, radiometrically accurate tool — with **zero-risk dual-boot coexistence** alongside the factory firmware and calibration.

<p align="center">
  <img src="docs/hero_ui_modes.png" alt="Three purpose-built thermal views: Inspect, Draft, and Night" width="100%" />
</p>

---

## Highlights

- **100% Non-Destructive Dual-Boot:** Installs into the unused `app1` (`0x150000`) OTA partition while leaving the stock `IR_CAM` firmware (`app0`), bootloader, partition table, and factory blackbody NVS calibration (`KT`) untouched. Switch back to stock anytime in 2 taps (`Settings → BOOT STOCK FW`).
- **56.25× Smooth Temperature-Space Upscaling (`32×32 → 240×240`):** Separable 2D Q12 **Clamped Catmull-Rom Cubic** interpolation in temperature space — eliminates blocky mosaic squares and RGB bilinear false-color halos while preserving **100% of 1-pixel hotspot contrast**.
- **Full Heimann `HTPA32x32d` Radiometric Pipeline:** Reads the 8 KB sensor EEPROM, applies PTAT/ambient/thermal-gradient/VDD compensation, order-independent dead-pixel repair, bilinear Table 119 lookup (`7 Ta × 1595 AD`), and the factory unit-specific blackbody NVS calibration (`KT: calia, calib`).
- **3 Purpose-Built Views:** **Inspect** (Inferno, unclipped hot-wire peak), **Draft** (neutral wall + vivid cyan cold air-leak detector with live `ΔT` vs room median), and **Night** (true-black zero-blue palette + pre-AGC Difference-of-Gaussians distant warm-target beacon).
- **Minimal-Touch, One-Handed Ergonomics:** Fixed center crosshair (no jumpy auto-tracking), **double-tap anywhere** for live 8-frame **Flat-Field NUC**, vertical drag for full `1–100%` manual brightness across all modes, and rounded-bezel-safe HUD geometry.
- **Rock-Solid Dual-Core Firmware:** Event-driven Core 1 DMA strip renderer (zero idle SPI traffic), 40 MHz GPIO-Matrix SPI, 5 s TWDT panic guard, independent hardware-timer 3 s failsafe power-off, and ~163 KB internal SRAM footprint (**no PSRAM required**, `354 KB` binary = 73% of `app1` free).

---

## Hardware Reverse Engineering

> **Tested Hardware:** [RT-Thermal / Q3 ESP32-S3 Thermal Camera (Taobao listing)](https://item.taobao.com/item.htm?id=895210694746)

The RT-Thermal / Q3 ships with no public schematics, SDK, or pinout. Starting from a full 4 MB SPI flash dump (`backups/stock_flash_4mb.bin`, gitignored locally), we extracted the partition table, disassembled the stock ESP-IDF binary (`IR_CAM`), verified live register behavior, and documented the complete hardware interface in **[`HARDWARE.md`](HARDWARE.md)**.

### Verified Hardware Architecture

| Subsystem | Component | Interface & Verified Pins | Key Reverse-Engineering Findings |
| :--- | :--- | :--- | :--- |
| **MCU** | `ESP32-S3FH4R2` (240 MHz dual-core LX7) | 4 MB XMC Quad Flash (`DIO @ 80 MHz`), 512 KB SRAM | Secure Boot & Flash Encryption disabled; custom FW fits in ~163 KB internal SRAM (2 MB PSRAM disabled). |
| **Thermal Sensor** | Heimann `HTPA32x32d` (`32×32` thermopile) | Dedicated `I2C_NUM_1` — SDA `GPIO 6`, SCL `GPIO 7` | Sensor ASIC `0x1A` @ `1 MHz` (4 top `0x0A` + 4 mirrored bottom `0x0B` blocks + interleaved BLIND/VDD `0x0F`); 8 KB EEPROM `0x50` @ `400 kHz`. |
| **Display** | `1.69"` `ST7789V` (`240×280` → `280×240` landscape) | `SPI2_HOST` — MOSI `12`, SCLK `13`, CS `14`, DC `17`, RST `9`, BL `18` | `MADCTL=0x60`, gap `(0, 20)`, `invert_color=true`, ~40 px physical rounded black corners. Backlight driven at `25 kHz` 10-bit LEDC PWM. |
| **Touch** | `CST816S` capacitive controller | Dedicated `I2C_NUM_0` — SDA `10`, SCL `11`, INT `8` (no RST) | Auto-sleeps and **NACKs** between touches — driver must stay silent until `INT` falls and never trip on expected idle NACKs. |
| **Power & Button** | Soft-latch hold + single active-LOW button | Latch `GPIO 36` (`HIGH` = on), Button `GPIO 37`, Batt ADC `GPIO 4` | `app_main()` must drive `GPIO 36 HIGH` immediately. Battery uses `150 kΩ / 56 kΩ` divider (`V_batt = V_adc × 206 / 56`). |

### Subtle Hardware Quirks Discovered & Fixed

1. **Sensor-to-Display Orientation (`Pure Transpose`):** Because the sensor is mounted rotated relative to the landscape-rotated `ST7789V`, native rows/columns map to screen pixels via `rot_90 = 3, mirror_x = true` — which simplifies to a pure matrix transpose `out[r, c] = native[c, r]` so hand motion matches screen motion 1:1 on all four axes.
2. **ESP32-S3 GPIO-Matrix SPI Ceiling (`40 MHz` vs `80 MHz`):** The display pins route through the ESP32-S3 GPIO Matrix (not IOMUX). Running `SPI2_HOST` at the stock `80 MHz` exceeds GPIO-Matrix timing specs; clamping to **`40 MHz`** still pushes a full double-buffered `280×240` frame in `26.9 ms` (`37 FPS` ceiling — nearly 3× faster than the `~13.5 Hz` sensor) with rock-solid DMA stability.
3. **CST816S Sleep-NACK Lockout:** Polling `0x15` while the touch IC is asleep triggers repeated I²C NACK timeouts and stalls the bus. Our driver parks on an `INT` (`GPIO 8`) falling-edge ISR and only performs I²C reads during active touch gestures.
4. **Rounded-Corner Safe HUD:** The `1.69"` glass bezel masks roughly `40 px` off every corner. All sidebar telemetry (`x = 242..273`, `y = 26..211`) and top temperature chips are inset to stay 100% readable inside the visible curve.
5. **Clean Soft-Latch Power-Off Without Reboot:** Releasing `GPIO 36` while the user is still holding `GPIO 37` causes the PMIC to immediately reboot the ESP32-S3. Our power-off path blanks the display, shows a clear shutdown state, waits for button release, and only then drops `GPIO 36 LOW` — backed by an independent `esp_timer` 3-second hardware failsafe that works even if a task deadlocks.

---

## Safe Dual-Boot OTA Architecture

One of the first discoveries from the flash dump was the **factory blackbody calibration** stored in NVS (`0x009000`, namespace `KT`, keys `calia` and `calib`). Every individual `HTPA32x32d` unit is calibrated against a reference blackbody at the factory; erasing NVS permanently shifts absolute temperature accuracy.

Instead of overwriting the stock firmware, our flasher (`scripts/flash_app1.py`) touches **only two flash regions**:
1. `0x150000` (`app1`) — our `354 KB` custom firmware binary (`thermal_cam_mini.bin`).
2. `0x00F000` (`otadata` sector 1) — writes a valid `esp_ota_select_entry_t` (`seq=4`, `ESP_OTA_IMG_VALID`) so the untouched stock bootloader boots `ota_1`.

<p align="center">
  <img src="docs/flash_memory_map.svg" alt="4 MB Dual-Boot Flash Partition Map" width="100%" />
</p>

Because stock `app0` (`0x010000`) and `otadata` sector 0 (`0x00E000`, `seq=3`) remain intact, selecting **`BOOT STOCK FW`** in the on-device Settings menu calls `esp_ota_set_boot_partition(app0)` and reboots straight back into the factory RT-Thermal firmware in under a second.

---

## Making `32×32` Look 56× Higher Resolution

Native `32×32` thermal sensors only output `1,024` pixels per frame. Stock pocket cameras typically stretch those pixels with nearest-neighbor blocks or naive RGB bilinear blending — producing either chunky mosaic grids or muddy false-color halos between palette stops.

Our firmware separates **sensor radiometry** (Core 0) from **perceptual DSP & DMA rendering** (Core 1) in a lock-free double-buffered pipeline:

```mermaid
flowchart LR
    subgraph C0["Core 0 — Acquisition & Radiometry (~13.5 Hz)"]
        A["HTPA32x32d I2C @ 1 MHz<br/>4 top + 4 bottom + BLIND/VDD"] --> B["Radiometric Pipeline<br/>FPU inv_pixc · 256-grp VddComp<br/>Dead-Pixel Repair · Table 119"]
        B --> C["Factory NVS Blackbody Cal<br/>KT: calia, calib"]
    end

    C -->|Lock-free snapshot + notify| D

    subgraph C1["Core 1 — Event-Driven DSP & Display"]
        D["Flat-Field NUC<br/>8-frame offset map"] --> E["cos⁴ Motion-Adaptive IIR<br/>~0.04–0.06 °C steady NETD"]
        E --> F["Pre-AGC DoG Detector<br/>1–2 px Night cat beacon"]
        E --> G["Display-Only 3×3 Bilateral<br/>Edge-preserving wall denoise"]
        G --> H["Double-Plateau AGC<br/>+ Clamped Catmull-Rom Q12<br/>32×32 → 240×240 (56.25×)"]
        H --> I["Palette LUT + 5×7 HUD<br/>6×40-line SPI DMA @ 40 MHz"]
    end
```

### Why Clamped Catmull-Rom Cubic in Temperature Space?

<p align="center">
  <img src="docs/upscaling_comparison.png" alt="Comparison of Nearest-Neighbor, RGB Bilinear, Temp-Space B-Spline, and Clamped Catmull-Rom Cubic upscaling" width="100%" />
</p>

1. **Interpolate °C first, map color last:** Naive RGB bilinear averages *already-colored* pixels, inventing muddy purple/gray colors that do not exist in the thermal palette (visible on the 1-px target in Panel 2 above). By running separable 2D cubic interpolation on **normalized temperature values (`Q8`/`Q12` fixed-point)** and looking up the `256`-entry `RGB565` palette *only at the final `240×240` pixel*, color gradients stay razor-clean and strictly monotonic.
2. **Catmull-Rom beats B-Spline on tiny targets:** A uniform Cubic B-Spline is an *approximating* filter (`w(0) = 4/6` per axis → `(4/6)² = 44.4%` in 2D), which washes out a distant 1-pixel cat or hot SMD resistor by **55.6%**. Catmull-Rom is an *interpolating* cubic (`w(0) = 1.0`), preserving **100% of 1-pixel peak contrast** while keeping curved edges and gradients silky smooth.
3. **Clamped zero-ringing:** Because Catmull-Rom has slight negative side lobes (`-1/16`), we clamp both the horizontal intermediate pass (`32×240`) and vertical pass (`240×240`) to `[0, 1]` so high-contrast edges never produce dark ringing halos.
4. **Noise suppression without smearing edges:**
   - **Flat-Field NUC:** Thermopile arrays accumulate tiny fixed-pattern pixel-to-pixel drift over temperature. Double-tapping anywhere while pointing at any uniform surface (wall, palm, desk) averages 8 frames and subtracts each pixel's residual DC offset, printing the exact RMS error flattened (e.g. `NUC OK 0.18C`).
   - **`cos⁴` Optical Noise Weighting:** Corner pixels receive less IR energy due to lens vignetting (`cos⁴(θ)`), so they carry higher noise. Our temporal IIR raises the motion-gate threshold smoothly toward the corners — silencing corner shimmer while keeping the center snappy.
   - **Display-Only 3×3 Bilateral Filter:** Smooths `±0.25–0.45 °C` flat-wall sensor noise before upscaling while preserving real thermal edges (`≥ 1.2 °C`), and **never touches the radiometric buffer** used for temperature readouts or the Night-mode DoG beacon.

---

## Modes & Controls

Because a `1.69"` screen is small in the field, the UI is deliberately designed to **rely on touch as little as possible** — fixed center aiming, no floating markers chasing noise, and fast single gestures.

### Thermal Views

| Mode | Palette | Tuned DSP Behavior | HUD Readout |
| :--- | :--- | :--- | :--- |
| **Inspect (`INSP`)** | Inferno (black → violet → orange → cream) | Calm steady IIR (`~0.06 °C` NETD), `0.5%` low clip, **unclipped top** so 1-px hot wires peak white | Center 2×2 average + Scene `HI` max |
| **Draft (`DRFT`)** | Cyan cold leaks → neutral charcoal → warm amber | Deep steady IIR (`~0.04 °C` NETD), tight `1.8 °C` min span, clips warm radiators so cold seams glow electric cyan | Center 2×2 average + signed `DT` vs room median |
| **Night (`NGHT`)** | True `#000000` black → crimson → amber (**zero blue**) | Fast low-latency pan (`α=0.42`), clips cold night sky/foliage to pure black, **pre-AGC DoG 1–2 px warm-target beacon** | Center 2×2 average + pulsing target brackets & temp |

### Controls & Gestures

| Input | Action |
| :--- | :--- |
| **Top Button — Short Press** | Freeze / Resume live thermal frame (`FRZ` badge) |
| **Top Button — Hold 1.5 s** | Clean software power-off (releases `GPIO 36` after button release) |
| **Top Button — Hold 3.0 s** | Independent hardware-timer failsafe power-off (works even if software hangs) |
| **Swipe Left / Right** | Switch views (`Inspect` ↔ `Draft` ↔ `Night`) |
| **Double-Tap Thermal Image** | Run 8-frame **Flat-Field NUC** (point at any uniform wall/palm; shows progress bar & `NUC OK 0.xxC`) |
| **Vertical Drag (Anywhere)** | Adjust backlight brightness smoothly (`1–100%`, persisted across all views) |
| **Tap Right Sidebar** | Lock / Unlock auto-ranging temperature span (`LCK` badge) |
| **Long Press (≥ 600 ms)** | Open 3-row Settings overlay: `TEMP UNIT (°C/°F)`, `FLAT-FIELD NUC`, `BOOT STOCK FW` (2-tap confirm) |

---

## Project Structure

```text
thermal-camera/
├── HARDWARE.md                 # Complete reverse-engineered pinout, buses, EEPROM, flash map & quirks
├── README.md                   # This document
├── docs/                       # Visual documentation assets (hero renders, DSP benchmark, flash map)
├── scripts/
│   └── flash_app1.py           # Safe dual-boot flasher (writes ONLY app1 @ 0x150000 + otadata @ 0xf000)
├── backups/                    # Local-only factory 4 MB flash dump (gitignored — never publish KT NVS!)
└── firmware/                   # ESP-IDF v5.5 project (target: esp32s3)
    ├── CMakeLists.txt
    ├── partitions.csv          # Exact stock 4 MB dual-OTA partition table
    ├── sdkconfig.defaults      # DIO 80 MHz, internal SRAM, 5 s TWDT panic, USB-Serial/JTAG console
    └── main/
        ├── main.c              # Dual-core tasks, power latch, button/touch gestures, 3 s failsafe timer
        ├── board_config.h      # Verified GPIO, SPI, I2C, ADC, LEDC & display geometry constants
        ├── htpa32x32d.c/.h     # Heimann 1 MHz sensor driver, 8 KB EEPROM loader, radiometry & Table 119
        ├── htpa_table119.c/.h  # Extracted 7×1595 Heimann radiometric temperature lookup table
        ├── thermal_dsp.c/.h    # NUC, cos⁴ IIR, bilateral denoiser, AGC, DoG beacon & Q12 Catmull-Rom cubic
        ├── hud_render.c/.h     # Strip-clipped 5×7 HUD, rounded-corner safe sidebar & 3-row Settings menu
        ├── st7789_dma.c/.h     # 40 MHz SPI2 DMA double-buffered 6×40-line display driver + PWM backlight
        ├── cst816s_touch.c/.h  # Interrupt-driven sleep-safe CST816S touch & gesture recognizer
        └── prefs_store.c/.h    # Read-only factory KT loader + separate NVS user prefs + OTA stock reboot
```

---

## Building & Safe Dual-Boot Flashing

> [!CAUTION]
> **NEVER run `idf.py flash`, `idf.py erase-flash`, or overwrite `0x009000` (`nvs`).**
> Always flash using `scripts/flash_app1.py`, which writes strictly to `app1` (`0x150000`) and `otadata` sector 1 (`0x00F000`). Before flashing any new unit for the first time, back up the full 4 MB flash (`esptool.py --chip esp32s3 read-flash 0x0 0x400000 backups/stock_flash_4mb.bin`) and keep it safe offline.

### Prerequisites

- **ESP-IDF `v5.5.x`** (tested with `v5.5.3`)
- Python 3 + `esptool` (included in the ESP-IDF environment)

### 1. Build Firmware

```bash
source ~/esp/esp-idf/export.sh
cd firmware
idf.py set-target esp32s3
idf.py build
```

Expected output size: `~354 KB` (`~27%` of the `1280 KB` `app1` partition, zero warnings).

### 2. Flash Safely to `app1`

Plug the camera in over USB-C, run the flasher, and **press and hold the top button** when prompted so the ESP32-S3 soft-latch stays powered during USB enumeration and flashing:

```bash
python3 scripts/flash_app1.py
```

The script automatically waits for `/dev/cu.usbmodem*` (macOS) or `/dev/ttyACM*` (Linux), flashes `firmware/build/thermal_cam_mini.bin` to `0x150000`, writes `otadata` sector 1 to `0x00F000`, verifies checksums, and hard-resets directly into the custom firmware.

*(Tip: If you previously switched back to stock via `Settings → BOOT STOCK FW`, the stock switch increments the OTA sequence counter in sector 0 — pass `--seq 6` or the next even number to `scripts/flash_app1.py` to select `app1` again.)*

---

## License

Reverse-engineered hardware documentation and custom firmware source code are provided for educational and personal hardware modification purposes. Proprietary stock flash backups and unit-specific factory NVS calibration data are intentionally excluded via `.gitignore`.
