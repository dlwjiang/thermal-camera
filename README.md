# RT-Thermal / Q3 — Open Custom Radiometric Firmware

**Reverse-engineered hardware documentation and ground-up ESP-IDF (`v5.5`) custom firmware for the pocket RT-Thermal / Q3 ESP32-S3 thermal camera (`Heimann HTPA32x32d` + `1.69" ST7789V` + `CST816S`).**

Built to turn a pocket `32×32` (`1,024`-pixel) thermopile array into a fast, calm, radiometrically honest instrument capable of picking up subtle `1-pixel` anomalies, hidden wall pipes, cold air drafts, and warm targets in sunlit clutter — with **100% non-destructive dual-boot coexistence** alongside the factory firmware and calibration.

<p align="center">
  <img src="docs/hero_ui_modes.png" alt="Three purpose-built salient thermal views on the 1.69-inch rounded ST7789V: Inspect, Draft, and Night" width="100%" />
</p>

---

## Key Capabilities

- **Zero-Risk Dual-Boot Coexistence:** Installs into the unused `app1` (`0x150000`) OTA slot while leaving the stock `IR_CAM` firmware (`app0`), bootloader, partition table, and unit-unique factory blackbody NVS calibration (`KT: calia, calib`) completely untouched. Reboot into stock firmware anytime in two taps (`Settings → BOOT STOCK FW`).
- **Full Heimann `HTPA32x32d` Float32 Radiometry:** Reads the `8 KB` sensor EEPROM, applies PTAT/ambient/thermal-gradient/`256`-group `VddComp` compensation, `3×3` neighbor-median dead-pixel repair, bilinear `Table 119` lookup (`7 Ta × 1595 AD`), and factory `KT` slope/offset calibration strictly in `float32 °C` up to the final pixel lookup.
- **Gain-Capped Plateau Histogram Equalization (PHE) + Noise-Gated DDE:** Compresses `50 °C+` dynamic range scenes without crushing mid-band detail, preserves **unclipped `1-pixel` `85 °C` PCB shorts**, prevents empty-room static (`σ = 4.3 / 255` levels on a uniform `24 °C` wall vs. `73.8` for standard HE), resamples its CDF in temperature space to eliminate AGC pumping, and renders the **exact active non-linear tone curve** on the HUD sidebar scale bar.
- **Dual-Mode Salient Contrast & Protected `K = 3` MoG Calibration:** Combines an `O(1)` 3-scale `33×33` summed-area **hollow-ring Difference-of-Gaussians** detector during handheld panning (`2.8×` solar-crossover separation + `100%` `1-px` speck retention) with an **auto-engaged per-pixel `K = 3` Online EM Mixture-of-Gaussians** background model (`SEN` badge) when propped still (`97.4`-level separation against sunlit foliage, zero swaying-branch false alarms, `> 9 s` stationary human lock, and zero departure "ghost holes").
- **56.25× Temperature-Space Clamped Catmull-Rom Cubic (`32×32 → 240×240`):** Streamed in `6 × 40`-line strips using `15 KB` of internal SRAM — eliminating mosaic blocks and RGB bilinear false-color fringes while retaining **100% of `1-pixel` peak intensity**.
- **Lean Dual-Core Footprint:** `356 KB` flash binary (`72%` of `app1` free) and `211 KB` static internal DIRAM (`123 KB` free, **zero PSRAM required**), with deterministic host C unit tests (`make -C tests`) verifying every mathematical invariant in `< 0.05 ms/frame`.

---

## System Architecture & Dual-Core Pipeline

Our firmware isolates blocking `1 MHz` I²C sensor acquisition and Heimann radiometric math on **Core 0** from deterministic perceptual DSP, scene calibration, and `40 MHz` SPI2 DMA strip rendering on **Core 1**:

```mermaid
flowchart LR
    subgraph C0["Core 0 — Acquisition & Radiometry (~13.5 Hz)"]
        A["HTPA32x32d I2C @ 1 MHz<br/>4 top + 4 mirrored bottom + BLIND/VDD"] --> B["Heimann Radiometry<br/>inv_pixc · 256-grp VddComp<br/>Table 119 · Pure Transpose"]
        B --> C["Factory NVS Blackbody Cal<br/>KT: calia, calib (float32 °C)"]
    end

    C -->|Lock-free snapshot + notify| D

    subgraph C1["Core 1 — Salient Contrast, Scene Calibration & Strip DMA"]
        D["Stage 0: 3×3 Dead-Pixel Repair<br/>+ 8-Frame Median NUC<br/>+ cos⁴ Motion-Gated IIR"] --> E["Stage 1: 3×3 Padé Bilateral<br/>Float32 Base / Detail Split"]
        E --> F["Stage 2: Gain-Capped PHE<br/>Temp-Resampled 129-pt CDF<br/>(or Draft T_ref Isotherm)"]
        D --> G["Stage 3: Dual-Mode Anomaly<br/>3-Scale Hollow-Ring DoG (Handheld)<br/>Protected K=3 EM MoG (Stationary)"]
        F --> H["Stage 4: Noise-Gated DDE<br/>+ Monotonic Salience Spotlight<br/>+ Hysteresis Night Beacon"]
        G --> H
        H --> I["Stage 5: Q12 Clamped Catmull-Rom<br/>+ Palette LUT + Honest CDF HUD<br/>6×40-line SPI2 DMA @ 40 MHz"]
    end
```

---

## The Engineering Journey: What We Noticed, Researched, Implemented & Measured

Every architectural decision in this firmware came from observing a concrete physical or perceptual failure mode on real `32×32` hardware, researching why standard desktop computer-vision textbooks fail at `1,024` pixels, and verifying the fix quantitatively.

---

### Chapter 1 — Reverse-Engineering Silicon, Radiometry & Display Geometry

<p align="center">
  <img src="docs/journey_01_radiometry_geometry.png" alt="Chapter 1 Before and After: Raw uncompensated sensor blocks vs Naive EEPROM lookup vs Full Heimann and KT calibration" width="100%" />
</p>

- **What We Noticed:**
  - The RT-Thermal / Q3 ships with zero public schematics, pinout, or SDK. Early raw bring-up showed a horizontally split image whose bottom half (`rows 16..31`) had inverted 4-row sub-blocks, hand movement moved the thermal image perpendicular to screen axes, driving `SPI2` at `80 MHz` produced intermittent horizontal bit-shift tears, polling the `CST816S` touch controller stalled I²C0 with `NACK` timeouts, and standard corner HUD labels were physically sliced off by the `1.69"` curved glass bezel.
  - Even after fixing pixel ordering, temperatures drifted by **`-3 °C to -5 °C`** across warm targets and shifted as battery/LDO voltage drooped.
- **What We Researched:**
  - Disassembling the stock `IR_CAM` binary from a full `4 MB` flash dump (`HARDWARE.md`) revealed five critical hardware contracts:
    1. Heimann `HTPA32x32d` reads out in 4 top blocks (`0x0A`) and 4 **row-mirrored** bottom blocks (`0x0B`), plus interleaved electrical offset (`BLIND`) and supply (`VDD`) frames (`0x0F`).
    2. Physical sensor mounting vs. landscape `ST7789V` (`MADCTL=0x60`, `x_gap=20`) reduces `rot_90 = 3, mirror_x = true` to an exact matrix transpose: `out[r, c] = native[c, r]`.
    3. Display pins (`GPIO 12/13/14`) route through the ESP32-S3 **GPIO Matrix** rather than direct IOMUX pins, capping reliable SPI timing at **`40 MHz`** (not `80 MHz`).
    4. `CST816S` enters deep sleep between touches and deliberately `NACK`s bus polls until woken by a physical touch edge on `INT` (`GPIO 8`).
    5. Partition `nvs` (`0x009000`, namespace `KT`) stores **per-unit factory blackbody calibration** (`calia` slope, `calib` offset) measured on the assembly line, while the `8 KB` sensor EEPROM (`0x50`) holds `256`-group `VddCompOff`/`VddCompGrad` tables.
- **What We Implemented:**
  - Full `float32` Heimann compensation (`V_ij → electrical offset → thermal gradient → 256-group VDD droop → FPU inv_pixc sensitivity → bilinear Table 119 → factory NVS KT`), pure-transpose pixel mapping, `INT`-driven zero-poll touch handling, `40 MHz` double-buffered `6 × 40`-line SPI2 DMA (`26.9 ms/frame` = `37 FPS` ceiling vs. `~13.5 Hz` sensor), and `40 px` bezel-inset HUD geometry (`x = 242..273, y = 26..211`).
- **The After:**
  - True `1:1` hand-to-display motion on all axes, rock-solid glitch-free DMA transfers, zero idle I²C traffic, `100%` readable bezel-safe HUD, and factory-matched absolute °C accuracy without touching stock firmware (`app0`).

---

### Chapter 2 — Flattening 4-Row Fixed-Pattern Striping & Corner Shimmer Without Motion Ghosting

<p align="center">
  <img src="docs/journey_02_nuc_temporal_denoise.png" alt="Chapter 2 Before and After: Raw sensor FPN vs Naive heavy temporal IIR ghosting vs 8-frame median NUC plus cos^4 motion-gated IIR" width="100%" />
</p>

- **What We Noticed:**
  - Pointing the calibrated sensor at an indoor drywall (`~22.8 °C`) hid subtle `+1.2 °C` hot-water pipes and `-0.7 °C` wall studs underneath static **4-row horizontal `eloffset` striping** and pixel-to-pixel DC offsets (`~0.35–0.45 °C` RMS), compounded by shimmering static in the four optical corners.
  - Trying to calm the image with a conventional heavy temporal IIR filter (`α ≈ 0.14`) left the DC fixed-pattern stripes frozen on screen while smearing a moving hand into a **6-frame thermal comet trail**.
- **What We Researched:**
  - Thermopile arrays without mechanical shutters accumulate slow ambient-dependent DC offset drift across readout mux rows that temporal averaging cannot remove (since FPN has zero temporal variance).
  - Meanwhile, miniature wide-angle chalcogenide IR lenses suffer steep **`cos⁴(θ)` irradiance falloff** toward the corners: corner pixels receive less photon flux and therefore exhibit `~1.8×` higher effective `NETD` than center pixels. A uniform motion gate either lets corner noise boil or over-filters center motion.
- **What We Implemented:**
  - **Double-Tap 8-Frame Median-Referenced Flat-Field NUC:** Pointing at any uniform surface (wall, notebook, palm) and double-tapping averages 8 frames and stores `offset[i] = mean_frame[i] - median(mean_frame)` (clamped to `±3 °C`), preserving absolute radiometric median temperature while printing exact flattened RMS error (`NUC OK 0.xxC`).
  - **`cos⁴` Optical Noise-Weighted Motion-Adaptive IIR + Pan-Snap:** Estimates baseline frame noise via robust median absolute deviation (MAD), scales the motion gate by `1 + 0.85 r⁴` toward the corners (`α_steady = 0.16 → ~0.05 °C` steady `NETD`), instantly unlocks to `α_fast = 0.80` when `|ΔT|` crosses the local noise gate, and snaps `100%` immediately when `> 40%` of pixels jump during a fast camera whip-pan.
- **The After:**
  - Post-NUC flat-field residual drops from `~0.36 °C` FPN to **`0.012 °C` RMS**, steady indoor walls calm to `~0.05 °C` effective `NETD` so `+1.28 °C` hidden pipes stand out clearly, and sweeping a warm hand across the frame leaves **zero motion trail**.

---

### Chapter 3 — Making `32×32` Look `56.25×` Higher Resolution Without Losing `1-Pixel` Hotspots

<p align="center">
  <img src="docs/upscaling_comparison.png" alt="Chapter 3 Upscaling Benchmark: Nearest-Neighbor vs RGB Bilinear vs Temp-Space B-Spline vs Clamped Catmull-Rom Cubic" width="100%" />
</p>

- **What We Noticed:**
  - Stretching `32×32` to the `240×240` viewport (`7.5×` per axis = `56.25×` pixel area) via nearest-neighbor looked like a Lego grid, while standard bilinear interpolation in `RGB565` color space wrapped warm objects in muddy gray/purple false-color fringes.
  - Switching to a smooth temperature-space **Cubic B-Spline** made contours silky, but distant `1-pixel` warm targets (a crouched cat across a yard or a tiny `0402` resistor) suddenly looked dim and washed out.
- **What We Researched:**
  - Interpolating *after* colormap lookup blends RGB vectors across non-collinear palette stops, inventing false intermediate hues. Interpolation must happen strictly on scalar intensity `[0, 1]` *before* the `256`-entry `RGB565` LUT.
  - Uniform Cubic B-Spline is an *approximating* kernel whose center weight is `w(0) = 4/6` per axis — attenuating an isolated `1×1` impulse to `(4/6)² = 44.4%` (**losing `55.6%` of peak contrast**!). **Catmull-Rom** (`a = -0.5`) is an *interpolating* cubic (`w(0) = 1.0`, `100%` peak preservation), and clamping its `[0, 1]` output eliminates `-1/16` side-lobe overshoot halos.
- **What We Implemented:**
  - Precomputed 4-tap `Q12` separable **Clamped Catmull-Rom Cubic** tables (`s_bs_idx[240][4]`, `s_bs_w[240][4]`), keeping only a `32 × 240` horizontal `Q8` intermediate buffer (`15,360 B` internal SRAM) and streaming vertical cubic + palette lookup directly into each `280 × 40` DMA strip.
- **The After:**
  - Silky anti-aliased diagonal contours, zero false-color RGB fringes, zero negative-lobe ringing, **`100.0%` `1-pixel` peak intensity**, and **`497 KB` of SRAM saved** compared to allocating full-frame float/RGBA upscale buffers.

---

### Chapter 4 — Escaping One-Size-Fits-All Auto-Rainbow: Purpose-Built `Draft` & Scotopic `Night` Views

<p align="center">
  <img src="docs/journey_04_purpose_views.png" alt="Chapter 4 Before and After: Generic stock Rainbow failing window air-leak detection and night vision vs Draft and Night modes" width="100%" />
</p>

- **What We Noticed:**
  - Generic pocket thermal cameras apply a single auto-ranging Rainbow/Ironbow palette to every task. Indoors, when checking window weatherstripping near a warm radiator (`40 °C`), the radiator hijacks the upper auto-range so a `-6 °C` cold air leak fades into indistinguishable mid-green.
  - Outdoors at night, Rainbow/Ironbow paints cold sky and trees in bright royal blue (`B ≈ 195`), instantly bleaching human rod cells (`rhodopsin` peak sensitivity `~498 nm`) and ruining dark-adapted night vision for 20 minutes.
- **What We Researched:**
  - Building-envelope thermography cares about **signed `ΔT` below room wall ambient**, not absolute scene hot extrema.
  - Human scotopic dark adaptation is preserved under long-wavelength deep red/amber (`> 600 nm`) when short-wavelength blue emission is strictly zero (`B = 0`) and backlight PWM reaches down to `0.4%` duty.
- **What We Implemented:**
  - **Swipe-Selectable Task Views:**
    - **`Inspect` (`INSP`):** Perceptually monotonic 9-stop `Inferno` palette for general radiometry and electronics inspection.
    - **`Draft` (`DRFT`):** Anchors `T_ref` to the room median (or any tapped wall spot), clips warm lamps/radiators above `T_ref + 0.75 ΔT_cold`, renders neutral walls in calm slate charcoal, illuminates cold air leaks in **electric cyan**, and prints live signed `DT` in the top pill.
    - **`Night` (`NGHT`):** Strictly **zero-blue** `#000000 → crimson → amber` LUT (`B = 0` across all 256 entries), `25 kHz` 10-bit LEDC backlight down to `1%` (`duty = 4/1023`), and hysteresis-stabilized warm target brackets.
- **The After:**
  - Cold window and door-frame leaks pop immediately even right beside hot radiators, and `Night` mode keeps forest backgrounds pitch-black while locking onto warm wildlife without disturbing night vision.

---

### Chapter 5 — Expanding Mid-Band Contrast Without Clipping `1-px` Shorts or Boiling Empty Rooms

<p align="center">
  <img src="docs/journey_05_phe_dde_contrast.png" alt="Chapter 5 Before and After: Naive linear vs p99-clipped HE vs Unclipped Gain-Capped PHE + Noise-Gated DDE and Empty Wall Anti-Boiling Guard" width="100%" />
</p>

- **What We Noticed:**
  - On high-dynamic-range scenes — such as a `28 °C` PCB with a `35 °C` SoC, warm copper trace, and a **`1-pixel` `85 °C` shorted `0402` capacitor** — naive linear `[min, max]` tone-mapping stretched the `57 °C` span so wide that the `35 °C` IC and copper traces collapsed into dark purple (`0.13`).
  - Standard `p99`-clipped Histogram Equalization boosted the IC, **but `p99` (`sorted[1013]`) clipped the top 10 pixels** — collapsing the `85 °C` `1-px` short into the exact same white (`1.00`) as the `35 °C` IC! Worse, pointing unbounded HE at an empty `24 °C` indoor wall stretched `0.12 °C` sensor noise into full-scale `0–255` **roaring static** (`σ = 73.8` levels), while tiled CLAHE created `8×8` block halos and naive CDF EWMA warped slopes whenever `min/max` shifted.
- **What We Researched:**
  - **Edge-Preserving Base/Detail Split (`FLIR DDE` principle):** Splitting `T = T_base + T_detail` via a `3×3` bilateral filter (`σ_r = 0.85 °C`, accelerated with a 2nd-order Padé rational kernel `1 / (1 + u + 0.5 u²)` for steep `O(1/ΔT⁴)` edge stopping with zero `expf()` calls) lets us compress `T_base` globally while re-injecting crisp high-frequency `T_detail` (`0.14 / °C`) **only above a `cos⁴`-weighted MAD noise deadzone** (`1.35 σ_detail`).
  - **Gain-Capped Plateau Histogram Equalization (PHE):** Clipping histogram votes at `plateau = 18` (`~1.75%` of `1,024` px) stops dominant background pixels from hogging palette bins, while capping per-bin step height by **`maxGainPerC × binWidth`** (`0.35 / °C ≈ 89 levels/°C`) guarantees `totalSpan` shrinks automatically on uniform empty walls (`floorOffset = 0.28 × (1 - totalSpan)`). Keeping `hi_raw = max(T)` **unclipped** while blending a `30%` wide-span physical baseline across empty intermediate bins preserves true thermal separation up to `85 °C+` `1-px` faults!
  - **Temperature-Space CDF Resampling & Honest Scale Bar:** Resampling `smoothCdf(T)` at the new temperature knots before EWMA (`α = 0.15`, fast-expand `0.55` on new hot arrivals) eliminates index-shift pumping, and passing `tone_cdf` to `hud_render.c` renders the **exact active non-linear tone curve** on the vertical sidebar gradient bar.
- **The After:**
  - On the `28–85 °C` PCB test, `Inspect` mode simultaneously resolves the `28 °C` board, `+2.8 °C` trace, `35 °C` SoC (`0.39`), and `1-px 85 °C` short (`0.76`) without clipping; on an empty `24 °C` noisy wall (`σ = 0.12 °C`), output spatial standard deviation is **`4.28 / 255` levels (`17×` quieter than HE)**.

---

### Chapter 6 — Defeating Solar Crossover & Bimodal Clutter: 3-Scale Hollow-Ring Spotlight + Protected `K = 3` MoG

<p align="center">
  <img src="docs/journey_06_salient_spotlight_mog.png" alt="Chapter 6 Before and After: Solar crossover global mapping vs Handheld 3-scale hollow-ring spotlight vs Naive 1-G/K=2 ghost holes vs Protected K=3 MoG sentinel" width="100%" />
</p>

- **What We Noticed:**
  - On sunny afternoons (**Solar Crossover**), `140+` pixels of sunlit leaves and bark (`33.6 °C`) reach nearly the exact same radiometric temperature as a `20-pixel` distant person (`34.0 °C` torso, `35.3 °C` head) alongside a `55 °C` sun-warmed rock. *Every* global temperature curve maps `33.6 °C` canopy and `34.0 °C` torso to almost identical brightness (`8.5 / 255` levels separation).
  - Testing standard spatial and temporal saliency methods exposed three subtle traps on `32×32`:
    1. A standard Gaussian Difference-of-Gaussians (`σ_core = 0.8` vs. `σ_surr = 2.8`) includes the center pixel in both kernels and blurs `1×1` specks down to **`0.228×`** (`A = 0.0` on a `+2 °C` distant mammal!), while darkening the interior of close-up `16×16` faces below their edges.
    2. A 1-Gaussian temporal background tracker triggers constant false alarms on **swaying sunlit branches** (alternating `23.0 °C` shade ↔ `33.8 °C` leaf) and leaves a dark **"ghost hole"** when a stationary person walks away after pulling the pixel mean up to `35 °C`.
    3. Even a standard `K = 2` Mixture-of-Gaussians (`MoG`) gets its secondary background mode (`w₁ ≈ 0.40` sunlit leaf) **evicted** the moment a `35.4 °C` passerby walks behind the branch (causing a false alarm on the next leaf swing!), and absorbs lingering stationary humans into the background after `~8.4 s` (`114` frames @ `13.5 Hz`).
- **What We Researched & Implemented:**
  - **Mode B (`moving_local` — Handheld Default): 3-Scale `33×33` Integral Hollow-Ring DoG:**
    - Builds a `33×33` summed-area table (`4.3 KB` SRAM) to evaluate three **true hollow surround rings** in `O(1)` per pixel: fine `5×5 \ 3×3` (`100%` `1-px` speck peak!), mid `11×11 \ 7×7` (human head/torso), and damped wide `0.45 × (19×19 \ 11×11)` (prevents close-up face hollowing), gated by `cos⁴`-weighted MAD background noise.
  - **Mode A (`stationary_mog` — Auto-Engaged `SEN` Sentinel): Protected `K = 3` Per-Pixel Online EM MoG (`36 KB` SRAM):**
    - Without requiring an IMU, `THERMAL_SALIENCE_AUTO` monitors the quiet-pixel fraction from Stage 0 and automatically engages `K = 3` MoG once the camera is propped still for `≥ 15` frames (`~1.1 s`), lighting the sidebar **`SEN`** badge (and instantly dropping back to `moving_local` if bumped or panned `> 40%`).
    - **Evaluate `Z` *before* EM update** across established background components (`w_k ≥ 0.20`), applying asymmetric polarity (`1.0×` warm vs. `0.35×` cold so cold shadows never outshine warm mammals).
    - **Protected 3rd Foreground Slot + Slow Foreground Cruise (`α_fg = 0.0004`):** Slots `ord[0]` and `ord[1]` hold bimodal swaying-leaf + shade backgrounds (`w₀ + w₁ ≈ 0.95`) while new arrivals seed `ord[2]` (`w = 0.05`) without evicting either background mode! Unestablished foreground modes learn at `0.0004` (`~37 s` hold before reaching `w = 0.20`), keeping lingering stationary humans bright past `150+` frames while leaving `w₀` intact so background snaps back to `A = 0.000` on the **very first frame** after departure.
  - **Monotonic Non-Clipping Spotlight Fusion (`Night` Mode):**
    - Applies adaptive clutter gamma recession `B_adj = B^(1 + 0.35 · S_scene · (1 - A))` and monotonic lift `B_adj + 0.65 · A · (1 - B_adj)` — recessing `A = 0` sunlit canopy while preserving internal head-to-torso thermal gradients (`0.880 > 0.867`, `max < 1.0`) without flat-topping.
- **The After:**
  - Single-frame handheld `moving_local` boosts human-vs-canopy contrast by **`2.80×`** (`23.8` vs. `8.5` levels) while locking onto `1-px` (`+2.1 °C`) specks (`A = 0.70`). Propped stationary (`SEN`), `K = 3` MoG achieves **`97.4` levels (`11.5×`)** human-vs-canopy separation, **`0.0000`** false anomaly on bimodal swaying leaves (both before and immediately after a passerby), **`1.0000`** anomaly after `120` stationary frames (`~9 s`), and **`0.0000`** ghost-hole residual on departure.

---

## Five Non-Negotiable Physical Invariants & Automated Verification

Every build of `firmware/main/thermal_dsp.c` and `firmware/main/hud_render.c` is compiled directly on the host with `-std=c11 -O2 -Wall -Wextra -Werror` and tested against `tests/test_thermal_dsp.c`:

1. **Strict `float32 °C` Radiometric Math:** Zero tone-mapping or spatial filtering on pre-quantized `uint8` values.
2. **Zero K-Means, Zero Tiled CLAHE:** Avoids centroid merging/strobing on `20-px` targets and `8×8` CLAHE block halos.
3. **Bounded Per-Degree Gain (`maxGainPerC = 0.35`) + Unclipped Top End:** Prevents empty-room static (`≤ 12 / 255` levels) while keeping `1-px` `85 °C` faults distinct from `35 °C` components.
4. **Pre-Update `Z` Evaluation + Protected `K = 3` Background Gating (`w_k ≥ 0.20`):** Preserves `1-frame` arrivals, bimodal swaying foliage, `> 9 s` lingering humans, and `0`-frame departure recovery.
5. **Scalar Intensity Upscaling Before Palette Lookup:** `Q12` Clamped Catmull-Rom runs strictly prior to `RGB565` LUT mapping.

### Run the Deterministic Verification Suite

```bash
make -C tests
```

| Test Case | Physical Scenario Verified | Pass Criterion | Measured Firmware Result |
| :--- | :--- | :--- | :--- |
| **1. Solar Crossover & Outlier** | `4 °C` sky, `22.5 °C` grass, `33.6 °C` canopy (`140 px`), `34–35.3 °C` human (`20 px`), `55 °C` rock | Handheld `≥ 2.5×` naive; MoG `≥ 50` lvls, `head > torso`, `max < 1.0` | **`2.80×`** handheld (`23.8` lvls); **`97.4` lvls** MoG (`0.880 > 0.867`) |
| **2. Empty-Room Anti-Boiling** | `20` frames of uniform `24.0 °C` wall + Gaussian noise (`σ = 0.12 °C`) | Spatial `std(S × 255) ≤ 12.0` levels | **`4.67` lvls** (IIR off) · **`4.28` lvls** (IIR on) |
| **3. Bimodal Swaying Foliage** | `60` frames `[23.0, 23.0, 33.8, 23.0, 33.8] °C` branch + `35.4 °C` target + leaf return | `f61, f62, f64 < 0.05`; `f63 > 0.65` | `f61=0.000`, `f62=0.000`, **`f63=0.657`**, **`f64=0.000`** |
| **4. Lingering & Zero Ghost-Hole** | `35` cal frames → `120` frames (`~9 s`) stationary `35 °C` block → revert to `23 °C` | `@+60f > 0.50`, `@+120f > 0.50`, `1st revert < 0.05` | `@+60f=1.000`, **`@+120f=1.000`**, **`revert=0.000`** |
| **5. Dead-Px, NUC & Bump Reset** | `NaN`/`±Inf`/`-273 °C` injection + `16`-frame FPN NUC + `60%` `+12 °C` camera bump | `0` NaNs, valid NUC RMS `< 0.02 °C`, `reset=1` & `max(A)=0` | **`0` NaNs**, **`0.0123 °C` RMS**, `reset=1`, `max(A)=0.000` |
| **6. Hardware Edge Regressions** | `1-px +2.1 °C` speck, `1-px 85 °C` PCB short vs `35 °C` IC, `AUTO` sentinel, `1000`-frame perf | Speck `A > 0.50`, `85 °C > 35 °C + 0.12`, monotonic CDF | Speck **`A=0.696`**, PCB `0.760` vs `0.393`, **`0.049 ms/frame`** |

---

## Hardware Architecture & Safe Dual-Boot Flash Map

> **Tested Hardware:** [RT-Thermal / Q3 ESP32-S3 Thermal Camera (Taobao listing)](https://item.taobao.com/item.htm?id=895210694746) — complete reverse-engineered pinout, register map, EEPROM layout, and disassembly notes in **[`HARDWARE.md`](HARDWARE.md)**.

| Subsystem | Component | Interface & Verified Pins | Key Hardware Contract |
| :--- | :--- | :--- | :--- |
| **MCU** | `ESP32-S3FH4R2` (`240 MHz` dual-core LX7) | `4 MB` XMC Quad Flash (`DIO @ 80 MHz`), `512 KB` SRAM | `356 KB` app binary (`72%` of `app1` free), `211 KB` static DIRAM (`123 KB` free, PSRAM unused). |
| **Thermal Sensor** | Heimann `HTPA32x32d` (`32×32` LWIR) | Dedicated `I2C_NUM_1` — SDA `GPIO 6`, SCL `GPIO 7` | Sensor ASIC `0x1A` @ `1 MHz` + `8 KB` EEPROM `0x50` @ `400 kHz` + sacred NVS `KT` blackbody cal. |
| **Display** | `1.69"` `ST7789V` (`280×240` landscape) | `SPI2_HOST` — MOSI `12`, SCLK `13`, CS `14`, DC `17`, RST `9`, BL `18` | `40 MHz` GPIO-Matrix SPI DMA, `x_gap=20`, `~40 px` rounded glass corners, `25 kHz` 10-bit PWM BL. |
| **Touch** | `CST816S` capacitive touch | Dedicated `I2C_NUM_0` — SDA `10`, SCL `11`, INT `8` (no RST) | Sleeps & `NACK`s when idle; interrupt-driven wake on `GPIO 8` falling edge only. |
| **Power & Button** | Soft-latch hold + top button | Latch `GPIO 36` (`HIGH` = on), Button `GPIO 37`, Batt ADC `GPIO 4` | `GPIO 36` latched immediately in `app_main()`; `1.5 s` clean shutdown + `3.0 s` hardware timer failsafe. |

<p align="center">
  <img src="docs/flash_memory_map.svg" alt="4 MB Dual-Boot Flash Partition Map" width="100%" />
</p>

Instead of overwriting stock `app0` (`0x010000`), `scripts/flash_app1.py` writes **only** `0x150000` (`app1`) and `0x00F000` (`otadata` sector 1, `seq=4`). Selecting **`BOOT STOCK FW`** in the long-press Settings menu calls `esp_ota_set_boot_partition(app0)` and reboots straight back into factory firmware in under one second.

---

## Views, Controls & Field Ergonomics

### Purpose-Built Thermal Views

| Mode | Palette | DSP & Salience Pipeline | HUD Readout |
| :--- | :--- | :--- | :--- |
| **Inspect (`INSP`)** | 9-stop `Inferno` (black → violet → orange → cream) | Calm `cos⁴` IIR (`~0.06 °C` NETD), `3×3` Padé bilateral, **unclipped Gain-Capped PHE + Noise-Gated DDE** | Center `2×2` °C + Scene `HI` + non-linear PHE scale bar |
| **Draft (`DRFT`)** | Electric cyan cold leaks → slate neutral → warm amber | Deep steady IIR (`~0.04 °C` NETD), room-median / tapped `T_ref` isotherm, clips warm fixtures + DDE | Center `2×2` °C + signed `DT` vs `T_ref` + linear scale bar |
| **Night (`NGHT`)** | True `#000000` black → crimson → amber (**zero blue**) | Fast pan (`α=0.42`), **3-scale Hollow-Ring Spotlight** (handheld) → **auto `K=3` MoG (`SEN`)** when still + warm beacon | Center `2×2` °C + pulsing target lock + `SEN` badge |

### One-Handed Controls & Gestures

| Input | Action |
| :--- | :--- |
| **Top Button — Short Press** | Freeze / Resume live thermal frame (`FRZ` badge; views & spot probes stay interactive while frozen!) |
| **Top Button — Hold 1.5 s / 3.0 s** | Clean software power-off (`1.5 s`, waits for release) / Independent hardware-timer failsafe (`3.0 s`) |
| **Swipe Left / Right** | Cycle thermal views (`Inspect` ↔ `Draft` ↔ `Night`) |
| **Tap Thermal Viewport** | Place/move/clear spot temperature probe (`Inspect`/`Night`) or set wall reference `T_ref` (`Draft`) |
| **Double-Tap Thermal Viewport** | Capture 8-frame **Flat-Field NUC** on any uniform surface (`NUC OK 0.xxC`) |
| **Vertical Drag (Anywhere)** | Smooth `1–100%` backlight dimmer (persisted across views) |
| **Tap Right Sidebar** | Lock / Unlock active temperature span & PHE curve (`LCK` badge) |
| **Long Press (≥ 600 ms)** | Open 3-row Settings menu: `TEMP UNIT (°C/°F)`, `FLAT-FIELD NUC`, `BOOT STOCK FW` (2-tap confirm) |

---

## Project Structure

```text
thermal-camera/
├── HARDWARE.md                 # Complete reverse-engineered pinout, buses, EEPROM, flash map & quirks
├── README.md                   # Architecture & visual Before -> After engineering chronicle
├── docs/                       # Pixel-accurate Retina benchmark renders & SVG partition map
│   ├── hero_ui_modes.png
│   ├── flash_memory_map.svg
│   ├── journey_01_radiometry_geometry.png
│   ├── journey_02_nuc_temporal_denoise.png
│   ├── upscaling_comparison.png
│   ├── journey_04_purpose_views.png
│   ├── journey_05_phe_dde_contrast.png
│   └── journey_06_salient_spotlight_mog.png
├── scripts/
│   └── flash_app1.py           # Safe dual-boot flasher (writes ONLY app1 @ 0x150000 + otadata @ 0x00F000)
├── tests/
│   ├── Makefile                # Host clang -Wall -Wextra -Werror build & runner (< 0.5 s)
│   ├── test_thermal_dsp.c      # Deterministic physical invariant & edge-case verification suite
│   └── stubs/                  # Minimal ESP-IDF type stubs so firmware C compiles unmodified on host
├── backups/                    # Local-only factory 4 MB flash dump (gitignored — never publish KT NVS!)
└── firmware/                   # ESP-IDF v5.5 project (target: esp32s3)
    ├── CMakeLists.txt
    ├── partitions.csv          # Exact stock 4 MB dual-OTA partition table
    ├── sdkconfig.defaults      # DIO 80 MHz, internal SRAM, -O3, 5 s TWDT panic, USB-Serial/JTAG
    └── main/
        ├── CMakeLists.txt
        ├── main.c              # Dual-core tasks, NVS prefs ("mini_ir"), gestures & stock OTA reboot
        ├── board_config.h      # Verified GPIO, SPI, I2C, ADC, LEDC & display geometry constants
        ├── board_power.c/.h    # GPIO 36 soft-latch hold, button state machine, 3 s timer failsafe & battery ADC
        ├── htpa32x32.c/.h      # Heimann 1 MHz driver, 8 KB EEPROM + sacred KT NVS loader & radiometry
        ├── htpa_table119.h     # Extracted 7×1595 Heimann ambient-compensated lookup table
        ├── thermal_dsp.c/.h    # Sanitizer, NUC, cos⁴ IIR, Padé bilateral, PHE, DDE, Hollow-Ring, K=3 MoG & Catmull-Rom
        ├── hud_render.c/.h     # Strip-clipped 5×7 HUD, non-linear PHE scale bar, SEN badge & Settings overlay
        ├── st7789_dma.c/.h     # 40 MHz SPI2 DMA double-buffered 6×40-line driver + 25 kHz PWM backlight
        └── cst816s_touch.c/.h  # Interrupt-driven sleep-safe CST816S touch & gesture recognizer
```

---

## Building, Testing & Safe Dual-Boot Flashing

> [!CAUTION]
> **NEVER run `idf.py flash`, `idf.py erase-flash`, or overwrite `0x009000` (`nvs`).**
> Always flash using `scripts/flash_app1.py`, which writes strictly to `app1` (`0x150000`) and `otadata` sector 1 (`0x00F000`). Before flashing any new unit for the first time, back up the full 4 MB flash (`esptool.py --chip esp32s3 read-flash 0x0 0x400000 backups/stock_flash_4mb.bin`) and keep it safe offline.

### 1. Run Deterministic DSP Verification Suite (macOS / Linux Host)

```bash
make -C tests
```

### 2. Build ESP32-S3 Firmware (`ESP-IDF v5.5.x`)

```bash
source ~/esp/esp-idf/export.sh
idf.py -C firmware build
```

Expected binary size: `~356 KB` (`72%` of the `1280 KB` `app1` partition free, zero warnings).

### 3. Flash Safely to `app1`

Plug the camera in over USB-C, run the flasher, and **press and hold the top button** when prompted so the ESP32-S3 soft-latch stays powered during USB enumeration and flashing:

```bash
python3 scripts/flash_app1.py
```

*(Tip: If you previously switched back to stock via `Settings → BOOT STOCK FW`, the stock switch increments the OTA sequence counter in sector 0 — pass `--seq 6` or the next even number to `scripts/flash_app1.py` to select `app1` again.)*

---

## License

Reverse-engineered hardware documentation, DSP verification tests, and custom firmware source code are provided for educational and personal hardware modification purposes. Proprietary stock flash backups and unit-specific factory NVS calibration data are intentionally excluded via `.gitignore`.
