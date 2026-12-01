# RT-Thermal / Q3 — Open Custom Radiometric Firmware

**Reverse-engineered hardware documentation and ground-up ESP-IDF (`v5.5`) custom firmware for the pocket RT-Thermal / Q3 ESP32-S3 thermal camera (`Heimann HTPA32x32d` + `1.69" ST7789V` + `CST816S`).**

Built to turn a pocket `32×32` (`1,024`-pixel) thermopile array into a fast, calm, radiometrically honest instrument capable of picking up subtle `1-pixel` anomalies, hidden wall pipes, cold air drafts, and warm targets in sunlit clutter — with **100% non-destructive dual-boot coexistence** alongside the factory firmware and calibration.

<p align="center">
  <img src="docs/hero_ui_modes.png" alt="Four purpose-built handheld thermal views on the 1.69-inch rounded ST7789V: Inspect, Spotter, Draft, and Night" width="100%" />
</p>

---

## Key Capabilities

- **Zero-Risk Dual-Boot Coexistence:** Installs into the unused `app1` (`0x150000`) OTA slot while leaving the stock `IR_CAM` firmware (`app0`), bootloader, partition table, and unit-unique factory blackbody NVS calibration (`KT: calia, calib`) completely untouched. Revert to stock anytime via `otadata` flip or `scripts/flash_app1.py`.
- **Full Heimann `HTPA32x32d` Float32 Radiometry:** Reads the `8 KB` sensor EEPROM, applies PTAT/ambient/thermal-gradient/`256`-group `VddComp` compensation, `3×3` neighbor-median dead-pixel repair, bilinear `Table 119` lookup (`7 Ta × 1595 AD`), and factory `KT` slope/offset calibration strictly in `float32 °C` up to the final pixel lookup.
- **Gain-Capped Plateau Histogram Equalization (PHE) + Noise-Gated DDE:** Expands both wide `50 °C+` scenes and narrow `5 °C` park scenes (`20/23/25 °C`), preserves **unclipped `1-pixel` `85 °C` PCB shorts** (`1.000`), keeps uniform `24 °C` walls calm (`σ = 4.28 / 255` levels vs. `73.8` for standard HE), resamples its CDF in temperature space to eliminate AGC pumping, and renders the **exact active non-linear tone curve** on the HUD sidebar scale bar.
- **Handheld `Spotter` Mode (`SPOT`) & 4-Cardinal Directional Top-Hat:** Renders cool terrain and broad sunlit trees (`33.6 °C`) in crisp monochrome slate-gray while popping compact warm targets (`35.3 °C` human, `25 °C` pet, `1-px` speck) in vivid orange-gold-cream — with **zero tripod or stillness required**, zero orange horizon/canopy edge halos, and **`14.3×` solar-crossover separation** in `Night` mode.
- **Universal Double-Tap Exposure (`EXP`):** Double-tap anywhere on the `240×240` viewport in **any** of the 4 modes to lock a `9×9` ROI contrast window + ROI-focused PHE curve (or wall reference `T_ref` in `Draft`), ignoring off-ROI `75 °C` pipes/lamps for a **`3.58×` subject contrast boost** (`50.2 → 179.3` levels) with a subtle corner AE reticle and `EXP` badge.
- **56.25× Temperature-Space Clamped Catmull-Rom Cubic (`32×32 → 240×240`):** Streamed in `6 × 40`-line strips using `15 KB` of internal SRAM — eliminating mosaic blocks and RGB bilinear false-color fringes while retaining **100% of `1-pixel` peak intensity**.
- **Lean Handheld Dual-Core Footprint:** `352 KB` flash binary (`73%` of `app1` free) and `171 KB` static internal DIRAM (**`170 KB` / `49.9%` internal SRAM free**, zero PSRAM required) after stripping tripod-only `MoG` & manual `NUC` buffers (`-44 KB` SRAM), with deterministic host C unit tests (`make -C tests`) verifying every invariant in `~0.11 ms/frame`.

---

## System Architecture & Dual-Core Pipeline

Our firmware isolates blocking `1 MHz` I²C sensor acquisition and Heimann radiometric math on **Core 0** from deterministic perceptual DSP, directional top-hat salience, and `40 MHz` SPI2 DMA strip rendering on **Core 1**:

```mermaid
flowchart LR
    subgraph C0["Core 0 — Acquisition & Radiometry (~13.5 Hz)"]
        A["HTPA32x32d I2C @ 1 MHz<br/>4 top + 4 mirrored bottom + BLIND/VDD"] --> B["Heimann Radiometry<br/>inv_pixc · 256-grp VddComp<br/>Table 119 · Pure Transpose"]
        B --> C["Factory NVS Blackbody Cal<br/>KT: calia, calib (float32 °C)"]
    end

    C -->|Lock-free snapshot + notify| D

    subgraph C1["Core 1 — Handheld DSP, Top-Hat Salience & Strip DMA"]
        D["Stage 0: 3×3 Dead-Pixel Repair<br/>+ cos⁴ Motion-Gated IIR<br/>(Pan-Snap > 40% Jump)"] --> E["Stage 1: 3×3 Padé Bilateral<br/>Float32 Base / Detail Split"]
        E --> F["Stage 2: Gain-Capped PHE<br/>Temp-Resampled 129-pt CDF<br/>(or 9×9 EXP ROI / Draft T_ref)"]
        D --> G["Stage 3: Handheld Salience<br/>4-Cardinal 2nd-Max Top-Hat<br/>(r = 2, 4, 6 · Zero Halo)"]
        F --> H["Stage 4: Noise-Gated DDE<br/>+ Spotter Color-Pop / Night<br/>+ Pre-AGC Speck Beacon"]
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
  - **`cos⁴` Optical Noise-Weighted Motion-Adaptive IIR + Pan-Snap:** Estimates baseline frame noise via robust median absolute deviation (MAD), scales the motion gate by `1 + 0.85 r⁴` toward the corners (`α_steady = 0.16 → ~0.05 °C` steady `NETD`), instantly unlocks to `α_fast = 0.80` when `|ΔT|` crosses the local noise gate, and snaps `100%` immediately when `> 40%` of pixels jump during a fast camera whip-pan.
  - *(Field Iteration Note: We initially paired this with an interactive 8-frame manual Flat-Field NUC on double-tap. After real handheld testing, we found the sensor's live `BLIND` electrical-offset + `VddComp` + `cos⁴` IIR already delivered clean imagery while manual NUC risked accidentally baking room gradients into the offset table — so we reclaimed the NUC buffer in Chapter 6 and repurposed double-tap for universal **Tap-to-Expose (`EXP`)**.)*
- **The After:**
  - Steady indoor walls calm to `~0.05 °C` effective `NETD` so `+1.28 °C` hidden pipes stand out clearly, corner shimmer disappears without manual flat-fielding, and sweeping a warm hand across the frame leaves **zero motion trail**.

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
  - **Anti-Boiling Gain-Capped Plateau Histogram Equalization (PHE):** Clipping histogram votes at `plateau = 18` (`~1.75%` of `1,024` px) stops dominant background pixels from hogging palette bins, while an anti-boiling `target_span` envelope keeps flat `≤ 1.5 °C` walls strictly gain-capped (`maxGainPerC = 0.35 / °C`, resting around `floorOffset = 0.28 × (1 - totalSpan)`) yet opens smoothly to full `[0, 1]` dynamic range on real `≥ 4.0 °C` scenes (like a `20/23/25 °C` park scene) and explicit `EXP` ROIs. Keeping `hi_raw = max(T)` **unclipped** preserves true thermal separation all the way up to `85 °C+` `1-px` faults!
  - **Temperature-Space CDF Resampling & Honest Scale Bar:** Resampling `smoothCdf(T)` at the new temperature knots before EWMA (`α = 0.15`, fast-expand `0.55` on new hot arrivals) eliminates index-shift pumping, and passing `tone_cdf` to `hud_render.c` renders the **exact active non-linear tone curve** on the vertical sidebar gradient bar.
- **The After:**
  - On the `28–85 °C` PCB test, `Inspect` mode resolves the `28 °C` board, `+2.8 °C` trace, `35 °C` SoC, and `1-px 85 °C` short (`1.000`) without clipping; on narrow `20/23/25 °C` scenes, the `25 °C` animal reaches `0.968` (`83.7` levels above ambient); and on an empty `24 °C` noisy wall (`σ = 0.12 °C`), spatial standard deviation stays at **`4.28 / 255` levels (`17×` quieter than HE)**.

---

### Chapter 6 — Real-World Handheld Iteration: Dedicated `Spotter` Mode (`4-Cardinal Top-Hat`) & Universal Tap-to-Expose (`EXP`)

<p align="center">
  <img src="docs/journey_06_handheld_spotter_expose.png" alt="Chapter 6 Before and After: Solar crossover temp-only vs Handheld SPOT 4-cardinal top-hat and Full-frame auto crushed by 75C pipe vs Universal Double-Tap EXP" width="100%" />
</p>

- **What We Noticed (Field Reality Check):**
  - On sunny afternoons (**Solar Crossover**), `140+` pixels of sunlit leaves and bark (`33.6 °C`) reach nearly the same temperature as a `20-pixel` person (`34.0 °C` torso, `35.3 °C` head) alongside a `55 °C` sun-warmed rock — global curves leave only `8.5 / 255` levels of separation.
  - Our first prototype added a stationary per-pixel `K = 3` Mixture-of-Gaussians background model (`SEN` badge) and double-tap manual `NUC`. **Real handheld use immediately exposed the flaw:** a tiny pocket camera has no tripod mount — even resting on a table, micro-vibrations and hand tremor made `SEN` flicker on and off, and `36 KB` of SRAM was tied up in a feature built for tripods.
  - Meanwhile, two real handheld problems kept showing up every day:
    1. **Warm-Target Spotting in Sunlit Clutter:** Arithmetic hollow-ring averages failed on Solar Crossover because cold `4 °C` sky pulled the surround mean down by `~8 °C`, causing broad `33.6 °C` sunlit canopies to glow as false warm anomalies — and even a `3-px` tangent probe bled across sharp sky/grass horizons and canopy borders, leaving a 1-px orange edge halo.
    2. **Off-Subject Hot/Cold Distractors:** Pointing at a `25–29 °C` circuit board or wall when a `75 °C` steam pipe or ceiling lamp sits in the corner of the frame stretches auto-range to `53 °C`, crushing the actual subject into dark indigo (`50.2` levels contrast).
- **What We Researched & Implemented:**
  - **Stripped Tripod Baggage (`-44 KB` Static SRAM):** Removed `SEN` (`K = 3` MoG), manual `NUC`, and the modal Settings menu completely. Long-press (`≥ 600 ms`) now toggles **`°C ↔ °F`** directly in one gesture with instant toast feedback.
  - **4th Swipe Mode — `Spotter` (`SPOT`) with 4-Cardinal `2nd-Max` Top-Hat:**
    - Instead of an arithmetic ring mean, each pixel compares its temperature against the **2nd-warmest of its 4 exact cardinal neighbors** `{N, S, E, W}` at scales `r = 2, 4, 6` (`tan_half = 0` — zero cross-edge bleed!).
    - Any broad warm surface (`≥ 9` px wide, like a sunlit `33.6 °C` tree canopy or sunlit wall) has at least 2 cardinal neighbors on the exact same warm surface — even along its edges, corners, and bordering `4 °C` sky — yielding **`0.0 °C` false anomaly** (`canopy_max = 0.315`, `horizon_max = 0.197`, zero orange halo!).
    - Any compact warm target (`1-px` speck, `4×4` animal, human head/torso) has `≥ 3` cardinal neighbors in cooler ambient — popping `100%` undiluted into a vivid **monochrome slate-gray `[0.00..0.68]` + orange-gold-cream `[0.73..0.99]`** split palette while panning freely by hand.
  - **Universal Double-Tap Exposure (`EXP`) Across All 4 Modes:**
    - Double-tapping anywhere on the `240×240` viewport samples a `9×9` thermal ROI around your finger, builds a dedicated ROI-focused PHE tone curve (or locks `T_ref` in `Draft`), displays a clean camera AE-lock corner reticle + `EXP` sidebar badge + `EXP xx-yyC` toast, and lets off-ROI `75 °C` pipes clip cleanly out of the way. Double-tap again (or tap the sidebar / swipe views) to restore `AUTO RANGE`.
- **The After:**
  - **Zero tripod required, `44 KB` SRAM reclaimed** (`49.9%` internal SRAM free), crisp 4-mode swipe ring (`INSP` → `SPOT` → `DRFT` → `NGHT`).
  - On Solar Crossover, `SPOT` keeps the entire `33.6 °C` canopy (`full_max = 0.315`) and sky-grass horizon (`0.197`) pure grayscale while popping the `35.3 °C` human (`0.961`) and `55 °C` rock (`0.990`), and `NIGHT` achieves **`121.9` levels (`14.34×` naive)** separation!
  - On the `75 °C` pipe + `25–29 °C` PCB distractor scene, Double-Tap `EXP` boosts subject contrast by **`3.58×` (`50.2 → 179.3` levels)** in one gesture.

---

## Five Non-Negotiable Physical Invariants & Automated Verification

Every build of `firmware/main/thermal_dsp.c` and `firmware/main/hud_render.c` is compiled directly on the host with `-std=c11 -O2 -Wall -Wextra -Werror` and tested against `tests/test_thermal_dsp.c`:

1. **Strict `float32 °C` Radiometric Math:** Zero tone-mapping or spatial filtering on pre-quantized `uint8` values.
2. **Zero K-Means, Zero Tiled CLAHE:** Avoids centroid merging/strobing on `20-px` targets and `8×8` CLAHE block halos.
3. **Anti-Boiling Gain-Capped PHE + Unclipped Top End:** Prevents empty-room static (`≤ 12 / 255` levels) while expanding narrow `5 °C` scenes and keeping `1-px` `85 °C` faults distinct (`1.000`).
4. **Zero-Halo 4-Cardinal Directional Top-Hat:** Broad sunlit canopies and straight sky/grass horizons stay strictly grayscale (`≤ 0.68`) across interiors, edges, and corners with zero stillness required.
5. **Scalar Intensity Upscaling Before Palette Lookup:** `Q12` Clamped Catmull-Rom runs strictly prior to `RGB565` LUT mapping.

### Run the Deterministic Verification Suite

```bash
make -C tests
```

| Test Case | Physical Scenario Verified | Pass Criterion | Measured Firmware Result |
| :--- | :--- | :--- | :--- |
| **1. Narrow-Span `20/23/25 °C`** | `20 °C` trees, `23 °C` ambient, `25 °C` `4×4` warm animal (`5 °C` span) | `INSP` animal `≥ 0.72` & sep `≥ 50` lvls; `SPOT` bg `≤ 0.68`, animal `≥ 0.75` | `INSP` **`0.968`** (`83.7` lvls); `SPOT` bg `0.369`, animal **`0.979`** |
| **2. Solar Crossover & Halo** | `4 °C` sky, `22.5 °C` grass, `33.6 °C` `14×10` canopy, `35.3 °C` human, `55 °C` rock | `SPOT` full canopy & horizon `≤ 0.68`, head `≥ 0.75`; `NIGHT ≥ 2.5×` naive | `SPOT` canopy **`0.315`**, horizon **`0.197`**, head **`0.961`**; `NIGHT` **`14.34×`** |
| **3. Empty-Room Anti-Boiling** | `20` frames of uniform `24.0 °C` wall + Gaussian noise (`σ = 0.12 °C`) | `std ≤ 12.0` lvls (`INSP` & `SPOT`, IIR off/on); `SPOT` zero false orange | `INSP` **`4.67 / 4.28`** lvls · `SPOT` **`3.14 / 2.94`** lvls (`max=0.236`) |
| **4. Universal Tap-to-Expose** | `25.5–28.5 °C` PCB + `75 °C` steam pipe distractor (`INSP` & `DRFT`) | `EXP` contrast `≥ 2.0×` auto & `≥ 120` lvls; `DRFT` anchors `T_ref` | `50.2 →` **`179.3` lvls (`3.58×` boost)** · `DRFT T_ref = 28.5 °C` |
| **5. `1-px` Specks & Dead-Px** | `1-px +2.1 °C` speck (`NIGHT`), `1-px 85 °C` short (`INSP`), `NaN`/`±Inf`/`-273 °C` | Beacon locks speck, `85 °C` unclipped, `0` NaNs | Beacon **`SNR = 14.05`**, short **`1.000`**, **`0` NaNs** |
| **6. Throughput & 4-View HUD** | `1,000`-frame continuous pipeline + all 4 view HUD strip renders | Monotonic CDF, zero-blue `NIGHT`, fast host perf | **`0.107 ms/frame`** (`9,384` host FPS) · **`0` failures** |

---

## Hardware Architecture & Safe Dual-Boot Flash Map

> **Tested Hardware:** [RT-Thermal / Q3 ESP32-S3 Thermal Camera (Taobao listing)](https://item.taobao.com/item.htm?id=895210694746) — complete reverse-engineered pinout, register map, EEPROM layout, and disassembly notes in **[`HARDWARE.md`](HARDWARE.md)**.

| Subsystem | Component | Interface & Verified Pins | Key Hardware Contract |
| :--- | :--- | :--- | :--- |
| **MCU** | `ESP32-S3FH4R2` (`240 MHz` dual-core LX7) | `4 MB` XMC Quad Flash (`DIO @ 80 MHz`), `512 KB` SRAM | `352 KB` app binary (`73%` of `app1` free), `171 KB` static DIRAM (`170 KB` / `49.9%` free, PSRAM unused). |
| **Thermal Sensor** | Heimann `HTPA32x32d` (`32×32` LWIR) | Dedicated `I2C_NUM_1` — SDA `GPIO 6`, SCL `GPIO 7` | Sensor ASIC `0x1A` @ `1 MHz` + `8 KB` EEPROM `0x50` @ `400 kHz` + sacred NVS `KT` blackbody cal. |
| **Display** | `1.69"` `ST7789V` (`280×240` landscape) | `SPI2_HOST` — MOSI `12`, SCLK `13`, CS `14`, DC `17`, RST `9`, BL `18` | `40 MHz` GPIO-Matrix SPI DMA, `x_gap=20`, `~40 px` rounded glass corners, `25 kHz` 10-bit PWM BL. |
| **Touch** | `CST816S` capacitive touch | Dedicated `I2C_NUM_0` — SDA `10`, SCL `11`, INT `8` (no RST) | Sleeps & `NACK`s when idle; interrupt-driven wake on `GPIO 8` falling edge only. |
| **Power & Button** | Soft-latch hold + top button | Latch `GPIO 36` (`HIGH` = on), Button `GPIO 37`, Batt ADC `GPIO 4` | `GPIO 36` latched immediately in `app_main()`; `1.5 s` clean shutdown + `3.0 s` hardware timer failsafe. |

<p align="center">
  <img src="docs/flash_memory_map.svg" alt="4 MB Dual-Boot Flash Partition Map" width="100%" />
</p>

Instead of overwriting stock `app0` (`0x010000`), `scripts/flash_app1.py` writes **only** `0x150000` (`app1`) and `0x00F000` (`otadata` sector 1, `seq=4`), keeping the original factory firmware intact on flash at all times.

---

## Views, Controls & Field Ergonomics

### Purpose-Built Handheld Thermal Views

| Mode | Palette | DSP & Salience Pipeline | HUD Readout |
| :--- | :--- | :--- | :--- |
| **Inspect (`INSP`)** | 9-stop `Inferno` (black → violet → orange → cream) | Calm `cos⁴` IIR (`~0.06 °C` NETD), `3×3` Padé bilateral, **unclipped Gain-Capped PHE + Noise-Gated DDE** | Center `2×2` °C + Scene `HI` + non-linear PHE scale bar |
| **Spotter (`SPOT`)** | Crisp slate-grayscale terrain (`[0..0.68]`) + **vivid orange-gold-cream** warm pop (`[0.73..0.99]`) | Fast handheld IIR (`α=0.34`), **4-cardinal `2nd-max` directional top-hat** (`r=2,4,6`) — ignores sunlit trees & sky horizons | Center `2×2` °C + Scene `HI` + orange-accent pill & split bar |
| **Draft (`DRFT`)** | Electric cyan cold leaks → slate neutral → warm amber | Deep steady IIR (`~0.04 °C` NETD), room-median / tapped `T_ref` isotherm, clips warm fixtures + DDE | Center `2×2` °C + signed `DT` vs `T_ref` + linear scale bar |
| **Night (`NGHT`)** | True `#000000` black → crimson → amber (**zero blue**) | Fast pan (`α=0.42`), **4-cardinal directional top-hat spotlight** (`14.3×` separation) + pre-AGC warm speck beacon | Center `2×2` °C + pulsing target lock bracket |

### One-Handed Controls & Gestures

| Input | Action |
| :--- | :--- |
| **Top Button — Short Press** | Freeze / Resume live thermal frame (`FRZ` badge; views, spot probes & `EXP` stay interactive while frozen!) |
| **Top Button — Hold 1.5 s / 3.0 s** | Clean software power-off (`1.5 s`, waits for release) / Independent hardware-timer failsafe (`3.0 s`) |
| **Swipe Left / Right** | Cycle 4 handheld thermal views (`Inspect` → `Spotter` → `Draft` → `Night`) |
| **Tap Thermal Viewport** | Place/move/clear spot temperature probe (`Inspect`/`Spotter`/`Night`) or set wall reference `T_ref` (`Draft`) |
| **Double-Tap Thermal Viewport** | **Tap-to-Expose (`EXP`):** lock `9×9` ROI contrast window & PHE curve around tapped target (or `T_ref` in `Draft`); double-tap again for `AUTO RANGE` |
| **Vertical Drag (Anywhere)** | Smooth `1–100%` backlight dimmer (persisted across views) |
| **Tap Right Sidebar** | Lock / Unlock full-frame temperature span (`LCK` badge, or clear active `EXP`) |
| **Long Press (≥ 600 ms)** | Toggle temperature units **`°C ↔ °F`** directly with instant toast feedback (saved to NVS) |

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
│   └── journey_06_handheld_spotter_expose.png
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
        ├── main.c              # Dual-core tasks, NVS prefs ("mini_ir"), 4-mode & EXP/°C-°F gestures
        ├── board_config.h      # Verified GPIO, SPI, I2C, ADC, LEDC & display geometry constants
        ├── board_power.c/.h    # GPIO 36 soft-latch hold, button state machine, 3 s timer failsafe & battery ADC
        ├── htpa32x32.c/.h      # Heimann 1 MHz driver, 8 KB EEPROM + sacred KT NVS loader & radiometry
        ├── htpa_table119.h     # Extracted 7×1595 Heimann ambient-compensated lookup table
        ├── thermal_dsp.c/.h    # Sanitizer, cos⁴ IIR, Padé bilateral, PHE, DDE, 4-Cardinal Top-Hat, EXP & Catmull-Rom
        ├── hud_render.c/.h     # Strip-clipped 5×7 HUD, non-linear PHE scale bar, SPOT accent & EXP AE reticle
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

Expected binary size: `~352 KB` (`73%` of the `1280 KB` `app1` partition free, zero warnings).

### 3. Flash Safely to `app1`

Plug the camera in over USB-C, run the flasher, and **press and hold the top button** when prompted so the ESP32-S3 soft-latch stays powered during USB enumeration and flashing:

```bash
python3 scripts/flash_app1.py
```

---

## License

Reverse-engineered hardware documentation, DSP verification tests, and custom firmware source code are provided for educational and personal hardware modification purposes. Proprietary stock flash backups and unit-specific factory NVS calibration data are intentionally excluded via `.gitignore`.
