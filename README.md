# cyd-thermal

PlatformIO firmware for the ESP32-2432S028R "Cheap Yellow Display" (CYD): an
MLX90640 thermal camera viewer, plus a bring-up/calibration sketch for the
board's display and resistive touch.

## Hardware

- **Board**: ESP32-2432S028R, a 2.8" 320x240 ILI9341 SPI TFT with XPT2046
  resistive touch, on an ESP32-WROOM-32 module. No PSRAM, ~330 KB usable heap.
- **Sensor**: Melexis MLX90640, a 32x24 pixel IR thermal array, connected via
  I2C to CN1 — the 4-pin connector nearest the microSD slot. That header is
  the only place the board exposes two free bidirectional GPIOs (27 and 22),
  so it's the only sensible place to hang an I2C peripheral.
- **SD card**: the onboard microSD slot, wired to the ESP32's other SPI bus
  (VSPI), so it doesn't contend with the display (which runs on HSPI).
- **Shutter**: the board's BOOT button (GPIO0). The ROM bootloader only reads
  it at power-on to decide whether to enter flashing mode, so once the sketch
  is running it's a free, ordinary input.

## Build targets

Two firmwares share one `platformio.ini`, switched with `-e`:

```
pio run -e bringup -t upload -t monitor   # display + touch bring-up / calibration
pio run -e thermal -t upload -t monitor   # MLX90640 thermal camera (default)
```

TFT_eSPI is configured entirely through `build_flags` in `platformio.ini`
(panel driver, pins, fonts, SPI speeds) rather than by editing the library's
`User_Setup.h`, so the project stays self-contained and survives a clean
`.pio` wipe.

The platform pin is pioarduino's fork of `platform-espressif32`, because the
official PlatformIO registry package is stuck on the older Arduino core.

The MLX90640 driver in `lib/MLX90640/` is Melexis's own API, vendored
directly rather than pulled in via the Adafruit MLX90640 library. Adafruit's
port makes the whole Melexis API private members of its own class, which
puts subpage-level reads out of reach — and subpage-level reads are what
make the fast render path in `thermal.cpp` possible (see below).

## `src/bringup.cpp` — display and touch bring-up

A standalone diagnostic sketch: prints chip/flash/PSRAM info over serial,
lights the onboard RGB LED, and draws a full-screen crosshair wherever the
touch panel is pressed.

It exists to calibrate the resistive touch panel, since raw XPT2046 readings
don't map linearly onto screen coordinates and vary panel to panel. Press
each of the four red corner dots; the raw touch reading is shown on screen
and echoed to serial. Take the extremes across all four presses and put them
into the `RAW_X_MIN/MAX` and `RAW_Y_MIN/MAX` constants at the top of the
file, then reflash — `loop()` uses those constants with `map()` and
`constrain()` to convert raw touch coordinates into screen pixels.

The onboard RGB LED reports state at a glance: green when idle, blue while a
touch is being tracked.

## `src/thermal.cpp` — the thermal camera

### Reading the sensor

The MLX90640 streams its 32x24 array as two interleaved "subpages" — in
chess (checkerboard) mode, each I2C read returns one half of a checkerboard
pattern of pixels, leaving the other half untouched in the result buffer.
`MLX90640_CalculateTo()` only writes the pixels belonging to the subpage it
was just given, so `frame[]` accumulates a complete image across two reads.
Factory-calibrated bad pixels (`brokenPixels`) and outlier pixels
(`outlierPixels`) are corrected every frame via `MLX90640_BadPixelsCorrection()`,
interpolating defect locations from valid neighbors.

The Melexis library in `lib/MLX90640/` has been optimized for ESP32 hardware:
emulated 64-bit double math was replaced with single-precision 32-bit hardware
FPU operations (`sqrtf`, float literals), inner chess-pattern checks use fast
bitwise masks, and I2C chunk transfers were doubled from 32 to 64 words.
Boot-time EEPROM extraction reuses the static `mlxFrame[]` buffer, eliminating
dynamic heap allocations.

I2C runs at 1 MHz once the sensor is confirmed up (conservatively probed at
400 kHz first, since the initial EEPROM dump is an 832-word read and the
worst possible moment to discover a marginal bus). If reads start failing at
speed, the bus falls back to 400 kHz automatically.

A power-cycle-proof recovery routine (`i2cRecover`) bit-bangs the bus free
before every `Wire.begin()`, terminating with a manual STOP sequence. This
matters because the ESP32 resetting (a reflash, a watchdog trip) does not
power-cycle the sensor — it can be left mid-transaction holding SDA low,
which a plain `Wire.begin()` retry cannot fix, since the master can't issue
a START while SDA is stuck low.

### Filtering and image enhancement

The raw thermal stream passes through three complementary stages:

1. **Subpage-aware temporal filter**: In `SUBPAGE_RENDER 1` mode, an exponential
   moving average (`FILTER_ALPHA`) smooths sensor noise across time. Only pixels
   belonging to the active subpage are updated each cycle, eliminating the
   checkerboard phase lag and tearing of a naive full-frame filter.
2. **Spatial 3×3 Gaussian pre-filter**: A separable 1D Gaussian kernel
   `[0.25, 0.50, 0.25]` is applied across rows and columns with clamp-to-edge
   boundary replication. This attenuates single-pixel NETD noise before
   upscaling, preventing random sensor jitter from expanding into large blotches.
3. **Thermal boundary sharpening**: A discrete 2D Laplacian operator evaluates
   edge gradients on the Gaussian-smoothed field and applies high-pass boost
   (`SHARPEN_BETA 0.35`). Because the field is already smoothed of sensor noise,
   this selectively sharpens real physical boundaries (edges of people, hot
   components, drafts) without amplifying noise grain.

### Rendering

The 32x24 sensor image is upscaled 8x to 256x192 and drawn into the left
side of the 320x240 landscape display, with a colour scale bar and
temperature readouts in the right-hand margin and a centre-point readout and
frame rate in the bottom margin.

Key performance and image quality choices:

- **Bicubic Catmull-Rom interpolation**: Replaces bilinear upscaling with
  4-point cubic Hermite splines ($C^1$ continuous tangents). Contours and
  isotherms become smooth, rounded curves rather than faceted diamonds.
- **Precomputed mapping tables**: Weight and coordinate maps (`xs0..xs3`,
  `ys0..ys3`, `xw0..xw3`, `yw0..yw3`) are built once at boot (`buildMaps()`)
  with horizontal/vertical mirror flipping folded in.
- **Separable scanline evaluation**: `renderBand()` computes a 32-element
  vertical cubic slice once per scanline ($\approx 128$ FLOPs), then evaluates
  4-point horizontal splines across the 256 screen pixels ($\approx 1.5$ ms
  per frame total).
- **Asynchronous double-buffered SPI DMA**: The image is rendered and pushed
  in 16-row bands. Two buffers alternate: while one is being transferred over
  SPI via `pushImageDMA()`, the other is being computed, fully overlapping
  computation with SPI bus transfer (`USE_DMA 1` with `-O3` optimization).
- **SPI wire-order colour LUT**: A 256-entry Inferno palette is built once at
  boot with bytes pre-swapped into SPI wire order (`lut[i] = (c >> 8) | (c << 8)`).
  This allows DMA to transmit directly to the ILI9341 display with zero runtime
  conversion, ensuring correct hue rendering and avoiding little-endian false contours.
- **Subpage rendering**: The screen redraws after every subpage (`SUBPAGE_RENDER 1`),
  delivering a smooth 16 Hz display update rate matching the sensor's subpage frequency.

### Auto-ranging and readouts

The colour scale's hot/cold endpoints auto-range every frame using the
2nd/98th percentiles (`std::nth_element` on a scratch buffer) rather than raw
min/max, with NaN guards and minimum span protection (`SPAN_MIN`). The range
itself is temporally smoothed (`SMOOTH`) to prevent flicker.

The crosshair temperature averages the 4 central sensor pixels of the
sharpened field, ensuring both checkerboard subpages contribute equally to
the readout.

### Screenshots

Pressing the BOOT button saves a JPEG to the SD card (`/thermal0000.jpg`,
incrementing, existing files are never overwritten). Screenshots read back
whatever is displayed on the glass via the display's MISO line, capturing
the actual rendered image, colour scale bar, and UI panels.

- **Tap (< 500 ms)**: saves a single screenshot.
- **Hold ($\ge 500$ ms)**: records a 2-second burst saving every rendered
  frame — useful for capturing transient thermal events.
- The JPEG encoder output buffer is right-sized to 32 KB to avoid heap fragmentation.

## Wiring summary

| Signal | GPIO | Bus |
|---|---|---|
| TFT (ILI9341) | MISO 12, MOSI 13, SCLK 14, CS 15, DC 2, BL 21 | HSPI |
| Touch (XPT2046) | MOSI 32, MISO 39, CLK 25, CS 33, IRQ 36 | VSPI (bringup only) |
| MLX90640 | SDA 27, SCL 22 | I2C, on CN1 |
| SD card | SCK 18, MISO 19, MOSI 23, CS 5 | VSPI (thermal only) |
| RGB LED | R 4, G 16, B 17 | common anode |
| LDR | GPIO 34 | analog in (bringup only) |
| Shutter | GPIO 0 | BOOT button, active low |
