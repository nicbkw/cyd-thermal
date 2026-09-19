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

I2C runs at 1 MHz once the sensor is confirmed up (conservatively probed at
400 kHz first, since the initial EEPROM dump is an 832-word read and the
worst possible moment to discover a marginal bus). If reads start failing at
speed, the bus falls back to 400 kHz automatically.

A power-cycle-proof recovery routine (`i2cRecover`) bit-bangs the bus free
before every `Wire.begin()`. This matters because the ESP32 resetting (a
reflash, a watchdog trip) does not power-cycle the sensor — it can be left
mid-transaction holding SDA low, which a plain `Wire.begin()` retry cannot
fix, since the master can't issue a START while SDA is stuck low.

### Rendering

The 32x24 sensor image is bilinearly upscaled 8x to 256x192 and drawn into
the left side of the 320x240 landscape display, with a colour scale bar and
temperature readouts in the right-hand margin and a centre-point readout and
frame rate in the bottom margin.

Key performance choices, since there's no PSRAM and the sensor is being read
as fast as I2C allows:

- **Bilinear interpolation weights are precomputed once** (`buildMaps()`),
  not recalculated per pixel per frame — this was previously ~49k `floorf`
  calls and divisions per frame for identical results every time.
- **The image is rendered and pushed in 8-row bands**, not as one 98 KB
  framebuffer (which wouldn't fit in heap). Two band buffers alternate: one
  is being transferred over SPI (via `pushImageDMA`) while the other is
  being computed, overlapping ~10 ms of arithmetic with ~18 ms of SPI per
  band for close to a free 40% speedup. DMA is currently disabled at compile
  time (`USE_DMA 0`) pending validation; the double-buffered path is in
  place and tested but falls back to plain blocking `pushImage()`.
- **The screen redraws after every subpage, not every full frame**
  (`SUBPAGE_RENDER 1`), doubling the perceived update rate at identical I2C
  cost — each redraw is half fresh pixels, half one subpage old.
- **A colour LUT (256 entries, Inferno) is built once at boot**, not
  evaluated per pixel. Inferno was picked over a single-hue or rainbow/jet
  ramp because it's monotonic in luminance (readable in greyscale, print, or
  to a colourblind viewer) while still resolving far more distinguishable
  steps than a single hue, since it varies luminance and hue together.

### Auto-ranging and filtering

The colour scale's hot/cold endpoints auto-range every frame, but by the
2nd/98th percentile of pixel values rather than raw min/max — a single noisy
pixel or a stale/fresh subpage mismatch during a fast scene change would
otherwise stretch the whole colour scale to one outlier and flash the image.
The range itself is then temporally smoothed (`SMOOTH`) so the scale doesn't
jitter frame to frame, and pixel values are separately low-pass filtered
(`FILTER_ALPHA`) to suppress the sensor's own per-pixel noise, which is
invisible against a real thermal gradient but reads as grain once the colour
scale is stretched tight around a narrow scene.

### Screenshots

Pressing the BOOT button saves a JPEG to the SD card (`/thermal0000.jpg`,
incrementing, existing files are never overwritten). Rather than
re-rendering the scene into an off-screen buffer, a screenshot reads back
whatever is actually on the glass via the display's MISO line and encodes
that directly — so it always matches what the viewer sees, colour scale and
readouts included, not just the raw thermal image.

Holding the button (or rather, the rising edge of a press while not already
capturing) starts a 2-second burst that saves every rendered frame instead
of a single shot — a diagnostic aid for catching a transient rendering
artifact frame-by-frame after the fact rather than trying to catch it live.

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
