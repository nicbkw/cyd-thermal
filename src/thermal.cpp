// MLX90640 thermal camera on the ESP32-2432S028R (Cheap Yellow Display).
//
// 32x24 IR array, bicubic (Catmull-Rom) upscaled 8x to a 256x192 image, with
// a colour scale and readouts in the margins. Landscape, 320x240.
//
// Wiring: the sensor goes on CN1, the 4-pin connector nearest the microSD slot,
// which carries 3V3, GND, GPIO 27 and GPIO 22. Those two GPIOs are the only
// bidirectional pins this board has left, so there is no alternative.
//
// Orientation: SDA on 27, SCL on 22. Confirmed by bus probe, not documentation:
// wired this way the sensor ACKs at 0x33, reversed nothing answers. It is
// counter-intuitive (the lower GPIO is the clock) but it is what the hardware
// says.
//
// Memory: no PSRAM, about 330 KB of heap. A full 256x192 16-bit framebuffer
// would be 98 KB, so the image is rendered and pushed in 8-row bands. Two bands
// are held so the SPI DMA can transfer one while the CPU computes the next.
//
// Screenshots: the CYD's microSD slot sits on the ESP32's other SPI bus (VSPI,
// hardware default pins) so it does not contend with the display, which this
// project already runs on HSPI. The shutter is the board's BOOT button
// (GPIO0): the ROM bootloader only samples it at power-on/reset to decide
// whether to enter flashing mode, so once the sketch is running it is an
// ordinary free input with nothing else wired to it. Rather than re-render the
// image a second time into an off-screen buffer, a screenshot reads back
// whatever is actually on the glass over the display's MISO line and hands
// that straight to the JPEG encoder, so it always matches what the viewer sees
// (colour scale, readouts, and all), not just the thermal image.

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <JPEGENC.h>
#include <TFT_eSPI.h>
#include <MLX90640_API.h>
#include <algorithm>

// Built with -DTHERMAL_WEB=1 by the `thermalweb` env: adds WiFi and a live
// browser view that streams spatial[]. See src/web.cpp.
#ifndef THERMAL_WEB
#define THERMAL_WEB 0
#endif
#if THERMAL_WEB
#include "web.h"
#endif

// ---------------------------------------------------------------- wiring ---
#define I2C_SDA 27
#define I2C_SCL 22

// Sensor mounting. Flip these if the image comes out mirrored or upside down.
#define FLIP_X  true
#define FLIP_Y  false

// ------------------------------------------------------------ screenshots ---
#define BTN_SHUTTER 0     // BOOT button, active low, free after boot

#define SD_SCK  18
#define SD_MISO 19
#define SD_MOSI 23
#define SD_CS    5

// Render after every subpage rather than after every complete frame.
//
// In CHESS mode each subpage carries a checkerboard half of the array, and
// MLX90640_CalculateTo only writes the pixels belonging to the subpage it was
// given, leaving the rest of the result buffer alone. So drawing after each
// subpage doubles the screen update rate at identical I2C cost: every frame is
// half fresh pixels and half one subpage old. Set to 0 to draw only complete
// frames.
#define SUBPAGE_RENDER 1

// Double-buffered SPI DMA transfers band N while the CPU computes band N+1.
#define USE_DMA 1

static const float EMISSIVITY     = 0.95f;
static const float TA_SHIFT   = 8.0f;   // Ta reads ~8 C above ambient in free air

// ---------------------------------------------------------------- layout ---
static const int16_t SRC_W = 32, SRC_H = 24;
static const int16_t SCALE = 8;
static const int16_t IMG_W = SRC_W * SCALE;    // 256
static const int16_t IMG_H = SRC_H * SCALE;    // 192
static const int16_t BAND  = 8;                // output rows per DMA transfer

static const int16_t PANEL_X = IMG_W;
static const int16_t PANEL_W = 320 - IMG_W;
static const int16_t FOOT_Y  = IMG_H;
static const int16_t FOOT_H  = 240 - IMG_H;

static const int16_t BAR_X = PANEL_X + 4, BAR_W = 14;
static const int16_t BAR_Y = 26, BAR_H = 150;

static const float SPAN_MIN = 5.0f;
static const float SMOOTH   = 0.20f;

// Auto-range by percentile rather than raw min/max. A chess-mode subpage
// mismatch during a fast scene change (see thermal.cpp history) leaves a
// checkerboard of stale/fresh pixels in the frame; raw min/max stretches the
// colour LUT to whatever single pixel is most extreme that frame, which turns
// an ordinary sensor noise spike -- or a handful of mismatched pixels -- into
// a full-contrast flash. Clipping the outer 2% at each end trades a little
// range at the true extremes for a scale that isn't at the mercy of outliers.
static constexpr float PCT_LO = 0.02f;
static constexpr float PCT_HI = 0.98f;

// Per-pixel temporal low-pass. MLX90640 NETD at 16 Hz/18-bit is on the order
// of 0.1-0.2 C RMS, which is invisible against a real thermal gradient but
// reads as constant salt-and-pepper grain across any flat/background area
// once the colour LUT is stretched tight around a narrow scene. This is
// separate from SMOOTH above, which only damps the range endpoints -- this
// filters the pixel data itself, at the cost of a few frames of motion lag.
static const float FILTER_ALPHA = 0.35f;

TFT_eSPI tft = TFT_eSPI();

// Calibration parameters, extracted from the sensor's EEPROM at boot.
static paramsMLX90640 params;
static uint16_t       serialNumber[3];

#define MLX_ADDR MLX90640_I2CADDR_DEFAULT

// Raw register values; the named enums lived in Adafruit's header.
static const uint8_t MLX_RES_18BIT = 2;
static const uint8_t MLX_RATE_16HZ = 5;   // SUBPAGE rate, see loop()

static uint16_t mlxFrame[834];
static float    frame[SRC_W * SRC_H];          // persistent across subpages
static float    smoothed[SRC_W * SRC_H];       // temporally filtered
static float    blurred[SRC_W * SRC_H];        // spatially Gaussian-filtered
static float    spatial[SRC_W * SRC_H];        // sharpened thermal field, what's drawn
static bool     haveSmoothed = false;
static float    rangeBuf[SRC_W * SRC_H];       // scratch copy for percentile scan
static uint16_t bandA[IMG_W * BAND];
static uint16_t bandB[IMG_W * BAND];
static uint16_t lut[256];

static float rangeLo = 20.0f, rangeHi = 35.0f;
static bool  haveRange = false;
static uint8_t seenSubpages = 0;               // bit 0 / bit 1
static bool    dmaOK = false;                  // false => plain blocking pushImage

static SPIClass sdSPI(VSPI);
static bool     sdReady  = false;
static uint16_t nextShot = 0;
static char     statusMsg[40] = {0};
static uint32_t statusUntil   = 0;             // millis() deadline, 0 = hidden

// Diagnostic burst mode: a press grabs every rendered frame for 2 seconds
// instead of one shot, so a fast, transient artifact can be inspected
// frame-by-frame afterwards instead of relying on catching it live.
static bool     bursting   = false;
static uint32_t burstUntil = 0;
static uint16_t burstShots = 0;

// ------------------------------------------------------------- colour map ---
// Inferno. Monotonic in luminance, which is the property that matters: every
// step is brighter than the one below it, so the image stays readable in
// greyscale, in print, and to a colourblind viewer.
//
// This deliberately departs from the usual "sequential = one hue" rule. A
// single-hue ramp resolves maybe 15 distinguishable steps; inferno resolves
// 40-plus because it varies luminance AND hue together. For a continuous
// thermal field that difference is real information. The rule exists to ban
// jet/rainbow, whose luminance zigzags and invents banding that is not in the
// data. Inferno is not that.
struct Stop { float t; uint8_t r, g, b; };
static const Stop STOPS[] = {
  {0.00f,   0,   0,   4},
  {0.14f,  22,  11,  57},
  {0.29f,  66,  10, 104},
  {0.43f, 106,  23, 110},
  {0.57f, 147,  38, 103},
  {0.71f, 188,  55,  84},
  {0.86f, 221,  81,  58},
  {0.94f, 243, 138,  38},
  {1.00f, 252, 255, 164},
};
static const int NSTOPS = sizeof(STOPS) / sizeof(STOPS[0]);

static void buildLut() {
  for (int i = 0; i < 256; i++) {
    float t = i / 255.0f;
    int s = 0;
    while (s < NSTOPS - 2 && t > STOPS[s + 1].t) s++;
    float span = STOPS[s + 1].t - STOPS[s].t;
    float f = span > 0 ? (t - STOPS[s].t) / span : 0.0f;
    uint8_t r = STOPS[s].r + f * (STOPS[s + 1].r - STOPS[s].r);
    uint8_t g = STOPS[s].g + f * (STOPS[s + 1].g - STOPS[s].g);
    uint8_t b = STOPS[s].b + f * (STOPS[s + 1].b - STOPS[s].b);
    uint16_t c = tft.color565(r, g, b);
    lut[i] = (uint16_t)((c >> 8) | (c << 8));
  }
}

static inline uint16_t mapColour(float v, float lo, float scale255) {
  int idx = (int)((v - lo) * scale255);
  if (idx < 0) idx = 0;
  else if (idx > 255) idx = 255;
  return lut[idx];
}

// Precomputed bicubic (Catmull-Rom) maps. Evaluates a 4x4 neighborhood with C1
// continuous derivatives, eliminating bilinear diamond creases.
// Built once with FLIP folded in so the inner loop has zero branches.
static uint8_t xs0[IMG_W], xs1[IMG_W], xs2[IMG_W], xs3[IMG_W];
static uint8_t ys0[IMG_H], ys1[IMG_H], ys2[IMG_H], ys3[IMG_H];
static float   xw0[IMG_W], xw1[IMG_W], xw2[IMG_W], xw3[IMG_W];
static float   yw0[IMG_H], yw1[IMG_H], yw2[IMG_H], yw3[IMG_H];

static void buildMaps() {
  for (int ox = 0; ox < IMG_W; ox++) {
    float fx = (ox + 0.5f) / SCALE - 0.5f;
    int   i  = (int)floorf(fx);
    float t  = fx - (float)i;

    int x0 = i - 1;
    int x1 = i;
    int x2 = i + 1;
    int x3 = i + 2;

    if (x0 < 0) x0 = 0;
    if (x1 < 0) x1 = 0;
    if (x2 < 0) x2 = 0;
    if (x3 < 0) x3 = 0;

    if (x0 > SRC_W - 1) x0 = SRC_W - 1;
    if (x1 > SRC_W - 1) x1 = SRC_W - 1;
    if (x2 > SRC_W - 1) x2 = SRC_W - 1;
    if (x3 > SRC_W - 1) x3 = SRC_W - 1;

    if (FLIP_X) {
      x0 = SRC_W - 1 - x0;
      x1 = SRC_W - 1 - x1;
      x2 = SRC_W - 1 - x2;
      x3 = SRC_W - 1 - x3;
    }

    xs0[ox] = (uint8_t)x0;
    xs1[ox] = (uint8_t)x1;
    xs2[ox] = (uint8_t)x2;
    xs3[ox] = (uint8_t)x3;

    float t2 = t * t;
    float t3 = t2 * t;
    xw0[ox] = 0.5f * (-t3 + 2.0f * t2 - t);
    xw1[ox] = 0.5f * (3.0f * t3 - 5.0f * t2 + 2.0f);
    xw2[ox] = 0.5f * (-3.0f * t3 + 4.0f * t2 + t);
    xw3[ox] = 0.5f * (t3 - t2);
  }

  for (int oy = 0; oy < IMG_H; oy++) {
    float fy = (oy + 0.5f) / SCALE - 0.5f;
    int   j  = (int)floorf(fy);
    float t  = fy - (float)j;

    int y0 = j - 1;
    int y1 = j;
    int y2 = j + 1;
    int y3 = j + 2;

    if (y0 < 0) y0 = 0;
    if (y1 < 0) y1 = 0;
    if (y2 < 0) y2 = 0;
    if (y3 < 0) y3 = 0;

    if (y0 > SRC_H - 1) y0 = SRC_H - 1;
    if (y1 > SRC_H - 1) y1 = SRC_H - 1;
    if (y2 > SRC_H - 1) y2 = SRC_H - 1;
    if (y3 > SRC_H - 1) y3 = SRC_H - 1;

    if (FLIP_Y) {
      y0 = SRC_H - 1 - y0;
      y1 = SRC_H - 1 - y1;
      y2 = SRC_H - 1 - y2;
      y3 = SRC_H - 1 - y3;
    }

    ys0[oy] = (uint8_t)y0;
    ys1[oy] = (uint8_t)y1;
    ys2[oy] = (uint8_t)y2;
    ys3[oy] = (uint8_t)y3;

    float t2 = t * t;
    float t3 = t2 * t;
    yw0[oy] = 0.5f * (-t3 + 2.0f * t2 - t);
    yw1[oy] = 0.5f * (3.0f * t3 - 5.0f * t2 + 2.0f);
    yw2[oy] = 0.5f * (-3.0f * t3 + 4.0f * t2 + t);
    yw3[oy] = 0.5f * (t3 - t2);
  }
}

// -------------------------------------------------------- spatial filter ---
// 3x3 separable Gaussian filter ([1, 2, 1]/4 horizontal and vertical) with
// clamped edge boundary replication. Smooths high-frequency NETD noise before
// sharpening and interpolation.
static void applySpatialGaussian(const float *src, float *dst) {
  static float temp[SRC_W * SRC_H];

  // Horizontal pass: kernel [0.25, 0.5, 0.25]
  for (int y = 0; y < SRC_H; y++) {
    const int row = y * SRC_W;
    temp[row] = 0.75f * src[row] + 0.25f * src[row + 1];
    for (int x = 1; x < SRC_W - 1; x++) {
      temp[row + x] = 0.25f * src[row + x - 1] + 0.5f * src[row + x] + 0.25f * src[row + x + 1];
    }
    temp[row + SRC_W - 1] = 0.25f * src[row + SRC_W - 2] + 0.75f * src[row + SRC_W - 1];
  }

  // Vertical pass: kernel [0.25, 0.5, 0.25]
  // Row 0 (clamp y-1 to 0)
  for (int x = 0; x < SRC_W; x++) {
    dst[x] = 0.75f * temp[x] + 0.25f * temp[SRC_W + x];
  }
  // Rows 1 to SRC_H - 2
  for (int y = 1; y < SRC_H - 1; y++) {
    const float *prev = &temp[(y - 1) * SRC_W];
    const float *curr = &temp[y * SRC_W];
    const float *next = &temp[(y + 1) * SRC_W];
    float       *out  = &dst[y * SRC_W];
    for (int x = 0; x < SRC_W; x++) {
      out[x] = 0.25f * prev[x] + 0.5f * curr[x] + 0.25f * next[x];
    }
  }
  // Row SRC_H - 1 (clamp y+1 to SRC_H - 1)
  const float *prev = &temp[(SRC_H - 2) * SRC_W];
  const float *curr = &temp[(SRC_H - 1) * SRC_W];
  float       *out  = &dst[(SRC_H - 1) * SRC_W];
  for (int x = 0; x < SRC_W; x++) {
    out[x] = 0.25f * prev[x] + 0.75f * curr[x];
  }
}

// ------------------------------------------------------ sharpening filter ---
// Laplacian edge-enhancement on the Gaussian-filtered field. Because the
// field was pre-smoothed of high-frequency NETD noise, this selectively boosts
// true thermal transitions (objects, components, boundaries) without amplifying
// sensor noise.
#define SHARPEN_BETA 0.35f

static void applySharpen(const float *src, float *dst) {
  for (int y = 0; y < SRC_H; y++) {
    const int ym1 = (y > 0) ? y - 1 : 0;
    const int yp1 = (y < SRC_H - 1) ? y + 1 : SRC_H - 1;
    const float *rPrev = &src[ym1 * SRC_W];
    const float *rCurr = &src[y * SRC_W];
    const float *rNext = &src[yp1 * SRC_W];
    float       *out   = &dst[y * SRC_W];

    for (int x = 0; x < SRC_W; x++) {
      const int xm1 = (x > 0) ? x - 1 : 0;
      const int xp1 = (x < SRC_W - 1) ? x + 1 : SRC_W - 1;
      const float lap = rPrev[x] + rNext[x] + rCurr[xm1] + rCurr[xp1] - 4.0f * rCurr[x];
      out[x] = rCurr[x] - SHARPEN_BETA * lap;
    }
  }
}

// --------------------------------------------------------------- drawing ---
// Bicubic Catmull-Rom evaluation: computes a 32-element vertical slice once per
// scanline, then evaluates 4-point horizontal cubic splines across output pixels.
static void renderBand(uint16_t *dst, int by, float lo, float scale255) {
  for (int r = 0; r < BAND; r++) {
    const int    oy   = by + r;
    const float  wy0  = yw0[oy], wy1 = yw1[oy], wy2 = yw2[oy], wy3 = yw3[oy];
    const float *r0   = &spatial[ys0[oy] * SRC_W];
    const float *r1   = &spatial[ys1[oy] * SRC_W];
    const float *r2   = &spatial[ys2[oy] * SRC_W];
    const float *r3   = &spatial[ys3[oy] * SRC_W];

    float line32[SRC_W];
    for (int j = 0; j < SRC_W; j++) {
      line32[j] = wy0 * r0[j] + wy1 * r1[j] + wy2 * r2[j] + wy3 * r3[j];
    }

    uint16_t *out = &dst[r * IMG_W];
    for (int ox = 0; ox < IMG_W; ox++) {
      const float val = xw0[ox] * line32[xs0[ox]] +
                        xw1[ox] * line32[xs1[ox]] +
                        xw2[ox] * line32[xs2[ox]] +
                        xw3[ox] * line32[xs3[ox]];
      out[ox] = mapColour(val, lo, scale255);
    }
  }
}

// Compute band N+1 while band N is on the wire.
//
// The two costs are comparable (roughly 10 ms of arithmetic against 18 ms of
// SPI for a full image), so overlapping them is close to a free 40%. Buffers
// alternate: while one is being DMA'd, the other is being filled. dmaWait()
// before each push guarantees the engine is free and that the buffer we are
// about to hand it is not still in flight from two bands ago.
static void drawImage(float lo, float hi) {
  const float invSpan = 1.0f / (hi - lo);
  const float scale255 = invSpan * 255.0f;
  uint16_t *buf[2] = { bandA, bandB };
  int idx = 0;

  if (!dmaOK) {                                   // DMA unavailable: plain path
    for (int by = 0; by < IMG_H; by += BAND) {
      renderBand(bandA, by, lo, scale255);
      tft.pushImage(0, by, IMG_W, BAND, bandA);
    }
    return;
  }

  tft.startWrite();
  for (int by = 0; by < IMG_H; by += BAND) {
    uint16_t *dst = buf[idx];
    renderBand(dst, by, lo, scale255);
    tft.dmaWait();
    tft.pushImageDMA(0, by, IMG_W, BAND, dst);
    idx ^= 1;
  }
  tft.dmaWait();
  tft.endWrite();
}

static void drawScaleBar() {
  for (int i = 0; i < BAR_H; i++) {
    uint16_t c = __builtin_bswap16(lut[255 - (i * 255) / (BAR_H - 1)]);   // hot end at the top
    tft.drawFastHLine(BAR_X, BAR_Y + i, BAR_W, c);
  }
  tft.drawRect(BAR_X - 1, BAR_Y - 1, BAR_W + 2, BAR_H + 2, TFT_DARKGREY);
}

static void drawPanel(float lo, float hi, float ta) {
  tft.setTextDatum(TL_DATUM);

  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  tft.setTextPadding(40);
  tft.drawString("degC", PANEL_X + 4, 6, 2);

  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextPadding(40);
  tft.drawFloat(hi, 1, PANEL_X + 22, BAR_Y - 2, 2);
  tft.drawFloat(lo, 1, PANEL_X + 22, BAR_Y + BAR_H - 12, 2);

  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  tft.setTextPadding(40);
  tft.drawString("amb", PANEL_X + 4, BAR_Y + BAR_H + 12, 2);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawFloat(ta, 1, PANEL_X + 4, BAR_Y + BAR_H + 28, 2);

  tft.setTextPadding(0);
}

static void drawFooter(float centre, float fps) {
  tft.setTextDatum(TL_DATUM);

  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  tft.setTextPadding(40);
  tft.drawString("centre", 6, FOOT_Y + 4, 2);

  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextPadding(110);
  tft.drawFloat(centre, 1, 6, FOOT_Y + 20, 4);

  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  tft.setTextPadding(90);
  tft.drawFloat(fps, 1, 150, FOOT_Y + 26, 2);
  tft.drawString("fps", 190, FOOT_Y + 26, 2);

#if THERMAL_WEB
  // Only repaint when it changes: nothing else draws in this corner.
  static char shown[24] = "";
  const char *addr = webAddress();
  if (strcmp(addr, shown) != 0) {
    strncpy(shown, addr, sizeof(shown) - 1);
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.setTextPadding(170);
    tft.drawString(shown, 150, FOOT_Y + 4, 2);
  }
#endif

  tft.setTextPadding(0);
}

static void drawCentreMark() {
  const int16_t cx = IMG_W / 2, cy = IMG_H / 2;
  tft.drawFastHLine(cx - 7, cy, 15, TFT_WHITE);
  tft.drawFastVLine(cx, cy - 7, 15, TFT_WHITE);
}

// ------------------------------------------------------------ screenshots ---
static const char *shotPath(uint16_t n) {
  static char path[24];
  snprintf(path, sizeof(path), "/thermal%04u.jpg", n);
  return path;
}

static void setStatus(const char *msg) {
  strncpy(statusMsg, msg, sizeof(statusMsg) - 1);
  statusMsg[sizeof(statusMsg) - 1] = 0;
  statusUntil = millis() + 1500;
}

// Read back exactly what's on screen and write it to the next free filename.
//
// TFT_eSPI's readRect() hands back pixels byte-swapped for re-transmission to
// the panel (see its own comment: "for compatibility with pushRect()"), which
// is the opposite convention from color565() / JPEGENC's JPEGE_PIXEL_RGB565.
// Each pixel gets byte-swapped back before it reaches the encoder.
static bool saveScreenshot() {
  if (!sdReady) { setStatus("no SD card"); return false; }

  const int32_t W = tft.width(), H = tft.height();   // 320 x 240, landscape

  const size_t outCap = 32768;
  uint8_t  *jpegBuf = (uint8_t  *)malloc(outCap);
  uint16_t *rowBuf  = (uint16_t *)malloc(W * 16 * sizeof(uint16_t));
  if (!jpegBuf || !rowBuf) {
    setStatus("out of memory");
    free(jpegBuf); free(rowBuf);
    return false;
  }

  JPEGENC     jpg;
  JPEGENCODE  jpe;
  bool ok = jpg.open(jpegBuf, outCap) == JPEGE_SUCCESS &&
            jpg.encodeBegin(&jpe, W, H, JPEGE_PIXEL_RGB565,
                             JPEGE_SUBSAMPLE_420, JPEGE_Q_HIGH) == JPEGE_SUCCESS;

  for (int32_t y = 0; ok && y < H; y += 16) {         // MCUs are 16 lines tall
    tft.readRect(0, y, W, 16, rowBuf);
    for (int32_t i = 0; i < W * 16; i++) rowBuf[i] = __builtin_bswap16(rowBuf[i]);
    for (int32_t x = 0; ok && x < W; x += 16) {
      ok = jpg.addMCU(&jpe, (uint8_t *)&rowBuf[x], W * sizeof(uint16_t)) == JPEGE_SUCCESS;
    }
  }
  free(rowBuf);

  const int size = jpg.close();
  if (!ok || size <= 0) {
    setStatus("jpeg encode failed");
    free(jpegBuf);
    return false;
  }

  File f = SD.open(shotPath(nextShot), FILE_WRITE);
  if (!f) {
    setStatus("SD write failed");
    free(jpegBuf);
    return false;
  }
  f.write(jpegBuf, size);
  f.close();
  free(jpegBuf);

  Serial.printf("saved %s (%d bytes)\n", shotPath(nextShot), size);
  char msg[40];
  snprintf(msg, sizeof(msg), "saved %s", shotPath(nextShot));
  setStatus(msg);
  nextShot++;
  return true;
}

// ------------------------------------------------------------ bus plumbing ---
// Release a hung I2C bus.
//
// An ESP32 reset does NOT power-cycle the sensor: it sits on CN1's permanent
// 3V3 while the MCU restarts. So if the ESP32 resets mid-transaction, which is
// exactly what a reflash or a watchdog does, the MLX90640 is left part-way
// through shifting out a byte and holds SDA low waiting for clocks that never
// come. The bus is then dead and retrying Wire.begin() cannot help, because the
// master cannot generate a START while SDA is held low.
//
// The fix is the standard one: bit-bang up to nine clock pulses to let the
// slave finish its byte and release SDA, then issue a manual STOP.
static bool i2cRecover(uint8_t sda, uint8_t scl) {
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  digitalWrite(scl, HIGH);
  delayMicroseconds(10);

  if (digitalRead(sda) == HIGH) {
    pinMode(scl, INPUT_PULLUP);
    return true;
  }

  Serial.println("I2C: SDA held low, clocking the bus free");
  for (int i = 0; i < 9 && digitalRead(sda) == LOW; i++) {
    digitalWrite(scl, LOW);
    delayMicroseconds(10);
    digitalWrite(scl, HIGH);
    delayMicroseconds(10);
  }

  digitalWrite(scl, LOW);
  delayMicroseconds(10);
  pinMode(sda, OUTPUT_OPEN_DRAIN);          // manual STOP: SCL low, SDA low, SCL high, SDA high
  digitalWrite(sda, LOW);
  delayMicroseconds(10);
  digitalWrite(scl, HIGH);
  delayMicroseconds(10);
  digitalWrite(sda, HIGH);
  delayMicroseconds(10);

  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, INPUT_PULLUP);
  const bool freed = digitalRead(sda) == HIGH;
  if (!freed) Serial.println("I2C: SDA still low after recovery");
  return freed;
}

static void startBus(uint32_t hz) {
  Wire.end();
  i2cRecover(I2C_SDA, I2C_SCL);
  Wire.setPins(I2C_SDA, I2C_SCL);
  Wire.begin();
  Wire.setClock(hz);
}

static bool probe(uint8_t sda, uint8_t scl, uint8_t addr) {
  Wire.end();
  i2cRecover(sda, scl);           // a hung bus is not the same as an absent device
  Wire.setPins(sda, scl);
  Wire.begin();
  Wire.setClock(100000);
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static void fatal(const char *msg) {
  const bool asWired  = probe(I2C_SDA, I2C_SCL, MLX90640_I2CADDR_DEFAULT);
  const bool reversed = probe(I2C_SCL, I2C_SDA, MLX90640_I2CADDR_DEFAULT);

  const char *verdict;
  if (asWired)       verdict = "device answers as wired: sensor fault?";
  else if (reversed) verdict = "found REVERSED: swap I2C_SDA / I2C_SCL";
  else               verdict = "nothing on the bus either way round";

  Serial.println(msg);
  Serial.printf("probe SDA=%d SCL=%d : %s\n", I2C_SDA, I2C_SCL, asWired ? "ACK" : "-");
  Serial.printf("probe SDA=%d SCL=%d : %s\n", I2C_SCL, I2C_SDA, reversed ? "ACK" : "-");
  Serial.println(verdict);

  tft.fillScreen(TFT_BLACK);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_RED, TFT_BLACK);
  tft.drawString("MLX90640 error", 10, 30, 4);

  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawString(msg, 10, 70, 2);

  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.drawString(verdict, 10, 94, 2);

  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  char line[48];
  snprintf(line, sizeof(line), "wired SDA=%d SCL=%d on CN1", I2C_SDA, I2C_SCL);
  tft.drawString(line, 10, 126, 2);
  tft.drawString("3V3 and GND from CN1 too", 10, 146, 2);
}

// Everything Adafruit's begin() did, minus the parts we cannot reach.
//
// Dumps the EEPROM, extracts calibration into our own params, sets chess mode,
// resolution and subpage rate, and reads the serial number. The 832-word EEPROM
// dump is needed only once, so it borrows mlxFrame (834 words, not yet in use)
// rather than taking a heap allocation or a dedicated 1664-byte BSS buffer.
static bool sensorBegin() {
  uint16_t *ee = mlxFrame;

  bool ok = (MLX90640_DumpEE(MLX_ADDR, ee) == 0) &&
            (MLX90640_ExtractParameters(ee, &params) == 0);
  if (!ok) return false;

  if (MLX90640_SetChessMode(MLX_ADDR) != 0)                  return false;
  if (MLX90640_SetResolution(MLX_ADDR, MLX_RES_18BIT) != 0)   return false;
  if (MLX90640_SetRefreshRate(MLX_ADDR, MLX_RATE_16HZ) != 0)  return false;

  MLX90640_I2CRead(MLX_ADDR, MLX90640_DEVICEID1, 3, serialNumber);
  return true;
}

// ------------------------------------------------------------------ setup ---
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\nMLX90640 thermal camera on CYD");

  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  tft.init();
  tft.setRotation(1);              // landscape, 320x240
  tft.fillScreen(TFT_BLACK);

  // DMA must be initialised after the bus is up. ctrl_cs stays false: CS is
  // managed by startWrite/endWrite around each image.
#if USE_DMA
  dmaOK = tft.initDMA();
  if (!dmaOK) Serial.println("warning: SPI DMA init failed, using blocking pushImage");
#else
  dmaOK = false;
  Serial.println("DMA disabled at build time (USE_DMA 0), using blocking pushImage");
#endif

  buildLut();
  buildMaps();

  pinMode(BTN_SHUTTER, INPUT_PULLUP);

  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  sdReady = SD.begin(SD_CS, sdSPI, 20000000);
  if (sdReady) {
    while (SD.exists(shotPath(nextShot))) nextShot++;   // don't overwrite old shots
    Serial.printf("SD card ready, next shot #%u\n", nextShot);
  } else {
    Serial.println("no SD card found; shutter button disabled");
  }

#if THERMAL_WEB
  // Non-blocking: the station join proceeds while the sensor comes up below.
  webBegin(FLIP_X, FLIP_Y);
#endif

  // Seed the result buffer. Until both subpages have arrived once, half of it
  // is whatever CalculateTo has not written yet.
  for (int i = 0; i < SRC_W * SRC_H; i++) frame[i] = 25.0f;

  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawString("starting MLX90640...", 10, 10, 2);

  // Give the sensor time to finish its own power-on reset. Datasheet start-up
  // is around 80 ms, and on a warm reset the two devices do not boot together:
  // the ESP32 restarts while the MLX90640 has been powered for hours.
  while (millis() < 250) delay(10);

  // Init conservatively at 400 kHz: the EEPROM dump is an 832-word read and
  // the worst moment to discover the bus is marginal.
  bool up = false;
  for (int attempt = 1; attempt <= 5 && !up; attempt++) {
    startBus(400000);
    up = sensorBegin();
    if (!up) {
      Serial.printf("begin attempt %d/5 failed\n", attempt);
      char msg[32];
      snprintf(msg, sizeof(msg), "retry %d/5...", attempt);
      tft.setTextColor(TFT_YELLOW, TFT_BLACK);
      tft.setTextPadding(200);
      tft.drawString(msg, 10, 34, 2);
      tft.setTextPadding(0);
      delay(120);
    } else if (attempt > 1) {
      Serial.printf("sensor came up on attempt %d\n", attempt);
    }
  }

  if (!up) {
    fatal("sensor not found at 0x33");
    while (true) delay(1000);
  }

  // Only now go fast. If reads start failing, loop() falls back.
  Wire.setClock(1000000);

  Serial.printf("serial : %04X %04X %04X\n",
                serialNumber[0], serialNumber[1], serialNumber[2]);
  Serial.printf("mode   : %s, dma %s, sd %s\n",
                SUBPAGE_RENDER ? "per subpage" : "per frame",
                dmaOK ? "on" : "off", sdReady ? "ready" : "absent");
  Serial.printf("heap   : %u bytes free\n", ESP.getFreeHeap());

  tft.fillScreen(TFT_BLACK);
  drawScaleBar();
}

// ------------------------------------------------------------------- loop ---
void loop() {
  static uint32_t lastDraw = 0, lastText = 0;
  static float    fps = 0;
  static uint8_t  failures = 0;
  static bool     slowedBus = false;

#if THERMAL_WEB
  webPoll();
#endif

  const int sub = MLX90640_GetFrameData(MLX_ADDR, mlxFrame);
  if (sub < 0) {
    Serial.println("frame read failed");
    if (!slowedBus && ++failures >= 5) {
      slowedBus = true;
      failures  = 0;
      startBus(400000);
      Serial.println("I2C fell back to 400 kHz; fit stronger pull-ups (2.2k) for 1 MHz");
    } else {
      // A read that died part-way can leave the sensor holding SDA. Free it
      // before trying again, otherwise every subsequent read fails too.
      startBus(slowedBus ? 400000 : 1000000);
    }
    delay(20);
    return;
  }
  failures = 0;
  seenSubpages |= (1 << (sub & 1));

  static bool shutterWasDown = false;
  static uint32_t pressStart = 0;
  const bool shutterDown = (digitalRead(BTN_SHUTTER) == LOW);
  if (shutterDown && !shutterWasDown) {
    pressStart = millis();
  } else if (shutterDown && !bursting && (millis() - pressStart >= 500)) {
    bursting   = true;
    burstUntil = millis() + 2000;
    burstShots = 0;
    setStatus("recording 2s...");
  } else if (!shutterDown && shutterWasDown) {
    if (!bursting && (millis() - pressStart < 500)) {
      saveScreenshot();
    }
  }
  shutterWasDown = shutterDown;

  // CalculateTo writes only this subpage's pixels and leaves the others as they
  // were, so `frame` accumulates into a complete image.
  const float ta = MLX90640_GetTa(mlxFrame, &params) - TA_SHIFT;
  MLX90640_CalculateTo(mlxFrame, &params, EMISSIVITY, ta, frame);
  MLX90640_BadPixelsCorrection(params.brokenPixels, frame, 1, &params);
  MLX90640_BadPixelsCorrection(params.outlierPixels, frame, 1, &params);

  if (seenSubpages != 0x03) return;          // still half-blank, do not draw
#if !SUBPAGE_RENDER
  if ((sub & 1) == 0) return;                // wait for the pair to complete
#endif

  if (!haveSmoothed) {
    memcpy(smoothed, frame, sizeof(smoothed));   // seed instead of ramping from 25C
    haveSmoothed = true;
  } else {
#if SUBPAGE_RENDER
    const uint8_t curSub = sub & 1;
    for (int i = 0; i < SRC_W * SRC_H; i++) {
      if ((((i >> 5) ^ i) & 1) == curSub) {
        smoothed[i] += FILTER_ALPHA * (frame[i] - smoothed[i]);
      }
    }
#else
    for (int i = 0; i < SRC_W * SRC_H; i++) {
      smoothed[i] += FILTER_ALPHA * (frame[i] - smoothed[i]);
    }
#endif
  }

  applySpatialGaussian(smoothed, blurred);
  applySharpen(blurred, spatial);

  const uint32_t now = millis();
  if (lastDraw) {
    const float dt = (now - lastDraw) / 1000.0f;
    if (dt > 0) fps = fps * 0.8f + (1.0f / dt) * 0.2f;
  }
  lastDraw = now;

  memcpy(rangeBuf, spatial, sizeof(rangeBuf));
  constexpr int N     = SRC_W * SRC_H;
  constexpr int loIdx = (int)(PCT_LO * (N - 1));
  constexpr int hiIdx = (int)(PCT_HI * (N - 1));

  std::nth_element(rangeBuf, rangeBuf + loIdx, rangeBuf + N);
  float lo = rangeBuf[loIdx];
  std::nth_element(rangeBuf + loIdx + 1, rangeBuf + hiIdx, rangeBuf + N);
  float hi = rangeBuf[hiIdx];

  if (isnan(lo) || isnan(hi)) {
    lo = rangeLo;
    hi = rangeHi;
  }

  if (hi - lo < SPAN_MIN) {
    const float mid = 0.5f * (lo + hi);
    lo = mid - SPAN_MIN * 0.5f;
    hi = mid + SPAN_MIN * 0.5f;
  }
  if (!haveRange) {
    rangeLo = lo; rangeHi = hi; haveRange = true;
  } else {
    rangeLo += SMOOTH * (lo - rangeLo);
    rangeHi += SMOOTH * (hi - rangeHi);
  }

  const float centre = 0.25f * (spatial[11 * SRC_W + 15] + spatial[11 * SRC_W + 16] +
                                spatial[12 * SRC_W + 15] + spatial[12 * SRC_W + 16]);

  drawImage(rangeLo, rangeHi);
  drawCentreMark();

#if THERMAL_WEB
  webPublish(spatial, rangeLo, rangeHi, ta, centre, fps);
#endif

  if (bursting) {
    saveScreenshot();
    burstShots++;
    if (millis() >= burstUntil) {
      bursting = false;
      char msg[40];
      snprintf(msg, sizeof(msg), "burst: %u frames", burstShots);
      setStatus(msg);
    }
  }

  // Self-clearing: drawImage() repaints this corner every frame, so once
  // statusUntil passes there is nothing left to erase.
  if (millis() < statusUntil) {
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.setTextPadding(IMG_W - 8);
    tft.drawString(statusMsg, 4, 4, 2);
    tft.setTextPadding(0);
  }

  // Text costs several milliseconds in padded fills and glyph writes. At 4 Hz
  // it is still readable and stops it competing with the image for budget.
  if (now - lastText >= 250) {
    lastText = now;
    drawPanel(rangeLo, rangeHi, ta);
    drawFooter(centre, fps);
  }
}
