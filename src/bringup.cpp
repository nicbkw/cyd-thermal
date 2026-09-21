// ESP32-2432S028R (CYD) bring-up and touch calibration.
//
// Proves out serial, backlight, display and resistive touch, and gives you the
// raw XPT2046 numbers needed to calibrate the panel.
//
// Press each of the four red corner dots in turn. The raw reading is shown live
// in the header and echoed to serial. Put the extremes into the RAW_* constants
// below and reflash.

#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>

// Touch controller sits on the other SPI bus from the display.
#define XPT2046_IRQ  36
#define XPT2046_MOSI 32
#define XPT2046_MISO 39
#define XPT2046_CLK  25
#define XPT2046_CS   33

// On-board extras.
#define LED_RED   4
#define LED_GREEN 16
#define LED_BLUE  17
#define LDR_PIN   34

TFT_eSPI tft = TFT_eSPI();
SPIClass touchSPI = SPIClass(VSPI);
XPT2046_Touchscreen touchscreen(XPT2046_CS, XPT2046_IRQ);

// Per-panel raw ranges. Replace with your own measured corner values.
// Calibrated 2026-09-11 against this panel from four-corner presses.
// Least-error linear fit; residual is about 3 px, which is the panel's own
// skew rather than a fitting error. See project doc for the raw measurements.
static const uint16_t RAW_X_MIN =  230, RAW_X_MAX = 3789;
static const uint16_t RAW_Y_MIN =  171, RAW_Y_MAX = 3768;

static const int16_t ARM       = 14;   // crosshair arm length
static const int16_t HEADER_H  = 58;
static const int16_t FOOTER_H  = 20;

static const char IDLE_MSG[] = "press the four red dots";

static int16_t lastX = -1, lastY = -1;   // -1 means no crosshair drawn
static uint32_t lastDraw = 0;
static char statusLine[40] = {0};
static int  ldrValue = 0;

static void setRgb(bool r, bool g, bool b) {
  // Common anode: LOW turns a channel on.
  digitalWrite(LED_RED,   r ? LOW : HIGH);
  digitalWrite(LED_GREEN, g ? LOW : HIGH);
  digitalWrite(LED_BLUE,  b ? LOW : HIGH);
}

static void drawBorder() {
  tft.drawRect(0, 0, tft.width(), tft.height(), TFT_DARKGREY);
}

// Opaque text write with padding, so it overwrites the previous value without a
// fillRect first. A fillRect here would flicker at the touch refresh rate.
static void writeStatus() {
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setTextPadding(tft.width() - 16);
  tft.drawString(statusLine, 8, 36, 2);
  tft.setTextPadding(0);
}

static void writeLdr() {
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  tft.setTextPadding(100);
  char buf[20];
  snprintf(buf, sizeof(buf), "ldr %d", ldrValue);
  tft.drawString(buf, 8, tft.height() - FOOTER_H + 2, 2);
  tft.setTextPadding(0);
}

static void repaintHeader() {
  tft.fillRect(1, 1, tft.width() - 2, HEADER_H - 1, TFT_BLACK);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.drawString("CYD bring-up", 8, 6, 4);
  tft.fillCircle(6, 6, 3, TFT_RED);
  tft.fillCircle(tft.width() - 7, 6, 3, TFT_RED);
  writeStatus();
  drawBorder();
}

static void repaintFooter() {
  tft.fillRect(1, tft.height() - FOOTER_H, tft.width() - 2, FOOTER_H - 1, TFT_BLACK);
  tft.fillCircle(6, tft.height() - 7, 3, TFT_RED);
  tft.fillCircle(tft.width() - 7, tft.height() - 7, 3, TFT_RED);
  writeLdr();
  drawBorder();
}

static bool hitsHeader(int16_t cy) { return (cy - ARM - 2) < HEADER_H; }
static bool hitsFooter(int16_t cy) { return (cy + ARM + 2) > (tft.height() - FOOTER_H); }

static void eraseCrosshair() {
  if (lastX < 0) return;

  const int16_t s = ARM * 2 + 3;
  tft.fillRect(lastX - ARM - 1, lastY - ARM - 1, s, s, TFT_BLACK);

  // Repair anything the erase square chewed into.
  if (hitsHeader(lastY)) repaintHeader();
  if (hitsFooter(lastY)) repaintFooter();
  drawBorder();

  lastX = lastY = -1;
}

static void drawCrosshair(int16_t x, int16_t y) {
  tft.drawFastHLine(x - ARM, y, ARM * 2 + 1, TFT_CYAN);
  tft.drawFastVLine(x, y - ARM, ARM * 2 + 1, TFT_CYAN);
  tft.fillCircle(x, y, 3, TFT_YELLOW);
  lastX = x;
  lastY = y;
}

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println("ESP32-2432S028R bring-up");
  Serial.printf("chip     : %s rev%d, %d core(s)\n",
                ESP.getChipModel(), ESP.getChipRevision(), ESP.getChipCores());
  Serial.printf("flash    : %u bytes\n", ESP.getFlashChipSize());
  Serial.printf("psram    : %u bytes\n", ESP.getPsramSize());
  Serial.printf("free heap: %u bytes\n", ESP.getFreeHeap());

  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  setRgb(false, false, false);

  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  tft.init();
  tft.setRotation(0);           // 0 = portrait, USB at the bottom
  tft.fillScreen(TFT_BLACK);

  ldrValue = analogRead(LDR_PIN);
  strncpy(statusLine, IDLE_MSG, sizeof(statusLine) - 1);
  repaintHeader();
  repaintFooter();

  touchSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  touchscreen.begin(touchSPI);
  touchscreen.setRotation(0);

  setRgb(false, true, false);
  Serial.println("ready");
}

void loop() {
  static uint32_t lastLdrRead = 0;
  static bool wasTouched = false;

  if (millis() - lastLdrRead > 1000) {
    lastLdrRead = millis();
    ldrValue = analogRead(LDR_PIN);
    if (!wasTouched) writeLdr();
  }

  bool touching = touchscreen.tirqTouched() && touchscreen.touched();

  if (touching) {
    // Throttle to ~30 Hz so redraws cannot outrun the panel.
    if (millis() - lastDraw >= 33) {
      lastDraw = millis();

      TS_Point p = touchscreen.getPoint();

      int16_t x = map(p.x, RAW_X_MIN, RAW_X_MAX, 0, tft.width() - 1);
      int16_t y = map(p.y, RAW_Y_MIN, RAW_Y_MAX, 0, tft.height() - 1);
      x = constrain(x, 0, tft.width() - 1);
      y = constrain(y, 0, tft.height() - 1);

      Serial.printf("touch raw(%4d,%4d) z=%4d -> screen(%3d,%3d)\n",
                    p.x, p.y, p.z, x, y);

      eraseCrosshair();

      snprintf(statusLine, sizeof(statusLine), "raw %d,%d  z%d", p.x, p.y, p.z);
      writeStatus();

      drawCrosshair(x, y);
      setRgb(false, false, true);
    }
    wasTouched = true;
  } else if (wasTouched) {
    // Released: clear the marker, back to the resting screen.
    eraseCrosshair();
    strncpy(statusLine, IDLE_MSG, sizeof(statusLine) - 1);
    writeStatus();
    setRgb(false, true, false);
    wasTouched = false;
  }
}
