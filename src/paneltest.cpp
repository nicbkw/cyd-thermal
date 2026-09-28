// Panel colour diagnostic for the CYD.
//
// 1. Identifies the controller by raw register reads over MISO (ILI9341 answers
//    0xD3 with 00 93 41; ST7789 answers 0x04 with 85 85 52).
// 2. Writes pure R/G/B/W and reads them back from GRAM, which proves the SPI
//    link and controller memory independently of what the glass shows.
// 3. Draws labelled colour bars and per-channel ramps so the glass can be
//    compared against what was written.
//
// Findings on this unit: the glass needs INVON (TFT_INVERSION_ON), and GRAM
// reads only frame correctly at <= ~6 MHz; at 20 MHz every read came back one
// byte late, which drops red from any read-back (screenshots included).

#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>

TFT_eSPI tft;

static void rawRead(uint8_t cmd, uint8_t *out, int n) {
  SPIClass &spi = tft.getSPIinstance();
  spi.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(TFT_CS, LOW);
  digitalWrite(TFT_DC, LOW);
  spi.transfer(cmd);
  digitalWrite(TFT_DC, HIGH);
  for (int i = 0; i < n; i++) out[i] = spi.transfer(0x00);
  digitalWrite(TFT_CS, HIGH);
  spi.endTransaction();
}

static void dumpReg(const char *name, uint8_t cmd, int n) {
  uint8_t b[6] = {0};
  rawRead(cmd, b, n);
  Serial.printf("  %-8s (0x%02X):", name, cmd);
  for (int i = 0; i < n; i++) Serial.printf(" %02X", b[i]);
  // Multi-byte reads on these controllers start with one dummy clock, so the
  // real bytes are the raw stream shifted left by one bit.
  uint32_t v = 0;
  for (int i = 0; i < 4 && i < n; i++) v = (v << 8) | b[i];
  Serial.printf("   <<1: %08lX\n", (unsigned long)(v << 1));
}

static void identify() {
  Serial.println("\n== Controller registers (raw bytes) ==");
  dumpReg("RDDID", 0x04, 4);
  dumpReg("RDDST", 0x09, 5);
  dumpReg("RDDPM", 0x0A, 2);
  dumpReg("MADCTL", 0x0B, 2);
  dumpReg("COLMOD", 0x0C, 2);
  dumpReg("ID4", 0xD3, 4);
  Serial.println("  ILI9341 => ID4 ends 00 93 41.  ST7789 => RDDID<<1 starts 8585 52.");
}

struct Swatch { const char *name; uint16_t c; };
static const Swatch SW[] = {
  {"RED", 0xF800}, {"GREEN", 0x07E0}, {"BLUE", 0x001F}, {"WHITE", 0xFFFF},
};

static void rawPixel(const char *name) {
  // Pixel (10,10), 1x1 window, then RAMRD. Dump the raw stream so the number
  // of leading dummy bytes is visible directly.
  tft.writecommand(0x2A); tft.writedata(0); tft.writedata(10); tft.writedata(0); tft.writedata(10);
  tft.writecommand(0x2B); tft.writedata(0); tft.writedata(10); tft.writedata(0); tft.writedata(10);
  uint8_t b[6];
  rawRead(0x2E, b, 6);
  Serial.printf("  %-5s RAMRD raw: %02X %02X %02X %02X %02X %02X\n", name, b[0], b[1], b[2], b[3], b[4], b[5]);
}

static void readbackTest() {
  Serial.println("\n== GRAM write/read-back (TFT_eSPI, MSB-first) ==");
  for (auto &s : SW) {
    tft.fillRect(0, 0, 20, 20, s.c);
    uint16_t got = tft.readPixel(10, 10);
    Serial.printf("  %-5s wrote %04X read %04X  %s\n", s.name, s.c, got,
                  got == s.c ? "OK" : "MISMATCH");
    rawPixel(s.name);
    uint16_t rr[4];
    tft.readRect(8, 8, 2, 2, rr);
    Serial.printf("        readRect (bswapped back) %04X\n", __builtin_bswap16(rr[0]));
  }
}

static void drawScreen(const char *mode) {
  tft.fillScreen(TFT_BLACK);
  const int bw = 80, top = 28, bh = 120;
  for (int i = 0; i < 4; i++) {
    tft.fillRect(i * bw, top, bw, bh, SW[i].c);
    tft.setTextColor(i == 3 ? TFT_BLACK : TFT_WHITE, SW[i].c);
    tft.drawCentreString(SW[i].name, i * bw + bw / 2, top + bh / 2 - 8, 2);
  }
  // Pure-channel ramps, 0..max left to right: red, green, blue.
  for (int x = 0; x < 320; x++) {
    uint16_t r = (x * 32 / 320) << 11, g = (x * 64 / 320) << 5, b = x * 32 / 320;
    tft.drawFastVLine(x, 156, 26, r);
    tft.drawFastVLine(x, 184, 26, g);
    tft.drawFastVLine(x, 212, 26, b);
  }
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString(mode, 4, 4, 4);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  tft.init();
  tft.setRotation(1);
  identify();
  readbackTest();
  drawScreen("PANEL TEST");
  Serial.println("\n== On screen: bars RED GREEN BLUE WHITE; ramps top-bottom R G B ==");
}

void loop() {}
