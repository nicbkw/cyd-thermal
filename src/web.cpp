// Live web view for the thermal camera.
//
// Streams the processed 32x24 field (spatial[] in thermal.cpp: after the
// temporal, Gaussian and sharpening filters) over a WebSocket instead of
// mirroring screen pixels. Mirroring would mean reading the panel's GRAM back,
// which is 230 KB per frame at the 6 MHz read clock, roughly 300 ms of HSPI
// during which the display itself cannot be drawn. The field is 1.5 KB and
// never touches the display bus. The browser does the Catmull-Rom upscale and
// Inferno mapping itself, using the same maths as renderBand().
//
// Networking: station mode with credentials from include/wifi_secrets.h when
// that file exists. If it does not, or the join has not succeeded within
// STA_TIMEOUT_MS, the board brings up its own access point instead. The
// on-screen footer shows the address either way. mDNS answers as
// http://thermal.local on a normal network; phones joined to the AP often do
// not resolve mDNS, so use the IP there.
//
// Threading: the server runs in AsyncTCP's task, webPublish() runs in loop().
// AsyncWebSocket locks its client list and each client's queue, so calling
// binaryAll() from loop() is safe. The queue is capped at 4 (platformio.ini)
// and a full queue discards the new frame, so a slow client sees dropped
// frames rather than growing lag.

#include "web.h"
#include "web_page.h"

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>

#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#define HAVE_STA 1
#else
#define HAVE_STA 0
#endif

#ifndef WIFI_AP_PASS
#define WIFI_AP_PASS "cydthermal"
#endif

static const char    *HOSTNAME       = "thermal";
static const char    *AP_SSID        = "cyd-thermal";
static const uint32_t STA_TIMEOUT_MS = 15000;
static const uint8_t  MAX_CLIENTS    = 4;

static const uint16_t FIELD_W = 32, FIELD_H = 24;

// Wire format, little-endian, 32-byte header then FIELD_W*FIELD_H int16
// samples in hundredths of a degree, sensor order (flips are applied by the
// browser from `flags`, same as buildMaps() does on the device). INT16_MIN
// marks a NaN.
struct __attribute__((packed)) FrameHeader {
  uint32_t seq;
  uint16_t w, h;
  uint8_t  flags;              // bit 0 flip X, bit 1 flip Y
  uint8_t  reserved[3];
  float    lo, hi;             // smoothed colour-scale endpoints, degC
  float    ta;                 // reflected temperature ("amb" on screen)
  float    centre;             // crosshair readout
  float    fps;                // device render rate
};
static_assert(sizeof(FrameHeader) == 32, "header layout is part of the protocol");

static uint8_t packet[sizeof(FrameHeader) + FIELD_W * FIELD_H * sizeof(int16_t)];

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");

enum class NetState { StaJoining, StaUp, ApUp };
static NetState netState;
static uint32_t joinStart;
static uint8_t  flipFlags;
static uint32_t seq;
static char     address[24];

static void startAp() {
  if (WiFi.getMode() & WIFI_STA) WiFi.disconnect(true);   // abandon a failed join
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, WIFI_AP_PASS);
  netState = NetState::ApUp;
  snprintf(address, sizeof(address), "AP %s", WiFi.softAPIP().toString().c_str());
  Serial.printf("web: access point \"%s\", password \"%s\", http://%s/\n",
                AP_SSID, WIFI_AP_PASS, WiFi.softAPIP().toString().c_str());
}

static void onWsEvent(AsyncWebSocket *, AsyncWebSocketClient *client,
                      AwsEventType type, void *, uint8_t *, size_t) {
  if (type == WS_EVT_CONNECT) {
    Serial.printf("web: client %u connected from %s\n", client->id(),
                  client->remoteIP().toString().c_str());
  } else if (type == WS_EVT_DISCONNECT) {
    Serial.printf("web: client %u disconnected\n", client->id());
  }
}

void webBegin(bool flipX, bool flipY) {
  flipFlags = (flipX ? 1 : 0) | (flipY ? 2 : 0);

  WiFi.persistent(false);          // don't wear flash rewriting credentials
  WiFi.setHostname(HOSTNAME);

#if HAVE_STA
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);            // modem sleep adds 100 ms+ stalls to the stream
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  netState  = NetState::StaJoining;
  joinStart = millis();
  Serial.printf("web: joining \"%s\"\n", WIFI_SSID);
#else
  Serial.println("web: no include/wifi_secrets.h, starting access point");
  startAp();
#endif

  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *req) {
    req->send(200, "text/html", WEB_PAGE);
  });
  server.onNotFound([](AsyncWebServerRequest *req) {
    req->send(404, "text/plain", "not found");
  });
  server.begin();

  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
}

void webPoll() {
  static uint32_t lastCleanup = 0;
  const uint32_t now = millis();

  switch (netState) {
    case NetState::StaJoining:
      if (WiFi.status() == WL_CONNECTED) {
        netState = NetState::StaUp;
        Serial.printf("web: connected, http://%s/ or http://%s.local/\n",
                      WiFi.localIP().toString().c_str(), HOSTNAME);
      } else if (now - joinStart > STA_TIMEOUT_MS) {
        Serial.println("web: station join timed out, falling back to access point");
        startAp();
      }
      break;
    case NetState::StaUp:
      // Auto-reconnect handles drops; just keep the footer honest.
      if (WiFi.status() == WL_CONNECTED) {
        snprintf(address, sizeof(address), "%s", WiFi.localIP().toString().c_str());
      } else {
        snprintf(address, sizeof(address), "wifi lost");
      }
      break;
    case NetState::ApUp:
      break;
  }

  if (now - lastCleanup >= 1000) {
    lastCleanup = now;
    ws.cleanupClients(MAX_CLIENTS);
  }
}

void webPublish(const float *field, float lo, float hi, float ta,
                float centre, float fps) {
  if (ws.count() == 0) return;

  FrameHeader hdr = {};
  hdr.seq    = seq++;
  hdr.w      = FIELD_W;
  hdr.h      = FIELD_H;
  hdr.flags  = flipFlags;
  hdr.lo     = lo;
  hdr.hi     = hi;
  hdr.ta     = ta;
  hdr.centre = centre;
  hdr.fps    = fps;
  memcpy(packet, &hdr, sizeof(hdr));

  int16_t *out = (int16_t *)(packet + sizeof(hdr));
  for (int i = 0; i < FIELD_W * FIELD_H; i++) {
    const float c = field[i] * 100.0f;
    if (isnan(c))             out[i] = INT16_MIN;
    else if (c >= 32767.0f)   out[i] = 32767;
    else if (c <= -32767.0f)  out[i] = -32767;
    else                      out[i] = (int16_t)lrintf(c);
  }

  ws.binaryAll(packet, sizeof(packet));
}

const char *webAddress() {
  return address;
}
