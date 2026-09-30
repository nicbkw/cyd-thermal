// Live web view for the thermal camera. Only built in the `thermalweb` env.
#pragma once

#include <stdint.h>

// Start WiFi (non-blocking), mDNS and the HTTP/WebSocket server.
void webBegin(bool flipX, bool flipY);

// Call every loop(): advances the WiFi state machine (station join, fallback
// to access point) and reaps dead WebSocket clients.
void webPoll();

// Send one processed 32x24 field to every connected browser. Cheap no-op when
// nobody is connected.
void webPublish(const float *field, float lo, float hi, float ta,
                float centre, float fps);

// Where to point a browser, for the on-screen footer. Empty until the network
// is up.
const char *webAddress();
