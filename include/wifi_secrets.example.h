// Copy to include/wifi_secrets.h (gitignored) and fill in your network.
//
// Without wifi_secrets.h the `thermalweb` firmware skips station mode and
// comes up as its own access point straight away. With it, it joins your
// network and falls back to the access point only if the join fails.
#pragma once

#define WIFI_SSID "your-network"
#define WIFI_PASS "your-password"

// Optional. The access point's password (WPA2, 8 to 63 characters). Defaults
// to "cydthermal" if left out.
// #define WIFI_AP_PASS "cydthermal"
