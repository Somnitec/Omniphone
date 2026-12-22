#pragma once
// ─────────────────────────────────────────────────────────────────────────────
// Template for secrets.h — copy this file to `secrets.h` (which is git-ignored)
// and fill in your real values:
//
//     cp secrets.example.h secrets.h     # then edit secrets.h
//
// config.h includes secrets.h automatically if present; if it's absent (e.g. a
// fresh clone) the placeholder defaults in config.h are used and WiFi simply
// won't connect (sensing + USB Teleplot still work). Never commit secrets.h.
// ─────────────────────────────────────────────────────────────────────────────
#define WIFI_SSID      "Music"
#define WIFI_PASSWORD  "Amsterdam750"
// Optional extra networks — the device joins whichever known AP is strongest.
 #define WIFI_SSID2      "Nothing"
 #define WIFI_PASSWORD2  "kleineletters"
#define TELEPLOT_HOST  "memo-laptop.local"              // IP of the machine running Teleplot, e.g. "192.168.1.20"

// OTA upload password (recommended on a shared network). Must match the shell env
// var OMNIPHONE_OTA_PASSWORD that the `…-ota` upload passes as --auth. "" = no auth.
#define OTA_PASSWORD   "omniphone-ota"

// Optional overrides (otherwise config.h defaults apply):
// #define OTA_HOSTNAME  "omniphone-esp32"
// #define TELEPLOT_PORT 47269
