#pragma once
// =====================================================================
//  Sky-Radar – feste Voreinstellungen.
//  WLAN, Standort und OpenSky-Zugang werden NICHT hier eingetragen,
//  sondern beim ersten Start ueber den Hotspot "Sky-Radar-Setup".
// =====================================================================

// Abfrageintervall OpenSky in Sekunden. Mit API-Client: 4000 Credits/Tag,
// 30 s = 2880/Tag. Anonym: 400 Credits/Tag -> 240 s.
#define OPENSKY_POLL_S       30
#define OPENSKY_POLL_ANON_S  240

// Reichweiten (km), umschaltbar mit -/+
#define DEFAULT_RANGE_IDX 2
static const int RANGES_KM[] = {10, 25, 50, 100, 200};

// Celestrak-Gruppen: "stations" = ISS, Tiangong usw., "visual" = ca. 150 hellste
#define TLE_GROUPS    "stations,visual"
#define MAX_SATS      220
#define TLE_REFRESH_H 12
#define ISS_NORAD     25544
#define ISS_MIN_EL    10.0

#define TZ_INFO  "CET-1CEST,M3.5.0,M10.5.0/3"   // Europa/Berlin

// Pixeltakt. Bei Bildwackeln waehrend WLAN-Abfragen auf 8000000 senken.
#define PCLK_HZ  12000000

#define SETUP_AP_NAME "Sky-Radar-Setup"
