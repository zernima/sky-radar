// =====================================================================
//  Sky-Radar – Flugzeug- & Satelliten-Radar fuer Guition ESP32-4848S040
//  Flugzeuge: OpenSky Network (OAuth2-Client oder anonym)
//  Satelliten: TLE von Celestrak, Bahnberechnung lokal mit SGP4
//  Bedienung: Kopfzeile antippen = Modus wechseln, Ziel antippen = Details,
//             -/+ unten = Reichweite (Flugzeugmodus)
// =====================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <Preferences.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <time.h>
#include <new>
#include <Arduino_GFX_Library.h>
#include <U8g2lib.h>   // nur fuer die Schriftarten
#include <ArduinoJson.h>
#include <Sgp4.h>
#include "esp_heap_caps.h"
#include "config.h"

// ------------------------------------------------------------------ Display
// Pinbelegung des 4848S040 (ST7701 per SW-SPI initialisiert, Bild ueber RGB-Bus)
#define PIN_BL 38
Arduino_DataBus *bus = new Arduino_SWSPI(GFX_NOT_DEFINED /*DC*/, 39 /*CS*/,
                                         48 /*SCK*/, 47 /*MOSI*/, GFX_NOT_DEFINED /*MISO*/);
Arduino_ESP32RGBPanel *rgbpanel = new Arduino_ESP32RGBPanel(
    18 /*DE*/, 17 /*VSYNC*/, 16 /*HSYNC*/, 21 /*PCLK*/,
    11, 12, 13, 14, 0,        /*R0..R4*/
    8, 20, 3, 46, 9, 10,      /*G0..G5*/
    4, 5, 6, 7, 15,           /*B0..B4*/
    1, 10, 8, 50,             /*hsync pol, front porch, pulse, back porch*/
    1, 10, 8, 20,             /*vsync pol, front porch, pulse, back porch*/
    0 /*pclk_active_neg*/, PCLK_HZ, false /*useBigEndian*/,
    0 /*de_idle_high*/, 0 /*pclk_idle_high*/,
    480 * 10 /*bounce_buffer_size_px: Puffer im internen RAM gegen Bildwackeln*/);
Arduino_RGB_Display *panel = new Arduino_RGB_Display(
    480, 480, rgbpanel, 0 /*rotation*/, true /*auto_flush*/,
    bus, GFX_NOT_DEFINED /*RST*/, st7701_type9_init_operations, sizeof(st7701_type9_init_operations));
// Zeichnen in einen PSRAM-Puffer, dann komplett ausgeben -> kein Flackern
Arduino_Canvas *gfx = new Arduino_Canvas(480, 480, panel);

static const int CX = 240, CY = 246, R = 182;

static inline uint16_t col(int r, int g, int b) {
  r = constrain(r, 0, 255); g = constrain(g, 0, 255); b = constrain(b, 0, 255);
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}
static inline uint16_t colf(int r, int g, int b, float f) { return col(r * f, g * f, b * f); }
static inline void polar(float bearingDeg, float rad, int &x, int &y) {
  float a = bearingDeg * DEG_TO_RAD;
  x = CX + lroundf(rad * sinf(a));
  y = CY - lroundf(rad * cosf(a));
}

// ------------------------------------------------------------------ Touch (GT911)
static uint8_t gtAddr = 0x5D;
static bool gtWrite(uint16_t reg, uint8_t v) {
  Wire.beginTransmission(gtAddr);
  Wire.write(reg >> 8); Wire.write(reg & 0xFF); Wire.write(v);
  return Wire.endTransmission() == 0;
}
static bool gtRead(uint16_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(gtAddr);
  Wire.write(reg >> 8); Wire.write(reg & 0xFF);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(gtAddr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}
static bool touchBegin() {
  Wire.begin(19 /*SDA*/, 45 /*SCL*/, 400000);
  for (uint8_t a : {0x5D, 0x14}) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { gtAddr = a; return true; }
  }
  return false;
}
// liefert true, solange ein Finger aufliegt
static bool touchGet(int &x, int &y) {
  uint8_t st;
  if (!gtRead(0x814E, &st, 1) || !(st & 0x80)) return false;
  bool ok = false;
  if ((st & 0x0F) > 0) {
    uint8_t b[5];
    if (gtRead(0x814F, b, 5)) { x = b[1] | (b[2] << 8); y = b[3] | (b[4] << 8); ok = true; }
  }
  gtWrite(0x814E, 0);
  return ok;
}

// ------------------------------------------------------------------ Gemeinsame Daten
struct Aircraft {
  char icao[7];
  char callsign[9];
  char country[22];
  float eKm, nKm;     // Position relativ zum Standort (Ost/Nord) zum Zeitpunkt tPos
  float altM;         // <0 = unbekannt
  float velMs;        // <0 = unbekannt
  float trackDeg;     // <0 = unbekannt
  float vrate;
  bool onGround;
  uint32_t tPos;
};
struct SatView {
  char name[25];
  uint32_t norad;
  float az, el, distKm;
  bool station;
};
struct PathPt { float az, el; };

#define MAX_AC 200
#define MAX_PATH 40

static SemaphoreHandle_t mtx;
// vom Netz-Task geschrieben (nur unter mtx)
static Aircraft acNet[MAX_AC];   static int acNetN = 0;
static SatView satNet[MAX_SATS]; static int satNetN = 0;
static PathPt pathNet[MAX_PATH]; static int pathNetN = 0; static uint32_t pathNetNorad = 0;
static uint32_t acFetchedAt = 0;          // Unixzeit der letzten erfolgreichen Abfrage
static uint32_t tleLoadedAt = 0;
// naechster ISS-Ueberflug (>= ISS_MIN_EL) und naechster SICHTBARER Ueberflug (dunkel + ISS beleuchtet)
struct IssPass { time_t start, end; float maxEl, startAz; bool visible; };
static IssPass issNext = {}, issVisNext = {};
static bool issKnown = false;
static char statusAir[60] = "warte auf WLAN...";
static char statusSat[60] = "warte auf Uhrzeit...";
// Wuensche der Oberflaeche an den Netz-Task
static volatile int rangeIdx = DEFAULT_RANGE_IDX;
static volatile bool rangeChanged = false;
static volatile uint32_t wantPathNorad = 0;

static void setStatus(char *dst, const char *fmt, ...) {
  char tmp[60];
  va_list ap; va_start(ap, fmt); vsnprintf(tmp, sizeof tmp, fmt, ap); va_end(ap);
  xSemaphoreTake(mtx, portMAX_DELAY);
  strlcpy(dst, tmp, 60);
  xSemaphoreGive(mtx);
}

// ------------------------------------------------------------------ Einstellungen (Flash)
struct Settings {
  String ssid, pass, osId, osSecret;
  double lat = 0, lon = 0;
  int altM = 0;
};
static Settings cfg;
#define HOME_LAT   (cfg.lat)
#define HOME_LON   (cfg.lon)
#define HOME_ALT_M (cfg.altM)

static void loadSettings() {
  Preferences p;
  p.begin("radar", true);
  cfg.ssid = p.getString("ssid", "");
  cfg.pass = p.getString("pass", "");
  cfg.osId = p.getString("osid", "");
  cfg.osSecret = p.getString("ossec", "");
  cfg.lat = p.getDouble("lat", 0);
  cfg.lon = p.getDouble("lon", 0);
  cfg.altM = p.getInt("alt", 0);
  p.end();
}
static bool settingsComplete() { return cfg.ssid.length() && (cfg.lat != 0 || cfg.lon != 0); }

static const float KM_PER_DEG_LAT = 110.57f;
static float kmPerDegLon() { return 111.32f * cosf(HOME_LAT * DEG_TO_RAD); }
static bool timeValid() { return time(nullptr) > 1700000000; }

// ------------------------------------------------------------------ ArduinoJson im PSRAM
struct SpiRamAllocator : ArduinoJson::Allocator {
  void *allocate(size_t n) override { return heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
  void deallocate(void *p) override { heap_caps_free(p); }
  void *reallocate(void *p, size_t n) override { return heap_caps_realloc(p, n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
};
static SpiRamAllocator psAlloc;

// ================================================================== OpenSky
static String osToken;
static String osLastErr;      // letzte Fehlermeldung des OpenSky-Logins (unter mtx)
static bool osLoginFailed = false;
static uint32_t osTokenExpMs = 0;
static bool osHasClient() { return cfg.osId.length() > 0 && cfg.osSecret.length() > 0; }

static String urlEnc(const char *s) {
  static const char *hex = "0123456789ABCDEF";
  String o;
  for (; *s; s++) {
    char c = *s;
    if (isalnum((unsigned char)c) || c == '-' || c == '_' || c == '.' || c == '~') o += c;
    else { o += '%'; o += hex[(c >> 4) & 15]; o += hex[c & 15]; }
  }
  return o;
}

static bool fetchToken() {
  WiFiClientSecure cli; cli.setInsecure();
  HTTPClient http;
  http.setTimeout(15000);
  if (!http.begin(cli, "https://auth.opensky-network.org/auth/realms/opensky-network/protocol/openid-connect/token"))
    return false;
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");
  String body = "grant_type=client_credentials&client_id=" + urlEnc(cfg.osId.c_str()) +
                "&client_secret=" + urlEnc(cfg.osSecret.c_str());
  int code = http.POST(body);
  if (code != 200) {
    String resp = code > 0 ? http.getString() : String();
    http.end();
    // Keycloak liefert {"error":"invalid_client","error_description":"..."}
    String err, desc;
    JsonDocument ed(&psAlloc);
    if (!deserializeJson(ed, resp)) { err = ed["error"] | ""; desc = ed["error_description"] | ""; }
    if (!err.length()) err = resp.substring(0, 60);
    setStatus(statusAir, "OpenSky-Login %d: %s", code, err.c_str());
    xSemaphoreTake(mtx, portMAX_DELAY);
    osLastErr = "HTTP " + String(code) + " " + err + (desc.length() ? " - " + desc : String()) +
                " | gesendete client_id: \"" + cfg.osId + "\" (" + String(cfg.osId.length()) +
                " Zeichen), secret: " + String(cfg.osSecret.length()) + " Zeichen";
    xSemaphoreGive(mtx);
    return false;
  }
  xSemaphoreTake(mtx, portMAX_DELAY);
  osLastErr = "";
  xSemaphoreGive(mtx);
  JsonDocument d(&psAlloc);
  DeserializationError e = deserializeJson(d, http.getString());
  http.end();
  if (e) return false;
  osToken = d["access_token"] | "";
  uint32_t exp = d["expires_in"] | 1800;
  osTokenExpMs = millis() + (exp > 120 ? exp - 60 : exp) * 1000UL;
  return osToken.length() > 0;
}

// Rueckgabe: 0 = ok, sonst Wartezeit in Sekunden bis zum naechsten Versuch
static uint32_t pollOpenSky() {
  if (osHasClient() && (osToken.isEmpty() || (int32_t)(millis() - osTokenExpMs) > 0)) {
    osLoginFailed = !fetchToken();   // bei Fehler: anonym weitermachen
  }
  int rk = RANGES_KM[rangeIdx];
  float dLat = rk / KM_PER_DEG_LAT * 1.05f;
  float dLon = rk / kmPerDegLon() * 1.05f;
  char url[220];
  snprintf(url, sizeof url,
           "https://opensky-network.org/api/states/all?lamin=%.4f&lomin=%.4f&lamax=%.4f&lomax=%.4f",
           HOME_LAT - dLat, HOME_LON - dLon, HOME_LAT + dLat, HOME_LON + dLon);

  WiFiClientSecure cli; cli.setInsecure();
  HTTPClient http;
  http.useHTTP10(true);          // kein chunked encoding -> direktes Stream-Parsen
  http.setTimeout(15000);
  if (!http.begin(cli, url)) return 60;
  if (osToken.length()) http.addHeader("Authorization", "Bearer " + osToken);
  int code = http.GET();
  if (code == 401) { http.end(); osToken = ""; setStatus(statusAir, "OpenSky: nicht autorisiert"); return 60; }
  if (code == 429) { http.end(); setStatus(statusAir, "OpenSky: Tageslimit erreicht"); return 900; }
  if (code != 200) { http.end(); setStatus(statusAir, "OpenSky Fehler %d", code); return 60; }

  JsonDocument doc(&psAlloc);
  DeserializationError err = deserializeJson(doc, http.getStream());
  http.end();
  if (err) { setStatus(statusAir, "OpenSky JSON: %s", err.c_str()); return 60; }

  static Aircraft tmp[MAX_AC];
  int n = 0;
  uint32_t tRef = doc["time"] | (uint32_t)time(nullptr);
  float kLon = kmPerDegLon();
  JsonArray states = doc["states"].as<JsonArray>();   // null, wenn keine Flugzeuge
  for (JsonVariant v : states) {
    if (n >= MAX_AC) break;
    JsonArray s = v.as<JsonArray>();
    if (s.size() < 14) continue;
    if (s[5].isNull() || s[6].isNull()) continue;
    Aircraft &a = tmp[n];
    strlcpy(a.icao, s[0] | "", sizeof a.icao);
    strlcpy(a.callsign, s[1] | "", sizeof a.callsign);
    for (int i = strlen(a.callsign) - 1; i >= 0 && a.callsign[i] == ' '; i--) a.callsign[i] = 0;
    if (!a.callsign[0]) { strlcpy(a.callsign, a.icao, sizeof a.callsign); for (char *p = a.callsign; *p; p++) *p = toupper(*p); }
    strlcpy(a.country, s[2] | "", sizeof a.country);
    a.eKm = (s[5].as<float>() - HOME_LON) * kLon;
    a.nKm = (s[6].as<float>() - HOME_LAT) * KM_PER_DEG_LAT;
    a.altM = !s[7].isNull() ? s[7].as<float>() : (!s[13].isNull() ? s[13].as<float>() : -1);
    a.onGround = s[8] | false;
    a.velMs = s[9].isNull() ? -1 : s[9].as<float>();
    a.trackDeg = s[10].isNull() ? -1 : s[10].as<float>();
    a.vrate = s[11].isNull() ? 0 : s[11].as<float>();
    a.tPos = s[3].isNull() ? tRef : s[3].as<uint32_t>();
    n++;
  }
  xSemaphoreTake(mtx, portMAX_DELAY);
  memcpy(acNet, tmp, n * sizeof(Aircraft));
  acNetN = n;
  acFetchedAt = tRef;
  if (osLoginFailed) strlcpy(statusAir, "OpenSky-Zugang abgelehnt - laeuft anonym", sizeof statusAir);
  else statusAir[0] = 0;
  xSemaphoreGive(mtx);
  return 0;
}

// ================================================================== Typ & Strecke (adsbdb.com)
struct AcInfo {
  char icao[7];
  char type[6];       // ICAO-Typcode, z.B. A20N
  char model[30];     // z.B. Airbus A320 271N
  char reg[10];       // Kennzeichen
  char fromC[5], toC[5];      // IATA-Code
  char fromN[22], toN[22];    // Stadt
  uint8_t state;      // 1 = gefunden, 2 = unbekannt
  uint32_t usedMs;
};
#define MAX_INFO 160
static AcInfo *infoCache = nullptr;   // PSRAM, nur unter mtx
static char wantInfoIcao[7] = "";     // ausgewaehltes Flugzeug (Vorrang)

// UTF-8 -> ASCII (die Displayschrift kann keine Umlaute)
static void fold(const char *in, char *out, size_t n) {
  size_t o = 0;
  const unsigned char *p = (const unsigned char *)in;
  while (*p && o + 3 < n) {
    if (*p < 0x80) { out[o++] = *p++; continue; }
    if (*p == 0xC3 && p[1]) {
      const char *r = nullptr;
      switch (p[1]) {
        case 0xA4: r = "ae"; break; case 0xB6: r = "oe"; break; case 0xBC: r = "ue"; break;
        case 0x84: r = "Ae"; break; case 0x96: r = "Oe"; break; case 0x9C: r = "Ue"; break;
        case 0x9F: r = "ss"; break;
        case 0xA0: case 0xA1: case 0xA2: case 0xA3: case 0xA5: r = "a"; break;
        case 0xA7: r = "c"; break;
        case 0xA8: case 0xA9: case 0xAA: case 0xAB: r = "e"; break;
        case 0xAC: case 0xAD: case 0xAE: case 0xAF: r = "i"; break;
        case 0xB1: r = "n"; break;
        case 0xB2: case 0xB3: case 0xB4: case 0xB5: case 0xB8: r = "o"; break;
        case 0xB9: case 0xBA: case 0xBB: r = "u"; break;
        case 0x89: r = "E"; break;
      }
      if (r) for (; *r && o + 1 < n; r++) out[o++] = *r;
      p += 2;
      continue;
    }
    p++;                                           // andere Zeichen ueberspringen
    while ((*p & 0xC0) == 0x80) p++;
  }
  out[o] = 0;
}

static AcInfo *findInfo(const char *icao) {        // nur unter mtx aufrufen
  if (!infoCache) return nullptr;
  for (int i = 0; i < MAX_INFO; i++) if (infoCache[i].state && strcmp(infoCache[i].icao, icao) == 0) return &infoCache[i];
  return nullptr;
}

static uint32_t infoBackoffUntil = 0;

static void fetchInfo(const char *icao, const char *callsign) {
  char upIcao[7]; strlcpy(upIcao, icao, sizeof upIcao);
  for (char *q = upIcao; *q; q++) *q = toupper(*q);
  bool realCs = callsign[0] && strcmp(callsign, upIcao) != 0;
  char url[140];
  snprintf(url, sizeof url, "https://api.adsbdb.com/v0/aircraft/%s%s%s", icao,
           realCs ? "?callsign=" : "", realCs ? callsign : "");
  WiFiClientSecure cli; cli.setInsecure();
  HTTPClient http;
  http.useHTTP10(true);
  http.setTimeout(10000);
  if (!http.begin(cli, url)) return;
  http.setUserAgent("sky-radar/1.0 (ESP32)");
  int code = http.GET();
  if (code == 429 || code < 0) { http.end(); infoBackoffUntil = millis() + 60000; return; }
  AcInfo inf;
  memset(&inf, 0, sizeof inf);
  strlcpy(inf.icao, icao, sizeof inf.icao);
  inf.state = 2;
  if (code == 200) {
    JsonDocument d(&psAlloc);
    if (!deserializeJson(d, http.getStream())) {
      JsonObject a = d["response"]["aircraft"];
      if (!a.isNull()) {
        strlcpy(inf.type, a["icao_type"] | "", sizeof inf.type);
        String m = String(a["manufacturer"] | "") + " " + String(a["type"] | "");
        m.trim();
        fold(m.c_str(), inf.model, sizeof inf.model);
        strlcpy(inf.reg, a["registration"] | "", sizeof inf.reg);
        inf.state = 1;
      }
      JsonObject r = d["response"]["flightroute"];
      if (!r.isNull()) {
        const char *fc = r["origin"]["iata_code"] | "";
        if (!fc[0]) fc = r["origin"]["icao_code"] | "";
        const char *tc = r["destination"]["iata_code"] | "";
        if (!tc[0]) tc = r["destination"]["icao_code"] | "";
        strlcpy(inf.fromC, fc, sizeof inf.fromC);
        strlcpy(inf.toC, tc, sizeof inf.toC);
        fold(r["origin"]["municipality"] | "", inf.fromN, sizeof inf.fromN);
        fold(r["destination"]["municipality"] | "", inf.toN, sizeof inf.toN);
        inf.state = 1;
      }
    }
  }
  http.end();
  inf.usedMs = millis();
  xSemaphoreTake(mtx, portMAX_DELAY);
  AcInfo *slot = findInfo(icao);
  if (!slot) {                                     // freien oder aeltesten Platz nehmen
    slot = &infoCache[0];
    for (int i = 0; i < MAX_INFO; i++) {
      if (!infoCache[i].state) { slot = &infoCache[i]; break; }
      if (infoCache[i].usedMs < slot->usedMs) slot = &infoCache[i];
    }
  }
  *slot = inf;
  xSemaphoreGive(mtx);
}

// naechstes Flugzeug ohne Typ-/Streckendaten holen (ausgewaehltes zuerst)
static void infoStep() {
  char icao[7] = "", cs[9] = "";
  xSemaphoreTake(mtx, portMAX_DELAY);
  if (wantInfoIcao[0] && !findInfo(wantInfoIcao)) {
    for (int i = 0; i < acNetN; i++)
      if (strcmp(acNet[i].icao, wantInfoIcao) == 0) { strlcpy(icao, acNet[i].icao, 7); strlcpy(cs, acNet[i].callsign, 9); break; }
  }
  if (!icao[0]) {
    for (int i = 0; i < acNetN; i++) {
      AcInfo *f = findInfo(acNet[i].icao);
      if (f) { f->usedMs = millis(); continue; }
      strlcpy(icao, acNet[i].icao, 7); strlcpy(cs, acNet[i].callsign, 9);
      break;
    }
  }
  xSemaphoreGive(mtx);
  if (icao[0]) fetchInfo(icao, cs);
}

// ================================================================== Satelliten
struct SatSlot { Sgp4 *sgp; char name[25]; uint32_t norad; bool station; };
static SatSlot slots[MAX_SATS];
static int slotN = 0;

static void addSat(const String &l0, const String &l1, const String &l2, bool station) {
  uint32_t norad = l1.substring(2, 7).toInt();
  for (int i = 0; i < slotN; i++) if (slots[i].norad == norad) return;   // doppelt
  if (slotN >= MAX_SATS) return;
  SatSlot &s = slots[slotN];
  if (!s.sgp) {   // einmalig im PSRAM anlegen, danach wiederverwenden
    void *mem = heap_caps_malloc(sizeof(Sgp4), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!mem) return;
    s.sgp = new (mem) Sgp4();
  }
  char n[25], a[130], b[130];
  strlcpy(n, l0.length() ? l0.c_str() : "?", sizeof n);
  strlcpy(a, l1.c_str(), sizeof a);
  strlcpy(b, l2.c_str(), sizeof b);
  s.sgp->site(HOME_LAT, HOME_LON, HOME_ALT_M);
  if (!s.sgp->init(n, a, b)) return;
  s.sgp->site(HOME_LAT, HOME_LON, HOME_ALT_M);
  strlcpy(s.name, n, sizeof s.name);
  s.norad = norad;
  s.station = station;
  slotN++;
}

static int parseTle(const String &txt, bool station) {
  int before = slotN, pos = 0, len = txt.length();
  String l0, l1;
  while (pos < len) {
    int e = txt.indexOf('\n', pos);
    if (e < 0) e = len;
    String line = txt.substring(pos, e);
    line.trim();
    pos = e + 1;
    if (!line.length()) continue;
    if (line.length() >= 69 && line[0] == '1' && line[1] == ' ') l1 = line;
    else if (line.length() >= 69 && line[0] == '2' && line[1] == ' ') {
      if (l1.length()) addSat(l0, l1, line, station);
      l1 = "";
    } else l0 = line;
  }
  return slotN - before;
}

static bool loadTle() {
  setStatus(statusSat, "lade Bahndaten...");
  slotN = 0;
  String groups = TLE_GROUPS;
  int start = 0;
  while (start < (int)groups.length()) {
    int c = groups.indexOf(',', start);
    if (c < 0) c = groups.length();
    String g = groups.substring(start, c); g.trim();
    start = c + 1;
    if (!g.length()) continue;
    WiFiClientSecure cli; cli.setInsecure();
    HTTPClient http;
    http.useHTTP10(true);
    http.setTimeout(20000);
    String url = "https://celestrak.org/NORAD/elements/gp.php?GROUP=" + g + "&FORMAT=tle";
    if (!http.begin(cli, url)) continue;
    int code = http.GET();
    if (code == 200) {
      String body = http.getString();
      int n = parseTle(body, g == "stations");
      Serial.printf("TLE %s: %d Satelliten\n", g.c_str(), n);
    } else {
      Serial.printf("TLE %s: HTTP %d\n", g.c_str(), code);
    }
    http.end();
  }
  if (slotN == 0) { setStatus(statusSat, "Bahndaten-Download fehlgeschlagen"); return false; }
  xSemaphoreTake(mtx, portMAX_DELAY);
  tleLoadedAt = time(nullptr);
  statusSat[0] = 0;
  xSemaphoreGive(mtx);
  issKnown = false;
  return true;
}

static void computeSats() {
  static SatView tmp[MAX_SATS];
  int n = 0;
  unsigned long now = (unsigned long)time(nullptr);
  for (int i = 0; i < slotN; i++) {
    Sgp4 *s = slots[i].sgp;
    s->findsat(now);
    if (s->satEl < 0) continue;
    SatView &v = tmp[n++];
    strlcpy(v.name, slots[i].name, sizeof v.name);
    v.norad = slots[i].norad;
    v.az = s->satAz; v.el = s->satEl; v.distKm = s->satDist;
    v.station = slots[i].station;
  }
  xSemaphoreTake(mtx, portMAX_DELAY);
  memcpy(satNet, tmp, n * sizeof(SatView));
  satNetN = n;
  xSemaphoreGive(mtx);
}

static SatSlot *findSlot(uint32_t norad) {
  for (int i = 0; i < slotN; i++) if (slots[i].norad == norad) return &slots[i];
  return nullptr;
}

// Bahn des ausgewaehlten Satelliten: 1 min zurueck bis 15 min voraus
static void computePath(uint32_t norad) {
  PathPt tmp[MAX_PATH];
  int n = 0;
  SatSlot *s = findSlot(norad);
  if (s) {
    time_t now = time(nullptr);
    for (int k = -2; k <= 30 && n < MAX_PATH; k++) {
      s->sgp->findsat((unsigned long)(now + k * 30));
      tmp[n++] = {(float)s->sgp->satAz, (float)s->sgp->satEl};
    }
  }
  xSemaphoreTake(mtx, portMAX_DELAY);
  memcpy(pathNet, tmp, n * sizeof(PathPt));
  pathNetN = n;
  pathNetNorad = norad;
  xSemaphoreGive(mtx);
}

// ---- Sonnenstand und Erdschatten (genau genug fuer Sichtbarkeit)
static void geoVec(double latDeg, double lonDeg, double r, double v[3]) {
  double la = latDeg * DEG_TO_RAD, lo = lonDeg * DEG_TO_RAD;
  v[0] = r * cos(la) * cos(lo); v[1] = r * cos(la) * sin(lo); v[2] = r * sin(la);
}
static void sunVec(time_t t, double s[3]) {          // Einheitsvektor zur Sonne, erdfest
  double n = t / 86400.0 + 2440587.5 - 2451545.0;
  double L = fmod(280.460 + 0.9856474 * n, 360.0);
  double g = fmod(357.528 + 0.9856003 * n, 360.0) * DEG_TO_RAD;
  double lam = (L + 1.915 * sin(g) + 0.020 * sin(2 * g)) * DEG_TO_RAD;
  double eps = (23.439 - 0.0000004 * n) * DEG_TO_RAD;
  double ra = atan2(cos(eps) * sin(lam), cos(lam));
  double dec = asin(sin(eps) * sin(lam));
  double gmst = fmod(280.46061837 + 360.98564736629 * n, 360.0) * DEG_TO_RAD;
  double lon = ra - gmst;
  s[0] = cos(dec) * cos(lon); s[1] = cos(dec) * sin(lon); s[2] = sin(dec);
}
static double sunAltDeg(time_t t) {
  double s[3], o[3];
  sunVec(t, s); geoVec(HOME_LAT, HOME_LON, 1.0, o);
  return asin(s[0] * o[0] + s[1] * o[1] + s[2] * o[2]) * RAD_TO_DEG;
}
static bool satSunlit(Sgp4 *sg, time_t t) {
  const double RE = 6371.0;
  double s[3], r[3];
  sunVec(t, s); geoVec(sg->satLat, sg->satLon, RE + sg->satAlt, r);
  double p = r[0] * s[0] + r[1] * s[1] + r[2] * s[2];
  if (p > 0) return true;                            // Tagseite
  double d2 = r[0] * r[0] + r[1] * r[1] + r[2] * r[2] - p * p;
  return d2 > RE * RE;                               // ausserhalb des Schattenzylinders
}

// Naechste ISS-Ueberfluege suchen (1-min-Raster, bis 48 h voraus)
static void computeIssPass() {
  SatSlot *s = findSlot(ISS_NORAD);
  IssPass any = {}, vis = {};
  bool haveA = false, haveV = false;
  if (s) {
    time_t now = time(nullptr);
    bool in = false, v = false; time_t st = 0; float mx = -90, az0 = 0;
    for (time_t t = now - 900; t < now + 48 * 3600 && !haveV; t += 60) {
      s->sgp->findsat((unsigned long)t);
      float el = s->sgp->satEl;
      if (el >= 0) {
        if (!in) { in = true; st = t; mx = -90; az0 = s->sgp->satAz; v = false; }
        if (el > mx) mx = el;
        if (!v && el >= ISS_MIN_EL && sunAltDeg(t) < -6.0 && satSunlit(s->sgp, t)) v = true;
      } else if (in) {
        in = false;
        if (t < now || mx < ISS_MIN_EL) continue;      // vorbei oder zu flach
        IssPass p = {st, t, mx, az0, v};
        if (!haveA) { any = p; haveA = true; }
        if (v) { vis = p; haveV = true; }
      }
    }
  }
  xSemaphoreTake(mtx, portMAX_DELAY);
  issKnown = true;
  issNext = any;
  issVisNext = vis;
  xSemaphoreGive(mtx);
}

// ================================================================== Regenradar (DWD ueber Bright Sky)
#include "mbedtls/base64.h"
#include "miniz.h"          // zlib-Entpacker aus dem ESP32-ROM

#define RAIN_MAX_FRAMES 25
#define RAIN_MAX_SIDE   250
#define RAIN_MAX_PX     (RAIN_MAX_SIDE * RAIN_MAX_SIDE)
#define RAIN_B64_MAX    (RAIN_MAX_PX * 2 + 1024)
#define RAIN_REQ_DIST_M 115000          // Radius des Ausschnitts (ergibt ca. 231 x 231 km)

struct RainMeta {
  int w, h, n, nowIdx;
  float x0, y0;                        // eigener Standort im Gitter (Pixel)
  time_t t[RAIN_MAX_FRAMES];
  time_t loadedAt;
  uint8_t nowClass;                    // Regenstaerke hier jetzt (0 = trocken)
  int startsInMin, endsInMin;          // -1 = nicht innerhalb der Vorhersage
};
static RainMeta rainMeta = {};                       // unter mtx
static uint8_t *rainBuf[2] = {nullptr, nullptr};     // Staerkeklassen, n*w*h, PSRAM
static int rainFront = 0;                            // unter mtx
static uint8_t *rainTmp16 = nullptr, *rainB64 = nullptr;
static char statusRain[60] = "lade Regenradar...";

// Klasse aus 0,01 mm / 5 min  (Schwellen ~0.1 / 0.5 / 1 / 2 / 5 / 10 / 20 / 50 mm/h)
static uint8_t rainClass(uint16_t v) {
  if (v < 1) return 0;
  if (v < 4) return 1;
  if (v < 8) return 2;
  if (v < 17) return 3;
  if (v < 42) return 4;
  if (v < 83) return 5;
  if (v < 167) return 6;
  if (v < 417) return 7;
  return 8;
}

static time_t parseIsoUtc(const char *s) {
  int Y, M, D, h, m, sec = 0;
  if (sscanf(s, "%d-%d-%dT%d:%d:%d", &Y, &M, &D, &h, &m, &sec) < 5) return 0;
  Y -= M <= 2;
  long era = (Y >= 0 ? Y : Y - 399) / 400;
  unsigned yoe = (unsigned)(Y - era * 400);
  unsigned doy = (153 * (M + (M > 2 ? -3 : 9)) + 2) / 5 + D - 1;
  unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  long days = era * 146097 + (long)doe - 719468;
  return (time_t)days * 86400 + h * 3600 + m * 60 + sec;
}

static uint8_t rainAt(const uint8_t *g, const RainMeta &m, int cx, int cy, int rad) {
  uint8_t best = 0;
  for (int y = cy - rad; y <= cy + rad; y++)
    for (int x = cx - rad; x <= cx + rad; x++)
      if (x >= 0 && y >= 0 && x < m.w && y < m.h && g[y * m.w + x] > best) best = g[y * m.w + x];
  return best;
}

static bool fetchRain() {
  if (!rainBuf[0] || !rainBuf[1] || !rainTmp16 || !rainB64) { setStatus(statusRain, "Regenradar: zu wenig Speicher"); return false; }
  char url[200];
  snprintf(url, sizeof url, "https://api.brightsky.dev/radar?lat=%.4f&lon=%.4f&distance=%d&format=compressed",
           HOME_LAT, HOME_LON, RAIN_REQ_DIST_M);
  WiFiClientSecure cli; cli.setInsecure();
  HTTPClient http;
  http.useHTTP10(true);
  http.setTimeout(20000);
  if (!http.begin(cli, url)) return false;
  http.setUserAgent("sky-radar/1.0 (ESP32)");
  int code = http.GET();
  if (code != 200) { http.end(); setStatus(statusRain, "Regenradar: Fehler %d", code); return false; }

  // Antwort komplett in den PSRAM laden (robuster als direkt aus dem Stream zu parsen)
  const size_t CAP = 1536 * 1024;
  char *body = (char *)heap_caps_malloc(CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!body) { http.end(); setStatus(statusRain, "Regenradar: zu wenig Speicher"); return false; }
  WiFiClient *st = http.getStreamPtr();
  int len = http.getSize();                          // -1, wenn unbekannt
  size_t got = 0;
  uint32_t last = millis();
  while (got < CAP - 1) {
    int a = st->available();
    if (a > 0) {
      int r = st->read((uint8_t *)body + got, min((size_t)a, CAP - 1 - got));
      if (r > 0) { got += r; last = millis(); }
      if (len > 0 && got >= (size_t)len) break;
    } else {
      if (!st->connected()) break;
      if (millis() - last > 20000) break;            // 20 s ohne Daten -> abbrechen
      vTaskDelay(pdMS_TO_TICKS(5));
    }
  }
  body[got] = 0;
  http.end();
  if (len > 0 && got < (size_t)len) {
    heap_caps_free(body);
    setStatus(statusRain, "Regenradar: Download abgebrochen (%u/%d B)", (unsigned)got, len);
    return false;
  }

  JsonDocument filter;
  filter["radar"][0]["timestamp"] = true;
  filter["radar"][0]["precipitation_5"] = true;
  filter["latlon_position"] = true;
  filter["bbox"] = true;
  JsonDocument doc(&psAlloc);
  DeserializationError e = deserializeJson(doc, (const char *)body, got, DeserializationOption::Filter(filter));  // const = Texte werden kopiert
  heap_caps_free(body);
  if (e) { setStatus(statusRain, "Regenradar: %s (%u B)", e.c_str(), (unsigned)got); return false; }

  int back;
  xSemaphoreTake(mtx, portMAX_DELAY); back = 1 - rainFront; xSemaphoreGive(mtx);
  uint8_t *dst = rainBuf[back];

  RainMeta m = {};
  m.x0 = doc["latlon_position"]["x"] | -1.0f;
  m.y0 = doc["latlon_position"]["y"] | -1.0f;
  int w = 0, h = 0;
  JsonArray bb = doc["bbox"];
  if (!bb.isNull() && bb.size() == 4) {
    w = (int)bb[3] - (int)bb[1] + 1;
    h = (int)bb[2] - (int)bb[0] + 1;
  }
  int byteOrder = -1;                                  // 0 = little endian, 1 = big endian
  for (JsonObject f : doc["radar"].as<JsonArray>()) {
    if (m.n >= RAIN_MAX_FRAMES) break;
    const char *b64 = f["precipitation_5"] | "";
    size_t olen = 0;
    if (mbedtls_base64_decode(rainB64, RAIN_B64_MAX, &olen, (const unsigned char *)b64, strlen(b64)) != 0) continue;
    size_t outLen = tinfl_decompress_mem_to_mem(rainTmp16, RAIN_MAX_PX * 2, rainB64, olen, TINFL_FLAG_PARSE_ZLIB_HEADER);
    if (outLen == TINFL_DECOMPRESS_MEM_TO_MEM_FAILED || outLen < 4) continue;
    int px = outLen / 2;
    if (w <= 0 || h <= 0 || w * h != px) {             // ohne bbox: quadratisch annehmen
      int sq = (int)lroundf(sqrtf((float)px));
      if (sq * sq != px) continue;
      w = h = sq;
    }
    if (px > RAIN_MAX_PX) continue;
    if (byteOrder < 0) {                               // Byte-Reihenfolge an den Werten erkennen
      long bigLE = 0, bigBE = 0;
      for (int i = 0; i < px; i += 7) {
        uint16_t le = rainTmp16[2 * i] | (rainTmp16[2 * i + 1] << 8);
        uint16_t be = (rainTmp16[2 * i] << 8) | rainTmp16[2 * i + 1];
        if (le > 5000) bigLE++;
        if (be > 5000) bigBE++;
      }
      byteOrder = bigBE < bigLE ? 1 : 0;
    }
    uint8_t *out = dst + (size_t)m.n * px;
    for (int i = 0; i < px; i++) {
      uint16_t v = byteOrder ? (uint16_t)((rainTmp16[2 * i] << 8) | rainTmp16[2 * i + 1])
                             : (uint16_t)(rainTmp16[2 * i] | (rainTmp16[2 * i + 1] << 8));
      out[i] = rainClass(v);
    }
    m.t[m.n] = parseIsoUtc(f["timestamp"] | "");
    m.n++;
  }
  if (!m.n) { setStatus(statusRain, "Regenradar: keine Daten"); return false; }
  m.w = w; m.h = h;
  if (m.x0 < 0 || m.y0 < 0) { m.x0 = w / 2.0f; m.y0 = h / 2.0f; }
  time_t now = time(nullptr);
  m.nowIdx = 0;
  for (int i = 0; i < m.n; i++) if (m.t[i] && m.t[i] <= now) m.nowIdx = i;
  m.loadedAt = now;
  // Regen am eigenen Standort (3 km Umkreis)
  int hx = (int)m.x0, hy = (int)m.y0;
  m.nowClass = rainAt(dst + (size_t)m.nowIdx * w * h, m, hx, hy, 3);
  m.startsInMin = -1; m.endsInMin = -1;
  for (int i = m.nowIdx + 1; i < m.n; i++) {
    uint8_t c = rainAt(dst + (size_t)i * w * h, m, hx, hy, 3);
    int mins = (int)((m.t[i] - now) / 60);
    if (!m.nowClass && c && m.startsInMin < 0) { m.startsInMin = mins < 0 ? 0 : mins; break; }
    if (m.nowClass && !c && m.endsInMin < 0) { m.endsInMin = mins < 0 ? 0 : mins; break; }
  }
  xSemaphoreTake(mtx, portMAX_DELAY);
  rainFront = back;
  rainMeta = m;
  statusRain[0] = 0;
  xSemaphoreGive(mtx);
  return true;
}

// ================================================================== Blitze (Blitzortung.org ueber MQTT)
#include <PubSubClient.h>

#define MAX_STRIKES 400
struct Strike { float eKm, nKm; uint32_t t; };
static Strike strikes[MAX_STRIKES];                 // Ringpuffer, unter mtx
static int strikeHead = 0, strikeCount = 0;
static volatile bool blitzConnected = false;

static void geohash(double lat, double lon, int prec, char *out) {
  static const char *b32 = "0123456789bcdefghjkmnpqrstuvwxyz";
  double la[2] = {-90, 90}, lo[2] = {-180, 180};
  bool even = true; int bit = 0, ch = 0, i = 0;
  while (i < prec) {
    if (even) { double mid = (lo[0] + lo[1]) / 2; if (lon > mid) { ch |= 1 << (4 - bit); lo[0] = mid; } else lo[1] = mid; }
    else      { double mid = (la[0] + la[1]) / 2; if (lat > mid) { ch |= 1 << (4 - bit); la[0] = mid; } else la[1] = mid; }
    even = !even;
    if (bit < 4) bit++;
    else { out[i++] = b32[ch]; bit = 0; ch = 0; }
  }
  out[i] = 0;
}

static void onStrike(char *topic, byte *payload, unsigned int len) {
  JsonDocument d;
  if (deserializeJson(d, payload, len)) return;
  float lat = d["lat"] | 999.0f, lon = d["lon"] | 999.0f;
  if (lat > 900 || lon > 900) return;
  float e = (lon - HOME_LON) * kmPerDegLon(), n = (lat - HOME_LAT) * KM_PER_DEG_LAT;
  if (e * e + n * n > 220.0f * 220.0f) return;
  uint32_t t = timeValid() ? (uint32_t)time(nullptr) : 0;
  xSemaphoreTake(mtx, portMAX_DELAY);
  strikes[strikeHead] = {e, n, t};
  strikeHead = (strikeHead + 1) % MAX_STRIKES;
  if (strikeCount < MAX_STRIKES) strikeCount++;
  xSemaphoreGive(mtx);
}

static void mqttTask(void *) {
  WiFiClient net;
  PubSubClient mq(net);
  mq.setServer("blitzortung.ha.sed.pl", 1883);
  mq.setBufferSize(4096);
  mq.setKeepAlive(60);
  mq.setSocketTimeout(10);
  mq.setCallback(onStrike);
  // Geohash-Zellen (ca. 156 km) um den Standort und die Nachbarzellen abonnieren
  char topics[9][40]; int nt = 0;
  for (int dy = -1; dy <= 1; dy++)
    for (int dx = -1; dx <= 1; dx++) {
      char gh[4]; geohash(HOME_LAT + dy * 1.3, HOME_LON + dx * 1.3, 3, gh);
      char tp[40]; snprintf(tp, sizeof tp, "blitzortung/1.1/%c/%c/%c/#", gh[0], gh[1], gh[2]);
      bool dup = false;
      for (int i = 0; i < nt; i++) if (!strcmp(topics[i], tp)) dup = true;
      if (!dup) strlcpy(topics[nt++], tp, 40);
    }
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) { blitzConnected = false; vTaskDelay(pdMS_TO_TICKS(2000)); continue; }
    if (!mq.connected()) {
      blitzConnected = false;
      char id[32]; snprintf(id, sizeof id, "sky-radar-%08lx", (unsigned long)(ESP.getEfuseMac() & 0xffffffff));
      if (mq.connect(id)) {
        for (int i = 0; i < nt; i++) mq.subscribe(topics[i], 0);
        blitzConnected = true;
      } else {
        vTaskDelay(pdMS_TO_TICKS(30000));
        continue;
      }
    }
    mq.loop();
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ================================================================== Netz-Task (Kern 0)
static void netTask(void *) {
  uint32_t nextPollMs = 0, nextTleMs = 0, lastSatMs = 0, lastPathMs = 0;
  uint32_t lastRangePollMs = 0;
  uint32_t pathFor = 0;
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      setStatus(statusAir, "kein WLAN");
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    uint32_t ms = millis();

    // --- Flugzeuge
    bool rangeReq = rangeChanged && (ms - lastRangePollMs > 5000);
    if (rangeReq || (int32_t)(ms - nextPollMs) >= 0) {
      if (rangeReq) { rangeChanged = false; lastRangePollMs = ms; }
      uint32_t wait = pollOpenSky();
      uint32_t interval = (osHasClient() && !osLoginFailed) ? OPENSKY_POLL_S : OPENSKY_POLL_ANON_S;
      nextPollMs = millis() + 1000UL * (wait ? wait : interval);
    }

    // --- Regenradar alle 5 Minuten
    static uint32_t nextRainMs = 0;
    if (timeValid() && (int32_t)(millis() - nextRainMs) >= 0) {
      bool ok = fetchRain();
      nextRainMs = millis() + (ok ? 300000UL : 120000UL);
    }

    // --- Typ & Strecke, hoechstens alle 1,5 s eine Abfrage
    static uint32_t lastInfoMs = 0;
    if (infoCache && millis() - lastInfoMs > 1500 && (int32_t)(millis() - infoBackoffUntil) >= 0) {
      lastInfoMs = millis();
      infoStep();
    }

    // --- Satelliten (brauchen gueltige Uhrzeit)
    if (timeValid()) {
      if ((int32_t)(millis() - nextTleMs) >= 0) {
        bool ok = loadTle();
        nextTleMs = millis() + (ok ? TLE_REFRESH_H * 3600000UL : 30 * 60000UL);
      }
      if (slotN > 0) {
        if (millis() - lastSatMs > 3000) { computeSats(); lastSatMs = millis(); }
        uint32_t want = wantPathNorad;
        if (want != pathFor || (want && millis() - lastPathMs > 30000)) {
          computePath(want); pathFor = want; lastPathMs = millis();
        }
        static uint32_t lastIssMs = 0;
        time_t tn = time(nullptr);
        if (!issKnown || (issNext.end && tn > issNext.end) || (issVisNext.end && tn > issVisNext.end) ||
            millis() - lastIssMs > 3600000UL) {
          computeIssPass();
          lastIssMs = millis();
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ================================================================== Oberflaeche (Kern 1)
enum Mode { MODE_AIR, MODE_SAT, MODE_RAIN };
static Mode nextMode(Mode m) { return m == MODE_AIR ? MODE_SAT : (m == MODE_SAT ? MODE_RAIN : MODE_AIR); }
static uint32_t lastTouchMs = 0;
// Wetter-Ansicht (nur Oberflaeche)
static uint8_t *rainFrameS = nullptr;                 // aktuell gezeigtes Radarbild
static RainMeta rainMetaS = {};
static int rainShowIdx = 0;
static bool rainPlay = true;
static uint32_t rainStepMs = 0;
static int rainRangeIdx = 1;
static const int RAIN_RANGES[] = {25, 50, 100};
static Strike strikeS[MAX_STRIKES]; static int strikeSN = 0;
static bool blitzConnS = false;
static Mode mode = MODE_AIR;
static char selIcao[7] = "";
static uint32_t selNorad = 0;

// Momentaufnahmen fuer das Zeichnen
static Aircraft acS[MAX_AC]; static int acSN = 0; static uint32_t acSAt = 0;
static AcInfo acInfoS[MAX_AC];   // Typ/Strecke passend zu acS (state 0 = noch unbekannt)
static SatView satS[MAX_SATS]; static int satSN = 0;
static PathPt pathS[MAX_PATH]; static int pathSN = 0; static uint32_t pathSNorad = 0;
static IssPass issNextS = {}, issVisS = {}; static bool issKnownS = false;
static uint32_t tleAtS = 0;
static char stAirS[60], stSatS[60];
// Bildschirmpositionen fuer Touch-Treffer
static int16_t hitX[MAX_SATS > MAX_AC ? MAX_SATS : MAX_AC], hitY[MAX_SATS > MAX_AC ? MAX_SATS : MAX_AC];
static int hitN = 0;

static void snapshot() {
  xSemaphoreTake(mtx, portMAX_DELAY);
  memcpy(acS, acNet, acNetN * sizeof(Aircraft)); acSN = acNetN; acSAt = acFetchedAt;
  for (int i = 0; i < acSN; i++) {
    AcInfo *f = findInfo(acS[i].icao);
    if (f) acInfoS[i] = *f; else acInfoS[i].state = 0;
  }
  memcpy(satS, satNet, satNetN * sizeof(SatView)); satSN = satNetN;
  memcpy(pathS, pathNet, pathNetN * sizeof(PathPt)); pathSN = pathNetN; pathSNorad = pathNetNorad;
  issNextS = issNext; issVisS = issVisNext; issKnownS = issKnown;
  strikeSN = 0;
  for (int i = 0; i < strikeCount; i++) strikeS[strikeSN++] = strikes[i];
  blitzConnS = blitzConnected;
  tleAtS = tleLoadedAt;
  strlcpy(stAirS, statusAir, sizeof stAirS);
  strlcpy(stSatS, statusSat, sizeof stSatS);
  xSemaphoreGive(mtx);
}

// ------------------------------------------------------------------ Stil: Farben & Schriften
static uint16_t C_BG, C_DISC_AIR, C_DISC_SAT, C_CARD, C_BORDER, C_RING, C_RING_DIM,
    C_GREEN, C_CYAN, C_BLUE, C_ORANGE, C_YELLOW, C_TXT, C_DIM, C_BTN, C_BTN_OFF, C_RING_SAT, C_RING_SAT_DIM;

static void initColors() {
  C_BG = col(12, 19, 25);
  C_DISC_AIR = col(9, 25, 24);
  C_DISC_SAT = col(9, 18, 32);
  C_CARD = col(21, 33, 43);
  C_BORDER = col(40, 64, 78);
  C_RING = col(46, 190, 130);
  C_RING_DIM = col(28, 95, 72);
  C_RING_SAT = col(60, 150, 230);
  C_RING_SAT_DIM = col(32, 70, 115);
  C_GREEN = col(80, 240, 140);
  C_CYAN = col(95, 225, 205);
  C_BLUE = col(50, 175, 255);
  C_ORANGE = col(255, 145, 95);
  C_YELLOW = col(255, 205, 60);
  C_TXT = col(226, 236, 240);
  C_DIM = col(128, 150, 160);
  C_BTN = col(28, 150, 235);
  C_BTN_OFF = col(34, 52, 66);
}

#define F_TITLE u8g2_font_helvB18_tf
#define F_BIG   u8g2_font_helvB14_tf
#define F_MED   u8g2_font_helvB10_tf
#define F_TXT   u8g2_font_helvR10_tf
#define F_SMALL u8g2_font_helvR08_tf

enum Align { AL_L, AL_C, AL_R };

static int textW(const uint8_t *f, const char *s) {
  gfx->setFont(f);
  int16_t x1, y1; uint16_t w, h;
  gfx->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  return w;
}
// y = Grundlinie der Schrift
static void txt(int x, int y, const uint8_t *f, uint16_t c, const char *s, Align a = AL_L) {
  if (a != AL_L) { int w = textW(f, s); x -= (a == AL_C ? w / 2 : w); }
  gfx->setFont(f);
  gfx->setTextSize(1);
  gfx->setTextColor(c);
  gfx->setCursor(x, y);
  gfx->print(s);
}
// Text auf maximale Breite kuerzen
static void txtFit(int x, int y, const uint8_t *f, uint16_t c, const char *s, int maxW) {
  char b[48]; strlcpy(b, s, sizeof b);
  while (strlen(b) > 1 && textW(f, b) > maxW) b[strlen(b) - 1] = 0;
  txt(x, y, f, c, b);
}

static void card(int x, int y, int w, int h) {
  gfx->fillRoundRect(x, y, w, h, 12, C_CARD);
  gfx->drawRoundRect(x, y, w, h, 12, C_BORDER);
}
static void button(int x, int y, int w, int h, const char *label, bool on) {
  gfx->fillRoundRect(x, y, w, h, 10, on ? C_BTN : C_BTN_OFF);
  txt(x + w / 2, y + h / 2 + 6, F_BIG, on ? col(255, 255, 255) : C_DIM, label, AL_C);
}

static bool showLabels = true;

// Layout
static const int TOP_H = 50;           // Kopfleiste
static const int BAR_Y = 438;          // Bedienleiste unten
static const int CARD_Y = 282;         // Infokarte (bei Auswahl)

static float sweepAngle() { return (millis() % 4000) * 360.0f / 4000.0f; }

static void drawSweepLines(float ang, int r, int g, int b) {
  const int N = 18;
  for (int i = N - 1; i >= 1; i--) {
    int x, y; polar(ang - i * 2.2f, R - 1, x, y);
    gfx->drawLine(CX, CY, x, y, colf(r, g, b, 0.55f * (1.0f - (float)i / N)));
  }
  int x, y; polar(ang, R - 1, x, y);
  gfx->drawLine(CX, CY, x, y, col(r, g, b));
}

static void drawScope(uint16_t disc, uint16_t ring, uint16_t ringDim, int rings) {
  gfx->fillCircle(CX, CY, R, disc);
  for (int k = 1; k < rings; k++) gfx->drawCircle(CX, CY, R * k / rings, ringDim);
  gfx->drawCircle(CX, CY, R, ring);
  gfx->drawCircle(CX, CY, R - 1, ring);
  for (int a = 0; a < 360; a += 10) {                       // Gradstriche am Rand
    int x0, y0, x1, y1;
    polar(a, R - (a % 30 == 0 ? 9 : 5), x0, y0);
    polar(a, R - 1, x1, y1);
    gfx->drawLine(x0, y0, x1, y1, a % 30 == 0 ? ring : ringDim);
  }
  const char *lbl[] = {"N", "O", "S", "W"};
  for (int i = 0; i < 4; i++) {
    int x, y; polar(i * 90, R - 20, x, y);
    txt(x, y + 5, F_MED, ring, lbl[i], AL_C);
  }
}

static const char *compass16(float az) {
  static const char *d[] = {"N", "NNO", "NO", "ONO", "O", "OSO", "SO", "SSO", "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW"};
  int i = (int)lroundf(fmodf(az + 360.0f, 360.0f) / 22.5f) % 16;
  return d[i];
}
// "heute 18:42", "morgen 05:10" oder "Fr 21:03"
static void dayTime(time_t t, char *out, size_t n) {
  static const char *wd[] = {"So", "Mo", "Di", "Mi", "Do", "Fr", "Sa"};
  time_t now = time(nullptr);
  struct tm a, b; localtime_r(&t, &a); localtime_r(&now, &b);
  int dd = (a.tm_year - b.tm_year) * 400 + (a.tm_yday - b.tm_yday);
  const char *d = dd == 0 ? "heute" : (dd == 1 ? "morgen" : wd[a.tm_wday]);
  snprintf(out, n, "%s %02d:%02d", d, a.tm_hour, a.tm_min);
}

static void drawTopBar(const char *sub, uint16_t subCol, const char *countTxt, uint16_t accent) {
  gfx->fillRect(0, 0, 480, TOP_H, C_BG);
  txt(14, 27, F_TITLE, accent, "Sky-Radar");
  txtFit(14, 43, F_SMALL, subCol, sub, 330);
  if (timeValid()) {
    time_t now = time(nullptr); struct tm lt; localtime_r(&now, &lt);
    char b[8]; snprintf(b, sizeof b, "%02d:%02d", lt.tm_hour, lt.tm_min);
    txt(466, 25, F_BIG, C_TXT, b, AL_R);
  }
  txt(466, 43, F_SMALL, accent, countTxt, AL_R);
  gfx->drawFastHLine(0, TOP_H, 480, C_BORDER);
}

static void drawBottomBar(const char *center, bool arrows) {
  gfx->fillRect(0, BAR_Y - 4, 480, 480 - BAR_Y + 4, C_BG);
  if (arrows) button(8, BAR_Y, 54, 36, "<", true);
  button(68, BAR_Y, 58, 36, "Aa", showLabels);
  txt(240, BAR_Y + 25, F_BIG, C_TXT, center, AL_C);
  {   // Modus-Taste zeigt den naechsten Modus
    const char *nm = mode == MODE_AIR ? "Sat" : (mode == MODE_SAT ? "Wetter" : "Flug");
    gfx->fillRoundRect(340, BAR_Y, 74, 36, 10, C_BTN_OFF);
    char b[16]; snprintf(b, sizeof b, "%s >", nm);
    txt(377, BAR_Y + 23, F_MED, C_TXT, b, AL_C);
  }
  if (arrows) button(420, BAR_Y, 54, 36, ">", true);
}

static void cardField(int x, int y, const char *label, const char *val, const uint8_t *f, uint16_t c, int maxW = 210) {
  txt(x, y, F_SMALL, C_DIM, label);
  txtFit(x, y + 18, f, c, val, maxW);
}

// ------------------------------------------------------------------ Flugzeuge
// Flugzeug-Silhouette: Punkte in Einheiten, Nase zeigt nach +y (vorn)
static void drawPlane(int cx, int cy, float headingDeg, float scale, uint16_t c) {
  float t = headingDeg * DEG_TO_RAD, ct = cosf(t), st = sinf(t);
  auto P = [&](float lx, float ly, int &sx, int &sy) {   // lokal -> Bildschirm
    lx *= scale; ly *= scale;
    sx = cx + lroundf(lx * ct + ly * st);
    sy = cy + lroundf(lx * st - ly * ct);
  };
  auto quad = [&](float ax, float ay, float bx, float by, float cx2, float cy2, float dx, float dy) {
    int x0, y0, x1, y1, x2, y2, x3, y3;
    P(ax, ay, x0, y0); P(bx, by, x1, y1); P(cx2, cy2, x2, y2); P(dx, dy, x3, y3);
    gfx->fillTriangle(x0, y0, x1, y1, x2, y2, c);
    gfx->fillTriangle(x0, y0, x2, y2, x3, y3, c);
  };
  // Rumpf
  quad(-1.4f, 6.0f, 1.4f, 6.0f, 1.1f, -7.0f, -1.1f, -7.0f);
  { int x0, y0, x1, y1, x2, y2; P(0, 9.5f, x0, y0); P(1.4f, 6.0f, x1, y1); P(-1.4f, 6.0f, x2, y2); gfx->fillTriangle(x0, y0, x1, y1, x2, y2, c); }
  // Tragflaechen (leicht gepfeilt)
  quad(1.0f, 3.2f, 9.5f, -1.2f, 9.5f, -2.8f, 1.0f, -0.4f);
  quad(-1.0f, 3.2f, -9.5f, -1.2f, -9.5f, -2.8f, -1.0f, -0.4f);
  // Hoehenleitwerk
  quad(0.8f, -5.2f, 4.2f, -7.8f, 4.2f, -9.0f, 0.8f, -7.4f);
  quad(-0.8f, -5.2f, -4.2f, -7.8f, -4.2f, -9.0f, -0.8f, -7.4f);
}

static void drawAir() {
  float sw = sweepAngle();
  int rk = RANGES_KM[rangeIdx];
  float pxPerKm = (float)R / rk;

  gfx->fillScreen(C_BG);
  drawScope(C_DISC_AIR, C_RING, C_RING_DIM, 4);
  drawSweepLines(sw, 70, 235, 150);
  for (int k = 1; k <= 3; k++) {                            // Entfernungsringe beschriften
    char b[10]; snprintf(b, sizeof b, "%g km", rk * k / 4.0f);
    int x, y; polar(28, R * k / 4.0f, x, y);
    txt(x + 3, y - 2, F_SMALL, C_RING_DIM, b);
  }
  gfx->fillCircle(CX, CY, 3, C_TXT);

  uint32_t now = timeValid() ? (uint32_t)time(nullptr) : 0;
  hitN = 0;
  int selIdx = -1;
  for (int i = 0; i < acSN; i++) {
    Aircraft &a = acS[i];
    float e = a.eKm, n = a.nKm;
    if (now && a.velMs > 0 && a.trackDeg >= 0) {          // Position bis jetzt fortschreiben
      float dt = constrain((int32_t)(now - a.tPos), 0, 90);
      float d = a.velMs * dt / 1000.0f;
      e += d * sinf(a.trackDeg * DEG_TO_RAD);
      n += d * cosf(a.trackDeg * DEG_TO_RAD);
    }
    float dist = sqrtf(e * e + n * n);
    hitX[i] = -999; hitY[i] = -999; hitN = i + 1;
    if (dist > rk) continue;
    int x = CX + lroundf(e * pxPerKm), y = CY - lroundf(n * pxPerKm);
    hitX[i] = x; hitY[i] = y;

    float brg = atan2f(e, n) * RAD_TO_DEG; if (brg < 0) brg += 360;
    float since = fmodf(sw - brg + 720.0f, 360.0f);
    float f = 1.0f - 0.55f * since / 360.0f;               // Nachleuchten nach dem Sweep
    bool sel = selIcao[0] && strcmp(a.icao, selIcao) == 0;
    if (sel) selIdx = i;
    uint16_t c = a.onGround ? colf(150, 160, 165, f) : colf(95, 225, 205, f);

    if (a.trackDeg >= 0 && !a.onGround) {
      float t = a.trackDeg;
      if (a.velMs > 0) {                                    // Strecke der naechsten Minute
        float d = a.velMs * 60 / 1000.0f * pxPerKm;
        gfx->drawLine(x, y, x + lroundf(d * sinf(t * DEG_TO_RAD)), y - lroundf(d * cosf(t * DEG_TO_RAD)), colf(95, 225, 205, f * 0.35f));
      }
      drawPlane(x, y, t, sel ? 1.25f : 1.0f, sel ? C_YELLOW : c);
    } else {
      gfx->fillCircle(x, y, 3, c);
    }
    if (sel) { gfx->drawCircle(x, y, 16, C_YELLOW); gfx->drawCircle(x, y, 17, C_YELLOW); }
    if (showLabels || sel) {
      char l1[20];
      if (acInfoS[i].state == 1 && acInfoS[i].type[0]) snprintf(l1, sizeof l1, "%s %s", a.callsign, acInfoS[i].type);
      else strlcpy(l1, a.callsign, sizeof l1);
      txt(x + 13, y + 4, F_SMALL, sel ? C_YELLOW : colf(95, 225, 205, f), l1);
    }
  }

  // Kopfleiste
  char sub[80], cnt[24];
  uint16_t subCol = C_DIM;
  if (stAirS[0]) { strlcpy(sub, stAirS, sizeof sub); subCol = C_ORANGE; }
  else if (acSAt && now) snprintf(sub, sizeof sub, "aktualisiert vor %lu s  \xC2\xB7  %s", (unsigned long)(now - acSAt), WiFi.localIP().toString().c_str());
  else snprintf(sub, sizeof sub, "warte auf Daten  \xC2\xB7  %s", WiFi.localIP().toString().c_str());
  snprintf(cnt, sizeof cnt, "%d Flugzeuge", acSN);
  drawTopBar(sub, subCol, cnt, C_GREEN);

  // Infokarte
  if (selIdx >= 0) {
    Aircraft &a = acS[selIdx];
    AcInfo &in = acInfoS[selIdx];
    float dist = sqrtf(a.eKm * a.eKm + a.nKm * a.nKm);
    char v[48];
    card(8, CARD_Y, 464, BAR_Y - CARD_Y - 8);
    txt(456, CARD_Y + 20, F_MED, C_DIM, "x", AL_R);
    int c1 = 24, c2 = 250, y = CARD_Y + 18;

    cardField(c1, y, "Callsign", a.callsign, F_BIG, C_ORANGE);
    if (in.state == 1 && in.model[0]) snprintf(v, sizeof v, "%s", in.model);
    else strlcpy(v, in.state == 0 ? "lade..." : "unbekannt", sizeof v);
    cardField(c2, y, in.reg[0] ? (String("Typ  \xC2\xB7  ") + in.reg).c_str() : "Typ", v, F_MED, C_CYAN);
    y += 38;

    bool route = in.state == 1 && in.fromC[0] && in.toC[0];
    snprintf(v, sizeof v, "%s  %s", route ? in.fromC : "-", route ? in.fromN : "");
    cardField(c1, y, "Von", v, F_MED, C_BLUE);
    snprintf(v, sizeof v, "%s  %s", route ? in.toC : "-", route ? in.toN : "");
    cardField(c2, y, "Nach", v, F_MED, C_BLUE);
    y += 38;

    if (a.onGround) strcpy(v, "am Boden");
    else if (a.altM >= 0) snprintf(v, sizeof v, "%d m  \xC2\xB7  FL%03d", (int)a.altM, (int)lroundf(a.altM * 3.28084f / 100));
    else strcpy(v, "?");
    cardField(c1, y, "H\xC3\xB6he", v, F_MED, C_GREEN);
    snprintf(v, sizeof v, "%d km/h", a.velMs >= 0 ? (int)(a.velMs * 3.6f) : 0);
    cardField(c2, y, "Geschwindigkeit", v, F_MED, C_GREEN);
    y += 38;

    const char *vs = a.vrate > 1 ? "steigt" : (a.vrate < -1 ? "sinkt" : "Reiseflug");
    if (a.trackDeg >= 0) snprintf(v, sizeof v, "%d\xC2\xB0  \xC2\xB7  %s", (int)a.trackDeg, vs);
    else strlcpy(v, vs, sizeof v);
    cardField(c1, y, "Kurs", v, F_MED, C_TXT);
    snprintf(v, sizeof v, "%.0f km  \xC2\xB7  %s", dist, a.country);
    cardField(c2, y, "Entfernung", v, F_MED, C_TXT);
  }

  char center[20]; snprintf(center, sizeof center, "%d km", rk);
  drawBottomBar(center, true);
}

// ------------------------------------------------------------------ Satelliten
static inline float elRad(float el) { return R * (90.0f - el) / 90.0f; }

static void drawSat() {
  gfx->fillScreen(C_BG);
  drawScope(C_DISC_SAT, C_RING_SAT, C_RING_SAT_DIM, 3);     // Ringe = 0, 30, 60 Grad Hoehe
  drawSweepLines(sweepAngle() * 0.5f, 80, 170, 255);
  { int x, y;
    polar(28, elRad(30), x, y); txt(x + 3, y - 2, F_SMALL, C_RING_SAT_DIM, "30\xC2\xB0");
    polar(28, elRad(60), x, y); txt(x + 3, y - 2, F_SMALL, C_RING_SAT_DIM, "60\xC2\xB0"); }

  if (selNorad && pathSNorad == selNorad) {                 // Bahn der naechsten 15 min
    for (int i = 1; i < pathSN; i++) {
      if (pathS[i - 1].el < 0 || pathS[i].el < 0) continue;
      int x0, y0, x1, y1;
      polar(pathS[i - 1].az, elRad(pathS[i - 1].el), x0, y0);
      polar(pathS[i].az, elRad(pathS[i].el), x1, y1);
      gfx->drawLine(x0, y0, x1, y1, colf(255, 205, 60, 0.7f));
    }
  }

  hitN = satSN;
  int selIdx = -1;
  bool issUp = false;
  for (int i = 0; i < satSN; i++) {
    SatView &s = satS[i];
    if (s.norad == ISS_NORAD) issUp = true;
    int x, y; polar(s.az, elRad(s.el), x, y);
    hitX[i] = x; hitY[i] = y;
    bool sel = selNorad == s.norad;
    if (sel) selIdx = i;
    uint16_t c = s.station ? C_YELLOW : C_BLUE;
    gfx->fillCircle(x, y, s.station ? 4 : 3, c);
    if (sel) { gfx->drawCircle(x, y, 12, C_YELLOW); gfx->drawCircle(x, y, 13, C_YELLOW); }
    if (sel || (showLabels && (s.station || s.el > 25))) {
      char nm[16]; strlcpy(nm, s.name, sizeof nm);
      txt(x + 8, y + 4, F_SMALL, sel ? C_YELLOW : (s.station ? C_YELLOW : colf(80, 175, 255, 0.85f)), nm);
    }
  }

  // Kopfleiste mit ISS-Hinweis
  char sub[80], cnt[24];
  uint16_t subCol = C_DIM;
  time_t tnow = time(nullptr);
  if (stSatS[0]) { strlcpy(sub, stSatS, sizeof sub); subCol = C_ORANGE; }
  else if (issUp) {
    bool vis = issVisS.start && tnow >= issVisS.start - 60 && tnow <= issVisS.end;
    strlcpy(sub, vis ? "Die ISS ist jetzt sichtbar - Antippen zeigt die Bahn!" : "Die ISS ist jetzt \xC3\xBC" "ber dem Horizont (nicht sichtbar)", sizeof sub);
    subCol = C_YELLOW;
  } else if (issVisS.start) {
    char when[20]; dayTime(issVisS.start, when, sizeof when);
    snprintf(sub, sizeof sub, "ISS sichtbar: %s \xC2\xB7 aus %s \xC2\xB7 max. %d\xC2\xB0", when, compass16(issVisS.startAz), (int)issVisS.maxEl);
    subCol = C_YELLOW;
  } else if (issNextS.start) {
    char when[20]; dayTime(issNextS.start, when, sizeof when);
    snprintf(sub, sizeof sub, "ISS: %s, max. %d\xC2\xB0 (zu hell, nicht sichtbar)", when, (int)issNextS.maxEl);
  } else if (issKnownS) strlcpy(sub, "ISS: kein \xC3\x9C" "berflug in den n\xC3\xA4" "chsten 48 h", sizeof sub);
  else strlcpy(sub, "berechne Bahnen...", sizeof sub);
  snprintf(cnt, sizeof cnt, "%d Satelliten", satSN);
  drawTopBar(sub, subCol, cnt, C_BLUE);

  if (selIdx >= 0) {
    SatView &s = satS[selIdx];
    char v[40];
    int top = BAR_Y - 8 - 86;
    card(8, top, 464, 86);
    txt(456, top + 20, F_MED, C_DIM, "x", AL_R);
    cardField(24, top + 18, s.station ? "Raumstation" : "Satellit", s.name, F_BIG, C_ORANGE, 300);
    snprintf(v, sizeof v, "%u", (unsigned)s.norad);
    cardField(340, top + 18, "NORAD", v, F_MED, C_DIM, 110);
    snprintf(v, sizeof v, "%d\xC2\xB0", (int)s.az);
    cardField(24, top + 56, "Azimut", v, F_MED, C_BLUE);
    snprintf(v, sizeof v, "%d\xC2\xB0", (int)s.el);
    cardField(170, top + 56, "H\xC3\xB6he \xC3\xBC" "ber Horizont", v, F_MED, C_GREEN);
    snprintf(v, sizeof v, "%d km", (int)s.distKm);
    cardField(340, top + 56, "Entfernung", v, F_MED, C_TXT, 120);
  }

  drawBottomBar("Himmel", false);
}

// ------------------------------------------------------------------ Wetter (Regen + Blitze)
static uint16_t RAIN_COL[9];
static void initRainColors() {
  RAIN_COL[0] = 0;
  RAIN_COL[1] = col(45, 95, 165);     // sehr leicht
  RAIN_COL[2] = col(35, 135, 225);    // leicht
  RAIN_COL[3] = col(25, 195, 205);
  RAIN_COL[4] = col(45, 205, 95);     // maessig
  RAIN_COL[5] = col(235, 220, 45);
  RAIN_COL[6] = col(250, 150, 35);    // stark
  RAIN_COL[7] = col(240, 55, 45);
  RAIN_COL[8] = col(225, 70, 225);    // Unwetter
}
static const char *rainWord(uint8_t c) {
  if (c <= 2) return "leichter Regen";
  if (c <= 4) return "m\xC3\xA4\xC3\x9Figer Regen";
  if (c <= 6) return "starker Regen";
  return "Starkregen";
}

static void drawRain() {
  const uint16_t disc = col(10, 22, 30);
  int rk = RAIN_RANGES[rainRangeIdx];
  float pxPerKm = (float)R / rk;
  gfx->fillScreen(C_BG);
  gfx->fillCircle(CX, CY, R, disc);

  // passendes Radarbild holen (Animation: 1 h Vergangenheit + 1 h Vorhersage)
  RainMeta m;
  xSemaphoreTake(mtx, portMAX_DELAY);
  m = rainMeta;
  if (m.n) {
    if (!rainPlay) rainShowIdx = m.nowIdx;
    else if (millis() - rainStepMs > (rainShowIdx == m.n - 1 ? 1500u : 350u)) {
      rainShowIdx = (rainShowIdx + 1) % m.n;
      rainStepMs = millis();
    }
    if (rainShowIdx >= m.n) rainShowIdx = 0;
    if (rainFrameS && rainBuf[rainFront])
      memcpy(rainFrameS, rainBuf[rainFront] + (size_t)rainShowIdx * m.w * m.h, (size_t)m.w * m.h);
  }
  char stRain[60]; strlcpy(stRain, statusRain, sizeof stRain);
  xSemaphoreGive(mtx);

  uint16_t *fb = gfx->getFramebuffer();
  if (m.n && fb && rainFrameS) {
    // Gitter des DWD: polarstereographisch, 1 km bei 60 Grad N, Mittelmeridian 10 Grad O
    float k = (1.0f + sinf(60.0f * DEG_TO_RAD)) / (1.0f + sinf(HOME_LAT * DEG_TO_RAD));   // Gitterpixel je km
    float th = (HOME_LON - 10.0f) * DEG_TO_RAD, ct = cosf(th), st = sinf(th);
    float kmPerPx = 1.0f / pxPerKm;
    for (int sy = CY - R + 1; sy < CY + R; sy++) {
      int dy = sy - CY;
      int half = (int)sqrtf((float)(R * R - dy * dy)) - 1;
      float n = -dy * kmPerPx;
      for (int sx = CX - half; sx <= CX + half; sx++) {
        float e = (sx - CX) * kmPerPx;
        int gx = (int)(m.x0 + k * (e * ct - n * st));
        int gy = (int)(m.y0 - k * (e * st + n * ct));
        if ((unsigned)gx >= (unsigned)m.w || (unsigned)gy >= (unsigned)m.h) continue;
        uint8_t c = rainFrameS[gy * m.w + gx];
        if (c) fb[sy * 480 + sx] = RAIN_COL[c];
      }
    }
  }

  // Ringe
  for (int i = 1; i <= 3; i++) gfx->drawCircle(CX, CY, R * i / 4, col(40, 75, 95));
  gfx->drawCircle(CX, CY, R, col(70, 150, 200));
  gfx->drawCircle(CX, CY, R - 1, col(70, 150, 200));
  for (int i = 1; i <= 3; i++) {
    char b[10]; snprintf(b, sizeof b, "%g km", rk * i / 4.0f);
    int x, y; polar(28, R * i / 4.0f, x, y);
    txt(x + 3, y - 2, F_SMALL, col(110, 150, 175), b);
  }
  const char *lbl[] = {"N", "O", "S", "W"};
  for (int i = 0; i < 4; i++) { int x, y; polar(i * 90, R - 20, x, y); txt(x, y + 5, F_MED, col(110, 170, 210), lbl[i], AL_C); }

  // Blitze der letzten Stunde (frisch = weiss, alt = dunkelrot)
  uint32_t now = timeValid() ? (uint32_t)time(nullptr) : 0;
  int n30 = 0;
  for (int i = 0; i < strikeSN; i++) {
    Strike &b = strikeS[i];
    if (!b.t || !now) continue;
    uint32_t age = now - b.t;
    if (age > 3600) continue;
    float d = sqrtf(b.eKm * b.eKm + b.nKm * b.nKm);
    if (d <= rk && age <= 1800) n30++;
    if (d > rk) continue;
    int x = CX + lroundf(b.eKm * pxPerKm), y = CY - lroundf(b.nKm * pxPerKm);
    uint16_t c = age < 300 ? col(255, 255, 255) : (age < 900 ? C_YELLOW : (age < 1800 ? col(255, 140, 40) : col(170, 50, 40)));
    int sz = age < 300 ? 5 : 4;
    gfx->drawLine(x - sz, y, x + sz, y, c); gfx->drawLine(x, y - sz, x, y + sz, c);
    if (age < 300) { gfx->drawLine(x - sz, y + 1, x + sz, y + 1, c); gfx->drawLine(x + 1, y - sz, x + 1, y + sz, c); }
  }

  // eigener Standort
  gfx->drawCircle(CX, CY, 5, C_TXT);
  gfx->fillCircle(CX, CY, 2, C_TXT);

  // Kopfleiste
  char sub[90], cnt[28];
  uint16_t subCol = C_DIM;
  if (stRain[0] && !m.n) { strlcpy(sub, stRain, sizeof sub); subCol = C_ORANGE; }
  else if (m.nowClass) {
    if (m.endsInMin >= 0) snprintf(sub, sizeof sub, "Hier: %s \xC2\xB7 h\xC3\xB6rt in ca. %d min auf", rainWord(m.nowClass), m.endsInMin);
    else snprintf(sub, sizeof sub, "Hier: %s \xC2\xB7 h\xC3\xA4lt noch \xC3\xBC" "ber 1 h an", rainWord(m.nowClass));
    subCol = C_CYAN;
  } else if (m.startsInMin >= 0) { snprintf(sub, sizeof sub, "Hier trocken \xC2\xB7 Regen in ca. %d min", m.startsInMin); subCol = C_YELLOW; }
  else if (m.n) strlcpy(sub, "Hier trocken \xC2\xB7 kein Regen in der n\xC3\xA4" "chsten Stunde", sizeof sub);
  else strlcpy(sub, "lade Regenradar...", sizeof sub);
  if (!blitzConnS) strlcpy(cnt, "Blitze: verbinde...", sizeof cnt);
  else if (n30) snprintf(cnt, sizeof cnt, "%d Blitze (30 min)", n30);
  else strlcpy(cnt, "keine Blitze", sizeof cnt);
  drawTopBar(sub, subCol, cnt, C_CYAN);

  // Zeitleiste und Legende
  char center[24] = "";
  if (m.n) {
    int dmin = (int)((m.t[rainShowIdx] - m.t[m.nowIdx]) / 60);
    if (dmin == 0) strlcpy(center, "jetzt", sizeof center);
    else snprintf(center, sizeof center, "%s%d min", dmin > 0 ? "+" : "", dmin);
    int x0 = 150, x1 = 330, y = BAR_Y - 10;
    gfx->drawFastHLine(x0, y, x1 - x0, C_BORDER);
    int xn = x0 + (x1 - x0) * m.nowIdx / (m.n > 1 ? m.n - 1 : 1);
    gfx->drawFastHLine(xn, y, x1 - xn, col(60, 110, 150));      // Vorhersage-Abschnitt
    gfx->drawFastVLine(xn, y - 4, 9, C_TXT);
    int xs = x0 + (x1 - x0) * rainShowIdx / (m.n > 1 ? m.n - 1 : 1);
    gfx->fillCircle(xs, y, 4, rainShowIdx > m.nowIdx ? C_CYAN : C_TXT);
  }
  txt(10, BAR_Y - 12, F_SMALL, C_DIM, "DWD \xC2\xB7 Blitzortung.org");
  for (int c = 1; c <= 8; c++) gfx->fillRect(354 + (c - 1) * 14, BAR_Y - 17, 13, 8, RAIN_COL[c]);
  if (m.n && rainShowIdx > m.nowIdx) strlcat(center, " Vorhersage", sizeof center);

  char rng[16]; snprintf(rng, sizeof rng, "%d km", rk);
  drawBottomBar(m.n ? center : rng, true);
}

// Hinweisband: ISS kommt / ist sichtbar, oder Gewitter in der Naehe
static void drawBanner() {
  if (!timeValid()) return;
  time_t now = time(nullptr);
  char msg[90] = "";
  uint16_t bg = 0;
  if (issVisS.start && now >= issVisS.start - 300 && now <= issVisS.end) {
    if (now < issVisS.start) {
      int mins = (int)((issVisS.start - now + 59) / 60);
      snprintf(msg, sizeof msg, "ISS in %d min \xC2\xB7 kommt aus %s \xC2\xB7 max. %d\xC2\xB0 hoch", mins, compass16(issVisS.startAz), (int)issVisS.maxEl);
    } else {
      bool found = false;
      for (int i = 0; i < satSN; i++)
        if (satS[i].norad == ISS_NORAD) {
          snprintf(msg, sizeof msg, "ISS jetzt sichtbar! Richtung %s, %d\xC2\xB0 hoch", compass16(satS[i].az), (int)satS[i].el);
          found = true;
        }
      if (!found) strlcpy(msg, "ISS jetzt sichtbar!", sizeof msg);
    }
    bg = col(120, 95, 10);
  } else {
    float best = 1e9; uint32_t bestAge = 0;
    for (int i = 0; i < strikeSN; i++) {
      if (!strikeS[i].t) continue;
      uint32_t age = (uint32_t)now - strikeS[i].t;
      if (age > 600) continue;
      float d = sqrtf(strikeS[i].eKm * strikeS[i].eKm + strikeS[i].nKm * strikeS[i].nKm);
      if (d < best) { best = d; bestAge = age; }
    }
    if (best <= 15.0f) {
      snprintf(msg, sizeof msg, "Gewitter! Blitz in %.0f km (vor %lu min)", best, (unsigned long)(bestAge / 60));
      bg = col(140, 45, 20);
    }
  }
  if (!msg[0]) return;
  gfx->fillRoundRect(8, TOP_H + 6, 464, 28, 10, bg);
  txt(240, TOP_H + 25, F_MED, col(255, 255, 255), msg, AL_C);
}

// ------------------------------------------------------------------ Touch-Logik
static void clearSelection() {
  selIcao[0] = 0; selNorad = 0; wantPathNorad = 0;
  xSemaphoreTake(mtx, portMAX_DELAY); wantInfoIcao[0] = 0; xSemaphoreGive(mtx);
}

static void switchMode() {
  mode = nextMode(mode);
  clearSelection();
}

static void onTap(int x, int y) {
  lastTouchMs = millis();
  if (y < TOP_H) { switchMode(); return; }                 // Kopfleiste: Modus wechseln
  if (y >= BAR_Y - 6) {                                     // Bedienleiste
    int nR = sizeof(RANGES_KM) / sizeof(RANGES_KM[0]);
    int nRR = sizeof(RAIN_RANGES) / sizeof(RAIN_RANGES[0]);
    if (x >= 64 && x < 132) {
      showLabels = !showLabels;
      Preferences p; p.begin("radar", false); p.putBool("labels", showLabels); p.end();
    } else if (x >= 336 && x < 416) {
      switchMode();
    } else if (x < 64) {
      if (mode == MODE_AIR && rangeIdx > 0) { rangeIdx = rangeIdx - 1; rangeChanged = true; }
      if (mode == MODE_RAIN && rainRangeIdx > 0) rainRangeIdx--;
    } else if (x >= 418) {
      if (mode == MODE_AIR && rangeIdx < nR - 1) { rangeIdx = rangeIdx + 1; rangeChanged = true; }
      if (mode == MODE_RAIN && rainRangeIdx < nRR - 1) rainRangeIdx++;
    }
    return;
  }
  if (mode == MODE_RAIN) {                                  // Tipp aufs Radar: Animation an/aus
    rainPlay = !rainPlay;
    rainStepMs = millis();
    return;
  }
  // Tipp auf die Infokarte schliesst sie
  if (mode == MODE_AIR && selIcao[0] && y >= CARD_Y) { clearSelection(); return; }
  if (mode == MODE_SAT && selNorad && y >= BAR_Y - 8 - 86) { clearSelection(); return; }

  int best = -1; long bestD = 30L * 30L;
  for (int i = 0; i < hitN; i++) {
    long dx = hitX[i] - x, dy = hitY[i] - y, d = dx * dx + dy * dy;
    if (d < bestD) { bestD = d; best = i; }
  }
  if (mode == MODE_AIR) {
    if (best >= 0) strlcpy(selIcao, acS[best].icao, sizeof selIcao); else selIcao[0] = 0;
    xSemaphoreTake(mtx, portMAX_DELAY); strlcpy(wantInfoIcao, selIcao, sizeof wantInfoIcao); xSemaphoreGive(mtx);
  } else {
    selNorad = best >= 0 ? satS[best].norad : 0;
    wantPathNorad = selNorad;
  }
}

static void handleTouch() {
  static bool down = false;
  static uint32_t lastTap = 0;
  int x, y;
  bool now = touchGet(x, y);
  if (now && !down && millis() - lastTap > 250) { onTap(x, y); lastTap = millis(); }
  down = now;
}

// ================================================================== Einstellungs-Webseite
static WebServer web(80);
static DNSServer dns;
static bool portalMode = false;
static String scanOptions;
static uint32_t portalStartMs = 0;

static String esc(const String &s) {
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '&') o += "&amp;";
    else if (c == '<') o += "&lt;";
    else if (c == '>') o += "&gt;";
    else if (c == '"') o += "&quot;";
    else o += c;
  }
  return o;
}

static void handleRoot() {
  String h = F("<!DOCTYPE html><html lang=de><head><meta charset=utf-8>"
               "<meta name=viewport content='width=device-width,initial-scale=1'><title>Sky-Radar</title><style>"
               "body{font-family:sans-serif;max-width:480px;margin:20px auto;padding:0 14px;background:#0b1410;color:#dfe}"
               "h1{color:#4f8}label{display:block;margin-top:16px;font-weight:bold}"
               "input{width:100%;box-sizing:border-box;padding:10px;font-size:16px;margin-top:4px;border-radius:6px;border:1px solid #385}"
               "small{color:#9b9;display:block;margin-top:4px}"
               "button{margin-top:24px;width:100%;padding:14px;font-size:18px;background:#2a6;color:#fff;border:0;border-radius:8px}"
               "</style></head><body><h1>Sky-Radar</h1><form method=post action=/save>");
  h += "<label>WLAN-Name</label><input name=ssid list=nets required value=\"" + esc(cfg.ssid) + "\">";
  h += "<datalist id=nets>" + scanOptions + "</datalist>";
  h += "<label>WLAN-Passwort</label><input name=pass type=password";
  if (cfg.pass.length()) h += " placeholder=\"(leer lassen = unverändert)\"";
  h += ">";
  String pos = (cfg.lat != 0 || cfg.lon != 0) ? String(cfg.lat, 5) + ", " + String(cfg.lon, 5) : String();
  h += "<label>Standort (Breite, Länge)</label><input name=pos required placeholder=\"48.13720, 11.57560\" value=\"" + pos + "\">";
  h += "<small>Google Maps: Rechtsklick auf dein Haus, dann oben auf die Zahlen tippen – sie sind dann kopiert.</small>";
  h += "<label>Höhe über Meer (m)</label><input name=alt type=number value=\"" + String(cfg.altM) + "\">";
  xSemaphoreTake(mtx, portMAX_DELAY);
  String lastErr = osLastErr;
  xSemaphoreGive(mtx);
  if (lastErr.length())
    h += "<p style='color:#ffb45c;margin-top:18px'>OpenSky hat den Zugang abgelehnt:<br><small style='color:#ffb45c'>" + esc(lastErr) + "</small></p>";
  h += "<label>OpenSky: Inhalt der credentials.json</label><textarea name=creds rows=4 autocapitalize=off spellcheck=false "
       "style='width:100%;box-sizing:border-box;padding:10px;font-size:14px;border-radius:6px;border:1px solid #385' "
       "placeholder='{\"clientId\": \"...\", \"clientSecret\": \"...\"}'></textarea>";
  h += "<small>Am einfachsten: die Datei öffnen, alles kopieren und hier einfügen. Oder die beiden Felder darunter einzeln ausfüllen.</small>";
  h += "<label>OpenSky client_id</label><input name=osid autocapitalize=off autocorrect=off spellcheck=false value=\"" + esc(cfg.osId) + "\">";
  h += "<small>opensky-network.org → Account → API Client anlegen. Leer lassen = anonym, dann nur alle 4 Minuten neue Daten.</small>";
  h += "<label>OpenSky client_secret</label><input name=ossec type=password autocapitalize=off autocorrect=off spellcheck=false";
  if (cfg.osSecret.length()) h += " placeholder=\"(leer lassen = unverändert)\"";
  h += "><button>Speichern &amp; neu starten</button></form></body></html>";
  web.send(200, "text/html; charset=utf-8", h);
}

// entfernt Leerzeichen, Anfuehrungszeichen und Kommas, falls aus der JSON-Datei kopiert
static String cleanVal(String v) {
  v.trim();
  int c = v.indexOf(':');                       // z.B. "clientId": "abc"
  if (v.startsWith("\"") && c > 0) v = v.substring(c + 1);
  v.trim();
  while (v.length() && (v[0] == '"' || v[0] == '\'' )) v.remove(0, 1);
  while (v.length() && (v[v.length() - 1] == '"' || v[v.length() - 1] == ',' || v[v.length() - 1] == '\'')) v.remove(v.length() - 1);
  v.trim();
  return v;
}

static void handleSave() {
  Preferences p;
  p.begin("radar", false);
  String ssid = web.arg("ssid"); ssid.trim();
  if (web.arg("pass").length() || ssid != cfg.ssid) p.putString("pass", web.arg("pass"));
  p.putString("ssid", ssid);
  String pos = web.arg("pos");
  pos.replace(";", ",");
  int c = pos.indexOf(',');
  if (c > 0) {
    p.putDouble("lat", pos.substring(0, c).toDouble());
    p.putDouble("lon", pos.substring(c + 1).toDouble());
  }
  p.putInt("alt", web.arg("alt").toInt());
  String osid = cleanVal(web.arg("osid"));
  String ossec = cleanVal(web.arg("ossec"));
  String creds = web.arg("creds"); creds.trim();
  if (creds.length()) {                         // Inhalt der credentials.json eingefuegt
    JsonDocument j;
    if (!deserializeJson(j, creds)) {
      const char *id = j["clientId"] | (j["client_id"] | "");
      const char *sec = j["clientSecret"] | (j["client_secret"] | "");
      if (id[0]) osid = id;
      if (sec[0]) ossec = sec;
    }
  }
  p.putString("osid", osid);
  if (!osid.length()) p.putString("ossec", "");
  else if (ossec.length()) p.putString("ossec", ossec);
  p.end();
  web.send(200, "text/html; charset=utf-8",
           "<meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
           "<body style='font-family:sans-serif;background:#0b1410;color:#dfe;padding:20px'>"
           "<h2>Gespeichert ✓</h2><p>Das Radar startet neu und verbindet sich mit deinem WLAN. "
           "Du kannst diese Seite schließen.</p>");
  delay(1500);
  ESP.restart();
}

static void handleNotFound() {
  if (portalMode) {   // Handy-Erkennung fuer Anmeldeseiten -> auf Formular umleiten
    web.sendHeader("Location", "http://" + WiFi.softAPIP().toString() + "/", true);
    web.send(302, "text/plain", "");
  } else {
    web.send(404, "text/plain", "nicht gefunden");
  }
}

static void startPortal() {
  portalMode = true;
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP_STA);
  int n = WiFi.scanNetworks();
  for (int i = 0; i < n; i++) scanOptions += "<option value=\"" + esc(WiFi.SSID(i)) + "\">";
  WiFi.softAP(SETUP_AP_NAME);
  delay(200);
  dns.start(53, "*", WiFi.softAPIP());
  portalStartMs = millis();
}

static void drawSetupScreen(const char *problem) {
  gfx->fillScreen(C_BG);
  txt(28, 58, F_TITLE, C_GREEN, "Sky-Radar");
  txt(28, 84, F_TXT, C_DIM, "Einrichtung");
  int y = 122;
  if (problem && problem[0]) { txtFit(28, y, F_SMALL, C_ORANGE, problem, 424); y += 26; }
  card(20, y, 440, 290);
  y += 36;
  txt(40, y, F_BIG, C_TXT, "1.  Mit dem Handy ins WLAN"); y += 30;
  txt(70, y, F_BIG, C_GREEN, SETUP_AP_NAME); y += 46;
  txt(40, y, F_BIG, C_TXT, "2.  Die Einstellungsseite \xC3\xB6" "ffnet"); y += 26;
  txt(70, y, F_TXT, C_DIM, "sich von selbst. Falls nicht:"); y += 28;
  txt(70, y, F_BIG, C_BLUE, "http://192.168.4.1"); y += 46;
  txt(40, y, F_BIG, C_TXT, "3.  WLAN, Standort und OpenSky"); y += 26;
  txt(70, y, F_TXT, C_DIM, "eintragen und speichern.");
  gfx->flush();
}

// ================================================================== Setup / Loop
static void splash(const char *line) {
  gfx->fillScreen(C_BG);
  txt(240, 220, F_TITLE, C_GREEN, "Sky-Radar", AL_C);
  txt(240, 256, F_TXT, C_DIM, line, AL_C);
  gfx->flush();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BL, OUTPUT);
  digitalWrite(PIN_BL, HIGH);
  if (!gfx->begin()) Serial.println("Display-Init fehlgeschlagen (PSRAM?)");
  gfx->setUTF8Print(true);
  initColors();
  initRainColors();
  mtx = xSemaphoreCreateMutex();
  infoCache = (AcInfo *)heap_caps_calloc(MAX_INFO, sizeof(AcInfo), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  for (int i = 0; i < 2; i++) rainBuf[i] = (uint8_t *)heap_caps_malloc((size_t)RAIN_MAX_FRAMES * RAIN_MAX_PX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  rainTmp16 = (uint8_t *)heap_caps_malloc(RAIN_MAX_PX * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  rainB64 = (uint8_t *)heap_caps_malloc(RAIN_B64_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  rainFrameS = (uint8_t *)heap_caps_malloc(RAIN_MAX_PX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!touchBegin()) Serial.println("GT911 nicht gefunden");
  loadSettings();
  { Preferences p; p.begin("radar", true); showLabels = p.getBool("labels", true); p.end(); }

  web.on("/", HTTP_GET, handleRoot);
  web.on("/save", HTTP_POST, handleSave);
  web.onNotFound(handleNotFound);

  if (!settingsComplete()) {
    startPortal();
    web.begin();
    drawSetupScreen("");
    return;
  }

  splash("Verbinde WLAN...");
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(cfg.ssid.c_str(), cfg.pass.c_str());
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 25000) delay(200);
  if (WiFi.status() != WL_CONNECTED) {
    startPortal();
    web.begin();
    String msg = "WLAN \"" + cfg.ssid + "\" nicht erreichbar - neuer Versuch in 5 min";
    drawSetupScreen(msg.c_str());
    return;
  }
  splash("WLAN ok, hole Daten...");
  configTzTime(TZ_INFO, "pool.ntp.org", "time.cloudflare.com");
  web.begin();
  xTaskCreatePinnedToCore(netTask, "net", 32768, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(mqttTask, "blitz", 8192, nullptr, 1, nullptr, 0);
}

void loop() {
  web.handleClient();
  if (portalMode) {
    dns.processNextRequest();
    // war schon eingerichtet und nur das WLAN weg? Dann spaeter neu versuchen.
    if (settingsComplete() && millis() - portalStartMs > 300000) ESP.restart();
    delay(5);
    return;
  }
  handleTouch();
  static uint32_t lastFrame = 0;
  if (millis() - lastFrame < 80) { delay(2); return; }   // ca. 12 fps, entlastet den PSRAM
  lastFrame = millis();
  snapshot();
  // sichtbarer ISS-Ueberflug: automatisch zur Himmelsansicht (wenn niemand bedient)
  static time_t issSwitchedFor = 0;
  time_t tn = time(nullptr);
  if (issVisS.start && tn >= issVisS.start && tn <= issVisS.end && issSwitchedFor != issVisS.start &&
      millis() - lastTouchMs > 60000) {
    mode = MODE_SAT; clearSelection();
    selNorad = ISS_NORAD; wantPathNorad = ISS_NORAD;
    issSwitchedFor = issVisS.start;
  }
  if (mode == MODE_AIR) drawAir();
  else if (mode == MODE_SAT) drawSat();
  else drawRain();
  drawBanner();
  gfx->flush();
}
