/*
 * Terrarium-Steuerung für ESP32_Relay X4 v1.1
 *
 * Relais (Board-Standard, aktiv HIGH):
 *   K1  GPIO32  Beleuchtung      – eine Ein- und eine Ausschaltzeit
 *   K2  GPIO33  Wasserheizung    – Thermostat mit DS18B20, optionale Nachtabsenkung
 *   K3  GPIO25  Belüftung        – 4 Startzeiten mit Dauer (Sekunden)
 *   K4  GPIO26  Regen (Pumpe)    – 4 Startzeiten mit Dauer (Sekunden)
 *
 * Sensoren (an der Stiftleiste):
 *   SHT30     I2C  SDA=GPIO21, SCL=GPIO22, 3,3 V   (Lufttemperatur/-feuchte, Adr. 0x44/0x45)
 *   DS18B20   GPIO4, 4,7 kΩ Pull-up nach 3,3 V     (Wassertemperatur)
 *   Schwimmerschalter  GPIO27 gegen GND            (Wasserstand)
 *       Kontakt geschlossen = Wasser OK, offen = Wasser zu niedrig
 *       (fail-safe: Kabelbruch wird als Wassermangel gemeldet)
 *   Für alle Messwerte ist im Webinterface ein Offset (Korrekturwert) einstellbar.
 *
 * Verlauf: alle 5 Minuten ein Eintrag (Messwerte + Schaltzustände), 5 Tage im RAM,
 *   stündlich im Flash (LittleFS, Partition "spiffs") gesichert.
 *
 * Der Hostname dient im Webinterface als Überschrift und Browsertitel; eine
 *   Beschreibung (max. 20 Zeichen) ist einstellbar und erscheint darunter bzw. im Titel.
 *
 * Der Hostname (Standard "terrarium") ist im Webinterface änderbar; danach startet das Board neu.
 *
 * Webinterface:  http://terrarium.local  bzw. IP-Adresse (siehe serieller Monitor)
 *
 * WLAN: Zugangsdaten werden im Webinterface eingestellt und im Flash gespeichert
 *   (secrets.h liefert nur die Werte für den ersten Start). Neue Daten werden vor dem
 *   Übernehmen getestet; schlägt die Verbindung fehl, bleibt das alte WLAN aktiv.
 *   Ohne WLAN öffnet das Board nach 1 min den Access-Point "Terrarium-XXXX"
 *   (XXXX = Ende der MAC-Adresse) mit Einrichtungsseite unter http://192.168.4.1.
 *
 * Zugangsschutz: optionales Passwort für das Webinterface (Benutzer "admin").
 *   Passwort vergessen: Taster IO0 im laufenden Betrieb 10 s gedrückt halten (LED blinkt
 *   schnell, danach Dauerlicht) oder im seriellen Monitor "reset-password" eingeben.
 *   Das löscht das Webinterface-Passwort und setzt das Access-Point-Passwort auf AP_PASS
 *   aus secrets.h zurück; alle anderen Einstellungen bleiben erhalten.
 *   Weitere serielle Befehle: status, wifi-reset, help.
 *
 * Benötigte Bibliotheken: OneWire, DallasTemperature,
 *   Adafruit SHT31 Library (unterstützt SHT30)
 */

#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_SHT31.h>
#include <time.h>
#include <sys/time.h>

// ------------------------------------------------------------------ Einstellungen
// Zugangsdaten (WIFI_SSID, WIFI_PASS, AP_PASS, OTA_PASS) stehen in secrets.h –
// Vorlage: secrets.example.h kopieren und anpassen. secrets.h wird nicht ins Git übernommen.
// WLAN- und AP-Zugangsdaten sind nur Startwerte; geänderte Werte liegen im Flash.
#include "secrets.h"
const char* HOSTNAME_DEF = "terrarium";                 // Standard, im Webinterface änderbar
const char* AP_PREFIX = "Terrarium-";                    // + letzte 4 Stellen der MAC
const char* WEB_USER  = "admin";                          // Benutzer für das Webinterface
const char* TZ_INFO   = "CET-1CEST,M3.5.0,M10.5.0/3";    // Deutschland inkl. Sommerzeit
const char* NTP_1     = "pool.ntp.org";
const char* NTP_2     = "ptbtime1.ptb.de";

const uint8_t RELAY_PIN[4]     = {32, 33, 25, 26};
const bool    RELAY_ACTIVE_HIGH = true;
const uint8_t LED_PIN          = 23;
const uint8_t BUTTON_PIN       = 0;       // Taster IO0 (nur im laufenden Betrieb verwenden)
const uint32_t BUTTON_RESET_MS = 10000;   // so lange halten zum Zurücksetzen der Passwörter
const uint8_t ONEWIRE_PIN      = 4;
const bool    ONEWIRE_INT_PULLUP = true;   // TEST: interner Pull-up (~45 kΩ) statt externem 4,7 kΩ – eigentlich zu schwach
const uint8_t LEVEL_PIN        = 27;
const bool    LEVEL_LOW_STATE  = HIGH;    // Pegel am Pin bei Wassermangel (Kontakt offen)
const uint32_t LEVEL_DEBOUNCE_MS = 3000;
const uint32_t MANUAL_RAIN_MAX_S = 120;   // "Regen manuell Ein" endet automatisch

enum { R_LIGHT = 0, R_HEAT = 1, R_VENT = 2, R_RAIN = 3 };
const char* RELAY_NAME[4] = {"Beleuchtung", "Wasserheizung", "Belüftung", "Regen"};

// ------------------------------------------------------------------ Konfiguration
struct Slot {
  uint8_t  en;      // 1 = aktiv
  uint16_t start;   // Minuten seit Mitternacht
  uint32_t dur;     // Sekunden
};

const size_t NAME_CHARS = 20;    // Beschreibung: max. 20 Zeichen
const size_t NAME_BYTES = 64;    // Puffer (UTF-8: Umlaute belegen 2 Byte)
const size_t HOST_BYTES = 33;    // Hostname: max. 32 Zeichen a–z, 0–9, "-"

struct Config {
  uint32_t magic;
  uint16_t lightOn, lightOff;    // Minuten seit Mitternacht
  Slot     rain[4];
  Slot     vent[4];
  float    waterSet;             // °C
  float    waterHyst;            // K
  uint8_t  lowBlocksRain;
  uint8_t  lowBlocksHeat;
  // ab hier neu – ältere gespeicherte Konfigurationen enden vor diesem Feld
  float    airTempOfs;           // K, wird auf den Messwert addiert
  float    airHumOfs;            // %rF
  float    waterTempOfs;         // K
  // ab hier neu (V3) – Nachtabsenkung, Name und Beschreibung
  uint8_t  nightEn;              // 1 = Nachtabsenkung aktiv
  uint16_t nightStart, nightEnd; // Minuten seit Mitternacht
  float    nightSet;             // °C
  char     name[NAME_BYTES];     // nicht mehr verwendet – bleibt für das Speicherformat erhalten
  char     desc[NAME_BYTES];
  // ab hier neu (V4)
  char     host[HOST_BYTES];     // Hostname für DHCP, mDNS (.local) und OTA
};
const size_t CFG_SIZE_V1 = offsetof(Config, airTempOfs);   // Größe ohne Offsets
const size_t CFG_SIZE_V2 = offsetof(Config, nightEn);      // Größe ohne Nachtabsenkung/Name
const size_t CFG_SIZE_V3 = offsetof(Config, host);         // Größe ohne Hostname
const uint32_t CFG_MAGIC = 0x54455231;   // "TER1"

Config cfg;
Preferences prefs;

// Hostname nach RFC 1123: 1–32 Zeichen a–z, 0–9, "-", nicht mit "-" beginnend/endend
bool validHost(const String& h) {
  if (h.length() < 1 || h.length() > HOST_BYTES - 1 || h[0] == '-' || h[h.length() - 1] == '-') return false;
  for (size_t i = 0; i < h.length(); i++) {
    char ch = h[i];
    if (!((ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') || ch == '-')) return false;
  }
  return true;
}

void defaultConfigV3() {
  cfg.nightEn    = 0;
  cfg.nightStart = 22 * 60;
  cfg.nightEnd   = 6 * 60;
  cfg.nightSet   = 22.0f;
  cfg.name[0] = 0;
  cfg.desc[0] = 0;
}

void defaultConfigV4() {
  strlcpy(cfg.host, HOSTNAME_DEF, sizeof(cfg.host));
}

void defaultConfig() {
  cfg = {};
  cfg.magic    = CFG_MAGIC;
  cfg.lightOn  = 8 * 60;
  cfg.lightOff = 20 * 60;
  const uint16_t rs[4] = {9 * 60, 12 * 60, 15 * 60, 18 * 60};
  const uint16_t vs[4] = {10 * 60, 13 * 60, 16 * 60, 19 * 60};
  for (int i = 0; i < 4; i++) {
    cfg.rain[i] = {uint8_t(i < 2), rs[i], 60};
    cfg.vent[i] = {uint8_t(i < 2), vs[i], 15 * 60};
  }
  cfg.waterSet      = 24.0f;
  cfg.waterHyst     = 0.5f;
  cfg.lowBlocksRain = 1;
  cfg.lowBlocksHeat = 1;
  defaultConfigV3();
  defaultConfigV4();
}

void loadConfig() {
  prefs.begin("terra", true);
  size_t n = prefs.getBytes("cfg", &cfg, sizeof(cfg));
  prefs.end();
  if (cfg.magic != CFG_MAGIC || (n != CFG_SIZE_V1 && n != CFG_SIZE_V2 && n != CFG_SIZE_V3 && n != sizeof(cfg))) {
    Serial.println("Keine gültige Konfiguration – Standardwerte");
    defaultConfig();
    return;
  }
  // ältere Konfiguration übernehmen und neue Felder vorbelegen
  if (n < CFG_SIZE_V2) cfg.airTempOfs = cfg.airHumOfs = cfg.waterTempOfs = 0;
  if (n < CFG_SIZE_V3) defaultConfigV3();
  if (n < sizeof(cfg)) defaultConfigV4();
  cfg.name[NAME_BYTES - 1] = cfg.desc[NAME_BYTES - 1] = cfg.host[HOST_BYTES - 1] = 0;
  if (!validHost(cfg.host)) defaultConfigV4();
}

void saveConfig() {
  prefs.begin("terra", false);
  prefs.putBytes("cfg", &cfg, sizeof(cfg));
  prefs.end();
}

// ------------------------------------------------------------------ Zustand
WebServer server(80);
OneWire oneWire(ONEWIRE_PIN);
DallasTemperature ds(&oneWire);
Adafruit_SHT31 sht;
bool shtOk = false;

float airTemp = NAN, airHum = NAN, waterTemp = NAN;
bool  waterLow = false;
bool  levelRaw = false;
uint32_t levelChangedAt = 0;

bool relayOn[4] = {false, false, false, false};
const char* relayReason[4] = {"", "", "", ""};
bool heatLatch = false;

// Handbetrieb: 0 = Automatik, 1 = Ein, 2 = Aus. Nicht gespeichert (Neustart = Automatik).
uint8_t  manMode[4]  = {0, 0, 0, 0};
uint32_t manUntil[4] = {0, 0, 0, 0};   // millis()-Ende, 0 = unbegrenzt

bool otaStarted = false;
uint32_t restartAt = 0;   // millis() für geplanten Neustart (nach Hostname-Änderung), 0 = keiner
bool apActive   = false;

// Netzwerk-Zugangsdaten (Preferences-Namespace "net"), Startwerte aus secrets.h
String staSsid, staPass;   // WLAN
String apSsid, apPass;     // eigener Access-Point
String webPass;            // Webinterface, leer = kein Schutz
DNSServer dns;             // beantwortet im AP-Betrieb alle Namen mit der eigenen IP (Einrichtungsseite)

// WLAN-Wechsel: neue Daten erst testen, dann speichern
enum WifiTest { WT_IDLE, WT_PENDING, WT_TESTING, WT_OK, WT_FAIL };
WifiTest wtState = WT_IDLE;
String   wtSsid, wtPass;
uint32_t wtStart = 0;
const uint32_t WT_TIMEOUT_MS = 20000;

// ------------------------------------------------------------------ Hilfsfunktionen
bool timeValid() {
  return time(nullptr) > 1700000000;   // nach Nov. 2023 = Zeit gesetzt
}

uint32_t secondsOfDay() {
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  return t.tm_hour * 3600UL + t.tm_min * 60UL + t.tm_sec;
}

// Zeitfenster [start, start+dur) mit Überlauf über Mitternacht
bool inSlot(uint32_t sod, uint32_t startS, uint32_t durS) {
  if (durS == 0) return false;
  uint32_t diff = (sod + 86400UL - startS) % 86400UL;
  return diff < durS;
}

// Zeitfenster [von, bis) in Minuten seit Mitternacht, auch über Mitternacht
bool inWindow(uint32_t sod, uint16_t fromMin, uint16_t toMin) {
  uint32_t on = fromMin * 60UL, off = toMin * 60UL;
  if (on == off) return false;
  if (on < off) return sod >= on && sod < off;
  return sod >= on || sod < off;                  // über Mitternacht
}

bool lightWindow(uint32_t sod) { return inWindow(sod, cfg.lightOn, cfg.lightOff); }

// Nachtabsenkung gerade aktiv? (nur mit gültiger Uhrzeit)
bool nightActive() {
  return cfg.nightEn && timeValid() && inWindow(secondsOfDay(), cfg.nightStart, cfg.nightEnd);
}

float waterSetActive() { return nightActive() ? cfg.nightSet : cfg.waterSet; }

// Text übernehmen: Steuerzeichen entfernen, Leerzeichen am Rand kürzen,
// auf NAME_CHARS Zeichen (UTF-8-Codepoints) bzw. den Puffer begrenzen
void copyText(char* dst, const String& src) {
  String s = src;
  s.trim();
  size_t o = 0, chars = 0;
  for (size_t i = 0; i < s.length(); ) {
    uint8_t b = s[i];
    size_t len = b < 0x80 ? 1 : (b >> 5) == 6 ? 2 : (b >> 4) == 14 ? 3 : (b >> 3) == 30 ? 4 : 0;
    if (!len || i + len > s.length()) { i++; continue; }          // ungültiges Byte überspringen
    if (len == 1 && b < 0x20) { i++; continue; }                  // Steuerzeichen
    if (chars >= NAME_CHARS || o + len >= NAME_BYTES) break;
    memcpy(dst + o, s.c_str() + i, len);
    o += len; i += len; chars++;
  }
  dst[o] = 0;
}

// Zeichenkette für JSON maskieren
String jsonStr(const char* s) {
  String r = "\"";
  for (; *s; s++) {
    if ((uint8_t)*s < 0x20) { char b[8]; snprintf(b, sizeof(b), "\\u%04x", *s); r += b; continue; }
    if (*s == '"' || *s == '\\') r += '\\';
    r += *s;
  }
  return r + "\"";
}

void writeRelay(int i, bool on) {
  relayOn[i] = on;
  digitalWrite(RELAY_PIN[i], (on == RELAY_ACTIVE_HIGH) ? HIGH : LOW);
}

// ------------------------------------------------------------------ Verlauf (5 Tage)
// Alle 5 Minuten ein Eintrag: Mittelwerte der Messungen und welche Relais im Intervall
// eingeschaltet waren. Ringpuffer im RAM, stündlich ins Flash (LittleFS) gesichert.
const uint32_t HIST_STEP_S  = 300;                              // 5 Minuten
const uint16_t HIST_N       = 5 * 24 * 3600 / HIST_STEP_S;      // 1440 Einträge = 5 Tage
const int16_t  HIST_NONE    = INT16_MIN;                        // kein Messwert
const uint32_t HIST_MAGIC   = 0x48495331;                       // "HIS1"
const char*    HIST_FILE    = "/hist.bin";
const char*    HIST_TMP     = "/hist.tmp";
const uint32_t HIST_SAVE_MS = 3600UL * 1000;                    // stündlich sichern

struct __attribute__((packed)) HistRec {
  int16_t at, ah, wt;    // Zehntel °C bzw. %rF
  uint8_t flags;         // Bit 0–3: Relais war im Intervall ein, Bit 7: Eintrag gültig
};
HistRec  hist[HIST_N];
uint32_t histLast = 0;   // Slot (Epoch / 300) des neuesten Eintrags, 0 = leer
uint32_t histCur  = 0;   // Slot, der gerade gesammelt wird
float    accAT = 0, accAH = 0, accWT = 0;
uint16_t cntAT = 0, cntAH = 0, cntWT = 0;
uint8_t  accRelays = 0;
bool     fsOk = false, histDirty = false;
uint32_t histSavedAt = 0;

void histClear(uint32_t from, uint32_t to) {          // Slots from..to (inkl.) leeren
  if (to < from) return;
  if (to - from >= HIST_N) from = to - HIST_N + 1;
  for (uint32_t sl = from; sl <= to; sl++) hist[sl % HIST_N] = {HIST_NONE, HIST_NONE, HIST_NONE, 0};
}

int16_t histVal(float sum, uint16_t n) { return n ? (int16_t)lroundf(sum / n * 10) : HIST_NONE; }

void histTick() {                                     // jede Sekunde aus control()
  if (!timeValid()) return;
  uint32_t slot = time(nullptr) / HIST_STEP_S;
  if (slot != histCur) {
    if (histCur && slot > histCur) {                  // Intervall abschließen
      if (histLast && histCur > histLast + 1) histClear(histLast + 1, histCur - 1);   // Lücke
      hist[histCur % HIST_N] = {histVal(accAT, cntAT), histVal(accAH, cntAH), histVal(accWT, cntWT),
                                uint8_t(0x80 | accRelays)};
      histLast  = histCur;
      histDirty = true;
    }
    if (histLast && slot <= histLast) {               // Uhr zurückgestellt
      histClear(slot, histLast);
      histLast = slot > 1 ? slot - 1 : 0;
    }
    histCur = slot;
    accAT = accAH = accWT = 0;
    cntAT = cntAH = cntWT = 0;
    accRelays = 0;
  }
  for (int i = 0; i < 4; i++) if (relayOn[i]) accRelays |= 1 << i;
}

void histAddSample() {                                // nach jeder Sensormessung
  if (!isnan(airTemp))   { accAT += airTemp;   cntAT++; }
  if (!isnan(airHum))    { accAH += airHum;    cntAH++; }
  if (!isnan(waterTemp)) { accWT += waterTemp; cntWT++; }
}

void saveHistory() {
  if (!fsOk || !histDirty) return;
  File f = LittleFS.open(HIST_TMP, "w");
  if (!f) return;
  uint32_t hdr[3] = {HIST_MAGIC, HIST_N, histLast};
  bool ok = f.write((uint8_t*)hdr, sizeof(hdr)) == sizeof(hdr) &&
            f.write((uint8_t*)hist, sizeof(hist)) == sizeof(hist);
  f.close();
  if (ok) {                                           // erst komplett schreiben, dann ersetzen
    LittleFS.remove(HIST_FILE);
    LittleFS.rename(HIST_TMP, HIST_FILE);
    histDirty = false;
  }
}

void loadHistory() {
  for (uint16_t i = 0; i < HIST_N; i++) hist[i] = {HIST_NONE, HIST_NONE, HIST_NONE, 0};
  if (!fsOk) return;
  File f = LittleFS.open(HIST_FILE, "r");
  if (!f) return;
  uint32_t hdr[3];
  if (f.size() == sizeof(hdr) + sizeof(hist) && f.read((uint8_t*)hdr, sizeof(hdr)) == sizeof(hdr) &&
      hdr[0] == HIST_MAGIC && hdr[1] == HIST_N && f.read((uint8_t*)hist, sizeof(hist)) == sizeof(hist)) {
    histLast = hdr[2];
  } else {
    for (uint16_t i = 0; i < HIST_N; i++) hist[i] = {HIST_NONE, HIST_NONE, HIST_NONE, 0};
  }
  f.close();
}

// ------------------------------------------------------------------ Sensoren
uint32_t lastSensor = 0;
bool dsRequested = false;

void readSensors() {
  // DS18B20: Messung anstoßen, eine Runde später auslesen (blockiert nicht)
  if (dsRequested) {
    float t = ds.getTempCByIndex(0);
    waterTemp = (t == DEVICE_DISCONNECTED_C || t == 85.0f || t < -20 || t > 60) ? NAN : t + cfg.waterTempOfs;
  }
  ds.requestTemperatures();
  dsRequested = true;

  if (!shtOk) shtOk = sht.begin(0x44) || sht.begin(0x45);
  if (shtOk) {
    float t, h;
    if (sht.readBoth(&t, &h) && !isnan(t) && t > -40 && t < 125) {
      airTemp = t + cfg.airTempOfs;
      airHum  = constrain(h + cfg.airHumOfs, 0.0f, 100.0f);
    } else {
      shtOk = false;                 // beim nächsten Durchlauf neu initialisieren
      airTemp = airHum = NAN;
    }
  }
  histAddSample();
}

void readLevel() {
  bool raw = digitalRead(LEVEL_PIN) == LEVEL_LOW_STATE;
  if (raw != levelRaw) { levelRaw = raw; levelChangedAt = millis(); }
  if (raw != waterLow && millis() - levelChangedAt >= LEVEL_DEBOUNCE_MS) {
    waterLow = raw;
    Serial.printf("Wasserstand: %s\n", waterLow ? "NIEDRIG" : "OK");
  }
}

// ------------------------------------------------------------------ Steuerung
void control() {
  bool tv = timeValid();
  uint32_t sod = tv ? secondsOfDay() : 0;
  bool want[4];

  // Beleuchtung
  want[R_LIGHT] = tv && lightWindow(sod);
  relayReason[R_LIGHT] = tv ? "Zeitplan" : "Keine Uhrzeit";

  // Belüftung / Regen
  want[R_VENT] = want[R_RAIN] = false;
  for (int i = 0; i < 4 && tv; i++) {
    if (cfg.vent[i].en && inSlot(sod, cfg.vent[i].start * 60UL, cfg.vent[i].dur)) want[R_VENT] = true;
    if (cfg.rain[i].en && inSlot(sod, cfg.rain[i].start * 60UL, cfg.rain[i].dur)) want[R_RAIN] = true;
  }
  relayReason[R_VENT] = relayReason[R_RAIN] = tv ? "Zeitplan" : "Keine Uhrzeit";

  // Wasserheizung: Ein unter (Soll − Hysterese), Aus ab Soll; nachts ggf. abgesenkter Sollwert
  bool night = nightActive();
  float set = night ? cfg.nightSet : cfg.waterSet;
  if (isnan(waterTemp)) {
    heatLatch = false;
    relayReason[R_HEAT] = "Sensorfehler";
  } else {
    if (waterTemp <= set - cfg.waterHyst) heatLatch = true;
    else if (waterTemp >= set)            heatLatch = false;
    relayReason[R_HEAT] = night ? "Thermostat (Nachtabsenkung)" : "Thermostat";
  }
  want[R_HEAT] = heatLatch;

  // Handbetrieb
  for (int i = 0; i < 4; i++) {
    if (manMode[i] && manUntil[i] && (int32_t)(millis() - manUntil[i]) >= 0) { manMode[i] = 0; manUntil[i] = 0; }
    if (manMode[i]) { want[i] = manMode[i] == 1; relayReason[i] = "Handbetrieb"; }
  }

  // Sicherheitssperren (gelten auch im Handbetrieb)
  if (waterLow && cfg.lowBlocksRain && want[R_RAIN]) { want[R_RAIN] = false; relayReason[R_RAIN] = "Gesperrt: Wassermangel"; }
  if (waterLow && cfg.lowBlocksHeat && want[R_HEAT]) { want[R_HEAT] = false; relayReason[R_HEAT] = "Gesperrt: Wassermangel"; }

  for (int i = 0; i < 4; i++)
    if (want[i] != relayOn[i]) {
      writeRelay(i, want[i]);
      Serial.printf("%s -> %s (%s)\n", RELAY_NAME[i], want[i] ? "EIN" : "AUS", relayReason[i]);
    }
  histTick();
}

// ------------------------------------------------------------------ Webinterface
extern const char INDEX_HTML[] PROGMEM;

String hm(uint16_t m) {
  char b[6];
  snprintf(b, sizeof(b), "%02u:%02u", m / 60, m % 60);
  return b;
}

String num(float v, int dec = 1) {
  if (isnan(v)) return "null";
  return String(v, dec);
}

int parseHM(const String& s, int fallback) {
  int h, m;
  if (sscanf(s.c_str(), "%d:%d", &h, &m) == 2 && h >= 0 && h < 24 && m >= 0 && m < 60) return h * 60 + m;
  return fallback;
}

void handleStatus() {
  String j;
  j.reserve(900);
  char tbuf[24] = "";
  if (timeValid()) {
    time_t now = time(nullptr);
    struct tm t;
    localtime_r(&now, &t);
    strftime(tbuf, sizeof(tbuf), "%d.%m.%Y %H:%M:%S", &t);
  }
  j += "{\"time\":\"" + String(tbuf) + "\",\"timeValid\":" + (timeValid() ? "true" : "false");
  j += ",\"sod\":" + String(timeValid() ? secondsOfDay() : 0);
  j += ",\"airTemp\":" + num(airTemp) + ",\"airHum\":" + num(airHum, 0);
  j += ",\"waterTemp\":" + num(waterTemp) + ",\"waterLow\":" + (waterLow ? "true" : "false");
  j += ",\"waterSetAct\":" + String(waterSetActive(), 1) + ",\"night\":" + (nightActive() ? "true" : "false");
  j += ",\"rssi\":" + String(WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0);
  j += ",\"uptime\":" + String(millis() / 1000);
  j += ",\"relays\":[";
  for (int i = 0; i < 4; i++) {
    if (i) j += ",";
    long left = (manMode[i] && manUntil[i]) ? (long)(manUntil[i] - millis()) / 1000 : -1;
    j += "{\"name\":\"" + String(RELAY_NAME[i]) + "\",\"on\":" + (relayOn[i] ? "true" : "false") +
         ",\"mode\":" + manMode[i] + ",\"left\":" + left + ",\"reason\":\"" + relayReason[i] + "\"}";
  }
  j += "]}";
  server.send(200, "application/json", j);
}

void slotsJson(String& j, const char* key, const Slot* s, uint32_t div) {
  j += ",\"" + String(key) + "\":[";
  for (int i = 0; i < 4; i++) {
    if (i) j += ",";
    j += "{\"en\":" + String(s[i].en ? "true" : "false") + ",\"start\":\"" + hm(s[i].start) +
         "\",\"dur\":" + String(s[i].dur / div) + "}";
  }
  j += "]";
}

void handleGetConfig() {
  String j;
  j.reserve(1100);
  j += "{\"desc\":" + jsonStr(cfg.desc) + ",\"host\":" + jsonStr(cfg.host);
  j += ",\"restart\":" + String(restartAt ? "true" : "false");
  j += ",\"lightOn\":\"" + hm(cfg.lightOn) + "\",\"lightOff\":\"" + hm(cfg.lightOff) + "\"";
  slotsJson(j, "rain", cfg.rain, 1);     // Sekunden
  slotsJson(j, "vent", cfg.vent, 1);     // Sekunden
  j += ",\"waterSet\":" + String(cfg.waterSet, 1) + ",\"waterHyst\":" + String(cfg.waterHyst, 1);
  j += ",\"nightEn\":" + String(cfg.nightEn ? "true" : "false") + ",\"nightStart\":\"" + hm(cfg.nightStart) +
       "\",\"nightEnd\":\"" + hm(cfg.nightEnd) + "\",\"nightSet\":" + String(cfg.nightSet, 1);
  j += ",\"airTempOfs\":" + String(cfg.airTempOfs, 1) + ",\"airHumOfs\":" + String(cfg.airHumOfs, 1) +
       ",\"waterTempOfs\":" + String(cfg.waterTempOfs, 1);
  j += ",\"lowBlocksRain\":" + String(cfg.lowBlocksRain ? "true" : "false");
  j += ",\"lowBlocksHeat\":" + String(cfg.lowBlocksHeat ? "true" : "false") + "}";
  server.send(200, "application/json", j);
}

void handlePostConfig() {
  Config c = cfg;
  bool hostChanged = false;
  if (server.hasArg("host")) {
    String h = server.arg("host");
    h.trim();
    h.toLowerCase();
    if (!validHost(h)) {
      server.send(400, "text/plain", "Ungültiger Hostname: 1–32 Zeichen a–z, 0–9 und \"-\" (nicht am Anfang/Ende)");
      return;
    }
    hostChanged = h != cfg.host;
    strlcpy(c.host, h.c_str(), sizeof(c.host));
  }
  if (server.hasArg("lightOn"))  c.lightOn  = parseHM(server.arg("lightOn"), c.lightOn);
  if (server.hasArg("lightOff")) c.lightOff = parseHM(server.arg("lightOff"), c.lightOff);
  for (int i = 0; i < 4; i++) {
    String p = String(i);
    if (server.hasArg("r" + p + "s")) {
      c.rain[i].en    = server.arg("r" + p + "e") == "1";
      c.rain[i].start = parseHM(server.arg("r" + p + "s"), c.rain[i].start);
      c.rain[i].dur   = constrain(server.arg("r" + p + "d").toInt(), 1, 3600);
    }
    if (server.hasArg("v" + p + "s")) {
      c.vent[i].en    = server.arg("v" + p + "e") == "1";
      c.vent[i].start = parseHM(server.arg("v" + p + "s"), c.vent[i].start);
      c.vent[i].dur   = constrain(server.arg("v" + p + "d").toInt(), 1, 86400);
    }
  }
  if (server.hasArg("waterSet"))  c.waterSet  = constrain(server.arg("waterSet").toFloat(), 10.0f, 35.0f);
  if (server.hasArg("waterHyst")) c.waterHyst = constrain(server.arg("waterHyst").toFloat(), 0.1f, 5.0f);
  if (server.hasArg("nightEn"))    c.nightEn    = server.arg("nightEn") == "1";
  if (server.hasArg("nightStart")) c.nightStart = parseHM(server.arg("nightStart"), c.nightStart);
  if (server.hasArg("nightEnd"))   c.nightEnd   = parseHM(server.arg("nightEnd"), c.nightEnd);
  if (server.hasArg("nightSet"))   c.nightSet   = constrain(server.arg("nightSet").toFloat(), 10.0f, 35.0f);
  if (server.hasArg("tdesc")) copyText(c.desc, server.arg("tdesc"));
  if (server.hasArg("airTempOfs"))   c.airTempOfs   = constrain(server.arg("airTempOfs").toFloat(), -10.0f, 10.0f);
  if (server.hasArg("airHumOfs"))    c.airHumOfs    = constrain(server.arg("airHumOfs").toFloat(), -20.0f, 20.0f);
  if (server.hasArg("waterTempOfs")) c.waterTempOfs = constrain(server.arg("waterTempOfs").toFloat(), -10.0f, 10.0f);
  if (server.hasArg("lowBlocksRain")) c.lowBlocksRain = server.arg("lowBlocksRain") == "1";
  if (server.hasArg("lowBlocksHeat")) c.lowBlocksHeat = server.arg("lowBlocksHeat") == "1";
  cfg = c;
  saveConfig();
  control();
  Serial.println("Konfiguration gespeichert");
  if (hostChanged) {                     // neuer Hostname wirkt erst nach Neustart (DHCP, mDNS, OTA)
    Serial.printf("Hostname geändert auf \"%s\" – Neustart\n", cfg.host);
    restartAt = millis() + 1500;         // Antwort noch ausliefern
    if (!restartAt) restartAt = 1;
  }
  handleGetConfig();
}

void handleOverride() {
  int r = server.arg("r").toInt();
  int m = server.arg("m").toInt();
  if (r < 0 || r > 3 || m < 0 || m > 2) { server.send(400, "text/plain", "Ungültig"); return; }
  manMode[r]  = m;
  manUntil[r] = (r == R_RAIN && m == 1) ? millis() + MANUAL_RAIN_MAX_S * 1000UL : 0;
  if (manUntil[r] == 0 && m == 1 && r == R_RAIN) manUntil[r] = 1;
  control();
  handleStatus();
}

void handleSetTime() {
  // Uhrzeit vom Browser übernehmen, falls kein NTP erreichbar ist
  long long epoch = atoll(server.arg("epoch").c_str());
  if (epoch < 1700000000LL) { server.send(400, "text/plain", "Ungültig"); return; }
  struct timeval tv = {(time_t)epoch, 0};
  settimeofday(&tv, nullptr);
  Serial.println("Uhrzeit vom Browser gesetzt");
  control();
  handleStatus();
}

void handleHistory() {
  // Binär: 3 × uint32 (Slot des neuesten Eintrags, Anzahl, Intervall in s),
  // danach die Einträge vom ältesten zum neuesten (je 7 Byte, little endian)
  uint32_t hdr[3] = {histLast, HIST_N, HIST_STEP_S};
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(sizeof(hdr) + (histLast ? sizeof(hist) : 0));
  server.send(200, "application/octet-stream", "");
  server.sendContent((const char*)hdr, sizeof(hdr));
  if (!histLast) return;
  uint16_t start = (histLast + 1) % HIST_N;            // ältester Eintrag
  server.sendContent((const char*)&hist[start], (HIST_N - start) * sizeof(HistRec));
  if (start) server.sendContent((const char*)hist, start * sizeof(HistRec));
}

// ---- Netzwerk-Zugangsdaten
void loadNet() {
  prefs.begin("net", true);
  staSsid = prefs.getString("ssid", WIFI_SSID);
  staPass = prefs.getString("pass", WIFI_PASS);
  apPass  = prefs.getString("appw", AP_PASS);
  webPass = prefs.getString("webpw", "");
  prefs.end();
  char sfx[5];
  uint64_t mac = ESP.getEfuseMac();                    // Byte 0 = erstes MAC-Byte
  snprintf(sfx, sizeof(sfx), "%02X%02X", uint8_t(mac >> 32), uint8_t(mac >> 40));
  apSsid = String(AP_PREFIX) + sfx;
}

void saveNet() {
  prefs.begin("net", false);
  prefs.putString("ssid", staSsid);
  prefs.putString("pass", staPass);
  prefs.putString("appw", apPass);
  prefs.putString("webpw", webPass);
  prefs.end();
}

void startAP();

// Passwort vergessen: Webinterface-Passwort löschen, AP-Passwort auf Standard
void resetPasswords() {
  webPass = "";
  apPass  = AP_PASS;
  saveNet();
  if (apActive) startAP();                             // AP mit Standardpasswort neu starten
  Serial.println("Passwörter zurückgesetzt: Webinterface ohne Passwort, Access-Point-Passwort = Standard");
}

// ---- Zugangsschutz (HTTP Basic Auth, nur wenn ein Passwort gesetzt ist)
bool authOK() {
  if (!webPass.length() || server.authenticate(WEB_USER, webPass.c_str())) return true;
  server.requestAuthentication(BASIC_AUTH, "Terrarium", "Anmeldung erforderlich");
  return false;
}

std::function<void()> guard(void (*h)()) {
  return [h] { if (authOK()) h(); };
}

// ---- WLAN-API
const char* wtName() {
  switch (wtState) {
    case WT_PENDING: case WT_TESTING: return "testing";
    case WT_OK:   return "ok";
    case WT_FAIL: return "failed";
    default:      return "idle";
  }
}

void handleGetWifi() {
  bool up = WiFi.status() == WL_CONNECTED;
  String j = "{\"ssid\":" + jsonStr(staSsid.c_str()) + ",\"connected\":" + (up ? "true" : "false");
  j += ",\"ip\":\"" + (up ? WiFi.localIP().toString() : String("")) + "\"";
  j += ",\"rssi\":" + String(up ? WiFi.RSSI() : 0);
  j += ",\"apActive\":" + String(apActive ? "true" : "false") + ",\"apSsid\":" + jsonStr(apSsid.c_str());
  j += ",\"test\":\"" + String(wtName()) + "\",\"testSsid\":" + jsonStr(wtSsid.c_str());
  j += ",\"auth\":" + String(webPass.length() ? "true" : "false") + ",\"user\":\"" + WEB_USER + "\"}";
  server.send(200, "application/json", j);
}

void handlePostWifi() {
  String ssid = server.arg("ssid"), pass = server.arg("pass");
  if (ssid.length() < 1 || ssid.length() > 32) { server.send(400, "text/plain", "WLAN-Name: 1–32 Zeichen"); return; }
  if (!pass.length() && ssid == staSsid) pass = staPass;   // Passwort unverändert lassen
  if (pass.length() && (pass.length() < 8 || pass.length() > 63)) {
    server.send(400, "text/plain", "WLAN-Passwort: 8–63 Zeichen (leer = offenes WLAN)"); return;
  }
  if (wtState == WT_PENDING || wtState == WT_TESTING) { server.send(409, "text/plain", "Test läuft bereits"); return; }
  wtSsid = ssid; wtPass = pass;
  wtState = WT_PENDING;                    // Wechsel erst nach dem Senden der Antwort
  wtStart = millis();
  handleGetWifi();
}

void handleScan() {
  if (server.hasArg("start")) { WiFi.scanDelete(); WiFi.scanNetworks(true); }
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_FAILED) { WiFi.scanNetworks(true); n = WIFI_SCAN_RUNNING; }
  if (n < 0) { server.send(200, "application/json", "{\"running\":true}"); return; }
  // je SSID nur das stärkste Netz, nach Signalstärke sortiert
  int idx[n]; int m = 0;
  for (int i = 0; i < n; i++) {
    if (!WiFi.SSID(i).length()) continue;
    int k = 0;
    for (; k < m; k++) if (WiFi.SSID(idx[k]) == WiFi.SSID(i)) break;
    if (k < m) { if (WiFi.RSSI(i) > WiFi.RSSI(idx[k])) idx[k] = i; }
    else idx[m++] = i;
  }
  for (int a = 1; a < m; a++)
    for (int b = a; b > 0 && WiFi.RSSI(idx[b]) > WiFi.RSSI(idx[b - 1]); b--) { int t = idx[b]; idx[b] = idx[b - 1]; idx[b - 1] = t; }
  String j = "{\"running\":false,\"nets\":[";
  for (int k = 0; k < m && k < 25; k++) {
    if (k) j += ",";
    j += "{\"ssid\":" + jsonStr(WiFi.SSID(idx[k]).c_str()) + ",\"rssi\":" + WiFi.RSSI(idx[k]) +
         ",\"open\":" + (WiFi.encryptionType(idx[k]) == WIFI_AUTH_OPEN ? "true" : "false") + "}";
  }
  j += "]}";
  WiFi.scanDelete();
  server.send(200, "application/json", j);
}

void handlePostAuth() {
  if (server.hasArg("webpw")) {
    String w = server.arg("webpw");
    if (w.length() && (w.length() < 4 || w.length() > 63)) { server.send(400, "text/plain", "Passwort: 4–63 Zeichen"); return; }
    webPass = w;
  }
  if (server.hasArg("appw") && server.arg("appw").length()) {
    String a = server.arg("appw");
    if (a.length() < 8 || a.length() > 63) { server.send(400, "text/plain", "Access-Point-Passwort: 8–63 Zeichen"); return; }
    apPass = a;
    if (apActive) startAP();
  }
  saveNet();
  Serial.println("Zugangsdaten geändert");
  handleGetWifi();
}

void setupWeb() {
  server.on("/", HTTP_GET, guard([] { server.send_P(200, "text/html; charset=utf-8", INDEX_HTML); }));
  server.on("/api/status", HTTP_GET, guard(handleStatus));
  server.on("/api/config", HTTP_GET, guard(handleGetConfig));
  server.on("/api/config", HTTP_POST, guard(handlePostConfig));
  server.on("/api/override", HTTP_POST, guard(handleOverride));
  server.on("/api/time", HTTP_POST, guard(handleSetTime));
  server.on("/api/history", HTTP_GET, guard(handleHistory));
  server.on("/api/wifi", HTTP_GET, guard(handleGetWifi));
  server.on("/api/wifi", HTTP_POST, guard(handlePostWifi));
  server.on("/api/scan", HTTP_GET, guard(handleScan));
  server.on("/api/auth", HTTP_POST, guard(handlePostAuth));
  server.onNotFound([] {
    // Einrichtungsseite: im AP-Betrieb fremde Adressen (Handy-Verbindungstest) auf das Webinterface umleiten
    if (apActive && server.client().localIP() == WiFi.softAPIP() && server.hostHeader() != WiFi.softAPIP().toString()) {
      server.sendHeader("Location", "http://" + WiFi.softAPIP().toString() + "/");
      server.send(302, "text/plain", "");
      return;
    }
    server.send(404, "text/plain", "Nicht gefunden");
  });
  server.begin();
}

// ------------------------------------------------------------------ WLAN
uint32_t staRetryAt = 0;   // letzter Verbindungsversuch im AP-Betrieb

void startAP() {
  if (apActive) { dns.stop(); WiFi.softAPdisconnect(false); }
  WiFi.mode(WIFI_AP_STA);
  WiFi.setAutoReconnect(false);             // Verbindungsversuche stören den AP – nur gelegentlich (s. u.)
  WiFi.softAP(apSsid.c_str(), apPass.c_str());
  dns.start(53, "*", WiFi.softAPIP());
  apActive = true;
  staRetryAt = millis();
  Serial.printf("Access-Point \"%s\" aktiv: http://%s\n", apSsid.c_str(), WiFi.softAPIP().toString().c_str());
}

void stopAP() {
  dns.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  apActive = false;
  Serial.println("Access-Point abgeschaltet");
}

void handleWifi() {
  // WLAN-Wechsel testen
  if (wtState == WT_PENDING && millis() - wtStart >= 500) {          // Antwort ist raus
    Serial.printf("Teste WLAN \"%s\" …\n", wtSsid.c_str());
    WiFi.disconnect();
    WiFi.begin(wtSsid.c_str(), wtPass.c_str());
    wtState = WT_TESTING;
    wtStart = millis();
  }
  bool up = WiFi.status() == WL_CONNECTED;
  if (wtState == WT_TESTING) {
    if (up && WiFi.SSID() == wtSsid && millis() - wtStart > 1000) {
      staSsid = wtSsid; staPass = wtPass;
      saveNet();
      wtState = WT_OK;
      Serial.printf("WLAN \"%s\" verbunden und gespeichert: %s\n", staSsid.c_str(), WiFi.localIP().toString().c_str());
    } else if (millis() - wtStart > WT_TIMEOUT_MS) {
      wtState = WT_FAIL;
      Serial.printf("WLAN \"%s\" fehlgeschlagen – zurück zu \"%s\"\n", wtSsid.c_str(), staSsid.c_str());
      WiFi.disconnect();
      WiFi.begin(staSsid.c_str(), staPass.c_str());
      staRetryAt = millis();
    }
  }
  bool testing = wtState == WT_PENDING || wtState == WT_TESTING;
  if (up && !otaStarted) {
    Serial.printf("WLAN verbunden: http://%s  bzw. http://%s.local\n", WiFi.localIP().toString().c_str(), cfg.host);
    ArduinoOTA.setHostname(cfg.host);
    ArduinoOTA.setPassword(OTA_PASS);
    ArduinoOTA.onStart([] { histDirty = true; saveHistory(); });   // Verlauf vor dem Update sichern
    ArduinoOTA.begin();                       // startet auch mDNS
    MDNS.addService("http", "tcp", 80);
    otaStarted = true;
  }
  // WLAN seit 1 min stabil – Access-Point abschalten (Zeit, um im AP das Ergebnis zu sehen)
  static uint32_t upSince = 0;
  if (!up) upSince = 0;
  else if (!upSince) upSince = millis() | 1;
  if (up && apActive && !testing && millis() - upSince > 60000) stopAP();
  static uint32_t downSince = 0;
  if (up || testing) downSince = 0;
  else if (!downSince) downSince = millis() | 1;
  else if (!apActive && millis() - downSince > 60000) startAP();   // 1 min ohne WLAN
  // im AP-Betrieb alle 3 min einen Verbindungsversuch, aber nicht, solange jemand am AP hängt
  if (apActive && !up && !testing && millis() - staRetryAt > 180000) {
    staRetryAt = millis();
    if (WiFi.softAPgetStationNum() == 0) WiFi.begin(staSsid.c_str(), staPass.c_str());
  }
  if (apActive) dns.processNextRequest();
  if (otaStarted) ArduinoOTA.handle();
}

// ------------------------------------------------------------------ Taster / serielle Befehle
bool btnResetDone = false;
uint32_t btnSince = 0;

void handleButton() {
  static bool armed = false;               // erst nach dem Loslassen scharf (nicht beim Booten gedrückt)
  bool pressed = digitalRead(BUTTON_PIN) == LOW;
  if (!pressed) { armed = true; btnSince = 0; btnResetDone = false; return; }
  if (!armed) return;
  if (!btnSince) btnSince = millis() | 1;
  if (!btnResetDone && millis() - btnSince >= BUTTON_RESET_MS) {
    Serial.println("Taster IO0 10 s gedrückt");
    resetPasswords();
    btnResetDone = true;
  }
}

void handleSerial() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { if (line.length() < 64) line += c; continue; }
    line.trim();
    if (!line.length()) continue;
    if (line == "reset-password") resetPasswords();
    else if (line == "wifi-reset") {
      prefs.begin("net", false); prefs.remove("ssid"); prefs.remove("pass"); prefs.end();
      staSsid = WIFI_SSID; staPass = WIFI_PASS;
      Serial.printf("WLAN-Daten gelöscht, verwende Standard \"%s\" aus secrets.h\n", staSsid.c_str());
      WiFi.disconnect();
      WiFi.begin(staSsid.c_str(), staPass.c_str());
    } else if (line == "status") {
      Serial.printf("Hostname %s, WLAN \"%s\" %s, IP %s, AP %s (\"%s\"), Webinterface-Passwort %s\n",
                    cfg.host, staSsid.c_str(), WiFi.status() == WL_CONNECTED ? "verbunden" : "getrennt",
                    WiFi.localIP().toString().c_str(), apActive ? "aktiv" : "aus", apSsid.c_str(),
                    webPass.length() ? "gesetzt" : "keins");
    } else {
      Serial.println("Befehle: status, reset-password (Webinterface-Passwort löschen, AP-Passwort auf Standard),"
                     " wifi-reset (WLAN-Daten aus secrets.h verwenden), help");
    }
    line = "";
  }
}

// ------------------------------------------------------------------ Setup / Loop
void setup() {
  for (int i = 0; i < 4; i++) { pinMode(RELAY_PIN[i], OUTPUT); writeRelay(i, false); }
  pinMode(LED_PIN, OUTPUT);
  pinMode(LEVEL_PIN, INPUT_PULLUP);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  Serial.begin(115200);
  delay(200);
  Serial.println("\nTerrarium-Steuerung");

  loadConfig();
  loadNet();
  fsOk = LittleFS.begin(true);              // formatiert beim ersten Start
  loadHistory();
  Serial.printf("Verlauf: %s\n", !fsOk ? "Dateisystem-Fehler" : histLast ? "geladen" : "leer");
  levelRaw = waterLow = digitalRead(LEVEL_PIN) == LEVEL_LOW_STATE;

  Wire.begin(21, 22);
  shtOk = sht.begin(0x44) || sht.begin(0x45);
  Serial.printf("SHT30: %s\n", shtOk ? "OK" : "nicht gefunden");
  if (ONEWIRE_INT_PULLUP) gpio_pullup_en((gpio_num_t)ONEWIRE_PIN);   // OneWire schaltet ihn sonst ab
  ds.begin();
  ds.setWaitForConversion(false);
  Serial.printf("DS18B20: %d Sensor(en)\n", ds.getDeviceCount());

  WiFi.setHostname(cfg.host);             // ab Core 3.x vor WiFi.mode() setzen, sonst "esp32-XXXXXX"
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(staSsid.c_str(), staPass.c_str());
  configTzTime(TZ_INFO, NTP_1, NTP_2);

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(250);
  if (WiFi.status() != WL_CONNECTED) startAP();

  setupWeb();
  readSensors();
}

void loop() {
  server.handleClient();
  handleWifi();
  handleButton();
  handleSerial();

  if (restartAt && (int32_t)(millis() - restartAt) >= 0) {
    histDirty = true;
    saveHistory();                           // Verlauf vor dem Neustart sichern
    ESP.restart();
  }
  readLevel();

  if (millis() - lastSensor >= 2000) {
    lastSensor = millis();
    readSensors();
  }

  if (millis() - histSavedAt >= HIST_SAVE_MS) {
    histSavedAt = millis();
    saveHistory();
  }

  static uint32_t lastCtrl = 0;
  if (millis() - lastCtrl >= 1000) {
    lastCtrl = millis();
    control();
  }

  // Status-LED: Dauerlicht = WLAN ok, Blinken = Wassermangel, aus = kein WLAN;
  // Taster IO0 gehalten: schnelles Blinken, nach dem Zurücksetzen Dauerlicht
  bool led = waterLow ? (millis() / 300) % 2 : WiFi.status() == WL_CONNECTED;
  if (btnSince && millis() - btnSince > 500) led = btnResetDone ? true : (millis() / 80) % 2;
  digitalWrite(LED_PIN, led);
  delay(2);
}

// ------------------------------------------------------------------ Webseite
const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html>
<html lang="de"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Terrarium</title>
<style>
:root{--bg:#f3f5f2;--card:#fff;--fg:#1d2420;--mut:#66706a;--line:#dde3dd;--acc:#2f7d4f;
--light:#e3b23c;--night:#4b5fa8;--rain:#3b82c4;--vent:#7a8f99;--heat:#d0603a;--bad:#c62f2f;
--c-at:#e0702a;--c-wt:#8b5cf6;--c-ah:#1f9fbf}
@media (prefers-color-scheme:dark){:root{--bg:#141816;--card:#1d2320;--fg:#e6ebe7;--mut:#94a09a;
--line:#2d3531;--acc:#5bb47e}}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.4 system-ui,sans-serif}
main{max-width:760px;margin:auto;padding:16px}
h1{font-size:22px;margin:4px 0 2px}#desc{color:var(--mut);font-size:15px;margin-bottom:2px}#desc:empty{display:none}h2{font-size:16px;margin:0 0 12px}
.sub{color:var(--mut);font-size:13px;margin-bottom:16px}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:16px;margin-bottom:16px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:10px}
.tile{border:1px solid var(--line);border-radius:10px;padding:10px}
.tile b{display:block;font-size:22px;font-variant-numeric:tabular-nums}
.tile span,.tile small{color:var(--mut);font-size:12px}.tile small{display:block}
.bad{color:var(--bad)!important}.tile.alarm{border-color:var(--bad);background:color-mix(in srgb,var(--bad) 10%,transparent)}
.out{display:flex;align-items:center;gap:10px;padding:8px 0;border-top:1px solid var(--line);flex-wrap:wrap}
.out:first-of-type{border-top:0}
.dot{width:12px;height:12px;border-radius:50%;background:var(--line);flex:none}
.dot.on{background:var(--acc);box-shadow:0 0 0 3px color-mix(in srgb,var(--acc) 25%,transparent)}
.out .n{flex:1;min-width:120px}.out .n small{display:block;color:var(--mut)}
.seg{display:flex;border:1px solid var(--line);border-radius:8px;overflow:hidden}
.seg button{border:0;background:none;color:var(--fg);padding:6px 10px;font:inherit;cursor:pointer}
.seg button.sel{background:var(--acc);color:#fff}
table{width:100%;border-collapse:collapse}td,th{padding:5px 4px;text-align:left}
th{font-weight:500;color:var(--mut);font-size:12px}
input[type=time],input[type=number],input[type=text],input[type=password],select{font:inherit;padding:5px 6px;border:1px solid var(--line);border-radius:6px;
background:var(--bg);color:var(--fg);width:100%;max-width:120px}
input[type=text],input[type=password],select{max-width:260px}
.hint{font-size:12px;color:var(--mut);margin-top:6px}.nmsg{color:var(--mut);margin-top:10px;min-height:1.4em}
.nst{margin-bottom:6px}.nst b.ok{color:var(--acc)}
input[type=checkbox]{width:18px;height:18px;accent-color:var(--acc)}
.row{display:flex;gap:16px;flex-wrap:wrap;align-items:end}.row label{display:flex;flex-direction:column;gap:4px;font-size:13px;color:var(--mut)}
.chk{display:flex;gap:8px;align-items:center;margin-top:8px}
h3{font-size:14px;margin:18px 0 6px;display:flex;align-items:center;gap:8px}
h3 i{width:10px;height:10px;border-radius:3px;display:inline-block}
.btn{background:var(--acc);color:#fff;border:0;border-radius:8px;padding:10px 18px;font:inherit;cursor:pointer}
.btn.sec{background:none;color:var(--acc);border:1px solid var(--acc)}
#msg{margin-left:10px;color:var(--mut)}
.plan{position:relative}.track{position:relative;height:22px;background:var(--bg);border-radius:5px;margin:4px 0 4px 78px}
.track .lbl{position:absolute;left:-78px;top:2px;font-size:12px;color:var(--mut)}
.track div{position:absolute;top:0;bottom:0;border-radius:4px;min-width:3px}
.axis{position:relative;height:16px;margin-left:78px;font-size:11px;color:var(--mut)}
.axis span{position:absolute;transform:translateX(-50%)}
#now{position:absolute;top:0;bottom:16px;width:2px;background:var(--bad);margin-left:78px}
.warn{background:color-mix(in srgb,var(--light) 20%,transparent);border:1px solid var(--light);border-radius:8px;padding:10px;margin-bottom:16px;display:none}
.hhead{display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px;margin-bottom:12px}.hhead h2{margin:0}
#hist{position:relative;touch-action:pan-y;user-select:none}
#hist svg{display:block;font-size:10px;fill:var(--mut)}
#hist .g{stroke:var(--line)}#hist .gm{stroke:var(--mut);stroke-opacity:.45}#hist .lane{fill:var(--bg)}
#hist path{fill:none;stroke-width:1.8;stroke-linejoin:round;stroke-linecap:round}
#hist #hx{stroke:var(--fg);stroke-opacity:.5;display:none}
.tip{position:absolute;top:8px;pointer-events:none;background:var(--card);border:1px solid var(--line);border-radius:8px;
padding:6px 9px;font-size:12px;line-height:1.5;display:none;white-space:nowrap;box-shadow:0 2px 10px #0003;color:var(--fg)}
.tip b{font-weight:600}
.legend{display:flex;gap:14px;flex-wrap:wrap;font-size:12px;color:var(--mut);margin-top:8px}
.legend i{display:inline-block;width:16px;height:3px;border-radius:2px;vertical-align:middle;margin-right:5px}
.empty{color:var(--mut);padding:28px 0;text-align:center;font-size:13px}
</style></head><body><main>
<h1 id="title">Terrarium</h1><div id="desc"></div><div class="sub" id="clock">–</div>
<div class="warn" id="notime">Keine Uhrzeit verfügbar (kein Internet?). Zeitpläne sind inaktiv.
<button class="btn sec" onclick="setTime()">Uhrzeit vom Browser übernehmen</button></div>

<div class="card"><h2>Messwerte</h2><div class="grid">
<div class="tile"><span>Lufttemperatur</span><b id="at">–</b></div>
<div class="tile"><span>Luftfeuchte</span><b id="ah">–</b></div>
<div class="tile"><span>Wassertemperatur</span><b id="wt">–</b><small id="wts"></small></div>
<div class="tile" id="wlt"><span>Wasserstand</span><b id="wl">–</b></div>
</div></div>

<div class="card"><h2>Ausgänge</h2><div id="outs"></div></div>

<div class="card"><h2>Tagesplan</h2><div class="plan" id="plan"></div></div>

<div class="card"><div class="hhead"><h2>Verlauf</h2><div class="seg" id="rng"></div></div>
<div id="hist"><div class="empty">Lade Verlauf…</div></div>
<div class="legend"><span><i style="background:var(--c-at)"></i>Lufttemperatur</span>
<span><i style="background:var(--c-wt)"></i>Wassertemperatur</span>
<span><i style="background:var(--c-ah)"></i>Luftfeuchte (rechte Achse)</span></div></div>

<form class="card" id="f" onsubmit="save(event)"><h2>Einstellungen</h2>
<h3>Allgemein</h3>
<div class="row"><label>Beschreibung (max. 20 Zeichen)<input type="text" name="tdesc" maxlength="20"></label></div>
<div class="row" style="margin-top:8px"><label>Hostname<input type="text" name="host" maxlength="32" required
pattern="[A-Za-z0-9]([A-Za-z0-9\-]*[A-Za-z0-9])?" title="a–z, 0–9 und - (nicht am Anfang/Ende)" autocapitalize="off" spellcheck="false"></label></div>
<div style="font-size:12px;color:var(--mut);margin-top:6px">Adresse im Netz: http://<span id="hostp">…</span>.local – nach einer Änderung startet das Board neu.</div>
<h3><i style="background:var(--light)"></i>Beleuchtung</h3>
<div class="row"><label>Ein<input type="time" name="lightOn"></label><label>Aus<input type="time" name="lightOff"></label></div>
<h3><i style="background:var(--rain)"></i>Regen</h3>
<table><tr><th>Aktiv</th><th>Start</th><th>Dauer (Sekunden)</th></tr><tbody id="rain"></tbody></table>
<h3><i style="background:var(--vent)"></i>Belüftung</h3>
<table><tr><th>Aktiv</th><th>Start</th><th>Dauer (Sekunden)</th></tr><tbody id="vent"></tbody></table>
<h3><i style="background:var(--heat)"></i>Wasserheizung</h3>
<div class="row"><label>Solltemperatur °C<input type="number" name="waterSet" step="0.1" min="10" max="35"></label>
<label>Hysterese K<input type="number" name="waterHyst" step="0.1" min="0.1" max="5"></label></div>
<div style="font-size:12px;color:var(--mut);margin-top:6px">Heizung schaltet ein unter Soll − Hysterese und aus beim Erreichen der Solltemperatur.</div>
<h3><i style="background:var(--night)"></i>Nachtabsenkung Wasser</h3>
<label class="chk"><input type="checkbox" name="nightEn">aktiv</label>
<div class="row" style="margin-top:8px"><label>Start<input type="time" name="nightStart"></label><label>Ende<input type="time" name="nightEnd"></label>
<label>Solltemperatur °C<input type="number" name="nightSet" step="0.1" min="10" max="35"></label></div>
<div style="font-size:12px;color:var(--mut);margin-top:6px">Im Zeitraum Start–Ende regelt die Heizung auf diese Temperatur (gleiche Hysterese). Benötigt eine gültige Uhrzeit.</div>
<h3>Sensor-Korrektur (Offset)</h3>
<div class="row"><label>Lufttemperatur K<input type="number" name="airTempOfs" step="0.1" min="-10" max="10"></label>
<label>Luftfeuchte %<input type="number" name="airHumOfs" step="0.1" min="-20" max="20"></label>
<label>Wassertemperatur K<input type="number" name="waterTempOfs" step="0.1" min="-10" max="10"></label></div>
<div style="font-size:12px;color:var(--mut);margin-top:6px">Wird auf den Messwert addiert, z.&nbsp;B. −0,5 wenn der Sensor 0,5 °C zu viel anzeigt. Die Heizung regelt auf den korrigierten Wert.</div>
<h3>Bei Wassermangel</h3>
<label class="chk"><input type="checkbox" name="lowBlocksRain">Regen sperren</label>
<label class="chk"><input type="checkbox" name="lowBlocksHeat">Wasserheizung sperren</label>
<div style="margin-top:18px"><button class="btn">Speichern</button><span id="msg"></span></div>
</form>

<div class="card" id="net"><h2>WLAN &amp; Zugang</h2>
<div class="nst" id="nst">–</div>
<h3>WLAN wechseln</h3>
<div class="row"><label>Netzwerk<select id="nsel" onchange="if(this.value)$('nssid').value=this.value"><option value="">– erst suchen –</option></select></label>
<button type="button" class="btn sec" id="nscan" onclick="scan()">Suchen</button></div>
<div class="row" style="margin-top:8px"><label>WLAN-Name<input type="text" id="nssid" maxlength="32" autocapitalize="off" spellcheck="false"></label>
<label>WLAN-Passwort<input type="password" id="npass" maxlength="63" placeholder="unverändert" autocomplete="new-password"></label></div>
<div style="margin-top:12px"><button type="button" class="btn" onclick="wifiSave()">Verbinden</button></div>
<div class="nmsg" id="nmsg"></div>
<div class="hint">Das Board testet die neuen Daten bis zu 20 s lang. Klappt die Verbindung nicht, bleibt es im bisherigen WLAN.
Nach einem Wechsel ist es unter <span class="hn">…</span>.local im neuen WLAN erreichbar – diese Seite verliert dann ggf. die Verbindung.
Ohne WLAN öffnet es nach 1 min den Access-Point <b id="napn">…</b> mit dieser Seite unter http://192.168.4.1.</div>
<h3>Zugangsschutz</h3>
<div class="row"><label>Webinterface-Passwort (Benutzer „admin“)<input type="password" id="nweb" maxlength="63" placeholder="neues Passwort" autocomplete="new-password"></label>
<label>wiederholen<input type="password" id="nweb2" maxlength="63" autocomplete="new-password"></label></div>
<div class="row" style="margin-top:8px"><label>Access-Point-Passwort<input type="password" id="nap" maxlength="63" placeholder="unverändert" autocomplete="new-password"></label></div>
<div style="margin-top:12px;display:flex;gap:10px;flex-wrap:wrap"><button type="button" class="btn" onclick="authSave(false)">Passwörter speichern</button>
<button type="button" class="btn sec" id="nrm" onclick="authSave(true)">Webinterface-Passwort entfernen</button></div>
<div class="nmsg" id="amsg"></div>
<div class="hint">Passwort vergessen? Taster <b>IO0</b> auf dem Board im laufenden Betrieb 10 s gedrückt halten, bis die LED nach schnellem Blinken dauerhaft leuchtet
(nicht beim Einschalten drücken). Das entfernt das Webinterface-Passwort und setzt das Access-Point-Passwort auf den Standard zurück; alle anderen Einstellungen bleiben erhalten.</div>
</div>
</main>
<script>
const $=id=>document.getElementById(id),F=$('f');
const P2=n=>String(n).padStart(2,'0');
const toMin=s=>{const[a,b]=(s||'0:0').split(':');return(+a)*60+(+b)};
let sod=-1;
function slotRows(k,unit){let h='';for(let i=0;i<4;i++)h+=`<tr><td><input type="checkbox" name="${k}${i}e"></td>
<td><input type="time" name="${k}${i}s"></td><td><input type="number" name="${k}${i}d" min="1" max="${k=='r'?3600:86400}"></td></tr>`;
$(k=='r'?'rain':'vent').innerHTML=h}
slotRows('r','s');slotRows('v','s');
function showHead(h,d){$('title').textContent=h;$('desc').textContent=d;document.title=h+(d?' – '+d:'')}
async function loadCfg(){const c=await(await fetch('/api/config')).json();
F.tdesc.value=c.desc;showHead(c.host,c.desc);F.host.value=c.host;$('hostp').textContent=c.host;
F.nightEn.checked=c.nightEn;F.nightStart.value=c.nightStart;F.nightEnd.value=c.nightEnd;F.nightSet.value=c.nightSet;
F.lightOn.value=c.lightOn;F.lightOff.value=c.lightOff;
c.rain.forEach((s,i)=>{F['r'+i+'e'].checked=s.en;F['r'+i+'s'].value=s.start;F['r'+i+'d'].value=s.dur});
c.vent.forEach((s,i)=>{F['v'+i+'e'].checked=s.en;F['v'+i+'s'].value=s.start;F['v'+i+'d'].value=s.dur});
F.waterSet.value=c.waterSet;F.waterHyst.value=c.waterHyst;
F.airTempOfs.value=c.airTempOfs;F.airHumOfs.value=c.airHumOfs;F.waterTempOfs.value=c.waterTempOfs;
F.lowBlocksRain.checked=c.lowBlocksRain;F.lowBlocksHeat.checked=c.lowBlocksHeat;plan()}
async function save(e){e.preventDefault();const p=new URLSearchParams();
for(const el of F.elements){if(!el.name)continue;p.append(el.name,el.type=='checkbox'?(el.checked?1:0):el.value)}
$('msg').textContent='Speichere…';
try{const r=await fetch('/api/config',{method:'POST',body:p});if(!r.ok)throw await r.text();const c=await r.json();
if(c.restart){restarting(c.host);return}
$('msg').textContent='Gespeichert ✓';await loadCfg();poll()}catch(x){$('msg').textContent=typeof x=='string'&&x?x:'Fehler beim Speichern'}
setTimeout(()=>$('msg').textContent='',3000)}
function restarting(h){const url='http://'+h+'.local/',viaName=location.hostname.endsWith('.local');
$('msg').innerHTML=`Gespeichert ✓ – Board startet neu, neue Adresse: <a href="${url}">${url}</a>`;
setTimeout(()=>{if(viaName)location.href=url;else location.reload()},12000)}
function segs(start,dur){const s=start%1440,e=s+dur;return e<=1440?[[s,e]]:[[s,1440],[0,e-1440]]}
function plan(){const tr=[];
const lo=toMin(F.lightOn.value),lf=toMin(F.lightOff.value);
tr.push(['Licht','--light',lo==lf?[]:segs(lo,(lf-lo+1440)%1440)]);
const ns=toMin(F.nightStart.value),ne=toMin(F.nightEnd.value);
const nOn=F.nightEn.checked&&ns!=ne,col=(a,c)=>a.map(x=>[...x,c]);
tr.push(['Heizung','--light',nOn?col(segs(ne,(ns-ne+1440)%1440),'--light').concat(col(segs(ns,(ne-ns+1440)%1440),'--night')):[[0,1440]]]);
for(const[k,n,c,m]of[['r','Regen','--rain',1/60],['v','Lüftung','--vent',1/60]]){let a=[];
for(let i=0;i<4;i++)if(F[k+i+'e'].checked)a=a.concat(segs(toMin(F[k+i+'s'].value),(+F[k+i+'d'].value||0)*m));tr.push([n,c,a])}
let h='';for(const[n,c,a]of tr){h+=`<div class="track"><span class="lbl">${n}</span>`;
for(const[s,e,sc]of a)h+=`<div style="left:${s/14.4}%;width:${(e-s)/14.4}%;background:var(${sc||c})"></div>`;h+='</div>'}
h+='<div class="axis">';for(let t=0;t<=24;t+=3)h+=`<span style="left:${t/.24}%">${t}</span>`;h+='</div>';
if(sod>=0)h+=`<div id="now" style="left:calc((100% - 78px)*${sod/86400})"></div>`;$('plan').innerHTML=h}
F.addEventListener('input',plan);
const MODES=['Auto','Ein','Aus'];
async function override(r,m){await fetch(`/api/override?r=${r}&m=${m}`,{method:'POST'});poll()}
async function setTime(){await fetch('/api/time?epoch='+Math.floor(Date.now()/1000),{method:'POST'});poll()}
const fmt=(v,u,d=1)=>v==null?'–':v.toFixed(d).replace('.',',')+' '+u;
async function poll(){try{const s=await(await fetch('/api/status')).json();
$('clock').textContent=(s.timeValid?s.time:'Uhrzeit unbekannt')+(s.rssi?` · WLAN ${s.rssi} dBm`:'');
$('notime').style.display=s.timeValid?'none':'block';
$('at').textContent=fmt(s.airTemp,'°C');$('ah').textContent=fmt(s.airHum,'%',0);$('wt').textContent=fmt(s.waterTemp,'°C');
$('wts').textContent='Soll '+fmt(s.waterSetAct,'°C')+(s.night?' (Nacht)':'');
$('wl').textContent=s.waterLow?'NIEDRIG':'OK';$('wl').className=s.waterLow?'bad':'';$('wlt').className='tile'+(s.waterLow?' alarm':'');
$('outs').innerHTML=s.relays.map((r,i)=>`<div class="out"><span class="dot${r.on?' on':''}"></span>
<div class="n">${r.name} – <b>${r.on?'Ein':'Aus'}</b><small${r.reason.startsWith('Gesperrt')||r.reason=='Sensorfehler'?' class="bad"':''}>${r.reason}${r.left>=0?` (noch ${r.left} s)`:''}</small></div>
<div class="seg">${MODES.map((m,j)=>`<button class="${r.mode==j?'sel':''}" onclick="override(${i},${j})">${m}</button>`).join('')}</div></div>`).join('');
const ns=s.timeValid?s.sod:-1;if(ns!=sod){sod=ns;plan()}}catch(_){$('clock').textContent='Verbindung unterbrochen'}}
loadCfg();poll();setInterval(poll,3000);
// ---------------------------------------------------------------- WLAN & Zugang
let NW=null,wtTimer=null;
const esc=t=>String(t).replace(/[&<>\x22]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','\x22':'&quot;'})[c]);
async function loadNet(){try{NW=await(await fetch('/api/wifi')).json();
$('nst').innerHTML=(NW.connected?`WLAN: <b class="ok">verbunden</b> mit <b>${esc(NW.ssid)}</b> · ${NW.ip} · ${NW.rssi} dBm`
:`WLAN: <b class="bad">nicht verbunden</b> (${esc(NW.ssid)})`)+(NW.apActive?` · Access-Point <b>${esc(NW.apSsid)}</b> aktiv`:'')
+` · Webinterface-Passwort: ${NW.auth?'gesetzt':'<span class="bad">keins</span>'}`;
$('napn').textContent=NW.apSsid;$('nrm').style.display=NW.auth?'':'none';
if(!$('nssid').value)$('nssid').value=NW.ssid;
const t=NW.test,m=$('nmsg');
if(t=='testing'){m.textContent=`Verbinde mit „${NW.testSsid}“ …`;if(!wtTimer)wtTimer=setInterval(loadNet,2000)}
else{if(wtTimer){clearInterval(wtTimer);wtTimer=null;
m.textContent=t=='ok'?`Verbunden mit „${NW.ssid}“ (${NW.ip}) – gespeichert ✓`:t=='failed'?`Verbindung mit „${NW.testSsid}“ fehlgeschlagen – bisheriges WLAN bleibt aktiv.`:''}}
}catch(_){if(wtTimer)$('nmsg').textContent='Verbindung zum Board unterbrochen – es wechselt vermutlich gerade das WLAN. Bitte unter der neuen Adresse öffnen.'}}
document.querySelectorAll('.hn').forEach(e=>e.textContent=location.hostname.endsWith('.local')?location.hostname.slice(0,-6):'hostname');
async function scan(){const b=$('nscan'),sel=$('nsel');b.disabled=true;b.textContent='Suche …';
try{let r=await(await fetch('/api/scan?start=1')).json();
for(let i=0;r.running&&i<20;i++){await new Promise(z=>setTimeout(z,1000));r=await(await fetch('/api/scan')).json()}
sel.innerHTML=r.nets&&r.nets.length?'<option value="">– Netzwerk wählen –</option>'+r.nets.map(n=>`<option value="${esc(n.ssid)}">${esc(n.ssid)} (${n.rssi} dBm${n.open?', offen':''})</option>`).join('')
:'<option value="">keine Netzwerke gefunden</option>'}catch(_){sel.innerHTML='<option value="">Fehler bei der Suche</option>'}
b.disabled=false;b.textContent='Suchen'}
async function post(url,data,msg){const r=await fetch(url,{method:'POST',body:new URLSearchParams(data)});
if(!r.ok){$(msg).textContent=await r.text()||'Fehler';return null}return r.json()}
async function wifiSave(){const ssid=$('nssid').value.trim(),pass=$('npass').value;
if(!ssid){$('nmsg').textContent='Bitte WLAN-Name angeben';return}
if(ssid!=NW.ssid&&!pass&&!confirm(`„${ssid}“ ohne Passwort (offenes WLAN) verbinden?`))return;
if(await post('/api/wifi',{ssid,pass},'nmsg')){$('npass').value='';loadNet()}}
async function authSave(rm){const w=$('nweb').value,w2=$('nweb2').value,ap=$('nap').value,d={};
if(rm){if(!confirm('Webinterface-Passwort entfernen? Dann kann jeder im Netz die Steuerung bedienen.'))return;d.webpw=''}
else{if(w||w2){if(w!=w2){$('amsg').textContent='Passwörter stimmen nicht überein';return}d.webpw=w}
if(ap)d.appw=ap;if(!Object.keys(d).length){$('amsg').textContent='Nichts geändert';return}}
const r=await post('/api/auth',d,'amsg');if(!r)return;$('nweb').value=$('nweb2').value=$('nap').value='';
if('webpw' in d&&d.webpw){$('amsg').textContent='Gespeichert ✓ – Seite wird neu geladen, bitte mit „admin“ und dem neuen Passwort anmelden.';setTimeout(()=>location.reload(),2500)}
else{$('amsg').textContent='Gespeichert ✓';loadNet()}}
loadNet();setInterval(()=>{if(!wtTimer)loadNet()},15000);
// ---------------------------------------------------------------- Verlauf
const RANGES=[[6,'6 h'],[24,'24 h'],[48,'48 h'],[120,'5 Tage']];
const LANES=[['Licht','--light'],['Heizung','--heat'],['Lüftung','--vent'],['Regen','--rain']];
const DAYS=['So','Mo','Di','Mi','Do','Fr','Sa'];
let H=null,RANGE=48;
try{RANGE=+localStorage.getItem('range')||48}catch(_){}
function rngBtns(){$('rng').innerHTML=RANGES.map(([h,l])=>`<button type="button" class="${h==RANGE?'sel':''}" onclick="setRange(${h})">${l}</button>`).join('')}
function setRange(h){RANGE=h;try{localStorage.setItem('range',h)}catch(_){}rngBtns();drawHist()}
async function loadHist(){try{const b=await(await fetch('/api/history')).arrayBuffer(),d=new DataView(b);
const last=d.getUint32(0,true),n=d.getUint32(4,true),st=d.getUint32(8,true),rows=[];
if(last&&b.byteLength>=12+n*7)for(let k=0;k<n;k++){const o=12+k*7,f=d.getUint8(o+6);if(!(f&128))continue;
const v=i=>{const x=d.getInt16(o+i,true);return x==-32768?null:x/10};
rows.push({t:(last-n+1+k)*st,at:v(0),ah:v(2),wt:v(4),r:f&15})}
H={rows,st};drawHist()}catch(_){}}
function scale(lo,hi,c){let s,m;for(s of c){m=Math.floor(lo/s)*s;if(m+5*s>=hi)break}return[m,s]}
const nf=v=>String(+v.toFixed(1)).replace('.',',');
function drawHist(){const el=$('hist');if(!H)return;
const st=H.st,W=Math.max(el.clientWidth,280),L=48,R=34,T=8,CH=190,LH=12,LG=4,G=T+CH+14,LB=G+4*(LH+LG)-LG,Hh=LB+20;
const t1=Date.now()/1000,t0=t1-RANGE*3600,PW=W-L-R,x=t=>L+(t-t0)/(t1-t0)*PW;
const rs=H.rows.filter(r=>r.t+st>t0);
if(!rs.length){el.innerHTML='<div class="empty">Noch keine Daten für diesen Zeitraum – alle 5 Minuten wird ein Messpunkt gespeichert.</div>';return}
const tv=[],hv=[];for(const r of rs){if(r.at!=null)tv.push(r.at);if(r.wt!=null)tv.push(r.wt);if(r.ah!=null)hv.push(r.ah)}
const[tm,ts]=scale(tv.length?Math.min(...tv):20,tv.length?Math.max(...tv):25,[.5,1,2,5,10,20]);
const[hm_,hs]=scale(hv.length?Math.min(...hv):40,hv.length?Math.max(...hv):90,[2,5,10,20]);
const yT=v=>T+CH-(v-tm)/(5*ts)*CH,yH=v=>T+CH-(v-hm_)/(5*hs)*CH;
let g=`<defs><clipPath id="cp"><rect x="${L}" y="0" width="${PW}" height="${Hh}"/></clipPath></defs>`;
for(let i=0;i<=5;i++){const y=T+i*CH/5;g+=`<line x1="${L}" x2="${W-R}" y1="${y}" y2="${y}" class="g"/>
<text x="${L-5}" y="${y+3}" text-anchor="end">${nf(tm+(5-i)*ts)}°</text><text x="${W-R+5}" y="${y+3}">${nf(hm_+(5-i)*hs)}%</text>`}
let ti=RANGE<=6?1:RANGE<=24?3:RANGE<=48?6:12;if(W<520)ti*=2;
const d=new Date(t0*1000);d.setMinutes(0,0,0);
for(;d.getTime()/1000<=t1;d.setHours(d.getHours()+1)){const t=d.getTime()/1000,h=d.getHours();if(t<t0||h%ti)continue;
const X=x(t).toFixed(1),mid=!h;g+=`<line x1="${X}" x2="${X}" y1="${T}" y2="${LB}" class="${mid?'gm':'g'}"/>
<text x="${X}" y="${Hh-5}" text-anchor="middle">${mid?DAYS[d.getDay()]+' '+P2(d.getDate())+'.'+P2(d.getMonth()+1)+'.':P2(h)+':00'}</text>`}
LANES.forEach(([n,c],i)=>{const y=G+i*(LH+LG);g+=`<text x="${L-5}" y="${y+LH-2}" text-anchor="end">${n}</text>
<rect x="${L}" y="${y}" width="${PW}" height="${LH}" rx="2" class="lane"/>`;
let s=null,e=null;const bar=()=>{if(s==null)return;const a=Math.max(x(s),L),b=x(e);
g+=`<rect x="${a.toFixed(1)}" y="${y}" width="${Math.max(b-a,1.5).toFixed(1)}" height="${LH}" rx="2" style="fill:var(${c})"/>`};
for(const r of rs)if(r.r>>i&1){if(s!=null&&r.t==e)e+=st;else{bar();s=r.t;e=r.t+st}}bar()});
const path=(k,y)=>{let p='',pt=null;for(const r of rs){if(r[k]==null){pt=null;continue}
p+=(pt!=null&&r.t-pt<=st*1.5?'L':'M')+x(r.t+st/2).toFixed(1)+','+y(r[k]).toFixed(1);pt=r.t}return p};
g+=`<g clip-path="url(#cp)"><path d="${path('ah',yH)}" style="stroke:var(--c-ah)"/><path d="${path('wt',yT)}" style="stroke:var(--c-wt)"/>
<path d="${path('at',yT)}" style="stroke:var(--c-at)"/></g><line id="hx" y1="${T}" y2="${LB}"/>`;
el.innerHTML=`<svg width="${W}" height="${Hh}">${g}</svg><div class="tip" id="tip"></div>`;
const sv=el.firstChild,tip=$('tip'),hx=$('hx');
const show=ev=>{const px=ev.clientX-sv.getBoundingClientRect().left;if(px<L||px>W-R){hide();return}
const t=t0+(px-L)/PW*(t1-t0),r=rs.find(r=>t>=r.t&&t<r.t+st);if(!r){hide();return}
const X=x(r.t+st/2);hx.setAttribute('x1',X);hx.setAttribute('x2',X);hx.style.display='block';
const dt=new Date(r.t*1000),on=LANES.filter((_,i)=>r.r>>i&1).map(l=>l[0]);
tip.innerHTML=`<b>${DAYS[dt.getDay()]} ${P2(dt.getDate())}.${P2(dt.getMonth()+1)}. ${P2(dt.getHours())}:${P2(dt.getMinutes())}</b><br>
Luft: ${fmt(r.at,'°C')} · ${fmt(r.ah,'%',0)}<br>Wasser: ${fmt(r.wt,'°C')}<br>Ein: ${on.length?on.join(', '):'–'}`;
tip.style.display='block';const tw=tip.offsetWidth;tip.style.left=(X+12+tw>W?X-12-tw:X+12)+'px'};
const hide=()=>{tip.style.display='none';hx.style.display='none'};
sv.addEventListener('pointermove',show);sv.addEventListener('pointerdown',show);sv.addEventListener('pointerleave',hide)}
rngBtns();loadHist();setInterval(loadHist,60000);
let rsz;window.addEventListener('resize',()=>{clearTimeout(rsz);rsz=setTimeout(drawHist,150)});
</script></body></html>)HTML";
