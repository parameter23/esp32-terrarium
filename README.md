# Terrarium-Steuerung (ESP32)

Steuerung für ein Terrarium auf Basis des **ESP32_Relay X4 v1.1** (ESP32 mit vier Relais) und einem Webinterface im Browser.

![ESP32_Relay X4 v1.1](ESP32_Relay-x4_V1.1-303E32AC411.DEeyMvMD_Z2doBXx.webp)

## Funktionen

| Relais | GPIO | Funktion |
|---|---|---|
| K1 | 32 | **Beleuchtung**: feste Ein- und Ausschaltzeit |
| K2 | 33 | **Wasserheizung**: Thermostat mit Hysterese, optionale **Nachtabsenkung** (Start, Ende, Solltemperatur) |
| K3 | 25 | **Belüftung**: 4 Startzeiten mit Dauer |
| K4 | 26 | **Regen (Pumpe)**: 4 Startzeiten mit Dauer |

- **Sensoren:** SHT30 (Lufttemperatur und -feuchte), DS18B20 (Wassertemperatur), Schwimmerschalter (Wasserstand). Für jeden Messwert ist ein Korrekturwert (Offset) einstellbar.
- **Sicherheit:** Bei Wassermangel lassen sich Regen und Heizung sperren. Der Schwimmerschalter ist fail-safe: Ein Kabelbruch wird als Wassermangel gemeldet.
- **Webinterface:** Messwerte, Schaltzustände, Handbetrieb (Auto/Ein/Aus), Tagesplan, Verlauf der letzten 5 Tage als Diagramm sowie alle Einstellungen.
- **Verlauf:** Alle 5 Minuten ein Messpunkt, im RAM gehalten und stündlich im Flash (LittleFS) gesichert.
- **Netzwerk:** Uhrzeit per NTP (mit Sommerzeit). Hostname und eine Beschreibung (max. 20 Zeichen) sind im Webinterface einstellbar. Ohne WLAN öffnet das Board einen eigenen Access-Point „Terrarium“ (http://192.168.4.1). Updates gehen auch per OTA über WLAN.

## Verdrahtung

| Bauteil | Anschluss |
|---|---|
| SHT30 | I²C: SDA = GPIO21, SCL = GPIO22, 3,3 V |
| DS18B20 | GPIO4, 4,7 kΩ Pull-up nach 3,3 V |
| Schwimmerschalter | GPIO27 gegen GND (geschlossen = Wasser OK) |
| Status-LED | GPIO23: Dauerlicht = WLAN ok, Blinken = Wassermangel |

## Installation

1. Benötigte Bibliotheken installieren: **OneWire**, **DallasTemperature**, **Adafruit SHT31 Library**. Board-Paket: esp32 (getestet mit Core 3.3.12).
2. `secrets.example.h` nach `secrets.h` kopieren und WLAN- sowie OTA-Zugangsdaten eintragen.
3. Kompilieren und hochladen, z. B. mit arduino-cli:
   ```sh
   arduino-cli compile --fqbn esp32:esp32:esp32 --upload -p /dev/ttyUSB0 .
   ```
4. Im Browser `http://terrarium.local` öffnen. Die IP-Adresse steht alternativ im seriellen Monitor (115200 Baud).

## Lizenz

MIT – siehe [LICENSE](LICENSE).
