# Terrarium-Steuerung (ESP32)

Steuerung für ein Terrarium auf Basis des **ESP32_Relay X4 v1.1** (ESP32 mit vier Relais) und einem Webinterface im Browser.

![ESP32_Relay X4 v1.1](esp32-relayx4.webp)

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
- **Netzwerk:** Uhrzeit per NTP (mit Sommerzeit). Hostname und eine Beschreibung (max. 20 Zeichen) sind im Webinterface einstellbar. Updates gehen auch per OTA über WLAN.

## Verdrahtung

| Bauteil | Anschluss |
|---|---|
| SHT30 | I²C: SDA = GPIO21, SCL = GPIO22, 3,3 V |
| DS18B20 | GPIO4, 4,7 kΩ Pull-up nach 3,3 V |
| Schwimmerschalter | GPIO27 gegen GND (geschlossen = Wasser OK) |
| Status-LED | GPIO23: Dauerlicht = WLAN ok, Blinken = Wassermangel |

### Spannungsregler für die Pumpe

Die Kreiselpumpe für den Filter hängt über einen einstellbaren LM317-Regler an 12 V. Mit dem Trimmer P1 lässt sich die Pumpenspannung einstellen.
Der ElKo C2 sorgt für eine hohe Anfangsspannung, die nach ca. einer Sekunde auf einen einstellbaren Wert absinkt. Dadurch lassen sich die Billigen Kreiselpumpen sehr leise betreiben und und laufen auch bei niedriger Spannung sicher an. 

![Spannungsregler für die Pumpe (LM317)](Spannungsregler_Pumpe.png)

## Installation

1. Benötigte Bibliotheken installieren: **OneWire**, **DallasTemperature**, **Adafruit SHT31 Library**. Board-Paket: esp32 (getestet mit Core 3.3.12).
2. `secrets.example.h` nach `secrets.h` kopieren und WLAN- sowie OTA-Zugangsdaten eintragen. Die WLAN-Daten sind nur Startwerte, später lässt sich das WLAN im Webinterface wechseln.
3. Kompilieren und hochladen, z. B. mit arduino-cli:
   ```sh
   arduino-cli compile --fqbn esp32:esp32:esp32 --upload -p /dev/ttyUSB0 .
   ```
4. Im Browser `http://terrarium.local` öffnen. Die IP-Adresse steht alternativ im seriellen Monitor (115200 Baud).

## WLAN und Zugangsschutz

- **WLAN wechseln:** Im Webinterface unter „WLAN & Zugang“ nach Netzwerken suchen, eines auswählen und das Passwort eingeben. Das Board testet die neuen Daten bis zu 20 s lang. Nur bei Erfolg werden sie gespeichert, sonst bleibt das bisherige WLAN aktiv. Die Daten liegen im Flash und überstehen Firmware-Updates.
- **Ohne WLAN**, zum Beispiel nach einem Umzug: Nach 1 min öffnet das Board den Access-Point **„Terrarium-XXXX“** (XXXX = Ende der MAC-Adresse, Passwort = `AP_PASS`). Nach dem Verbinden öffnet sich auf dem Handy automatisch die Einrichtungsseite, sonst http://192.168.4.1 aufrufen. Dort das neue WLAN einstellen. Der Access-Point schaltet sich 1 min nach erfolgreicher Verbindung ab. Die Steuerung läuft die ganze Zeit weiter.
- **Webinterface-Passwort:** optional, Benutzer `admin`. Es schützt alle Seiten. Die Übertragung erfolgt unverschlüsselt per HTTP Basic Auth und ist deshalb nur für das Heimnetz gedacht.
- **Passwort vergessen:** Den Taster **IO0** auf dem Board **im laufenden Betrieb** 10 s gedrückt halten. Die LED blinkt erst schnell und leuchtet dann dauerhaft. Das entfernt das Webinterface-Passwort und setzt das Access-Point-Passwort auf `AP_PASS` zurück. Alle anderen Einstellungen bleiben erhalten. IO0 **nicht beim Einschalten** gedrückt halten, sonst startet das Board im Programmiermodus.
- **Serieller Monitor** (115200 Baud): `status`, `reset-password` (wie der Taster), `wifi-reset` (WLAN-Daten aus `secrets.h` verwenden), `help`.

## Lizenz

MIT – siehe [LICENSE](LICENSE).
