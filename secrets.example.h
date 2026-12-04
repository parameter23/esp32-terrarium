// Vorlage: als secrets.h kopieren und eigene Zugangsdaten eintragen.
// WLAN- und AP-Daten sind nur Startwerte – im Webinterface änderbar, dann im Flash gespeichert.
#pragma once
const char* WIFI_SSID = "MeinWLAN";
const char* WIFI_PASS = "MeinWLANPasswort";
const char* AP_PASS   = "terrarium";   // Access-Point-Passwort, mind. 8 Zeichen
const char* OTA_PASS  = "bitte-aendern"; // Passwort für Updates über WLAN (OTA)
