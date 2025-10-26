/*!
 * @file config.h
 * @author Anhaltiner
 * @brief Zentrale Konfigurationsdatei für das ESP32 DSC Teleskop Interface
 * @date 2025-10-26
 */
#ifndef CONFIG_H
#define CONFIG_H

// Optional wurde auf der Leiterplatte GPIO16 / GPOI17 (UART2) für ein HC-05 Bluetooth Modul verdrahtet,
// was derzeit nicht benutzt wird

// =================================================================
// DEBUG-EINSTELLUNGEN
// =================================================================
#define DEBUG_MODE 1 // Setze auf 1 für USB-Debug-Ausgabe, 0 zum Deaktivieren

// =================================================================
// 0. PROTOKOLL-AUSWAHL
// =================================================================
// WICHTIG: Wählen Sie hier das primäre Protokoll für Zeit/Ort und 
//          konfliktierende Befehle.
//
// 0 = LX200_MODE / ASCOM: (Empfohlen für SkySafari / ältere Apps)
//     - Aktiviert textbasierte LX200-Zeit/Ort-Befehle (:Sg, :St, :SL...).
//     - Aktiviert die Längengrad-Bug-Workarounds.
//     - 'V' = SkySafari Version, 'H' = SkySafari Resolution, 'h' = ASCOM.
//
// 1 = NEXSTAR_MODE: (Empfohlen für neue Stellarium-Versionen)
//     - Aktiviert binäre NexStar-Zeit/Ort-Befehle (w, W, h, H).
//     - 'V' = NexStar Version, 'h' = NexStar Get Time, 'H' (1-Byte) ist inaktiv.

#define PROTOCOL_MODE 0 // 0 = LX200 Ascom MODE, 1 = NEXSTAR MODE

// =================================================================
// I. PIN-KONFIGURATION
// =================================================================

// Altitude - Höhenwinkel
#define PIN_ENCODER_ALT_A 23
#define PIN_ENCODER_ALT_B 22

// Azimuth - Stundenwinkel
#define PIN_ENCODER_AZI_A 21
#define PIN_ENCODER_AZI_B 19

// =================================================================
// II. ENCODER- & MECHANIK-KONFIGURATION
// =================================================================

// Define the number of pulses that your encoder (1 and 2) gives by turn, and multiply by 4
// In my case: 600 x 15 x 4  (600 pulses by turn; 15 is the gear ratio)
// Gesamtimpulse für eine 360°-Umdrehung der Teleskop-Achse (inkl. Getriebe)
// HINWEIS: Diese Werte müssen für Ihr Teleskop genau kalibriert werden!
#define PULSES_FOR_360_DEG_ALTITUDE 110680L
#define PULSES_FOR_360_DEG_AZIMUTH  34500L

// Standard-Entprellzeit für die Encoder in Mikrosekunden.
// Mechanische Encoder: ~1000, Optische Encoder: 0-200.
#define ENCODER_DEBOUNCE_TIME_US 500

// =================================================================
// III. TELESKOP- & STANDORT-KONFIGURATION
// =================================================================

// Informationen, die an Planetariums-Software gesendet werden
const char TelescopeProductName[] PROGMEM    = "TelescopeDSC";
const char TelescopeFirmwareNumber[] PROGMEM = "02.1";
const char TelescopeFirmwareDate[] PROGMEM   = "Okt 26 2025";
const char TelescopeFirmwareTime[] PROGMEM   = "18:00:00";
const char ScopeAlignmentStatus[] PROGMEM    = "AN2";  // A=AltAz, N=not tracking, 2=two star aligned

// Standard-Standort (wird bei Verbindung mit App überschrieben)
// Koordinaten für Dessau
#define DEFAULT_LAT_HH 51    // nördliche Breite = positiv
#define DEFAULT_LAT_MM 50
#define DEFAULT_LAT_SS 19

#define DEFAULT_LONG_HH 12   // östliche Länge = positiv
#define DEFAULT_LONG_MM 14
#define DEFAULT_LONG_SS 44

// UTC-Offset für die Standard-Zeitzone (Winterzeit = 1.0, Sommerzeit = 2.0)
#define DEFAULT_UTC_OFFSET 2.0F

// =================================================================
// IV. BLUETOOTH EINSTELLUNGEN
// =================================================================

// Name des Bluetooth-Geräts
#define BLUETOOTH_DEVICE_NAME "TelescopeDSC_BT"
// Länge des seriellen Empfangspuffers - es gibt im LX200 Protokoll Szenarien, wo 16 Byte überschritten werden
#define UART_BUFFER_LENGTH 32

// =================================================================
// V. BLUETOOTH LE EINSTELLUNGEN
// =================================================================
#define BLE_DEVICE_NAME "TelescopeDSC_BLE"

// Eindeutige UUIDs für den BLE Service (z.B. Nordic UART Service)
#define BLE_SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

// =================================================================
// VI. WI-FI AP EINSTELLUNGEN
// =================================================================
#define WIFI_AP_SSID "TelescopeDSC_WiFi"
#define WIFI_AP_PASSWORD "12345678" // Passwort muss mind. 8 Zeichen lang sein
#define WIFI_TCP_PORT 4030          // Standard-Port für SkySafari / LX200 / ASCOM Protokoll
// Standard IP: 192.168.4.1 -> wird immer erst mal so gesetzt

// =================================================================
// VII. GPS-KONFIGURATION (optionaler Anschluß)
// =================================================================
#define PIN_GPS_RX 26 // Verbinden mit TX des GPS-Moduls
#define PIN_GPS_TX 27 // Verbinden mit RX des GPS-Moduls
#define GPS_BAUD_RATE 9600

#endif // CONFIG_H