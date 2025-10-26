/*
MIT License

Copyright (c) [2025] [Anhaltiner]

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

/*!
 * @file Teleskop_DSC.ino
 * @brief Hauptprogramm für das ESP32 Teleskop Digital Setting Circles Interface.
 * @details Diese Firmware liest zwei Quadratur-Encoder aus und stellt die
 * Position des Teleskops über verschiedene Protokolle und Kanäle bereit.
 * VERSION 2.1: Implementiert eine Zustandsmaschine für exklusive
 * Verbindungen (BT Classic, BLE oder WLAN). Nur der erste verbundene
 * Kanal bleibt aktiv, die anderen werden zur Stabilisierung abgeschaltet.
 * Als Protokolle wurden das einfache SkySafari , Nexstar , LX200 und Ascom Protokoll implementiert.
 * UART0 wird über USB Anschluß des Boards als Debug Schnittstelle benutzt.
 *
 * Optional kann auch ein GPS-Modul vom Typ GY-NEO6mv2 an UART1 angeschlossen werden.
 *
 * Beachte: ESP32 Dev Module -> Partition Scheme - no OTA (2MB APP /2MB SPIFFS), andernfalls Flash zu klein
 *
 * Hinweis:
 * Es ist leider derzeit am zuverlässigsten, SkySafari 7 Pro (7.6.4.0) im PROTOCOL_MODE 0 (LX200) und Stellarium (1.15.1) im PROTOCOL_MODE 1 (NexStar) zu betreiben.
 * Beide Apps weisen derzeit Protokollmängel in der Anbindung von Teleskopen auf. Dashalb wurden auch spezielle Anpassungen im jeweiligen Protokoll getätigt.
 *
 * @version 2.1
 * @author Anhaltiner
 * @date 2025-10-26
 */

// Eigene Header
#include "config.h"

// Bibliotheken
#include <time.h>
#include <Preferences.h>
#include "BluetoothSerial.h"
#include <TinyGPS++.h>        // Bibliothek von M.Hart TinyGPSPlus 1.0.3 benutzt
#include <HardwareSerial.h>
#include <WiFi.h>
#include "esp_bt.h" // Bibliothek aus dem ESP-Framework für direkten Zugriff auf Bluetooth-Geräteeinstellungen ab Boardversionen ESP32 3.x von Espressif

// Bibliotheken für BLE
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLE2902.h>

// =================================================================
// ZENTRALE KONSTANTE FÜR DEN IDLE-TIMEOUT - Neustart des ESP32
// =================================================================
const unsigned long RESTART_TIMEOUT_MS = 30000UL; // Timeout in Millisekunden (30 Sekunden)
unsigned long timeEnteredWaitingState = 0;

// =================================================================
// NEU: ZUSTANDS-MASCHINE FÜR DIE KOMMUNIKATION
// =================================================================
enum ConnectionState {
  WAITING_FOR_CONNECTION,
  WIFI_ACTIVE,
  BT_CLASSIC_ACTIVE,
  BLE_ACTIVE
};
ConnectionState currentState = WAITING_FOR_CONNECTION;

// =================================================================
// NEU: BLUETOOTH LE OBJEKTE UND DEFINITIONEN
// =================================================================
BLEServer* pServer = NULL;
BLECharacteristic* pTxCharacteristic = NULL;
volatile bool bleClientConnected = false; // Flag wird von Callbacks gesetzt

// Bluetooth-Check
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Please run `make menuconfig` to and enable it
#endif

// WiFi & TCP Server Objekte
WiFiServer tcpServer(WIFI_TCP_PORT); // Ein einziger Server auf dem Standard-Port
WiFiClient tcpClient;                // Ein einziger Client für alle WLAN-Verbindungen
String wifiCommandBuffer = "";
String btCommandBuffer = "";

// GPS Objekte
TinyGPSPlus gps;
HardwareSerial SerialGPS(1); // GPS an UART1

// Status-Flag für gültige GPS-Daten
volatile bool gpsHasFix = false;

// =================================================================
// Funktions-Prototypen (Vorwärtsdeklarationen)
// =================================================================
void updateLocationDependentVariables();
void setLocalTime(int hour, int minute, int second, int day, int month, int year);
void handleClient(Stream &client);
void handleBT();
void handleWIFI();
void handleGPS();
String handleNexstarCommand(String command);
String ParsingLX200(String command);
String processCommand(String command);
void calculateSiderealTime();
void printEncoderValueBT(long val);
void setupBLE();
void deactivateOtherServices(ConnectionState activeState);
void runCoreTasks();

// =================================================================
// GLOBALE VARIABLEN FÜR DIE ENCODER-AUSWERTUNG
// =================================================================
volatile long EncoderValueAlt = 0;
volatile int lastEncoderValueAlt = 0;
volatile long EncoderValueAzi = 0;
volatile int lastEncoderValueAzi = 0;

// =================================================================
// Globale Objekte und Variablen
// =================================================================
Preferences preferences;
BluetoothSerial SerialBT;
const double pi = 3.14159265358979324;
double cos_phi, sin_phi;
long TSL;
long Az_tel_s, Alt_tel_s;
long AR_tel_s = 0, DEC_tel_s = 0;

// Variablen für die Synchronisation
long targetAR_s = 0, targetDEC_s = 0;
long encoderAltOffset = 0, encoderAziOffset = 0;

// Variablen für die Zeit- Synchronisation
int temp_hr = -1, temp_mi = -1, temp_sec = -1;
int temp_d = -1, temp_mnth = -1, temp_yr = -1;

char BufferUART[UART_BUFFER_LENGTH];
char txAR[10];
char txDEC[16];

int latHH, latMM, latSS;
int longHH, longMM, longSS;
int hr, mi, sec, d, mnth, yr;
float utc;

struct tm timeinfo;

const unsigned long LOOP_INTERVAL_MS = 20; // 50Hz Loop-Rate

// =================================================================
// NEU: BLE CALLBACK-KLASSEN
// =================================================================
/**
 * @class MyServerCallbacks
 * @brief Behandelt Verbindungs- und Trennungsereignisse des BLE-Servers.
 */
class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
      bleClientConnected = true;
      #if DEBUG_MODE == 1
        Serial.println("[DEBUG BLE] Client verbunden");
      #endif
    }
    void onDisconnect(BLEServer* pServer) {
      bleClientConnected = false;
      #if DEBUG_MODE == 1
        Serial.println("[DEBUG BLE] Client getrennt");
      #endif
    }
};

/**
 * @class MyCharacteristicCallbacks
 * @brief Behandelt Schreib-Anfragen von der Client-App auf die RX-Characteristic.
 * Diese Version ist voll ausgestattet und nutzt die zentrale Parser-Logik.
 */
class MyCharacteristicCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pCharacteristic) {
    String rxValue = pCharacteristic->getValue();

    if (rxValue.length() > 0) {
      #if DEBUG_MODE == 1
        Serial.printf("[DEBUG BLE] <--- ANFRAGE: %s\n", rxValue.c_str());
      #endif

      // 1. Übergebe den kompletten Befehl an die universelle Verarbeitungsfunktion
      String response = processCommand(rxValue);

      // 2. Wenn eine Antwort generiert wurde, sende sie zurück
      if (response.length() > 0) {
        pTxCharacteristic->setValue(response.c_str());
        pTxCharacteristic->notify();
        #if DEBUG_MODE == 1
          Serial.printf("[DEBUG BLE] ---> ANTWORT: %s", response.c_str());
        #endif
      }
    }
  }
};

// =================================================================
// Encoderauswertung mittels ISR
// =================================================================
IRAM_ATTR void isrEncoderAlt() {
  int encoded = (digitalRead(PIN_ENCODER_ALT_A) << 1) | digitalRead(PIN_ENCODER_ALT_B);
  int sum  = (lastEncoderValueAlt << 2) | encoded;
  
  if (sum == 0b1101 || sum == 0b0100 || sum == 0b0010 || sum == 0b1011) {
    EncoderValueAlt = EncoderValueAlt + 1;
  }
  if (sum == 0b1110 || sum == 0b0111 || sum == 0b0001 || sum == 0b1000) {
    EncoderValueAlt = EncoderValueAlt - 1;
  }
  
  lastEncoderValueAlt = encoded;
}

IRAM_ATTR void isrEncoderAzi() {
  int encoded = (digitalRead(PIN_ENCODER_AZI_A) << 1) | digitalRead(PIN_ENCODER_AZI_B);
  int sum  = (lastEncoderValueAzi << 2) | encoded;

  if (sum == 0b1101 || sum == 0b0100 || sum == 0b0010 || sum == 0b1011) {
    EncoderValueAzi = EncoderValueAzi + 1;
  }
  if (sum == 0b1110 || sum == 0b0111 || sum == 0b0001 || sum == 0b1000) {
    EncoderValueAzi = EncoderValueAzi - 1;
  }
  
  lastEncoderValueAzi = encoded;
}

// =================================================================
// SETUP
// =================================================================
void setup() {
  // --- 1. Hardware-Initialisierung (Pins, Interrupts) ---
  pinMode(PIN_ENCODER_ALT_A, INPUT_PULLUP);
  pinMode(PIN_ENCODER_ALT_B, INPUT_PULLUP);
  pinMode(PIN_ENCODER_AZI_A, INPUT_PULLUP);
  pinMode(PIN_ENCODER_AZI_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_ALT_A), isrEncoderAlt, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_ALT_B), isrEncoderAlt, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_AZI_A), isrEncoderAzi, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_AZI_B), isrEncoderAzi, CHANGE);
  

  Serial.begin(115200); // USB-Kommunikation für Debugging
  #if DEBUG_MODE == 1
    Serial.println("\n--- Debug-Modus Aktiviert ---");
    Serial.println("[SETUP] System startet im Zustand: WAITING_FOR_CONNECTION");
  #endif

  // --- 2. Starten ALLER Kommunikationsdienste ---
  // A) Bluetooth Classic
  SerialBT.begin(BLUETOOTH_DEVICE_NAME);
  #if DEBUG_MODE == 1
    Serial.printf("[SETUP] Bluetooth Dienst '%s' gestartet. \n", BLUETOOTH_DEVICE_NAME);
  #endif

  // --- KORREKTE IMPLEMENTIERUNG FÜR VERSION 3.x ESP32 Boards ---
  #if DEBUG_MODE == 1
    Serial.println("[SETUP] Setze Bluetooth Class of Device (CoD)...");
  #endif
  // 1. Erstelle eine Variable vom Typ der CoD-Struktur
  esp_bt_cod_t cod;
  // 2. Setze die Felder der Struktur
  cod.major = ESP_BT_COD_MAJOR_DEV_PERIPHERAL; // Haupt-Typ: Peripheriegerät
  cod.minor = 0x04;                            // Unter-Typ: Experimentell für astronomische Geräte
  cod.service = ESP_BT_COD_SRVC_OBJ_TRANSFER;  // Dienste: Objekt-Transfer-Dienst
  // 3. Übergebe die komplette Struktur (als Wert, nicht als Pointer) an die Funktion
  esp_err_t ret = esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_ALL);
  #if DEBUG_MODE == 1
  if (ret == ESP_OK) {
    Serial.println("[SETUP] Bluetooth CoD erfolgreich gesetzt");
  } else {
    Serial.printf("[SETUP] Fehler beim Setzen der CoD: %d\n", ret);
  }
  #endif
  // -----------------------------------------------------------------

  // C) Bluetooth LE
  setupBLE();
  #if DEBUG_MODE == 1
    Serial.printf("[SETUP] Bluetooth LE Server '%s' gestartet. \n", BLE_DEVICE_NAME);
  #endif

  // C) WLAN Access Point
  #if DEBUG_MODE == 1
    Serial.printf("[SETUP] Erstelle WiFi Access Point '%s'...\n", WIFI_AP_SSID);
  #endif
  WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD);
  #if DEBUG_MODE == 1
    Serial.print("[SETUP] AP IP-Adresse: ");
    Serial.println(WiFi.softAPIP());
  #endif
  tcpServer.begin();
  #if DEBUG_MODE == 1
    Serial.printf("[SETUP] Kombinierter TCP-Server auf Port %d gestartet.\n", WIFI_TCP_PORT);
  #endif

  // --- 3. Initialisierung von GPS, Zeit und Standort ---
  SerialGPS.begin(GPS_BAUD_RATE, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  latHH = DEFAULT_LAT_HH;
  latMM = DEFAULT_LAT_MM;
  latSS = DEFAULT_LAT_SS;
  longHH = DEFAULT_LONG_HH;
  longMM = DEFAULT_LONG_MM;
  longSS = DEFAULT_LONG_SS;
  utc = DEFAULT_UTC_OFFSET;

  configTime(3600 * 1, 3600, "pool.ntp.org");
  setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1);
  tzset();
  setLocalTime(18, 0, 0, 26, 10, 2025);  // Stellen des Systemtimers mit default Werten

  updateLocationDependentVariables();
}

// =================================================================
// LOOP (komplett strukturiert als Zustands-Maschine)
// =================================================================
void loop() {
  unsigned long loopStartTime = millis();

  WiFiClient newWifiClient; 

  switch (currentState) {
    
    case WAITING_FOR_CONNECTION:
      handleGPS(); // GPS-Daten immer verarbeiten, auch im Wartezustand
      // Timeout-Logik für den Neustart
      if (timeEnteredWaitingState > 0 && (millis() - timeEnteredWaitingState > RESTART_TIMEOUT_MS)) {
        #if DEBUG_MODE == 1
          Serial.println("[SYSTEM] Timeout im Wartezustand erreicht. Starte neu, um alle Dienste anzubieten...");
        #endif
        delay(1000);
        ESP.restart();
      }

      newWifiClient = tcpServer.accept();
      if (newWifiClient) {
        if (tcpClient && tcpClient.connected()) {
          tcpClient.stop();
        }
        tcpClient = newWifiClient;
        tcpClient.setTimeout(50);

        #if DEBUG_MODE == 1
          Serial.println(">>> WLAN-Client verbunden! Wechsle zu WIFI_ACTIVE. <<<");
        #endif
        currentState = WIFI_ACTIVE;
        deactivateOtherServices(currentState);
      }
      else if (SerialBT.hasClient()) {
        SerialBT.setTimeout(50);
        #if DEBUG_MODE == 1
          Serial.println(">>> Bluetooth Classic Client verbunden! Wechsle zu BT_CLASSIC_ACTIVE. <<<");
        #endif
        currentState = BT_CLASSIC_ACTIVE;
        deactivateOtherServices(currentState);
      } 
      else if (bleClientConnected) {
        #if DEBUG_MODE == 1
          Serial.println(">>> Bluetooth LE Client verbunden! Wechsle zu BLE_ACTIVE. <<<");
        #endif
        currentState = BLE_ACTIVE;
        deactivateOtherServices(currentState);
      }
      break;

    case WIFI_ACTIVE:
      runCoreTasks();
      handleWIFI();
      if (!tcpClient || !tcpClient.connected()) {
        #if DEBUG_MODE == 1
          Serial.println(">>> WLAN-Client getrennt. Gehe zurück in den Wartezustand. <<<");
        #endif
        tcpClient.stop(); // Client-Objekt sauber schließen
        currentState = WAITING_FOR_CONNECTION;
        timeEnteredWaitingState = millis(); // Zeitstempel setzen für Restart ESP32
      }
      break;

    case BT_CLASSIC_ACTIVE:
      runCoreTasks();
      handleBT();
      if (!SerialBT.connected()) {
        #if DEBUG_MODE == 1
          Serial.println(">>> BT Classic Client getrennt. Gehe zurück in den Wartezustand. <<<");
        #endif
        currentState = WAITING_FOR_CONNECTION;
        timeEnteredWaitingState = millis(); // Zeitstempel setzen für Restart ESP32
      }
      break;

    case BLE_ACTIVE:
      runCoreTasks();
      if (!bleClientConnected) {
        #if DEBUG_MODE == 1
          Serial.println(">>> BLE Client getrennt. Gehe zurück in den Wartezustand. <<<");
        #endif
        // Die Advertising-Funktion läuft im Hintergrund weiter, 
        // wir müssen nur den Zustand ändern.
        currentState = WAITING_FOR_CONNECTION;
        timeEnteredWaitingState = millis(); // Zeitstempel setzen für Restart ESP32
      }
      break;
  }
  
  // =================================================================
  // Loop-Ratensteuerung (MODIFIZIERT FÜR WLAN-STABILITÄT)
  // =================================================================
  if (currentState == WIFI_ACTIVE) {
    // Im WLAN-Modus verwenden wir eine feste, kleine Pause, um dem WiFi-Stack 
    // garantiert Zeit zum Arbeiten zu geben. Dies erhöht die Stabilität drastisch.
    delay(5); 
  }
  else if (currentState == BT_CLASSIC_ACTIVE || currentState == BLE_ACTIVE) {
    // Für die weniger anspruchsvollen Bluetooth-Modi behalten wir die präzise 50Hz-Rate bei.
    unsigned long loopTime = millis() - loopStartTime;
    if (loopTime < LOOP_INTERVAL_MS) {
      delay(LOOP_INTERVAL_MS - loopTime);
    }
  } 
  else { // WAITING_FOR_CONNECTION
    delay(100); 
  }
}

// =================================================================
// HILFSFUNKTIONEN FÜR DIE ZUSTANDS-MASCHINE
// =================================================================

/**
 * @brief Führt die astronomischen Kernberechnungen aus.
 * @details Diese Funktion wurde aus der loop() ausgelagert, um den Code
 * übersichtlicher zu machen. Sie wird in jedem aktiven Kommunikations-Zustand aufgerufen.
 */
void runCoreTasks() {
  handleGPS();
  updateTimeVariables();
  calculateSiderealTime();
  read_sensors();
  AZ_to_EQ();
}

/**
 * @brief Deaktiviert ungenutzte Dienste intelligent. (FINALE, STABILE VERSION)
 * @details Diese Version fährt den Bluetooth-Stack im WLAN-Modus "sanft" herunter,
 * um Hardware-Konflikte und WLAN-Abbrüche zu vermeiden.
 * @param activeState Der Zustand, der aktiv bleiben soll.
 */
void deactivateOtherServices(ConnectionState activeState) {
  #if DEBUG_MODE == 1
    Serial.println("[SYSTEM] Deaktiviere ungenutzte Dienste intelligent...");
  #endif

  if (activeState == WIFI_ACTIVE) {
    #if DEBUG_MODE == 1
      // Diese Nachricht bestätigt, dass die korrekte, sanfte Methode verwendet wird
      Serial.println("  > WLAN aktiv. Schalte Bluetooth-Dienste ab (sanfte Methode)...");
    #endif
    
    // Wir beenden nur die High-Level-Dienste, um den Controller nicht zu stören.
    SerialBT.end(); 
    BLEDevice::deinit(true);

    // Diese Befehle bleiben auskommentiert, da sie die WLAN-Stabilität beeinträchtigen.
    // esp_bt_controller_disable();
    // esp_bt_controller_deinit();
  } 
  else if (activeState == BT_CLASSIC_ACTIVE) {
    #if DEBUG_MODE == 1
      Serial.println("  > BT Classic aktiv. Schalte WLAN und BLE Advertising ab...");
    #endif
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    tcpServer.stop();
    
    if (pServer != NULL) {
        BLEDevice::getAdvertising()->stop();
    }
  }
  else if (activeState == BLE_ACTIVE) {
    #if DEBUG_MODE == 1
      Serial.println("  > BLE aktiv. Schalte WLAN und BT Classic ab...");
    #endif
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    tcpServer.stop();

    SerialBT.end();
  }
}

/**
 * @brief Initialisiert den kompletten Bluetooth LE Server.
 */
void setupBLE() {
  BLEDevice::init(BLE_DEVICE_NAME);
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  
  BLEService *pService = pServer->createService(BLE_SERVICE_UUID);

  pTxCharacteristic = pService->createCharacteristic(
                      BLE_CHARACTERISTIC_UUID_TX, // KORRIGIERT
                      BLECharacteristic::PROPERTY_NOTIFY
                    );
  pTxCharacteristic->addDescriptor(new BLE2902());

  BLECharacteristic *pRxCharacteristic = pService->createCharacteristic(
                                           BLE_CHARACTERISTIC_UUID_RX,
                                           BLECharacteristic::PROPERTY_WRITE
                                         );
  pRxCharacteristic->setCallbacks(new MyCharacteristicCallbacks());

  pService->start();
  pServer->getAdvertising()->start();
}

// =================================================================
// KERNFUNKTIONEN
// =================================================================

/**
 * @brief Wandelt die rohen Encoder-Zählimpulse in kalibrierte Winkel um.
 * @details Diese Funktion ist das Bindeglied zwischen der reinen Hardware-Messung
 * (den 'volatile' Zählvariablen) und der astronomischen Berechnungslogik.
 * Sie führt drei wesentliche Schritte aus:
 * 1. Anwenden des Synchronisations-Offsets, um das Teleskop am Himmel auszurichten.
 * 2. Skalieren der Zählimpulse in eine physikalische Winkeleinheit (Bogensekunden),
 * basierend auf den Kalibrierungswerten aus der config.h.
 * 3. Normalisieren der Winkel auf einen Standardbereich von 0-360 Grad, um
 * gültige Eingabewerte für die nachfolgenden trigonometrischen Funktionen
 * zu gewährleisten.
 */
void read_sensors() {
  
  // --- 1. Synchronisations-Offset anwenden ---
  // Addiert den bei einem Sync-Befehl (:CM#) berechneten Offset zum rohen
  // Encoder-Wert. Ohne Sync ist der Offset 0. Dies richtet die internen
  // Zähler auf die tatsächlichen Himmelskoordinaten eines Referenzobjekts aus.
  long currentAltCount = EncoderValueAlt + encoderAltOffset;
  long currentAziCount = EncoderValueAzi + encoderAziOffset;
  
  // Eine Konstante für die Gesamtzahl der Bogensekunden in einem Vollkreis (360° * 60' * 60").
  // Dient der besseren Lesbarkeit und verhindert "magische Zahlen" im Code.
  const double ARCSECONDS_PER_REVOLUTION = 1296000.0;
  
  // --- 2. Skalierung: Umrechnung von Impulsen in Bogensekunden ---
  // Hier wird der (offset-korrigierte) Zählimpuls in einen Winkel umgerechnet.
  // Die Formel ist ein einfacher Dreisatz:
  // Winkel = Zählimpuls * (Gesamtwinkel eines Kreises / Impulse für einen Kreis)
  // Der Cast zu (double) erzwingt eine Fließkommaberechnung für maximale Präzision.
  Alt_tel_s = (long)((double)currentAltCount * ARCSECONDS_PER_REVOLUTION / PULSES_FOR_360_DEG_ALTITUDE);
  Az_tel_s  = (long)((double)currentAziCount * ARCSECONDS_PER_REVOLUTION / PULSES_FOR_360_DEG_AZIMUTH);
  
  // --- 3. Normalisierung: Winkel auf den Bereich 0-360° beschränken ---
  // Dieser Schritt ist entscheidend, damit die trigonometrischen Funktionen in AZ_to_EQ()
  // korrekte Ergebnisse liefern. Ohne diese "Umwicklung" würden die Winkelwerte
  // unendlich weiterzählen (z.B. 370° statt 10°), was zu falschen Berechnungen führt.
  
  // Azimut auf den Bereich 0...1295999 Bogensekunden normalisieren.
  Az_tel_s = Az_tel_s % (long)ARCSECONDS_PER_REVOLUTION;
  // Der Modulo-Operator (%) kann negative Ergebnisse liefern, wenn der Eingangswert
  // negativ ist. Diese Abfrage korrigiert z.B. -10° zu +350°.
  if (Az_tel_s < 0) {
    Az_tel_s += (long)ARCSECONDS_PER_REVOLUTION;
  }

  // Altitude ebenfalls auf den Bereich 0...1295999 Bogensekunden normalisieren.
  Alt_tel_s = Alt_tel_s % (long)ARCSECONDS_PER_REVOLUTION;
  // Dieselbe Korrektur für negative Werte wie beim Azimut.
  if (Alt_tel_s < 0) {
    Alt_tel_s += (long)ARCSECONDS_PER_REVOLUTION;
  }
}

/**
 * @brief Rechnet äquatoriale Koordinaten (RA/DEC) in Azimut/Altitude um.
 * @details Verwendet eine mathematisch stabile atan2-Methode zur Berechnung
 * des Azimuts, um fehlerhafte Sync-Offsets zu vermeiden.
 * @param targetAR_s Die Ziel-Rektaszension in Zeitsekunden.
 * @param targetDEC_s Die Ziel-Deklination in Bogensekunden.
 * @param resultAZ Ein Zeiger, um das berechnete Azimut in Bogensekunden zu speichern.
 * @param resultALT Ein Zeiger, um die berechnete Altitude in Bogensekunden zu speichern.
 */
void EQ_to_AZ(long targetAR_s, long targetDEC_s, long* resultAZ, long* resultALT) {
  // --- 1. Deklaration und Umrechnung in Radiant ---
  double H_rad, DEC_rad, lat_rad;
  double sin_h, h_rad;
  long H_s;

  DEC_rad = (targetDEC_s / 3600.0) * pi / 180.0;
  lat_rad = asin(sin_phi); // sin_phi ist bereits global verfügbar

  // --- 2. Stundenwinkel (H) berechnen ---
  // H = Lokale Sternzeit - Rektaszension
  H_s = TSL - targetAR_s;
  // Umrechnung von Zeitsekunden in Radiant
  H_rad = (H_s / 240.0) * pi / 180.0;

  // --- 3. Altitude (Höhe) berechnen ---
  // Diese Formel ist stabil und bleibt unverändert.
  sin_h = sin(lat_rad) * sin(DEC_rad) + cos(lat_rad) * cos(DEC_rad) * cos(H_rad);
  h_rad = asin(sin_h);
  *resultALT = (long)((h_rad * 180.0 / pi) * 3600.0);
  
  // --- 4. KORRIGIERTE BERECHNUNG des Azimuts (A) mit atan2 ---
  // Wir ersetzen die instabile acos()-Formel durch die stabile atan2()-Methode.
  // A = atan2(y, x)
  double y = -sin(H_rad) * cos(DEC_rad);
  double x = cos(H_rad) * cos(DEC_rad) * sin(lat_rad) - sin(DEC_rad) * cos(lat_rad);
  double A_rad = atan2(y, x);

  // Das Ergebnis wird in Bogensekunden konvertiert und auf den Bereich 0-360° normalisiert.
  long azimut_s = (long)((A_rad * 180.0 / pi) * 3600.0);
  azimut_s %= 1296000L;
  if (azimut_s < 0) {
    azimut_s += 1296000L;
  }
  *resultAZ = azimut_s;
}

/**
 * @brief Rechnet Azimut/Altitude-Koordinaten in äquatoriale Koordinaten (RA/DEC) um.
 * @details Version mit mathematisch stabiler atan2-Methode
 * und korrekter Formel für die Stundenwinkel-Berechnung.
 */
void AZ_to_EQ() {
  // --- 1. Deklaration und Umrechnung in Radiant ---
  double delta_tel, h_telRAD, A_telRAD;

  // Korrigiere den Wertebereich der Höhe von [0, 360] auf [-90, +90] Grad
  long corrected_alt_s = Alt_tel_s;
  if (corrected_alt_s > 90L * 3600L && corrected_alt_s <= 270L * 3600L) {
      // Dieser Bereich ist unter dem Horizont und wird hier nicht behandelt,
      // aber zur Sicherheit auf 0 gesetzt.
      corrected_alt_s = 0; 
  } else if (corrected_alt_s > 270L * 3600L) {
      // Bereich von 270° bis 360° wird auf -90° bis 0° abgebildet
      corrected_alt_s = corrected_alt_s - 360L * 3600L;
  }

  double sin_h, cos_h, sin_A, cos_A;
  double H_telRAD;
  long arHH, arMM, arSS;
  long decDEG, decMM, decSS;
  char sDEC_tel;

  A_telRAD = (Az_tel_s / 3600.0) * pi / 180.0;
  h_telRAD = (corrected_alt_s / 3600.0) * pi / 180.0;

  // --- 2. Vorberechnung von Sinus und Cosinus ---
  sin_h = sin(h_telRAD);
  cos_h = cos(h_telRAD);
  sin_A = sin(A_telRAD);
  cos_A = cos(A_telRAD);

  // --- 3. Berechnung der Deklination (DEC) ---
  // Diese Formel ist stabil und korrekt.
  delta_tel = asin((sin_phi * sin_h) + (cos_phi * cos_h * cos_A));
  DEC_tel_s = (long)((delta_tel * 180.0 / pi) * 3600.0);

  // --- 4. Stundenwinkel-Berechnung (H) ---
  // H = atan2(y, x)
  double y = -sin_A * cos_h;
  
  double x = sin_h * cos_phi - cos_A * cos_h * sin_phi;
  H_telRAD = atan2(y, x);
  
  long H_tel = (long)((H_telRAD * 180.0 / pi) * 240.0);

  // --- 5. Finale Berechnung: Rektaszension (RA) ---
  AR_tel_s = TSL - H_tel;
  AR_tel_s %= 86400L;
  if (AR_tel_s < 0) {
    AR_tel_s += 86400L;
  }

  // --- 6. Formatierung der Ausgabewerte ---
  arHH = AR_tel_s / 3600;
  arMM = (AR_tel_s % 3600) / 60;
  arSS = AR_tel_s % 60;
  
  decDEG = abs(DEC_tel_s) / 3600;
  decMM = (abs(DEC_tel_s) % 3600) / 60;
  decSS = abs(DEC_tel_s) % 60;
  
  (DEC_tel_s < 0) ? sDEC_tel = '-' : sDEC_tel = '+';

  sprintf(txAR, "%02ld:%02ld:%02ld#", arHH, arMM, arSS);
  //sprintf(txDEC, "%c%02ld*%02ld:%02ld#", sDEC_tel, decDEG, decMM, decSS); // Das Protokoll (laut offenem Quellcode) von Stellarium erwartet keinen * sondern °
  sprintf(txDEC, "%c%02ld\xDF%02ld:%02ld#", sDEC_tel, decDEG, decMM, decSS); // Daten mit '°' in den Daten
}

void updateLocationDependentVariables() {
  double latitudeInDegrees = (double)latHH + ((double)latMM / 60.0) + ((double)latSS / 3600.0);
  cos_phi = cos(latitudeInDegrees * pi / 180.0);
  sin_phi = sin(latitudeInDegrees * pi / 180.0);
}

void updateTimeVariables() {
  time_t now;
  time(&now);
  localtime_r(&now, &timeinfo);
  hr = timeinfo.tm_hour;
  mi = timeinfo.tm_min;
  sec = timeinfo.tm_sec;
  d = timeinfo.tm_mday;
  mnth = timeinfo.tm_mon + 1;
  yr = timeinfo.tm_year + 1900;
}

void setLocalTime(int hour, int minute, int second, int day, int month, int year) {
  struct tm tm_to_set;
  tm_to_set.tm_year = year - 1900;
  tm_to_set.tm_mon = month - 1;
  tm_to_set.tm_mday = day;
  tm_to_set.tm_hour = hour;
  tm_to_set.tm_min = minute;
  tm_to_set.tm_sec = second;
  
  time_t t = mktime(&tm_to_set);
  struct timeval now = { .tv_sec = t, .tv_usec = 0 }; // Warnung behoben
  settimeofday(&now, NULL);
}

/**
 * @brief Berechnet die aktuelle lokale Sternzeit (Local Sidereal Time - LST).
 * @details Diese Funktion berechnet die LST basierend auf der aktuellen Systemzeit (UTC)
 * und dem Längengrad des Beobachters. Sie ist die Grundlage für die Umrechnung
 * von Alt/Az zu RA/DEC.
 */
void calculateSiderealTime() {
  time_t now_utc;
  struct tm *tm_utc;
  double jd, j2000, mjd0, ut, gmst, lmst;

  // Hole die aktuelle Zeit als UTC
  time(&now_utc);
  tm_utc = gmtime(&now_utc);

  // Julianisches Datum berechnen
  int m = tm_utc->tm_mon + 1;
  int y = tm_utc->tm_year + 1900;
  int d = tm_utc->tm_mday;
  if (m <= 2) { m += 12; y -= 1; }
  jd = (int)(365.25 * (y + 4716)) + (int)(30.6001 * (m + 1)) + d - 1524.5;
  
  // Julianisches Datum um Mitternacht
  mjd0 = jd - 2400000.5;
  j2000 = mjd0 - 51544.5;

  // Greenwich Mean Sidereal Time (GMST) um Mitternacht
  gmst = fmod(18.697374558 + 24.06570982441908 * j2000, 24.0);
  
  // Aktuelle UT in Stunden
  ut = tm_utc->tm_hour + (tm_utc->tm_min / 60.0) + (tm_utc->tm_sec / 3600.0);
  
  // Lokale Sternzeit (LMST) in Stunden
  // 1. Längengrad von Grad in Stunden umrechnen
  double longitude_in_hours = (longHH + (longMM / 60.0) + (longSS / 3600.0)) / 15.0;

  // 2. Lokale Sternzeit (LMST) in Stunden korrekt berechnen
  lmst = fmod(gmst + ut * 1.002737909 + longitude_in_hours, 24.0);
  if (lmst < 0) { lmst += 24; }

  // 3. Umrechnung in Sekunden für die weitere Verwendung im Code
  TSL = (long)(lmst * 3600.0);
}

/**
 * @brief Parst alle NexStar-spezifischen Befehle.
 * @details Wird von processCommand() aufgerufen.
 * Welche Befehle aktiv sind, steuert PROTOCOL_MODE in config.h.
 * @param command Der vollständige Befehlsstring.
 * @return Die Antwort als String, die an den Client gesendet werden soll.
 */
String handleNexstarCommand(String command) {
  char firstChar = command.charAt(0);

  // --- Modus-spezifische NexStar-Befehle ---
#if PROTOCOL_MODE == 1 // Nur im NEXSTAR_MODE

  // Befehl 'e': Get high-precision RA/DEC (1-Byte-Befehl)
  if (firstChar == 'e' && command.length() == 1) {
    #if DEBUG_MODE == 1
      Serial.println("[DEBUG] NEXSTAR <--- ANFRAGE: e (Get High-Precision Position)");
    #endif
    unsigned long ra_nexstar = (unsigned long)((double)AR_tel_s * (double)0xFFFFFFFF / 86400.0);
    long dec_nexstar = (long)((double)DEC_tel_s * (double)0xFFFFFFFF / (360.0 * 3600.0));
    char response[20];
    sprintf(response, "%08lX,%08lX#", ra_nexstar, dec_nexstar);
    #if DEBUG_MODE == 1
      Serial.printf("[DEBUG] NEXSTAR ---> ANTWORT: %s\n", response);
    #endif
    return String(response);
  }

  // Befehl 'E': Get AZM/ALT Position (Altes Format, 1-Byte-Befehl)
  if (firstChar == 'E' && command.length() == 1) {
    #if DEBUG_MODE == 1
      Serial.println("[DEBUG] NEXSTAR <--- ANFRAGE: E (Get Position, altes Format)");
    #endif
    long az_raw = EncoderValueAzi % PULSES_FOR_360_DEG_AZIMUTH;
    if (az_raw < 0) az_raw += PULSES_FOR_360_DEG_AZIMUTH;
    uint16_t az_scaled = (uint16_t)((az_raw * 65535L) / PULSES_FOR_360_DEG_AZIMUTH);
    long alt_raw = EncoderValueAlt % PULSES_FOR_360_DEG_ALTITUDE;
    if (alt_raw < 0) alt_raw += PULSES_FOR_360_DEG_ALTITUDE;
    uint16_t alt_scaled = (uint16_t)((alt_raw * 65535L) / PULSES_FOR_360_DEG_ALTITUDE);
    byte responseBytes[8];
    responseBytes[0] = highByte(az_scaled);
    responseBytes[1] = lowByte(az_scaled);
    responseBytes[2] = highByte(alt_scaled);
    responseBytes[3] = lowByte(alt_scaled);
    responseBytes[4] = 0x00;
    responseBytes[5] = 0x00;
    responseBytes[6] = 0x00;
    int checksum_sum = 0;
    for(int i = 0; i < 7; i++) {
      checksum_sum += responseBytes[i];
    }
    responseBytes[7] = (byte)(-checksum_sum & 0xFF);
    return String((char*)responseBytes, sizeof(responseBytes));
  }

  // Befehl 'V': Get Version (1-Byte-Befehl)
  if (firstChar == 'V' && command.length() == 1) {
    #if DEBUG_MODE == 1
      Serial.println("[DEBUG] NEXSTAR <--- ANFRAGE: V (Get Version)");
    #endif
    char versionString[16];
    strcpy_P(versionString, TelescopeFirmwareNumber); 
    int majorVersion = 0;
    int minorVersion = 0;
    sscanf(versionString, "%d.%d", &majorVersion, &minorVersion);
    char responseBytes[] = {(char)majorVersion, (char)minorVersion, '#'};
    #if DEBUG_MODE == 1
      Serial.printf("[DEBUG] NEXSTAR ---> ANTWORT: %d.%d#\n", majorVersion, minorVersion);
    #endif
    return String(responseBytes, sizeof(responseBytes));
  }
  
  // Befehl 'm': Get Model (1-Byte-Befehl)
  if (firstChar == 'm' && command.length() == 1) {
    #if DEBUG_MODE == 1
      Serial.println("[DEBUG] NEXSTAR <--- ANFRAGE: m (Get Model)");
    #endif
    // Wir geben uns als CPC (Modell 9) aus, ein gängiges GPS-Modell
    char response[] = { (char)9, '#' };
    return String(response, 2);
  }

  // Befehl 't': Get Tracking Mode
  if (firstChar == 't' && command.length() == 1) {
    #if DEBUG_MODE == 1
      Serial.println("[DEBUG] NEXSTAR <--- ANFRAGE: t (Get Tracking Mode)");
    #endif
    // Als DSC ist Tracking immer aus (Mode 0)
    char response[] = { (char)0, '#' };
    return String(response, 2);
  }

  // Befehl 'T': Set Tracking Mode
  if (firstChar == 'T' && command.length() == 2) { // Befehl ist 'T' + 1 Byte Mode
     byte mode = (byte)command.charAt(1);
    #if DEBUG_MODE == 1
      Serial.printf("[DEBUG] NEXSTAR <--- ANFRAGE: T (Set Tracking Mode to %d)\n", (int)mode);
    #endif
    // Wir ignorieren den Modus, da wir kein Tracking haben, bestätigen aber den Befehl
    return "#";
  }

  // Befehl 'h': Get Time (1-Byte-Befehl)
  if (firstChar == 'h' && command.length() == 1) {
    #if DEBUG_MODE == 1
      Serial.println("[DEBUG] NEXSTAR <--- ANFRAGE: h (Get Time)");
    #endif
    updateTimeVariables(); 
    char response[10]; 
    response[0] = (char)hr;   
    response[1] = (char)mi;   
    response[2] = (char)sec;  
    response[3] = (char)mnth;
    response[4] = (char)d;    
    response[5] = (char)(yr - 2000); 
    int utc_offset = (int)utc;
    if (utc_offset < 0) {
      response[6] = (char)(256 + utc_offset);
    } else {
      response[6] = (char)utc_offset;
    }
    response[7] = (timeinfo.tm_isdst > 0) ? (char)1 : (char)0;
    response[8] = '#';
    #if DEBUG_MODE == 1
      Serial.printf("[DEBUG] NEXSTAR ---> ANTWORT: (binär) %02d:%02d:%02d %02d/%02d/%02d Offset:%d DST:%d\n",
                    (int)response[0], (int)response[1], (int)response[2], 
                    (int)response[4], (int)response[3], (int)response[5], 
                    (int)utc_offset, (int)response[7]);
    #endif
    return String(response, 9); 
  }

  // Befehl 'H': Set Time (9-Byte-Befehl)
  if (firstChar == 'H' && command.length() == 9) {
    #if DEBUG_MODE == 1
      Serial.println("[DEBUG] NEXSTAR <--- ANFRAGE: H (Set Time)");
    #endif
    if (gpsHasFix) {
      #if DEBUG_MODE == 1
        Serial.println("[DEBUG] > Befehl ignoriert, da GPS-Fix aktiv ist.");
      #endif
      return "#"; // Bestätigen, aber nichts tun
    }
    
    int t_hr   = (unsigned char)command.charAt(1);
    int t_mi   = (unsigned char)command.charAt(2);
    int t_sec  = (unsigned char)command.charAt(3);
    int t_mnth = (unsigned char)command.charAt(4);
    int t_d    = (unsigned char)command.charAt(5);
    int t_yr   = (unsigned char)command.charAt(6) + 2000;
    int t_utc_raw = (unsigned char)command.charAt(7);
    int t_dst     = (unsigned char)command.charAt(8);
    if (t_utc_raw > 127) { 
      utc = (float)(t_utc_raw - 256);
    } else {
      utc = (float)t_utc_raw;
    }
    configTime((long)(utc * 3600), t_dst ? 3600 : 0, "pool.ntp.org");
    setLocalTime(t_hr, t_mi, t_sec, t_d, t_mnth, t_yr);
    #if DEBUG_MODE == 1
      Serial.printf("[DEBUG] > Zeit gesetzt auf: %02d:%02d:%02d %02d/%02d/%d UTC:%+.1f DST:%d\n",
                    t_hr, t_mi, t_sec, t_d, t_mnth, t_yr, utc, t_dst);
    #endif
    return "#";
  }

  // Befehl 'w': Get Location (1-Byte-Befehl)
  if (firstChar == 'w' && command.length() == 1) {
    #if DEBUG_MODE == 1
      Serial.println("[DEBUG] NEXSTAR <--- ANFRAGE: w (Get Location)");
    #endif
    char response[10]; 
    response[0] = (char)abs(latHH); 
    response[1] = (char)abs(latMM); 
    response[2] = (char)abs(latSS);
    response[3] = (latHH < 0) ? (char)1 : (char)0; 
    response[4] = (char)abs(longHH); 
    response[5] = (char)abs(longMM); 
    response[6] = (char)abs(longSS);
    response[7] = (longHH < 0) ? (char)1 : (char)0; 
    response[8] = '#';
    #if DEBUG_MODE == 1
      Serial.printf("[DEBUG] NEXSTAR ---> ANTWORT: (binär) Lat: %d %d %d (%d) Lon: %d %d %d (%d)\n",
                    (int)response[0], (int)response[1], (int)response[2], (int)response[3],
                    (int)response[4], (int)response[5], (int)response[6], (int)response[7]);
    #endif
    return String(response, 9); 
  }

  // Befehl 'W': Set Location (9-Byte-Befehl)
  if (firstChar == 'W' && command.length() == 9) {
    #if DEBUG_MODE == 1
      Serial.println("[DEBUG] NEXSTAR <--- ANFRAGE: W (Set Location)");
    #endif
    if (gpsHasFix) {
      #if DEBUG_MODE == 1
        Serial.println("[DEBUG] > Befehl ignoriert, da GPS-Fix aktiv ist.");
      #endif
      return "#"; // Bestätigen, aber nichts tun
    }
    
    latHH  = (unsigned char)command.charAt(1);
    latMM  = (unsigned char)command.charAt(2);
    latSS  = (unsigned char)command.charAt(3);
    char latSign = (unsigned char)command.charAt(4); 
    longHH = (unsigned char)command.charAt(5);
    longMM = (unsigned char)command.charAt(6);
    longSS = (unsigned char)command.charAt(7);
    char longSign = (unsigned char)command.charAt(8); 
    if (latSign == 1) latHH = -latHH; 
    if (longSign == 1) longHH = -longHH; 
    updateLocationDependentVariables();
    #if DEBUG_MODE == 1
      Serial.printf("[DEBUG] > Standort gesetzt auf: Lat:%d %d %d Lon:%d %d %d\n",
                    latHH, latMM, latSS, longHH, longMM, longSS);
    #endif
    return "#";
  }
  
  // Befehl 'P': Pass-through (8-Byte-Befehl)
  if (firstChar == 'P' && command.length() == 8) {
    byte dev_id = (byte)command.charAt(2); // Das Gerät (16=Motor, 176=GPS)
    byte cmd_id = (byte)command.charAt(3); // Der Befehl

    #if DEBUG_MODE == 1
      Serial.printf("[DEBUG] NEXSTAR <--- ANFRAGE: P (Gerät: %d, Befehl: %d)\n", dev_id, cmd_id);
    #endif

    switch (dev_id) {
      
      // ===== GERÄT 16 (AZM/RA Motor) =====
      case 16: 
        switch (cmd_id) {
          // "Get Device Version"
          case 254: 
          {
            #if DEBUG_MODE == 1
              Serial.println("[DEBUG] NEXSTAR ---> ANTWORT: P (Version für Gerät 16)");
            #endif
            
            // Nutzerwunsch: Verwende die globale Firmware-Nummer
            char versionString[16];
            strcpy_P(versionString, TelescopeFirmwareNumber); 
            int majorVersion = 0;
            int minorVersion = 0;
            sscanf(versionString, "%d.%d", &majorVersion, &minorVersion);
            char responseBytes[] = {(char)majorVersion, (char)minorVersion, '#'};
            
            return String(responseBytes, 3);
          }
          
          // Slew-Befehle (z.B. 6, 7, 36, 37)
          // Da wir ein DSC sind, ignorieren wir Slew-Befehle, bestätigen sie aber.
          default:
            return "#";
        }
        break; // Ende case 16

      // ===== GERÄT 17 (ALT/DEC Motor) =====
      case 17:
        // Analog zu Gerät 16
        switch (cmd_id) {
          // "Get Device Version"
          case 254:
          {
            #if DEBUG_MODE == 1
              Serial.println("[DEBUG] NEXSTAR ---> ANTWORT: P (Version für Gerät 17)");
            #endif
            
            // Nutzerwunsch: Verwende die globale Firmware-Nummer
            char versionString[16];
            strcpy_P(versionString, TelescopeFirmwareNumber); 
            int majorVersion = 0;
            int minorVersion = 0;
            sscanf(versionString, "%d.%d", &majorVersion, &minorVersion);
            char responseBytes[] = {(char)majorVersion, (char)minorVersion, '#'};

            return String(responseBytes, 3);
          }
          // Slew-Befehle (z.B. 6, 7, 36, 37)
          default:
            return "#";
        }
        break; // Ende case 17

      // ===== GERÄT 176 (GPS Unit) =====
      case 176:
        switch (cmd_id) {
        
          // NEU: "Get Device Version" für GPS
          case 254:
          {
            #if DEBUG_MODE == 1
              Serial.println("[DEBUG] NEXSTAR ---> ANTWORT: P (Version 1.0 für Gerät 176/GPS)");
            #endif
            // Das GPS ist ein 'eigenes' Gerät, wir geben eine fiktive, aber gültige Version 1.0 zurück.
            char responseBytes[] = { (char)1, (char)0, '#' }; 
            return String(responseBytes, 3);
          }

          // "Is GPS Linked?"
          case 55: 
          {
            char linkStatus = gpsHasFix ? (char)1 : (char)0;
            char responseBytes[] = { linkStatus, '#' };
            #if DEBUG_MODE == 1
              Serial.printf("[DEBUG] NEXSTAR ---> ANTWORT: P (GPS Linked: %d)\n", (int)linkStatus);
            #endif
            return String(responseBytes, 2);
          }
          
          // "Get Latitude"
          case 1:
          {
            double lat_decimal = (double)latHH + ((double)latMM / 60.0) + ((double)latSS / 3600.0);
            if (lat_decimal < 0) {
              lat_decimal += 360.0;
            }
            unsigned long lat_24bit = (unsigned long)((lat_decimal / 360.0) * 16777216.0);
            char responseBytes[5];
            responseBytes[0] = (char)((lat_24bit >> 16) & 0xFF); // x
            responseBytes[1] = (char)((lat_24bit >> 8) & 0xFF);  // y
            responseBytes[2] = (char)(lat_24bit & 0xFF);         // z
            responseBytes[3] = '#';
            #if DEBUG_MODE == 1
              Serial.printf("[DEBUG] NEXSTAR ---> ANTWORT: P (GPS Lat: %f -> %lX)\n", lat_decimal, lat_24bit);
            #endif
            return String(responseBytes, 4);
          }

          // "Get Longitude"
          case 2:
          {
            double lon_decimal = (double)longHH + ((double)longMM / 60.0) + ((double)longSS / 3600.0);
            if (lon_decimal < 0) {
              lon_decimal += 360.0;
            }
            unsigned long lon_24bit = (unsigned long)((lon_decimal / 360.0) * 16777216.0);
            char responseBytes[5];
            responseBytes[0] = (char)((lon_24bit >> 16) & 0xFF); // x
            responseBytes[1] = (char)((lon_24bit >> 8) & 0xFF);  // y
            responseBytes[2] = (char)(lon_24bit & 0xFF);         // z
            responseBytes[3] = '#';
            #if DEBUG_MODE == 1
              Serial.printf("[DEBUG] NEXSTAR ---> ANTWORT: P (GPS Lon: %f -> %lX)\n", lon_decimal, lon_24bit);
            #endif
            return String(responseBytes, 4);
          }

          // "Get Date"
          case 3:
          {
            updateTimeVariables();
            char responseBytes[] = { (char)mnth, (char)d, '#' };
            return String(responseBytes, 3);
          }

          // "Get Year"
          case 4:
          {
            updateTimeVariables();
            char responseBytes[] = { (char)(yr >> 8), (char)(yr & 0xFF), '#' };
            return String(responseBytes, 3);
          }

          // "Get Time"
          case 51:
          {
            updateTimeVariables();
            char responseBytes[] = { (char)hr, (char)mi, (char)sec, '#' };
            return String(responseBytes, 4);
          }

          default:
            // Unbekannter GPS-Befehl
            return "#"; 
        }
        break; // Ende case 176

      // ===== ANDERE GERÄTE (z.B. 178 RTC) =====
      default:
        // Alle anderen Geräte-Anfragen (Slew, RTC, etc.), die wir nicht
        // implementieren, werden einfach bestätigt.
        return "#";
    }
  }

#endif // Ende PROTOCOL_MODE == 1

  // Fallback, wenn ein unbekannter Befehl hier landet
  return "";
}

/**
 * @brief Liest und verarbeitet im Hintergrund GPS-Daten und gibt Debug-Infos aus.
 * @details Diese Funktion wird in jeder loop()-Iteration aufgerufen, liest verfügbare
 * Daten von der seriellen GPS-Schnittstelle und füttert sie in den TinyGPS++ Parser.
 * Sobald ein gültiger "Fix" gefunden wird, aktualisiert sie einmalig die Systemvariablen.
 * Zusätzlich gibt sie alle 5 Sekunden den aktuellen GPS-Status aus.
 */
void handleGPS() {
  // Lese alle verfügbaren Zeichen vom GPS-Modul
  while (SerialGPS.available() > 0) {
    gps.encode(SerialGPS.read());
  }

  // --- Periodische Debug-Ausgabe (alle 5 Sekunden) ---
  #if DEBUG_MODE == 1
    static unsigned long lastGpsDebugPrint = 0;
    if (millis() - lastGpsDebugPrint > 5000) {
      lastGpsDebugPrint = millis();
      
      // Sammle alle gewünschten Informationen
      const char* fixStatus = gps.location.isValid() ? "Ja" : "Nein";
      uint32_t satellites = gps.satellites.value();
      
      // Gebe den Status im seriellen Monitor aus
      Serial.printf("[DEBUG GPS] Fix: %s, Satelliten: %lu", fixStatus, satellites);

      // Gebe Datum, Zeit und Standort nur aus, wenn sie gültig sind
      if (gps.date.isValid() && gps.time.isValid()) {
        Serial.printf(", UTC: %04d-%02d-%02d %02d:%02d:%02d", 
                      gps.date.year(), gps.date.month(), gps.date.day(),
                      gps.time.hour(), gps.time.minute(), gps.time.second());
      }
      if (gps.location.isValid()) {
        Serial.printf(", Lat: %.6f, Lon: %.6f", gps.location.lat(), gps.location.lng());
      }
      Serial.println(); // Zeilenumbruch am Ende
    }
  #endif

  // --- Einmalige Aktualisierung bei erstem Fix ---
  // Wenn wir noch keinen Fix haben, prüfen wir, ob neue gültige Daten da sind
  if (!gpsHasFix && gps.location.isValid() && gps.date.isValid() && gps.time.isValid()) {
    
    // GPS hat einen Fix!
    // Setze das Flag, damit dies nur einmal passiert.
    gpsHasFix = true;
    
    // 1. Systemzeit mit der exakten UTC-Zeit vom GPS aktualisieren
    setLocalTime(gps.time.hour(), gps.time.minute(), gps.time.second(), gps.date.day(), gps.date.month(), gps.date.year());
    
    // 2. Standort-Variablen mit GPS-Koordinaten aktualisieren
    latHH = (int)gps.location.lat();
    latMM = (int)((gps.location.lat() - latHH) * 60);
    latSS = 0; // Wir verwenden hier keine Sekunden für die Kompatibilität

    longHH = (int)gps.location.lng();
    longMM = (int)((gps.location.lng() - longHH) * 60);
    longSS = 0;
    
    // 3. Wichtige standortabhängige Berechnungen neu anstoßen
    updateLocationDependentVariables();
    
    #if DEBUG_MODE == 1
      Serial.println("[DEBUG GPS] >>> Systemzeit und Standort wurden mit GPS-Daten synchronisiert! <<<");
    #endif
  }
}

// =================================================================
// KOMMUNIKATION & PARSING
// =================================================================
/**
 * @brief Verarbeitet einen beliebigen Befehl und gibt die passende Antwort zurück.
 * @details Dies ist die zentrale Verteiler-Funktion (Router).
 * Sie leitet Befehle an die spezialisierten Parser weiter und
 * löst Konflikte (wie bei 'V', 'h', 'H') basierend auf PROTOCOL_MODE.
 * @param command Der von handleClient() extrahierte Befehlsstring.
 * @return Die Antwort, die an den Client gesendet werden soll.
 */
String processCommand(String command) {
  if (command.length() == 0) return "";
  
  command.trim();
  if (command.length() == 0) return "";

  // --- 1. Universelle Pings & Handshakes (Immer aktiv) ---

  // NexStar 'K' Echo-Ping (Befehl: "Kx", Antwort: "x#")
  if (command.startsWith("K") && command.length() == 2) {
    char echoChar = command.charAt(1);
    char response[] = {echoChar, '#'};
    #if DEBUG_MODE == 1
      Serial.printf("[DEBUG] <--- ANFRAGE: %s (NexStar Echo)\n", command.c_str());
      Serial.printf("[DEBUG] ---> ANTWORT: %c#\n", echoChar);
    #endif
    return String(response, 2);
  }

  // SkySafari GET-Handshake
  if (command.startsWith("GET")) {
    return "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\n";
  }

  // Stellarium Ping
  if (command.equals("##")) {
    #if DEBUG_MODE == 1
        Serial.printf("[DEBUG BT] ---> Stellarium Ping empfangen");
    #endif
    return "#";
  }

  // NexStar 'L' (Is GOTO in Progress?)
  if (command.equals("L")) {
    #if DEBUG_MODE == 1
      Serial.println("[DEBUG] NEXSTAR <--- ANFRAGE: L (Is GOTO in Progress?)");
    #endif
    // Da dies ein DSC (Push-To) ist, läuft nie ein GOTO. Antwort ist immer '0' (Nein).
    return "0#"; 
  }

  // Undokumentierter 'J' Befehl (Antwort mit #) Nexstar Protokoll (Mount Status?)
  if (command.equals("J")) {
    #if DEBUG_MODE == 1
      Serial.println("[DEBUG] NEXSTAR <--- ANFRAGE: J (Undokumentiert - Mount Status?)");
    #endif
    // Antwort analog zu 'L' mit "0#" (Status: Nicht beschäftigt/OK)
    return "0#";
  }
  
  // --- 2. Universelle SkySafari-Befehle (Immer aktiv) ---

  char firstChar = command.charAt(0);

  // SkySafari 'S'-Sync
  if (firstChar == 'S') {
    long targetAziCount = 0, targetAltCount = 0;
    if (sscanf(command.c_str() + 1, "%ld,%ld", &targetAziCount, &targetAltCount) == 2) {
      encoderAziOffset = targetAziCount - EncoderValueAzi;
      encoderAltOffset = targetAltCount - EncoderValueAlt;
      return "1";
    } else {
      return "0";
    }
  }
  
  // --- 3. Befehls-Routing (Syntax-basiert) ---
  
  // Eindeutige NexStar-Befehle
  // (Positionsabfragen E/e, Binär-Set H/W, 8-Byte P, 1-Byte m/w/t/T)
  if ( (command.length() == 1 && String("eEwmtT").indexOf(firstChar) != -1) || 
       (command.length() == 9 && (firstChar == 'H' || firstChar == 'W'))  ||
       (command.length() == 8 && firstChar == 'P') ) { 
    return handleNexstarCommand(command);
  }

  // Eindeutige LX200 / ASCOM-Befehle
  // (Beginnt mit ':', 0x06 (ACK), oder ASCOM y/p/z)
  if (firstChar == ':' || firstChar == 0x06 || String("ypz").indexOf(firstChar) != -1) {
    return ParsingLX200(command);
  }

  // --- 4. Konflikt-Befehle (Abhängig von PROTOCOL_MODE) ---

  if (command.length() == 1) {
    
#if PROTOCOL_MODE == 1 // NEXSTAR_MODE
    // Im NexStar-Modus gehen 'V' und 'h' an den NexStar-Parser
    if (firstChar == 'V' || firstChar == 'h') {
      return handleNexstarCommand(command);
    }
    // 'H' (1-Byte) wird ignoriert (da 9-Byte-Version aktiv)

#else // LX200_MODE
    // Im LX200-Modus...
    if (firstChar == 'V') {
      // ...ist 'V' der SkySafari-Versionsbefehl
      char versionBuffer[16];
      strcpy_P(versionBuffer, TelescopeFirmwareNumber);
      return String(versionBuffer) + "\r\n";
    }
    if (firstChar == 'H') {
      // ...ist 'H' der SkySafari-Auflösungsbefehl
      char resolutionBuffer[25];
      sprintf(resolutionBuffer, "%ld-%ld\r\n", PULSES_FOR_360_DEG_AZIMUTH, PULSES_FOR_360_DEG_ALTITUDE);
      return String(resolutionBuffer);
    }
    if (firstChar == 'h') {
      // ...ist 'h' der ASCOM-Befehl und geht an den LX200-Parser
      return ParsingLX200(command);
    }
#endif

    // Universelle 1-Zeichen-Befehle (SkySafari Q/?, !/I)
    if (firstChar == 'Q' || firstChar == '?') {
      char response[40];
      sprintf(response, "%+06ld\t%+06ld\r\n", EncoderValueAzi + encoderAziOffset, EncoderValueAlt + encoderAltOffset);
      return String(response);
    }
    if (firstChar == '!' || firstChar == 'I') {
      EncoderValueAzi = 0;
      EncoderValueAlt = 0;
      return "";
    }
  }

  // --- 5. Fallback ---
  #if DEBUG_MODE == 1
    Serial.printf("[processCommand] Unbekannter Befehl ignoriert: '%s'\n", command.c_str());
  #endif
  return "";
}

/**
 * @brief Liest Daten von einem Stream, formt einen Befehls-String und übergibt 
 * ihn an den zentralen Parser.
 * (FINALE UNIVERSAL-VERSION)
 * @details Diese Version ist universell und kann alle bekannten Formate
 * (LX200, NexStar, SkySafari) erkennen und bündeln.
 * @param client Der aktive Kommunikations-Stream (SerialBT oder tcpClient).
 */
void handleClient(Stream &client) {
  if (client.available() == 0) {
    return;
  }

  char firstChar = client.peek();
  String commandToProcess = "";
  bool commandComplete = false;
  // Flag, um zu signalisieren, ob ein Befehl erfolgreich gelesen wurde

  // 1. Stellarium Ping
  if (firstChar == '#') {
    client.read();
    if (client.available() > 0 && client.peek() == '#') {
      client.read();
      commandToProcess = "##";
      commandComplete = true;
    } 
    else {
      #if DEBUG_MODE == 1
        Serial.println("[handleClient] Einzelnes '#' empfangen, verworfen.");
      #endif
      return; // Einzelnes '#' ist kein gültiger Befehl
    }
  }

  // 2. SkySafari Ping
  else if (firstChar == 'G') {
    String requestLine = client.readStringUntil('\n');
    #if DEBUG_MODE == 1
      Serial.printf("[handleClient] SkySafari GET-Handshake empfangen: %s", requestLine.c_str());
    #endif
    // Rest des Puffers leeren
    while (client.available() > 0) { client.read();
    }
    
    // HTTP 200 OK Antwort
    client.println("HTTP/1.1 200 OK");
    client.println("Content-Type: text/plain");
    client.println("Connection: close");
    client.println();
    commandComplete = true; // Handshake ist komplett, aber kein Befehl für processCommand
    commandToProcess = "";
    // Kein Befehl weiterleiten
    // return; // NICHT returnen, damit die Antwort gesendet wird (aber leer)
  }

  // 2. SkySafari 'S'-Sync-Befehl (textbasiert, endet mit #)
  else if (firstChar == 'S') {
    size_t len = client.readBytesUntil('#', BufferUART, UART_BUFFER_LENGTH - 1);
    // Nur verarbeiten, wenn das '#' gefunden wurde (readBytesUntil gibt 0 zurück, wenn Delimiter nicht gefunden)
    // UND wenn das nächste Zeichen tatsächlich '#' ist
    if (len > 0 && client.peek() == '#') {
      client.read();
      // Das '#' konsumieren
      BufferUART[len] = '#';
      // '#' an den gelesenen String anhängen
      BufferUART[len+1] = '\0';
      commandToProcess = String(BufferUART);
      commandComplete = true;
    } 
    else {
      #if DEBUG_MODE == 1
      Serial.printf("[handleClient] Unvollständiger 'S'-Befehl oder '#' fehlt.\n");
      #endif
      while(client.available()) client.read(); // Puffer leeren
      return;
    }
  }

  // --- NUR im LX200 MODE aktiv ---
  #if PROTOCOL_MODE == 0

    // 3. LX200-Befehle (beginnen mit ':')
    else if (firstChar == ':') {
      // Lese bis zum '#' ODER bis zum Timeout (1 Sekunde)
      commandToProcess = client.readStringUntil('#'); 
      
      if (client.peek() == '#') {
        // FALL A: '#' wurde gefunden. Normaler LX200-Befehl.
        client.read(); // '#' konsumieren
        commandToProcess += '#';
        commandComplete = true;
        #if DEBUG_MODE == 1
          Serial.printf("[handleClient] LX200-Befehl mit '#' gefunden: %s\n", commandToProcess.c_str());
        #endif
      } else {
        // FALL B: '#' wurde NICHT gefunden (Timeout).
        // Annahme: App (SkySafari) hat das '#' weggelassen.
        // commandToProcess enthält jetzt z.B. ":St+51*44"
        
        commandToProcess.trim(); // Entferne eventuelle \r oder \n
        
        if (commandToProcess.length() > 0) { // Stelle sicher, dass wir nicht nur Müll gelesen haben
          #if DEBUG_MODE == 1
            Serial.printf("[handleClient] LX200-Befehl ohne '#' erkannt (Workaround): %s\n", commandToProcess.c_str());
          #endif
          
          // Füge das '#' manuell hinzu, damit der *interne* Parser (ParsingLX200) funktioniert.
          commandToProcess += '#'; 
          commandComplete = true;
          
          // Leere den Rest des Puffers (z.B. \n oder \r Reste)
          while(client.available()) client.read(); 
        } else {
          #if DEBUG_MODE == 1
            Serial.printf("[handleClient] Leerer ':'-Befehl nach Trim verworfen.\n");
          #endif
          return;
        }
      }
    }

  // --- Ende für NUR im LX200 MODE aktiv ---
  #endif

  // --- NUR im NEXSTAR MODE aktiv ---
  #if PROTOCOL_MODE == 1

    // 4. NexStar 'K' Ping (K + 1 Byte Echo-Zeichen)
    else if (firstChar == 'K') {
      client.read();
      // 'K' konsumieren
      client.setTimeout(50); // Kurzer Timeout für das zweite Zeichen
      if (client.available() > 0) {
        char echoChar = (char)client.read();
        commandToProcess = String('K') + echoChar;
        commandComplete = true;
      } else {
        // Nur 'K' empfangen ist kein gültiger Befehl laut Doku
        #if DEBUG_MODE == 1
          Serial.println("[handleClient] Nur 'K' empfangen, kein Echo-Zeichen. Befehl verworfen.");
        #endif
        return; // Ungültig
      }
    }
    
    // 4. NexStar binäre SET-Befehle (H/W + 8 Datenbytes = 9 Bytes)
    else if (firstChar == 'H' || firstChar == 'W') {
      client.setTimeout(150); // Längerer Timeout für 9 Bytes
      if (client.available() >= 9) {
        char cmd[9];
        size_t bytesRead = client.readBytes(cmd, 9);
        if (bytesRead == 9) {
          commandToProcess = String(cmd, 9);
          commandComplete = true;
        } else { /* Fehler wird unten geloggt */ }
      }
      
      // Falls nicht komplett (weniger als 9 Bytes), logge Fehler und leere Puffer
      if (!commandComplete) {
        #if DEBUG_MODE == 1
          Serial.printf("[handleClient] Timeout oder unvollständiger NexStar '%c'-Befehl (%d Bytes gelesen).\n", firstChar, client.available() + (client.peek() == firstChar ? 1:0) );
        #endif
        while(client.available()) client.read(); // Puffer leeren
        return;
      }
    }

    // 5. NexStar 'P' (Pass-through) Befehle (P + 7 Datenbytes = 8 Bytes)
    else if (firstChar == 'P') {
      client.setTimeout(150);
      // Timeout für 8 Bytes
      if (client.available() >= 8) {
          char cmd[8];
          size_t bytesRead = client.readBytes(cmd, 8);
          if (bytesRead == 8) {
            commandToProcess = String(cmd, 8);
            commandComplete = true;
          } else { /* Fehler wird unten geloggt */ }
      }
      // Falls nicht komplett, logge Fehler und leere Puffer
      if (!commandComplete) {
        #if DEBUG_MODE == 1
          Serial.printf("[handleClient] Timeout oder unvollständiger 'P'-Befehl (%d Bytes verfügbar).\n", client.available());
        #endif
        while(client.available()) client.read();
        // Puffer leeren
        return;
      }
    }

  // --- Ende für NUR im NEXSTAR_MODE aktiv ---
  #endif

  // 8. Alle anderen Ein-Zeichen-Befehle
  else if (String("Q?V!IEypzehwLmJtTH").indexOf(firstChar) != -1 || firstChar == 0x06) {
    commandToProcess = String((char)client.read());
    commandComplete = true;
  }

  // 9. Alles andere verwerfen
  else {
    #if DEBUG_MODE == 1
      Serial.printf("[handleClient] Verwerfe unbekanntes Zeichen: '%c'\n", (char)client.read());
    #endif
    client.read();
    return; // Kein gültiger Befehl erkannt
  }

  // --- Verarbeitung & Antwort (nur wenn ein Befehl komplett gelesen wurde) ---
  if (commandComplete && commandToProcess.length() > 0) {
    #if DEBUG_MODE == 1
      Serial.printf("[handleClient] Befehl extrahiert: \"%s\". Übergabe an processCommand...\n", commandToProcess.c_str());
    #endif
    String response = processCommand(commandToProcess);
    if (response.length() > 0) {
      #if DEBUG_MODE == 1
        String debugResponse = "";
        for (char c : response) {
          if (isprint(c)) { debugResponse += c;
          }
          else { char hex[5]; sprintf(hex, "[%02X]", (unsigned char)c);
          debugResponse += hex; }
        }
        Serial.printf("[handleClient] ---> ANTWORT: \"%s\"\n", debugResponse.c_str());
      #endif
      client.print(response);

      // Kurze Pause nach dem Senden der Antwort, um dem Client Zeit zu geben.
      //delay(10); // 10 Millisekunden sollten reichen
    }
  } else if (!commandComplete && commandToProcess.length() == 0 && firstChar != 'G') {
      // Wenn wir hier landen, wurde der Start eines Befehls erkannt, aber er konnte nicht
      // vollständig gelesen werden (z.B. wegen Timeout bei readBytes oder fehlendem '#').
      // Der GET-Handshake wird hier ignoriert, da er keine processCommand-Ausführung braucht.
      #if DEBUG_MODE == 1
       Serial.printf("[handleClient] Befehl beginnend mit '%c' konnte nicht vollständig gelesen oder war ungültig.\n", firstChar);
      #endif
      // Der Puffer sollte in den jeweiligen Fehlerfällen oben bereits geleert worden sein.
  }
}

/**
 * @brief Wrapper-Funktion für die WLAN-Kommunikation.
 * @details Diese Funktion wird in jeder loop()-Iteration aufgerufen, wenn der Status 'WIFI_ACTIVE' ist.
 * Sie prüft, ob ein Client verbunden ist und Daten gesendet hat. Wenn ja, übergibt sie
 * den Client-Stream an die zentrale handleClient()-Funktion zur weiteren Verarbeitung.
 */
void handleWIFI() {
  // Prüfe, ob ein Client existiert, verbunden ist UND Daten zum Lesen bereitstellt.
  if (tcpClient && tcpClient.connected() && tcpClient.available()) {
    #if DEBUG_MODE == 1
      // Diese Nachricht erscheint nur, wenn tatsächlich neue Daten im Puffer sind.
      Serial.println("[WIFI] Eingehende Daten erkannt. Übergabe an handleClient...");
    #endif
    handleClient(tcpClient);
  }
}

/**
 * @brief Wrapper-Funktion für die Bluetooth-Classic-Kommunikation.
 * @details Diese Funktion wird in jeder loop()-Iteration aufgerufen, wenn der Status 'BT_CLASSIC_ACTIVE' ist.
 * Sie prüft, ob ein Client verbunden ist und Daten gesendet hat. Wenn ja, übergibt sie
 * den Client-Stream an die zentrale handleClient()-Funktion zur weiteren Verarbeitung.
 */
void handleBT() {
  // Prüfe, ob ein Client verbunden ist UND Daten zum Lesen bereitstellt.
  if (SerialBT.connected() && SerialBT.available()) {
    #if DEBUG_MODE == 1
      // Diese Nachricht erscheint nur, wenn tatsächlich neue Daten im Puffer sind.
      Serial.println("[BT] Eingehende Daten erkannt. Übergabe an handleClient...");
    #endif
    handleClient(SerialBT);
  }
}

/**
 * @brief Parst und verarbeitet alle Befehle von LX200 und ASCOM.
 * @details Je nach PROTOCOL_MODE in config.h werden entweder ALLE Befehle
 * (inkl. Zeit/Ort und Workarounds) oder nur die universellen
 * Befehle (Sync, ASCOM, :GR, :GD) verarbeitet.
 * @param command Der zu parsende LX200/ASCOM-Befehl.
 * @return Die Antwort als String

 integrierte LX200 Get-Befehle:
    :GR# (Rektaszension holen)
    :GD# (Deklination holen)
    :GVP# (Produktname holen)
    :GVN# (Firmware-Nummer holen)
    :GVD# (Firmware-Datum holen)
    :GVT# (Firmware-Zeit holen)
    :GW# (Alignment-Status holen)
    :GC# (Aktuelles Datum holen)
    :GL# (Lokale Zeit holen)
    :GG# (UTC-Offset holen)
    :Gt# (Breitengrad holen)
    :Gg# (Längengrad holen)

LX200 Set-Befehle:
    :St...# (Breitengrad setzen)
    :Sg...# (Längengrad setzen)
    :SG...# (UTC-Offset setzen)
    :SL...# (Lokale Zeit setzen)
    :SC...# (Datum setzen)

Andere Befehle:
    0x06 (Alignment-Status abfragen)
    :D# (Distanz abfragen)
    y (ASCOM: Encoder-Positionen melden)
    h (ASCOM: Encoder-Auflösung melden)
    z (ASCOM: Encoder-Auflösung setzen)
    p (ASCOM: Encoder-Fehler melden)
 */
String ParsingLX200(String command) {
  String response = "";
  char tempBuf[30]; 

  // --- 1. Universelle Befehle (Immer aktiv) ---

  // Alignment Query
  if (command.charAt(0) == 0x06) {
    // A If scope in AltAz Mode
    // D If scope is currently in the Downloader [Autostar II & Autostar]
    // L If scope in Land Mode
    // P If scope in Polar Mode
    response = 'A';
  }

  // LX200 Get-Befehle
  else if (command.startsWith(":G")) { 
    // Universelle Get-Befehle
    if (command.equals(":GR#")) { 
      Serial.printf("[DEBUG GET] Sende Rektaszension: %s\n", txAR);
      response = txAR; 
    }
    else if (command.equals(":GD#")) {
      Serial.printf("[DEBUG GET] Sende Deklination: %s\n", txDEC);
      response = txDEC; 
    }
    else if (command.equals(":GVP#")) {
      for (byte i = 0; i < strlen_P(TelescopeProductName); i++) { response += (char)pgm_read_byte_near(TelescopeProductName + i); }
      response += '#';
    }
    else if (command.equals(":GVN#")) {
      for (byte i = 0; i < strlen_P(TelescopeFirmwareNumber); i++) { response += (char)pgm_read_byte_near(TelescopeFirmwareNumber + i); }
      response += '#';
    }
    else if (command.equals(":GVD#")) {
      for (byte i = 0; i < strlen_P(TelescopeFirmwareDate); i++) { response += (char)pgm_read_byte_near(TelescopeFirmwareDate + i); }
      response += '#';
    }
    else if (command.equals(":GVT#")) {
      for (byte i = 0; i < strlen_P(TelescopeFirmwareTime); i++) { response += (char)pgm_read_byte_near(TelescopeFirmwareTime + i); }
      response += '#';
    }
    else if (command.equals(":GW#")) {
      for (byte i = 0; i < strlen_P(ScopeAlignmentStatus); i++) { response += (char)pgm_read_byte_near(ScopeAlignmentStatus + i); }
      response += '#';
    }

// --- Modus-spezifische LX200-Befehle ---
#if PROTOCOL_MODE == 0 // Nur im LX200_MODE
    
    // Zeit- und Ortsbefehle (inkl. Längengrad-Workaround)
    
    else if (command.equals(":GC#")) {
      sprintf(tempBuf, "%02d/%02d/%02d#", mnth, d, yr % 100);
      Serial.printf("[DEBUG GET] Sende Datum: %s\n", tempBuf);
      response = tempBuf; 
    } 
    else if (command.equals(":GL#")) {
      sprintf(tempBuf, "%02d:%02d:%02d#", hr, mi, sec);
      Serial.printf("[DEBUG GET] Sende Lokale Zeit: %s\n", tempBuf);
      response = tempBuf;
    } 
    else if (command.equals(":GG#")) {
      sprintf(tempBuf, "%+.1f#", utc);
      Serial.printf("[DEBUG GET] Sende UTC-Offset: %s\n", tempBuf);
      response = tempBuf; 
    }

    else if (command.equals(":Gt#")) {
      //sprintf(tempBuf, "%+03d\xDF%02d#", latHH, latMM); // abweichende Antwort mit "°"
      sprintf(tempBuf, "%+03d*%02d#", latHH, latMM);
      // Get Current Site Latitude Returns: sDD*MM#  The current site Latitude. Positive inplies North latitude.
      // Daten für Dessau 51°50' N -> Rückgabewert für Dessau ist :St+51*10# bei ausgeschaltener GPS Datennutzung der Standort des Netzbetreibers und
      // nicht der manuell eingegebene Standort
      Serial.printf("[DEBUG GET] Sende Breitengrad: %s\n", tempBuf);
      response = tempBuf;
    }

    // Get Current Site Longitude Returns: sDDD*MM#  The current site Longitude. East Longitudes are expressed as negative.
    // Daten für Dessau 12°14' E  :Gg-012*14#
    else if (command.equals(":Gg#")) {
      int displayLong = longHH;
      
      sprintf(tempBuf, "%+04d*%02d#", displayLong, longMM); // Stellarium und SkySafari weicht von diesem Format ab !!!
      
      //Serial.printf("[DEBUG GET] Sende Längengrad: %s\n", tempBuf);
      //response = tempBuf;


      // INTERNE Logik der App Stellarium weicht erheblich vom LX200 Protokoll ab !!! 
      // Der ESP32 rechnet mit longHH im Bereich +/- 180 Grad.
      // KOMMUNIKATIONS-Logik: Die App erwartet die Antwort im 0-360 Grad Format ohne Vorzeichen
      // internen Wert für die Antwort umrechnen
      
      int longitude_for_app = longHH;

      // Nach LX200-Standard: Ost-Längengrade sind positiv in der Antwort. (+12 Ost für Dessau)
      /*
      if (longitude_for_app > 0) { // Wenn östliche Länge
        longitude_for_app = -longitude_for_app; // ...interpretiere sie als negativ -> nicht erfolgreich
      }
      */
      // longitude_for_app = -longitude_for_app; // Drehe die Darstellungsrichtung um zur Kompensation der 9Grad Abweichung in Richtung Osten -> nicht erfolgreich

      // Für fehlerfreie Standortrückmeldung, wenn der interne Wert negativ ist (westliche Länge), rechne ihn um.
      // z.B. -13 wird zu 347
      if (longitude_for_app < 0) {
        longitude_for_app = longitude_for_app + 360;
      }
      
      // Sende den Wert immer als positive, 3-stellige Zahl.
      // Das '+' Vorzeichen wird hier nicht mehr benötigt.
      sprintf(tempBuf, "%03d*%02d#", longitude_for_app, longMM);
      
      Serial.printf("[DEBUG GET] Sende Längengrad (an App): %s\n", tempBuf);
      response = tempBuf;
    }
#endif // Ende PROTOCOL_MODE == 0
  }

  // LX200 "Set" Befehle
  else if (command.startsWith(":S")) {
    int t_hr, t_mi, t_sec = 0, t_d, t_mnth, t_yr, t_deg;
    char sign;

    // :Sr und :Sd (Set Target) sind universell
    if (sscanf(command.c_str(), ":Sr%d:%d:%d#", &t_hr, &t_mi, &t_sec) == 3) {
      targetAR_s = (long)t_hr * 3600L + (long)t_mi * 60L + t_sec;

      // Die Ziel-RA muss in
      // Zeit-Sekunden bleiben, nicht in Bogen-Sekunden umgerechnet werden.
      // targetAR_s *= 15;

      #if DEBUG_MODE == 1
        Serial.printf("[DEBUG] SET Target RA empfangen: %02d:%02d:%02d\n", t_hr, t_mi, t_sec);
        Serial.printf("[DEBUG] > Gespeicherter Wert (targetAR_s): %ld Zeitsekunden\n", targetAR_s);
      #endif
      response = '1';
    }
    else if (sscanf(command.c_str(), ":Sd%c%d*%d:%d#", &sign, &t_deg, &t_mi, &t_sec) == 4 || sscanf(command.c_str(), ":Sd%c%d*%d#", &sign, &t_deg, &t_mi) == 3) {
      targetDEC_s = (long)t_deg * 3600L + (long)t_mi * 60L + t_sec;
      if (sign == '-') {
        targetDEC_s = -targetDEC_s;
      }
      #if DEBUG_MODE == 1
        Serial.printf("[DEBUG] SET Target DEC empfangen: %c%d*%d:%d\n", sign, t_deg, t_mi, t_sec);
        Serial.printf("[DEBUG] > Gespeicherter Wert (targetDEC_s): %ld Bogensekunden\n", targetDEC_s);
      #endif
      response = '1';
    }

    // --- Modus-spezifische LX200-Befehle ---
#if PROTOCOL_MODE == 0 // Nur im LX200_MODE

    // Zeit- und Ortsbefehle (inkl. Workarounds)
    
    else if (sscanf(command.c_str(), ":St%c%2d*%2d#", &sign, &latHH, &latMM) == 3) {
      if (gpsHasFix) {
        response = '0';
      } else {
        #if DEBUG_MODE == 1
          Serial.printf("[DEBUG] SET Latitude empfangen: %c%d*%d\n", sign, latHH, latMM);
        #endif
        if (sign == '-') latHH = -latHH;
        latSS = 0;
        updateLocationDependentVariables();
        // --- SOFORTIGE NEUBERECHNUNG ---
        calculateSiderealTime();
        AZ_to_EQ();
        #if DEBUG_MODE == 1
          Serial.printf("[DEBUG] > Neu gesetzt: latHH=%d, latMM=%d, sin_phi=%.4f\n", latHH, latMM, sin_phi);
        #endif
        response = '1';
      }
    }

    // Set Longitude (:Sg sDDD*MM#)
    // Wenn das Format ohne Vorzeichen war, setzen wir es manuell auf '+' Achtung: Fehler in Protokoll LX200 von Stellarium und SlySafari!!!
    else if (strncmp(command.c_str(), ":Sg", 3) == 0) {
      if (gpsHasFix) {
        #if DEBUG_MODE == 1
          Serial.printf("[DEBUG] SET Longitude empfangen, werden abgewiesen, da GPS aktv (Original: %s)\n", command.c_str());
        #endif
        response = '1'; // GPS-Daten sind aktiv, Befehl bestätigen
      } 
      else {
        // Prüfe, ob das Zeichen nach ':Sg' eine Ziffer ist (kein Vorzeichen)
        if (isdigit(command.charAt(3))) { 
          sscanf(command.c_str(), ":Sg%3d*%2d#", &longHH, &longMM);
          sign = '+';
        } 
        else {
          sscanf(command.c_str(), ":Sg%c%3d*%2d#", &sign, &longHH, &longMM);
        }

        // Unklarheiten im LX200 Protokoll bei :Sg https://github.com/Stellarium/stellarium/blob/master/plugins/TelescopeControl/src/Lx200/Lx200Command.cpp
        // Apps senden 0-360 Grad ohne Vorzeichen. Wir rechnen das in +/- 180 Grad um.
        // Ein Wert > 180 (z.B. 347°) ist eine westliche Länge.
        if (longHH > 180) {
          longHH = longHH - 360; // 347° - 360° wäre -13° (wäre westliche Länge)
                                 // Dessau liegt aber Ost! Hier liegt das Problem.
                                 // Stellarium und SkySafari sollten ca. 12° senden. 360° - 347° ist die Lösung
        }
        
        // Originaldatensatz:    ":Sg347*33#"
        // HINWEIS: Laut Ihrem Log sendet Stellarium 347°. Das ist für Dessau (ca. 12° Ost) falsch.
        // Standort- Verarbeitung der beiden Astronomie App ist falsch!

        // Wandlung bei negativ behafteten Vorzeichen ()
        if (sign == '-') longHH = -longHH;

        longSS = 0;

        // --- SOFORTIGE NEUBERECHNUNG ---
        calculateSiderealTime();
        AZ_to_EQ();
        
        #if DEBUG_MODE == 1
          Serial.printf("[DEBUG] SET Longitude empfangen (Original: %s)\n", command.c_str());
          Serial.printf("[DEBUG] > Neu gesetzt: longHH=%d, longMM=%d\n", longHH, longMM);
        #endif
        
        response = '1';
      }
    }

    // Set UTC-Offset (:SG f.f#)
    else if (sscanf(command.c_str(), ":SG%f#", &utc) == 1) {
    #if DEBUG_MODE == 1
      Serial.printf("[DEBUG] SET UTC-Offset empfangen: %.1f\n", utc);
    #endif
    
    // Konfiguriere die ESP32-Zeitzone dynamisch mit dem Offset von der App
    configTime((long)(utc * -3600.0), 0, "pool.ntp.org");

    // --- SOFORTIGE NEUBERECHNUNG ---
      calculateSiderealTime();
      AZ_to_EQ();

    #if DEBUG_MODE == 1
      Serial.println("[DEBUG] > ESP32-Zeitzone mit App-Offset neu konfiguriert.");
    #endif

    response = '1';
  }

    // Set Local Time (:SL HH:MM:SS#)
    else if (sscanf(command.c_str(), ":SL%2d:%2d:%2d#", &t_hr, &t_mi, &t_sec) == 3) {
      if (gpsHasFix) {
        #if DEBUG_MODE == 1
          Serial.printf("[DEBUG] SET Local Time empfangen, werden abgewiesen, da GPS aktv: %02d:%02d:%02d\n", t_hr, t_mi, t_sec);
        #endif
        response = '1'; // GPS-Daten sind aktiv, Befehl bestätigen
      } 
      else {
        #if DEBUG_MODE == 1
          Serial.printf("[DEBUG] SET Local Time empfangen: %02d:%02d:%02d\n", t_hr, t_mi, t_sec);
        #endif
        // Speichere die Zeit nur temporär
        temp_hr = t_hr; temp_mi = t_mi; temp_sec = t_sec;

        // Wenn wir auch schon ein Datum haben, setze beides zusammen
        if (temp_d != -1) {
          setLocalTime(temp_hr, temp_mi, temp_sec, temp_d, temp_mnth, temp_yr);
          updateTimeVariables();
          calculateSiderealTime();
          AZ_to_EQ();
          #if DEBUG_MODE == 1
            Serial.printf("[DEBUG] > Systemzeit & Datum atomar gesetzt auf: %02d/%02d/%d %02d:%02d:%02d\n", mnth, d, yr, hr, mi, sec);
          #endif
          // Reset der temporären Variablen
          temp_d = -1; 
        }
        response = '1';
      }
    }

    // Set Date (:SC MM/DD/YY#)
    else if (sscanf(command.c_str(), ":SC%2d/%2d/%2d#", &t_mnth, &t_d, &t_yr) == 3) {
      if (gpsHasFix) {
        #if DEBUG_MODE == 1
          Serial.printf("[DEBUG] SET Date empfangen, werden abgewiesen, da GPS aktv: %02d/%02d/%02d\n", t_mnth, t_d, t_yr);
        #endif
        response = '1'; // GPS-Daten sind aktiv, Befehl abweisen
      } 
      else {
        #if DEBUG_MODE == 1
          Serial.printf("[DEBUG] SET Date empfangen: %02d/%02d/%02d\n", t_mnth, t_d, t_yr);
        #endif
        // Speichere das Datum nur temporär
        temp_d = t_d; temp_mnth = t_mnth; temp_yr = t_yr + 2000;

        // Wenn wir auch schon eine Zeit haben, setze beides zusammen
        if (temp_hr != -1) {
          setLocalTime(temp_hr, temp_mi, temp_sec, temp_d, temp_mnth, temp_yr);
          updateTimeVariables();
          calculateSiderealTime();
          AZ_to_EQ();
          #if DEBUG_MODE == 1
            Serial.printf("[DEBUG] > Systemzeit & Datum atomar gesetzt auf: %02d/%02d/%d %02d:%02d:%02d\n", mnth, d, yr, hr, mi, sec);
          #endif
          // Reset der temporären Variablen
          temp_hr = -1;
        }
        response = '1';
      }
    }
#endif // Ende PROTOCOL_MODE == 0
  }

  // LX200 Sync Command
  else if (command.equals(":CM#")) {
    long targetAz_s, targetAlt_s;
    long targetAziCount, targetAltCount;
    const double ARCSECONDS_PER_REVOLUTION = 1296000.0;

    // 1. Berechne, welche Alt/Az-Koordinaten das Ziel haben sollte
    EQ_to_AZ(targetAR_s, targetDEC_s, &targetAz_s, &targetAlt_s);

    // 2. Berechne, welchem Encoder-Wert diese "wahren" Koordinaten entsprechen
    targetAltCount = (long)(targetAlt_s * (double)PULSES_FOR_360_DEG_ALTITUDE / ARCSECONDS_PER_REVOLUTION);
    targetAziCount = (long)(targetAz_s * (double)PULSES_FOR_360_DEG_AZIMUTH / ARCSECONDS_PER_REVOLUTION);

    // 3. Berechne den Unterschied zum aktuell gemessenen Roh-Wert der Encoder
    encoderAltOffset = targetAltCount - EncoderValueAlt;
    encoderAziOffset = targetAziCount - EncoderValueAzi;
    
    // Bestätige die Synchronisation
    response = '1'; // SYNC COMPLETE Oder eine andere passende Antwort
  }

  // LX200 Distance Query
  else if (command.equals(":D#")) {
    #if DEBUG_MODE == 1
      // Gib im seriellen Monitor aus, dass wir auf die Distanz-Anfrage antworten.
      Serial.println("[DEBUG] BT (LX200) ---> ANTWORT: # (auf :D# Anfrage)");
    #endif
    response = '#';
  }

  // ASCOM Befehle
  else if (command.charAt(0) == 'y') { // Report encoder positions
    int altVal = EncoderValueAlt;
    int aziVal = EncoderValueAzi;
    byte buf[4] = {0, 0, 0, 0}; // Puffer standardmäßig mit Nullen initialisieren
    // Werte über 16Bit (+/- 32767) sind abzuweisen für EK's Files, Bit 15 sollte automatisch schon für negative Zahl gesetzt sein,
    // wenn der Wert sich zwischen 0 und -32767 befindet
    // PRÜFUNG: Sicherstellen, dass die Werte im gültigen 16-Bit-Bereich liegen (-32768 bis 32767)
    if (altVal >= -32768 && altVal <= 32767 && aziVal >= -32768 && aziVal <= 32767) {
      // Werte sind gültig, in Puffer schreiben.
      // Negative Werte werden automatisch korrekt umgewandelt.
      buf[0] = lowByte(altVal);
      buf[1] = highByte(altVal);
      buf[2] = lowByte(aziVal);
      buf[3] = highByte(aziVal);
    }
    // Wenn die Werte ungültig sind, wird der mit Nullen initialisierte Puffer gesendet,
    // genau wie in Ihrem ursprünglichen Code.
    response = String((char*)buf, 4);

  } 
  else if (command.charAt(0) == 'z') {
    preferences.begin("EncRes", false);
    preferences.putUChar("EncA", command.charAt(1));
    preferences.putUChar("EncB", command.charAt(2));
    preferences.putUChar("EncC", command.charAt(3));
    preferences.putUChar("EncD", command.charAt(4));
    preferences.end();
    response = 'r';
  } 
  else if (command.charAt(0) == 'p') {
    response = String((char)0x00);
  }
  // ASCOM 'h' (nur im LX200-Modus aktiv, da es mit NexStar 'h' kollidiert)
#if PROTOCOL_MODE == 0
  else if (command.charAt(0) == 'h') {
    byte encoderRes[4];
    preferences.begin("EncRes", true);
    encoderRes[0] = preferences.getUChar("EncA", 0);
    encoderRes[1] = preferences.getUChar("EncB", 0);
    encoderRes[2] = preferences.getUChar("EncC", 0);
    encoderRes[3] = preferences.getUChar("EncD", 0);
    preferences.end();
    response = String((char*)encoderRes, 4);
  } 
#endif

  return response; // 3. Die gesammelte Antwort ganz am Ende zurückgeben
}

// =================================================================
// HILFSFUNKTIONEN
// =================================================================

void printEncoderValueBT(long val) {
  char buffer[12];
  sprintf(buffer, "%+06ld", val);

  #if DEBUG_MODE == 1
    Serial.print(buffer); // Gebe die formatierte Zahl auch im Debug-Monitor aus
  #endif

  SerialBT.print(buffer);
}