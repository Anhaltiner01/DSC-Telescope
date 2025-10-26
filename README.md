# ESP32 Teleskop DSC Interface

Ein ESP32-basiertes Interface für Teleskope (Digital Setting Circles), das Encoder-Positionen ausliest und an gängige Planetariums-Software übermittelt.

Dieses Projekt (Version 2.1) liest zwei Quadratur-Encoder (für Altitude und Azimut) aus und stellt die Position des Teleskops über verschiedene Protokolle und Kanäle bereit.

Eine zentrale Funktion dieser Firmware ist eine Zustandsmaschine für exklusive Verbindungen. Um die Stabilität zu maximieren, bleibt nur der erste verbundene Kanal (sei es Bluetooth Classic, BLE oder WLAN) aktiv, während die anderen zur Stabilisierung abgeschaltet werden.

## Hauptmerkmale

* **Multikanal-Konnektivität**: Bietet drei Verbindungsmöglichkeiten:
    * WLAN (Wi-Fi Access Point)
    * Bluetooth Classic
    * Bluetooth LE (BLE)
* **Multi-Protokoll-Unterstützung**: Implementiert die Protokolle LX200, NexStar, ASCOM und das einfache SkySafari-Protokoll.
* **Intelligente Zustandsmaschine**: Nur die erste aktive Verbindung wird bedient, um Konflikte und WLAN/Bluetooth-Instabilitäten zu vermeiden.
* **GPS-Integration**: Optionale Unterstützung für ein GPS-Modul (z.B. GY-NEO6mv2) zum automatischen Abruf von Standort und genauer Zeit.
* **USB-Debugging**: Bietet eine Debug-Schnittstelle über den USB-Anschluss (UART0).
* **Hohe Kompatibilität**: Durch einen umschaltbaren `PROTOCOL_MODE` kann die Firmware für verschiedene Programme optimiert werden.

## Benötigte Hardware

* ESP32 Dev Module
* Zwei Quadratur-Encoder (für die Alt/Az-Achsen)
* Optional: GPS-Modul (z.B. GY-NEO6mv2)

## Konfiguration

Die gesamte Konfiguration des Projekts erfolgt in der Datei `config.h`.

Die wichtigsten Einstellungen sind:

* `PROTOCOL_MODE`: Wählt das primäre Protokoll aus.
    * `0 = LX200_MODE`: Empfohlen für SkySafari 7 Pro.
    * `1 = NEXSTAR_MODE`: Empfohlen für neue Stellarium-Versionen.
* `PIN_ENCODER_...`: Definiert die GPIO-Pins, an denen die Encoder für Altitude und Azimut angeschlossen sind.
* `PULSES_FOR_360_...`: **(WICHTIGSTE EINSTELLUNG)** Hier muss die genaue Anzahl der Encoder-Impulse (inkl. Getriebeübersetzung, multipliziert mit 4 für Quadratur) für eine 360°-Drehung jeder Achse kalibriert und eingetragen werden.
* `WIFI_AP_SSID` / `WIFI_AP_PASSWORD`: Legt die Zugangsdaten für den WLAN Access Point fest.
* `BLUETOOTH_DEVICE_NAME` / `BLE_DEVICE_NAME`: Legt die Namen für die Bluetooth-Dienste fest.
* `PIN_GPS_RX` / `PIN_GPS_TX`: Definiert die Pins für das optionale GPS-Modul.
* `DEFAULT_LAT...` / `DEFAULT_LONG...`: Ein Fallback-Standort, falls kein GPS verwendet wird.

## Installation & Kompilierung

Das Projekt ist für die Arduino IDE (mit ESP32-Board-Unterstützung) ausgelegt.

### Benötigte Bibliotheken

Die meisten Bibliotheken sind Teil des ESP32-Cores. Folgende externe Bibliothek muss über den Arduino Bibliotheksverwalter installiert werden:

* `TinyGPSPlus` von M.Hart (Version 1.0.3 wurde verwendet)

### WICHTIGER HINWEIS ZUR KOMPILIERUNG

Aufgrund der Größe der Firmware (durch die gleichzeitige Nutzung von WLAN, BT Classic und BLE) muss in der Arduino IDE ein angepasstes Partitionsschema ausgewählt werden.

Wählen Sie unter `Werkzeuge -> Partition Scheme`:
**`No OTA (2MB APP / 2MB SPIFFS)`**

Andernfalls ist der Flash-Speicher für die Applikation zu klein, und das Kompilieren schlägt fehl.

## Verwendung

1.  Flashen Sie die Firmware auf den ESP32 (mit dem korrekten Partitionsschema).
2.  Der ESP32 startet und bietet alle drei Verbindungsdienste gleichzeitig an (WLAN AP, BT Classic, BLE).
3.  Verbinden Sie Ihre Planetariums-Software mit einem der Geräte:
    * **WLAN**: `TelescopeDSC_WiFi` (Passwort: `12345678`), IP: `192.168.4.1`, Port: `4030`
    * **Bluetooth**: `TelescopeDSC_BT`
    * **BLE**: `TelescopeDSC_BLE`
4.  Sobald die erste Verbindung erfolgreich hergestellt wurde, werden die anderen beiden Kanäle deaktiviert, um die Stabilität zu gewährleisten.
5.  Bei einer Trennung startet der ESP32 nach einem Timeout (30 Sekunden) neu und bietet wieder alle Kanäle an.

### Protokoll-Empfehlung

(Stand Oktober 2025)

* Für **SkySafari 7 Pro**: `PROTOCOL_MODE = 0` (LX200) verwenden.
* Für **Stellarium** (neue Versionen): `PROTOCOL_MODE = 1` (NexStar) verwenden.

## Autor

* Anhaltiner01
