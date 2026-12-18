# Leuchtspiegel

Ein Ganzkörperspiegel (40 × 160 × 5 cm), der dort leuchtet, wo deine Hand ist.
Je näher die Hand, desto heller. Je mehr Fläche sie abdeckt, desto grösser das Licht.
Gesteuert übers Handy, ohne Internet und ohne Cloud.

- **Demo im Browser:** `docs/index.html` (über GitHub Pages: `https://jan302.github.io/leuchtspiegel/`)
- **Bauanleitung:** `docs/anleitung.html`
- **Programm für den ESP32:** `firmware/spiegel/spiegel.ino`

## So funktioniert es

- 1012 LEDs (WS2812B, 60/m) in 11 senkrechten Bahnen hinter Opal-Polystyrol und Spionspiegel-Glas
- 2 Tiefensensoren VL53L5CX (8 × 8 Zonen) oben und unten erkennen die Hand
- Ein ESP32 berechnet das Licht und macht ein eigenes WLAN «Spiegel» für die Handy-App
- In der App: Ein/Aus, Farbe, Helligkeit, Grundleuchten, Abstand, Lichtgrösse und ein kleiner Spiegel zum Drüberfahren

## Programm aufspielen

1. Arduino IDE 2 installieren
2. Boards Manager: `esp32 by Espressif Systems`
3. Library Manager: `FastLED` und `SparkFun VL53L5CX`
4. `firmware/spiegel/spiegel.ino` öffnen, `AP_PASS` ändern, Board «ESP32 Dev Module», hochladen

Alle Details stehen in der Bauanleitung.
