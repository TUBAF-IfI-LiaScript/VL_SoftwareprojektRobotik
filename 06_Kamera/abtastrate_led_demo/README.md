<!--
author:  Sebastian Zug; Claude (Anthropic)
version: 0.1.0
-->

# abtastrate_led_demo

Live-Demo für **[VL 06 Kamera](../06_Kamera.md)** (Robotik, WiSe 2026/27): Wie beeinflusst die Bildrate einer Kamera, was wir von einem periodischen Signal sehen? Ein MXChip AZ3166 (Azure IoT DevKit) lässt LEDs mit bekannten Frequenzen blinken, die Studierenden filmen das Board mit verschiedenen Kameras bzw. Bildraten.

## Belegung

| LED              | Frequenz                       |
| ---------------- | ------------------------------ |
| WiFi             | fest 5 Hz                      |
| Azure            | fest 10 Hz                     |
| User             | fest 30 Hz                     |
| RGB (grün)       | Taste A: 5 → 10 → 30 → 5 Hz    |

- **Taste B:** Tastverhältnis aller LEDs 50 % ↔ 10 % (kurze Blitze, zeigt verpasste Ereignisse bei kurzer Belichtungszeit)
- **OLED:** aktuelle RGB-Frequenz und Tastverhältnis
- Frequenz = volle Ein/Aus-Zyklen pro Sekunde. Bei jedem Tastendruck starten alle LEDs phasengleich; das Timing läuft driftfrei über `micros()`.
- Die RGB-LED wird nur mit 0 % / 100 % betrieben, damit ihre interne 1-kHz-PWM keine zusätzlichen Artefakte erzeugt.

## Bauen und Flashen

```bash
pio run -t upload
```

Alternativ `.pio/build/mxchip_az3166/firmware.bin` per Drag & Drop auf das USB-Laufwerk `AZ3166` kopieren. Beim Reset keine Taste gedrückt halten, sonst startet das Board im Konfigurationsmodus.

## Erwartete Beobachtung (Kamera mit 30 fps)

- **5 Hz:** sauber aufgelöst, ca. 3 Bilder an / 3 Bilder aus
- **10 Hz:** nur 3 Bilder pro Periode, unregelmäßiges Muster
- **30 Hz:** Blinkfrequenz = Bildrate → LED wirkt dauerhaft an/aus oder ändert sich nur langsam (Aliasing); bei 10 % Tastverhältnis oft ganz dunkel

Vergleich: Smartphone-Zeitlupe (120/240 fps) löst auch 30 Hz wieder auf.
