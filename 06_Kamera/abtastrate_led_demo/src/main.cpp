/*
 * Kamera-Abtastraten-Demo für das MXChip AZ3166 (Azure IoT DevKit)
 *
 * Feste Frequenzen:
 *   WiFi-LED  :  5 Hz
 *   Azure-LED : 10 Hz
 *   User-LED  : 30 Hz
 * RGB-LED (grün): umschaltbar
 *   Taste A : RGB-Frequenz   5 Hz -> 10 Hz -> 30 Hz -> 5 Hz ...
 *   Taste B : Tastverhältnis aller LEDs  50 % <-> 10 % (kurze Blitze)
 *
 * Frequenz = volle Ein/Aus-Zyklen pro Sekunde (30 Hz = 30 Blitze pro Sekunde).
 * Hinweis: Beim Reset keine Taste gedrückt halten (sonst startet das Board
 * im Konfigurationsmodus).
 */
#include <Arduino.h>
#include "OledDisplay.h"
#include "RGB_LED.h"

static const uint32_t FREQS_HZ[] = {5, 10, 30};
static const uint8_t  NUM_FREQS  = sizeof(FREQS_HZ) / sizeof(FREQS_HZ[0]);
static const uint8_t  DUTY_PCT[] = {50, 10};

RGB_LED rgbLed;   // 1-kHz-PWM intern, wird aber nur mit 0 % / 100 % betrieben

struct Channel {
    int      pin;        // -1 = RGB-LED
    uint32_t freqHz;
    bool     on;
    uint32_t onUs, offUs, nextEdgeUs;
};

static Channel channels[] = {
    {LED_WIFI,  5,  false, 0, 0, 0},
    {LED_AZURE, 10, false, 0, 0, 0},
    {LED_USER,  30, false, 0, 0, 0},
    {-1,        5,  false, 0, 0, 0},   // RGB, per Taste A umschaltbar
};
static const uint8_t NUM_CH = sizeof(channels) / sizeof(channels[0]);
static Channel &rgbCh = channels[NUM_CH - 1];

static uint8_t rgbFreqIdx = 0;
static uint8_t dutyIdx    = 0;

static void writeChannel(Channel &c, bool on)
{
    c.on = on;
    if (c.pin < 0) {
        if (on) rgbLed.setColor(0, 255, 0);   // grün, volle Helligkeit, keine PWM-Modulation
        else    rgbLed.turnOff();
    } else {
        digitalWrite(c.pin, on ? HIGH : LOW);
    }
}

static void updateDisplay()
{
    char buf[32];
    Screen.clean();
    Screen.print(0, "WiFi5 Az10 Usr30");
    snprintf(buf, sizeof(buf), "RGB:  %lu Hz", (unsigned long)rgbCh.freqHz);
    Screen.print(1, buf);
    snprintf(buf, sizeof(buf), "Duty: %u %%", DUTY_PCT[dutyIdx]);
    Screen.print(2, buf);
    Screen.print(3, "A:RGB-Hz B:Duty");
}

// Setzt Zeiten neu und startet alle Kanäle phasengleich
static void applySettings()
{
    rgbCh.freqHz = FREQS_HZ[rgbFreqIdx];
    for (uint8_t i = 0; i < NUM_CH; i++) {
        Channel &c = channels[i];
        uint32_t periodUs = 1000000UL / c.freqHz;
        c.onUs  = periodUs * DUTY_PCT[dutyIdx] / 100;
        c.offUs = periodUs - c.onUs;
        writeChannel(c, false);
    }
    updateDisplay();                       // I2C-Ausgabe dauert einige ms -> danach neu synchronisieren
    Serial.printf("RGB %lu Hz, Duty %u %%\r\n",
                  (unsigned long)rgbCh.freqHz, DUTY_PCT[dutyIdx]);
    uint32_t now = micros();
    for (uint8_t i = 0; i < NUM_CH; i++) channels[i].nextEdgeUs = now;
}

// Entprellte Flankenerkennung (Tasten sind active-low)
static bool pressed(int pin, bool &lastState, uint32_t &lastChangeMs)
{
    bool down = digitalRead(pin) == LOW;
    uint32_t now = millis();
    if (down != lastState && now - lastChangeMs > 30) {
        lastState = down;
        lastChangeMs = now;
        return down;
    }
    return false;
}

void setup()
{
    Serial.begin(115200);
    pinMode(LED_WIFI, OUTPUT);
    pinMode(LED_AZURE, OUTPUT);
    pinMode(LED_USER, OUTPUT);
    pinMode(USER_BUTTON_A, INPUT);
    pinMode(USER_BUTTON_B, INPUT);
    applySettings();
}

void loop()
{
    static bool aState = false, bState = false;
    static uint32_t aMs = 0, bMs = 0;

    if (pressed(USER_BUTTON_A, aState, aMs)) {
        rgbFreqIdx = (rgbFreqIdx + 1) % NUM_FREQS;
        applySettings();
    }
    if (pressed(USER_BUTTON_B, bState, bMs)) {
        dutyIdx = (dutyIdx + 1) % 2;
        applySettings();
    }

    // Driftfreies Timing je Kanal: nächste Flanke relativ zur vorigen planen (überlauffest)
    uint32_t now = micros();
    for (uint8_t i = 0; i < NUM_CH; i++) {
        Channel &c = channels[i];
        if ((int32_t)(now - c.nextEdgeUs) >= 0) {
            writeChannel(c, !c.on);
            c.nextEdgeUs += c.on ? c.onUs : c.offUs;
        }
    }
}
