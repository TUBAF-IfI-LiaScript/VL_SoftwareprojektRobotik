// nano_imu.ino – Firmware für die Live-Demo „Messkette IMU“ (VL 04 Sensorik)
//
// Board:      Arduino Nano 33 BLE Sense Rev2 (BMI270 + BMM150)
// Bibliothek: Arduino_BMI270_BMM150 (Bibliotheksverwalter der Arduino-IDE)
// Autoren:    Sebastian Zug, Claude (Anthropic)
//
// Das Board schickt Rohwerte in den Einheiten der Bibliothek (g, °/s, µT)
// als Textzeilen über USB. Umrechnen in SI-Einheiten, Zeitstempel und
// frame_id sind bewusst Aufgabe des ROS-Treibers auf dem Rechner.
//
// Zeilenformat (eine Messung je Zeile, Felder durch Komma getrennt):
//   I,<millis>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>   Beschleunigung [g], Drehrate [°/s]
//   M,<millis>,<mx>,<my>,<mz>                  Magnetfeld [µT]
//   # <Text>                                   Kommentar (Start, Abtastraten)

#include "Arduino_BMI270_BMM150.h"

const unsigned long PERIODE_US = 10000;   // 100 Hz

void printInfo() {
  Serial.print("# Nano 33 BLE Sense Rev2, BMI270/BMM150, Raten [Hz]: acc=");
  Serial.print(IMU.accelerationSampleRate());
  Serial.print(" gyro=");
  Serial.print(IMU.gyroscopeSampleRate());
  Serial.print(" mag=");
  Serial.println(IMU.magneticFieldSampleRate());
}

void setup() {
  Serial.begin(115200);
  while (!Serial) { }                 // warten, bis der Rechner den Port öffnet

  if (!IMU.begin()) {
    Serial.println("# FEHLER: IMU nicht gefunden");
    while (true) { }
  }
  Wire1.setClock(400000);             // interner I2C-Bus zum Chip: 400 kHz statt 100 kHz
  printInfo();
}

void loop() {
  float ax, ay, az, gx, gy, gz, mx, my, mz;

  // Die Firmware taktet selbst: alle 10 ms (100 Hz, wie der Chip) eine Messung.
  // Auf das Bereit-Flag des Chips zu warten kostete jede Runde eine I2C-Abfrage
  // und ergab nur ~60–80 Hz.
  static unsigned long naechste = micros();
  if ((long)(micros() - naechste) >= 0) {
    naechste += PERIODE_US;
    IMU.readAcceleration(ax, ay, az);
    IMU.readGyroscope(gx, gy, gz);
    // Zeile erst zusammensetzen, dann in einem Aufruf senden:
    // viele kleine Serial.print-Aufrufe bremsen die USB-Verbindung aus.
    String z = "I," + String(millis()) + "," + String(ax, 5) + "," + String(ay, 5) + "," + String(az, 5)
             + "," + String(gx, 4) + "," + String(gy, 4) + "," + String(gz, 4);
    Serial.println(z);
  }

  // Das Magnetometer liefert seltener neue Werte – eigene Zeile
  if (IMU.magneticFieldAvailable()) {
    IMU.readMagneticField(mx, my, mz);
    String z = "M," + String(millis()) + "," + String(mx, 2) + "," + String(my, 2) + "," + String(mz, 2);
    Serial.println(z);
  }

  // Ein 'i' vom Rechner fragt die Abtastraten erneut ab
  if (Serial.available() && Serial.read() == 'i') {
    printInfo();
  }
}
