<!--
author:  Sebastian Zug; Claude (Anthropic)
version: 0.1.3
-->

# nano_imu_demo

Live-Demo für **[VL 04 Sensorik](../04_Sensorik.md)** (Robotik, WiSe 2026/27): die komplette Messkette einer IMU, vom Chip bis zur Drift, am Arduino Nano 33 BLE Sense **Rev2** (BMI270 + BMM150). Die Demo ist kein Übungsgegenstand.

```mermaid
flowchart LR
  A["BMI270 / BMM150<br/>Rohwerte in g, °/s, µT"] --> B["firmware/nano_imu<br/>Textzeilen über USB"]
  B -->|"/dev/ttyACM0"| C["treiber<br/>Einheiten, header.stamp,<br/>frame_id, Kovarianz"]
  C -->|"/imu, /imu/mag<br/>QoS sensor_data"| D["drift<br/>Bias schätzen, integrieren"]
  D -->|"/drift/winkel_roh<br/>/drift/winkel_korrigiert"| E["rqt_plot"]
```

**Warum diese Demo?** Am TurtleBot sind Firmware (OpenCR) und Treiber (`turtlebot3_node`) im Betrieb nicht einsehbar, `/imu` kommt dort bereits gefiltert an. Hier ist jede Station offen: Sie sehen, welche Entscheidungen zwischen Chip und ROS-Nachricht fallen, und können sie ändern. Dieselben fünf Fragen stellt VL 04 danach dem TurtleBot-Treiber.

## Inhalt

| Teil | Datei | Aufgabe |
| --- | --- | --- |
| Firmware | `firmware/nano_imu/nano_imu.ino` | liest den Chip, schickt `I,<ms>,ax,ay,az,gx,gy,gz` und `M,<ms>,mx,my,mz` |
| Treiber | `nano_imu_demo/nano_imu_demo/treiber.py` | rechnet in SI-Einheiten um, setzt Zeitstempel (Empfangszeit), `frame_id` und Kovarianz, `orientation_covariance[0] = -1` |
| Verarbeitung | `nano_imu_demo/nano_imu_demo/drift.py` | schätzt Bias und σ der Drehrate um z im Stillstand, integriert den Gierwinkel roh und korrigiert |
| Start | `nano_imu_demo/launch/demo.launch.py` | startet Treiber und Verarbeitung (Argumente `port`, `kalibrierzeit`, `gyro_std`) |
| Test ohne Board | `nano_imu_demo/nano_imu_demo/board_simulator.py` | erzeugt **erfundene** Zeilen auf einem Pseudo-Terminal, nur zum Testen |

## Die Messkette im Detail

An jeder der vier Stationen fällt eine Entscheidung, die man dem fertigen Messwert später nicht mehr ansieht. Die Zahlen stammen aus einer Aufnahme am 30.11.2026 (Board liegt still).

### 1 · Chip: BMI270 und BMM150

| | BMI270 | BMM150 |
| :-- | :-- | :-- |
| misst | Beschleunigung und Drehrate, je 3 Achsen (MEMS) | Magnetfeld, 3 Achsen |
| Rate (von der Bibliothek eingestellt) | 100 Hz | ≈ 10 Hz |
| Einheit der Bibliothek `Arduino_BMI270_BMM150` | g, °/s | µT |
| Auflösung Drehrate | ± 2000 °/s auf 16 Bit → **0,061 °/s je Stufe** | – |
| Anbindung | interner I²C-Bus `Wire1` | über den BMI270 |

Bias und Rauschen stecken schon in den Rohwerten. Gemessen im Stillstand: Bias der Drehrate um z **−0,106 °/s**, Streuung **σ = 0,042 °/s**. Das Rauschen ist also kleiner als eine Stufe: Hier begrenzt die Auflösung, nicht das Rauschen. Das Datenblatt erlaubt einen Bias bis ± 0,5 °/s.

### 2 · Firmware: wie oft, und in welchem Format?

Die Firmware entscheidet über die **Abtastrate** und das **Übertragungsformat**.

**Format:** eine Textzeile je Messung, Felder durch Komma getrennt:

```text
I,<millis>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>     Beschleunigung [g], Drehrate [°/s]
M,<millis>,<mx>,<my>,<mz>                    Magnetfeld [µT]
# <Text>                                     Kommentar (Start, Abtastraten)
```

+ Text statt Binär: im seriellen Monitor lesbar. Eine `I`-Zeile hat rund 60 Byte, bei 100 Hz also ≈ 6 kB/s – für USB kein Problem.
+ `<millis>` ist die Uhr des Boards seit dem Einschalten. Sie läuft **nicht synchron** zum Rechner und wird deshalb nicht als Zeitstempel verwendet.
+ Ein `i` vom Rechner fragt die eingestellten Abtastraten erneut ab; der Treiber schickt es beim Start.

**Abtastrate – die Fehlersuche bei der Vorbereitung.** Die Bibliothek stellt den Chip auf 100 Hz, die erste Firmware schickte aber nur 56 Zeilen pro Sekunde. Gemessen jeweils mit `ros2 topic hz /imu`:

| Schritt | Rate | Erkenntnis |
| :-- | --: | :-- |
| erste Firmware: auf das Bereit-Flag des Chips warten, Felder einzeln mit `Serial.print` | 56 Hz | zu langsam |
| Flags anders abfragen | 60 Hz | war nicht die Ursache |
| ganze Zeile zusammensetzen, ein `Serial.println` | 78 Hz | viele kleine USB-Pakete kosten Zeit |
| eigener 10-ms-Takt mit `micros()` statt Bereit-Flag | 85 Hz | ein Durchlauf dauerte noch 11–14 ms |
| **`Wire1.setClock(400000)`**: I²C mit 400 statt 100 kHz | **101 Hz** | Ursache: das Auslesen über den I²C-Bus |

Ohne Nachmessen wäre das nicht aufgefallen. Daraus folgt die erste der fünf Fragen an jeden Treiber: *Wie oft liefert er wirklich Werte?*

### 3 · Treiber: aus der Zeile wird eine ROS-Nachricht

`treiber.py` ist ein gewöhnlicher ROS-2-Knoten. Ein eigener Thread liest die serielle Schnittstelle, damit `rclpy.spin` nicht blockiert. Die fünf Fragen aus VL 04 beantwortet dieser Treiber so:

| Frage | Antwort im Treiber | Code |
| :-- | :-- | :-- |
| Wie oft? | so oft die Firmware schickt: `/imu` ≈ 100 Hz, `/imu/mag` ≈ 10 Hz | – |
| Wann gestempelt? | **Empfangszeit** auf dem Rechner, direkt nach `readline()` | `self.get_clock().now()` |
| Einheit, Frame? | °/s → rad/s, g → m/s² (× 9,80665), µT → T; Frame `imu_link` | Konstanten `DEG`, `G`, `MICRO_TESLA`; Parameter `frame_id` |
| Gemessen oder geschätzt? | nur gemessen; keine Orientierung → `orientation_covariance[0] = -1` (REP 145) | `imu_senden` |
| Wie unsicher? | Kovarianz aus den Parametern `gyro_std`, `accel_std`; Standard 0 = „unbekannt“ | Diagonale `[0]`, `[4]`, `[8]` |

+ **Zeitstempel = Empfangszeit ist eine Notlösung.** Die Messung lag schon ein paar Millisekunden zurück (USB, Puffer). Über USB ist das vertretbar, über WLAN wäre es das nicht. Besser wäre die Uhr des Boards plus ein geschätzter Versatz zur Rechneruhr.
+ **QoS `sensor_data`** (best effort): Eine verlorene IMU-Nachricht nachzuliefern lohnt nicht, die nächste kommt in 10 ms.
+ **Kovarianz mit dem gemessenen σ eintragen:** σ = 0,042 °/s = 0,00073 rad/s, also

  ```bash
  ros2 launch nano_imu_demo demo.launch.py port:=/dev/ttyACM0 gyro_std:=0.00073
  ```

  Ohne `gyro_std` bleibt die Kovarianz 0 („unbekannt“).

### 4 · Verarbeitung: vom Bias zur Drift

`drift.py` arbeitet in zwei Phasen:

1. **Kalibrieren** (Parameter `kalibrierzeit`, Standard 10 s): Das Board liegt still. Aus allen Drehraten um z schätzt der Knoten Bias $\hat b$ (Mittelwert) und σ – bei 100 Hz aus rund 1000 Werten.
2. **Integrieren**: Gierwinkel roh und mit abgezogenem Bias,

   $$\psi_{k+1} = \psi_k + (\omega_{z,k} - \hat b)\,\Delta t_k$$

   mit $\Delta t_k$ aus den Zeitstempeln (`header.stamp`), nicht aus der Soll-Rate.

Alle 5 s meldet der Knoten Winkel, tatsächliche Rate und die größte Lücke zwischen zwei Nachrichten. `/drift/neu` setzt die Winkel auf 0 und kalibriert neu.

**Warum auch der korrigierte Winkel driftet:** Der Bias ist nur geschätzt. Bei σ = 0,042 °/s und N ≈ 1000 Werten liegt die Schätzung grob um $\sigma/\sqrt N \approx 0{,}0013$ °/s daneben. Nach 53 s sind das ≈ 0,07° – gemessen wurden −0,06°. Dazu kommt, dass sich der Bias mit der Temperatur verschiebt. (Weil σ kleiner als eine Stufe des Chips ist, gilt $\sigma/\sqrt N$ hier nur grob.)

| nach 53 s Stillstand | Gierwinkel |
| :-- | --: |
| roh integriert | −5,6° |
| Bias abgezogen | −0,06° |

### Zum Vergleich: der TurtleBot

| Frage | Nano (diese Demo) | TurtleBot (`turtlebot3_node` + OpenCR) |
| :-- | :-- | :-- |
| Wie oft? | 100 Hz | 20 Hz (Timer 50 ms) |
| Wann gestempelt? | Empfang am Rechner | Timer auf dem Pi, **vor** dem Auslesen |
| Gemessen oder geschätzt? | keine Orientierung (−1) | Orientierung auf dem OpenCR geschätzt: Bias beim Start, Totzone \|ω\| < 0,18 °/s, Madgwick-Filter ohne Magnetometer |
| Wie unsicher? | Kovarianz 0 oder aus `gyro_std` | Kovarianz 0 |

## Vorbereitung

1. Arduino-IDE: Board-Paket „Arduino Mbed OS Nano Boards“ und Bibliothek `Arduino_BMI270_BMM150` installieren, Sketch hochladen. Im seriellen Monitor erscheinen die Abtastraten und dann die Messzeilen. Alternativ mit `arduino-cli` (FQBN `arduino:mbed_nano:nano33ble`).
2. Das Paket liegt im Kurs-Repo unter `04_Sensorik/nano_imu_demo`. Kurs-Repo klonen, den Ordner in einen Workspace verlinken, bauen und sourcen. Der Ordnername des Workspace ist beliebig:

   ```bash
   git clone https://github.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik.git ~/VL_SoftwareprojektRobotik
   mkdir -p ~/nano_ws/src
   ln -s ~/VL_SoftwareprojektRobotik/04_Sensorik/nano_imu_demo ~/nano_ws/src/nano_imu_demo
   cd ~/nano_ws && colcon build --symlink-install
   source install/setup.bash                # in zsh: source install/setup.zsh
   ```

   Nur diesen Ordner statt des ganzen Kurs-Repos holen:

   ```bash
   git clone --filter=blob:none --sparse https://github.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik.git ~/VL_SoftwareprojektRobotik
   cd ~/VL_SoftwareprojektRobotik && git sparse-checkout set 04_Sensorik/nano_imu_demo
   ```

   Die Firmware enthält ein `COLCON_IGNORE`, colcon baut nur das ROS-Paket. Das `source` gilt nur für das aktuelle Terminal; dauerhaft per Zeile in `~/.bashrc` bzw. `~/.zshrc`.
3. Zugriff auf den Port: Benutzer in der Gruppe `dialout` (`sudo usermod -aG dialout $USER`, danach neu anmelden).

## Ablauf der Demo

```bash
ros2 launch nano_imu_demo demo.launch.py port:=/dev/ttyACM0
```

1. **Stillstand:** Board liegt still, `drift` kalibriert 10 s und meldet Bias und σ der Drehrate. Theorie dazu: Bias, Rauschen, Präzision.
2. **Nachricht ansehen:** `ros2 topic echo /imu --once`. Wo kommen `stamp` und `frame_id` her? Warum steht in `orientation_covariance[0]` eine −1? `ros2 topic hz /imu` und `ros2 topic hz /imu/mag`: zwei Sensoren, zwei Raten.
3. **Drift sehen:** `ros2 run rqt_plot rqt_plot /drift/winkel_roh/data /drift/winkel_korrigiert/data`. Der rohe Winkel läuft weg, obwohl sich nichts dreht. (Meldungen zu `inotify`, `QLayout` oder `tight_layout` beim Start von `rqt_plot` sind harmlos.)
4. **Um 90° drehen:** Board von Hand um 90° drehen und zurück. Wie gut trifft der integrierte Winkel?
5. **Neu starten:** `ros2 service call /drift/neu std_srvs/srv/Trigger`. Auch der korrigierte Winkel driftet mit der Zeit, weil der Bias nie genau bekannt ist. Abhilfe: absolute Referenz und Fusion (VL 10/11).

## Zum Ausprobieren

+ **Kalibrierzeit ändern:** `kalibrierzeit:=1.0` gegen `kalibrierzeit:=30.0` – wie stark driftet der korrigierte Winkel jeweils?
+ **Temperatur:** Board nach der Kalibrierung eine Minute in der Hand halten. Was passiert mit dem korrigierten Winkel?
+ **Rate:** `PERIODE_US` in der Firmware auf 20000 setzen (50 Hz) oder `Wire1.setClock(400000)` auskommentieren und mit `ros2 topic hz /imu` nachmessen.
+ **Kovarianz:** `gyro_std` setzen und in `ros2 topic echo /imu --once` nachsehen, wo der Wert landet.

## Test ohne Hardware

```bash
ros2 run nano_imu_demo board_simulator          # gibt z. B. /dev/pts/3 aus
ros2 launch nano_imu_demo demo.launch.py port:=/dev/pts/3
```

Die Werte des Simulators sind erfunden (Bias 0,3 °/s, σ 0,1 °/s) und dürfen nicht als Messung gezeigt werden.
