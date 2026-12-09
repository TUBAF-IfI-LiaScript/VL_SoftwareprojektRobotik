<!--

author:   Sebastian Zug & Georg Jäger & Claude Code (Opus 5.5) mit LiaScript Teaching-Agent
email:    sebastian.zug@informatik.tu-freiberg.de & Georg.Jaeger@informatik.tu-freiberg.de
version:  0.7.6
language: de
narrator: Deutsch Female

import:  https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/refs/heads/master/config.md
         https://raw.githubusercontent.com/liaTemplates/mermaid_template/master/README.md

-->

<!-- pruefe_hinweise: grenze=10 -->

[![LiaScript](https://raw.githubusercontent.com/LiaScript/LiaScript/master/badges/course.svg)](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/refs/heads/master/04_Sensorik/04_Sensorik.md)

# Sensorik und Odometrie

| Parameter            | Kursinformationen                                                                                         |
| -------------------- | --------------------------------------------------------------------------------------------------------- |
| **Veranstaltung:**   | @config.lecture                                                                                           |
| **Semester**         | @config.semester                                                                                          |
| **Hochschule:**      | `Technische Universität Freiberg`                                                                         |
| **Inhalte:**         | `Kenngrößen von Sensoren, Abtastung, IMU und Drift, Odometrie am Differentialantrieb`                     |
| **Link auf GitHub:** | https://github.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/blob/master/04_Sensorik/04_Sensorik.md |
| **Autoren**          | @author                                                                                                   |

--------------------------------------------------------------------------------

**Zielstellung der heutigen Veranstaltung** — nach dieser Vorlesung können Sie

+ die Sensoren des TurtleBots klassifizieren und jedem sein Topic und seinen Nachrichtentyp zuordnen,
+ Messbereich, Auflösung, Genauigkeit, Präzision und Querempfindlichkeit aus Datenblatt und Messreihe bestimmen,
+ eine Abtastrate bewerten, Aliasing vorhersagen und den Zeitstempel einer Nachricht von ihrer Empfangszeit unterscheiden,
+ die Messgrößen einer IMU nennen und die Drift aus einem Bias berechnen,
+ einem Sensortreiber fünf Fragen stellen (Rate, Zeitstempel, Einheit/Frame, gemessen oder geschätzt, Unsicherheit) und sie aus Code und Messung beantworten,
+ die Bewegungsgleichungen des Differentialantriebs über den Momentanpol herleiten, aus Encoder-Ticks ein Pose-Update berechnen, Fehlerquellen benennen und den Frame `odom` deuten.

<!-- kurslandkarte:knopf-start -->

<a href="https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=01" style="display: inline-block; padding: 0.5em 1.1em; background-color: #00718A; color: #ffffff; text-decoration: none; font-family: 'IBM Plex Sans', 'Segoe UI', system-ui, sans-serif; font-weight: 600;">🗺️ Diese Vorlesung in der Kurslandkarte →</a>

<!-- kurslandkarte:knopf-ende -->

--------------------------------------------------------------------------------

<!-- kurslandkarte:wo-start -->

## Wo stehen wir?

    --{{0}}--
Kurz zur Orientierung. Wir sind in Block 2, Termin 8 von 32. Sie wissen, was die Sensoren Ihres TurtleBots messen, wie genau und wie oft – und warum seine Odometrie nach jeder Runde ein Stück danebenliegt. Neu sind heute: Genauigkeit vs. Präzision, Abtastrate und Aliasing, IMU, Drift durch Integration, Differentialantrieb, Odometrie.

**Ziel im Projekt:** Sie wissen, was die Sensoren Ihres TurtleBots messen, wie genau und wie oft – und warum seine Odometrie nach jeder Runde ein Stück danebenliegt.

**Block 2 · Sensorgrundlagen** – Termin 8 von 32, heute farbig markiert

<!-- data-type="none" -->
| Woche | Vorlesung | Übung | Praktikum |
| :-- | :-- | :-- | :-- |
| **KW 49 · 30.11.–4.12.**<!-- style="background-color: rgba(255, 166, 0, 0.35); padding: 2px 6px; border-radius: 4px;" --> | **[VL 04 Sensorik + Odometrie](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/04_Sensorik/04_Sensorik.md)**<!-- style="background-color: rgba(255, 166, 0, 0.35); padding: 2px 6px; border-radius: 4px;" --> · Mi 2.12. |  |  |
| KW 50 · 7.–11.12. | [VL 05 Bildverarbeitung](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/05_Bildverarbeitung.md) · Mi 9.12.<br>[VL 06 Kamera + Draufsicht](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/06_Kamera/06_Kamera.md) · Do 10.12. |  |  |
| KW 51 · 14.–18.12. | [VL 07 LiDAR](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/07_LiDAR/07_LiDAR.md) · Mi 16.12. |  |  |
| KW 1 · 4.–8.1. |  | Ü 3 Sensordaten prüfen & visualisieren · Mi 6.1.<br>Ü 4 Kameradaten · Do 7.1. |  |
| KW 2 · 11.–15.1. |  |  | P 2 Bildkorrektur · Mi 13.1. |
| KW 3 · 18.–22.1. |  |  | P 3 Spurerkennung · Mi 20.1. |

- **Sie brauchen:** [Topics des TurtleBot](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=tbtopics) (VL 01) · [Aufbau einer Nachricht](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=msgdef) (VL 01) · [Pose](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=pose) (VL 03) · [Quaternion](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=quaternion) (VL 03) · [tf-Baum](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=tftree) (VL 03) · [Header & frame\_id](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=frameid) (VL 03) · [Steuerung ohne Rückkopplung](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=openloop) (Ü 2) · [ros2 bag](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=rosbag) (Ü 2)
- **Heute neu:** [Genauigkeit vs. Präzision](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=genauigkeit) · [Abtastrate und Aliasing](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=abtastung) · [IMU](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=imu) · [Drift durch Integration](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=drift) · [Differentialantrieb](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=diffdrive) · [Odometrie](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=odometrie)

> [!TIP]
> **Tipp – Kurslandkarte:** [Ganze Kurslandkarte öffnen](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=01) – dort finden Sie jeden Begriff mit Erklärung, typischer Stolperfalle, Link auf die passende Folie und die roten Fäden durch die Veranstaltung.

<!-- kurslandkarte:wo-ende -->

## Leitfrage: Wem glaubt der Roboter?

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 3; min-width: 300px;">

**Drei Beobachtungen am TurtleBot**

<!-- data-type="none" -->
| Beobachtung                                                       | Sensor          |
| :---------------------------------------------------------------- | :-------------- |
| Eine Runde gefahren, wieder am Start – `/odom` meldet eine andere Pose | Radencoder, IMU |
| Abstand zur Wand schwankt von Scan zu Scan                        | LiDAR           |
| LED-Ampel flackert im Kamerabild, mit bloßem Auge nicht           | Kamera          |

**Vorhersage:** Welcher der drei Fehler wird mit der Zeit größer?

**Fahrplan heute**

1. Kenngrößen: Was steht im Datenblatt, was in der Nachricht?
2. Abtastung und Zeitstempel: wann und wie oft gemessen?
3. IMU und Drift – live am Arduino und im TurtleBot-Treiber
4. Radencoder und Odometrie: vom Rad zur Pose

</div>

<div style="flex: 2; min-width: 220px;">

![TurtleBot3 Burger mit LiDAR, Raspberry Pi, OpenCR und zwei DYNAMIXEL-Radantrieben](https://emanual.robotis.com/assets/images/platform/turtlebot3/hardware_setup/turtlebot3_burger_components.png "TurtleBot3 Burger (Ausführung ohne Kamera, mit älterem LiDAR). Quelle: [ROBOTIS e-Manual](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/)")

</div>

</section>

    --{{0}}--
Im ersten Praktikum haben Sie zum ersten Mal echte Sensordaten aufgezeichnet. Wer genau hinsieht, findet darin Fehler. Die Odometrie behauptet nach einer Runde, der Roboter stehe woanders, als er wirklich steht. Der Abstand zur Wand ist nie zweimal gleich. Und eine Ampel, die für Sie ruhig leuchtet, flackert im Kamerabild. Überlegen Sie kurz, welcher dieser Fehler mit der Zeit wächst. Am Ende der Vorlesung können Sie jeden der drei Fehler einer Kenngröße zuordnen und begründen, welchem Sensor der Roboter wann glauben darf.

## Was misst Ihr TurtleBot?

<!-- data-type="none" -->
| Sensor            | Topic                | Nachrichtentyp                | misst                          | Rate (Labor) |
| :---------------- | :------------------- | :---------------------------- | :----------------------------- | :----------- |
| RPLIDAR C1        | `/scan`              | `sensor_msgs/msg/LaserScan`   | Abstände ringsum               | 10 Hz        |
| Pi-Kamera         | `/camera/image_compressed` | `sensor_msgs/msg/CompressedImage` | Farbbild 640 × 480, als JPEG | ≈ 20 Hz (gemessen 20,5 Hz) |
| IMU auf dem OpenCR (MPU9250) | `/imu`, `/magnetic_field` | `sensor_msgs/msg/Imu`, `MagneticField` | Beschleunigung, Drehrate, Magnetfeld | 20 Hz |
| Radencoder        | `/joint_states` → `/odom` | `sensor_msgs/msg/JointState` → `nav_msgs/msg/Odometry` | Radumdrehungen → Bewegung | 20 Hz |

+ ein Sensor – ein Treiber – ein oder mehrere Topics
+ IMU und Encoder liefert ein gemeinsamer Treiber: `turtlebot3_node`
+ Raten aus einer Aufnahme am Laborroboter; Ihre eigenen: `ros2 bag info <ordner>`
+ selbst untersuchen: `ros2 topic list`, `ros2 topic info -v`, `ros2 topic hz`, `ros2 topic echo --once`

    --{{0}}--
Der TurtleBot hat vier Sensoren, und jeder veröffentlicht seine Messungen auf einem eigenen Topic mit einem eigenen Nachrichtentyp. Zwei davon kennen Sie aus dem Praktikum, den Scan und das Kamerabild. Die IMU sitzt auf dem OpenCR-Board unter dem Raspberry Pi. Die Radencoder stecken in den beiden Motoren; aus ihren Zählerständen rechnet der Treiber die Odometrie. Wie das geht, sehen Sie am Ende der Vorlesung. Mit ros2 bag info sehen Sie, welche dieser Topics in Ihrer Aufnahme stecken.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Welcher Nachrichtentyp gehört zu `/scan`?

[( )] `sensor_msgs/msg/PointCloud2`
[(X)] `sensor_msgs/msg/LaserScan`
[( )] `nav_msgs/msg/Odometry`
***
Der RPLIDAR C1 liefert eine Liste von Abständen über dem Winkel: `LaserScan`. `PointCloud2` beschreibt Punkte im Raum, etwa von 3D-Sensoren; Ihr C1 liefert so etwas nicht. `Odometry` ist das Ergebnis der Odometrie, berechnet aus Encodern und IMU.
***

</details>

## Was ist ein Sensor?

**Sensor:** wandelt eine physikalische Messgröße in ein elektrisches Signal

```mermaid @mermaid
flowchart LR
  G["Messgröße<br/>z. B. Abstand"] --> W["Wandler<br/>Licht, Kapazität …"]
  W --> A["Digitalisierung<br/>ADC, Zähler"]
  A --> F["Firmware<br/>Rate, Filter"]
  F --> T["Treiber<br/>Einheit, Stempel, Frame"]
  T --> NZ["Netz<br/>WLAN"]
  NZ --> N["ROS-Nachricht<br/>auf einem Topic"]
```

<!-- data-type="none" -->
| Schritt         | Beispiel LiDAR                 | Was kann schiefgehen?                 | heute       |
| :-------------- | :----------------------------- | :------------------------------------ | :---------- |
| Wandler         | Laufzeit des Lichts            | Farbe und Glanz des Ziels             | Querempfindlichkeit |
| Digitalisierung | Zeitmessung in Schritten       | kleinste Stufe, Rauschen              | Auflösung, σ |
| Firmware        | 10 Umdrehungen/s               | zu selten abgetastet                  | Abtastung   |
| Treiber         | Meter, `laser`, Zeitstempel    | falsche Einheit, Zeit oder Frame      | Treiber prüfen |
| Netz            | WLAN zum Laptop                | Verzögerung, Verlust                  | Latenz      |

    --{{0}}--
Ein Sensor wandelt eine physikalische Größe, etwa einen Abstand, eine Beschleunigung oder eine Helligkeit, in ein elektrisches Signal um. Das Wort kommt vom lateinischen sentire, fühlen. Historisch gab es auch rein mechanische Sensoren, etwa den Fliehkraftregler an der Dampfmaschine, der die Drehzahl misst und direkt das Ventil verstellt. Im Roboter endet die Kette heute in einer Nachricht, die ein Knoten abonniert. Zwischen Messgröße und Nachricht liegen mehrere Schritte, und jeder davon kann den Wert verfälschen, verzögern oder auslassen. Die Tabelle ordnet jedem Schritt eine Fehlerart zu; die rechte Spalte nennt den Abschnitt der Vorlesung, in dem sie vorkommt. Sie ordnet so die Fehlerarten ein, die heute vorkommen.

### Integrationsebenen eines Sensors

![Vier Varianten, wie Messelement, Signalverarbeitung, A/D-Wandler, Mikrocontroller und Kommunikation auf Baugruppen verteilt sind – von getrennten Baugruppen bis zum vollständig integrierten Sensor](images/SensorIntegrationsLevel.png "Integrationsebenen von Sensoren (eigene Darstellung)")

<!-- data-type="none" -->
| Sensor am TurtleBot bzw. in der Demo | Ebene | was das bedeutet                                   |
| :----------------------------------- | :---: | :------------------------------------------------- |
| BMI270 (Nano), MPU9250 (OpenCR)      | (b)   | Chip liefert digitale Werte, Rate und Messbereich per Register |
| OpenCR-Board mit MPU9250             | (b) + µC | Mikrocontroller dahinter: Bias, Totzone, Filter |
| RPLIDAR C1                           | (d)   | Motor, Messung, Auswertung im Gehäuse, sendet fertige Abstände |

+ je höher integriert, desto mehr Entscheidungen fallen im Sensor – unsichtbar für Sie
+ DIN 1319 spricht statt vom Sensor vom **Messaufnehmer** als Beginn der Messkette

    --{{0}}--
Was ein Sensor ist, hängt davon ab, wie weit man die Grenze zieht. Das Bild zeigt vier Varianten. Im einfachsten Fall liefert das Messelement ein analoges Signal, und alles Weitere geschieht auf einer anderen Baugruppe. Moderne MEMS-Chips wie der BMI270 auf dem Nano oder der MPU9250 auf dem OpenCR bringen den Wandler schon mit und liefern digitale Werte. Das OpenCR-Board setzt noch einen Mikrocontroller dazu, der Bias abzieht und filtert. Der LiDAR ist vollständig integriert: Er dreht sich selbst, misst und schickt fertige Abstände. Je höher die Integration, desto bequemer, aber desto mehr Entscheidungen sehen Sie nicht. Genau deshalb stellen wir später jedem Treiber fünf Fragen.

### Klassifikation von Sensoren

<!-- data-type="none" -->
| Kriterium           | Frage                                  | Ausprägungen                                   | TurtleBot                          |
| :------------------ | :------------------------------------- | :--------------------------------------------- | :--------------------------------- |
| Bezug               | Misst er den Roboter oder die Umgebung? | **propriozeptiv** (intern) / **exterozeptiv** (extern) | Encoder, IMU / LiDAR, Kamera |
| Energie             | Sendet er selbst etwas aus?            | **aktiv** / **passiv**                         | LiDAR / Kamera, IMU; Encoder: je nach Prinzip |
| Messprinzip         | Welche physikalische Größe wirkt?      | taktil, akustisch, optisch, magnetisch, inertial | optisch, inertial, magnetisch    |
| Ergebnisdimension   | Was kommt heraus?                      | 1D Wert, 2D Bild, 2,5D Tiefenbild, 3D Punktwolke | Encoder 1D, Scan 2D, Kamera 2D   |

```mermaid @mermaid
flowchart TD
  S["Sensoren eines Roboters"] --> I["intern · propriozeptiv"]
  S --> E["extern · exterozeptiv"]
  I --> ENC["Radencoder"]
  I --> IMU["IMU: Beschleunigung, Drehrate"]
  I --> MAG["Magnetometer, Motorstrom"]
  E --> T["taktil<br/>Bumper, Kraftsensor"]
  E --> B["berührungslos"]
  B --> AK["akustisch<br/>Ultraschall"]
  B --> OP["optisch<br/>LiDAR, ToF"]
  B --> BI["bildbasiert<br/>Kamera, Stereo"]
  B --> FU["Funk<br/>GNSS"]
  style ENC fill:#ffe9b3,stroke:#b37400,color:#000
  style IMU fill:#ffe9b3,stroke:#b37400,color:#000
  style MAG fill:#ffe9b3,stroke:#b37400,color:#000
  style OP fill:#cde7ee,stroke:#00718A,color:#000,stroke-width:3px
  style BI fill:#cde7ee,stroke:#00718A,color:#000
```

+ farbig: Sensoren Ihres TurtleBots · dick umrandet: aktiv

    --{{0}}--
Sensoren lassen sich nach mehreren Kriterien ordnen, und jedes beantwortet eine andere Frage. Die wichtigste für uns ist der Bezug: Misst der Sensor den Roboter selbst oder seine Umgebung? IMU und Radencoder messen, wie sich der Roboter bewegt; sie heißen propriozeptiv. LiDAR und Kamera messen die Umgebung; sie heißen exterozeptiv. Die zweite Frage: Sendet der Sensor selbst etwas aus? Der LiDAR schickt Laserpulse und wertet das Echo aus, er ist aktiv; die Kamera empfängt nur vorhandenes Licht. Dazu kommen das Messprinzip und die Dimension des Ergebnisses: ein einzelner Wert, ein Bild, ein Tiefenbild oder eine Punktwolke. Der Baum ordnet bekannte Sensoren ein; farbig sind die Ihres TurtleBots.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Ordnen Sie zu.

<!-- data-randomize -->
- [[propriozeptiv] [exterozeptiv]]
- [    [X]           [ ]          ]  Radencoder
- [    [ ]           [X]          ]  RPLIDAR C1
- [    [X]           [ ]          ]  IMU
- [    [ ]           [X]          ]  Pi-Kamera
***
Encoder und IMU messen die Bewegung des Roboters, LiDAR und Kamera seine Umgebung.
***

Welcher Sensor des TurtleBots ist **aktiv**?

[( )] Pi-Kamera
[(X)] RPLIDAR C1
[( )] IMU
***
Der LiDAR sendet selbst Laserpulse aus und wertet ihr Echo aus. Kamera und IMU empfangen nur.
***

</details>

### Was folgt aus der Klasse?

<!-- data-type="none" -->
|            | Stärke                                   | Schwäche                                   |
| :--------- | :--------------------------------------- | :----------------------------------------- |
| propriozeptiv | hohe Rate, unabhängig von der Umgebung | kein Bezug zur Welt → Fehler summieren sich |
| exterozeptiv  | Bezug zur Umgebung, Fehler bleibt begrenzt | Ausreißer, Verdeckung, Licht und Farbe   |
| aktiv         | arbeitet auch im Dunkeln               | Sensoren können sich gegenseitig stören    |
| passiv        | stört niemanden, wenig Energie         | Kamera: braucht Licht von außen           |

+ beide ergänzen sich: häufige, glatte Werte + Bezug zur Welt → Sensorfusion (VL 10/11)

    --{{0}}--
Die Klasse eines Sensors sagt schon viel über seine Fehler. Propriozeptive Sensoren liefern häufig und glatt, kennen aber die Welt nicht; ihre Fehler summieren sich auf, das sehen Sie heute bei IMU und Odometrie. Exterozeptive Sensoren haben den Bezug zur Umgebung, liefern aber Ausreißer und hängen von Licht und Oberflächen ab. Aktive Sensoren funktionieren auch im Dunkeln, können sich aber gegenseitig stören, wenn zwei Roboter nebeneinander fahren. Weil sich die Stärken ergänzen, kombiniert man beide Klassen; das ist die Sensorfusion.

## Kenngrößen eines Sensors

<!-- data-type="none" -->
| Kenngröße              | Frage                                      | RPLIDAR C1 (Datenblatt)              | in `/scan` am Laborroboter          |
| :--------------------- | :----------------------------------------- | :----------------------------------- | :---------------------------------- |
| Messbereich            | Was kann er überhaupt messen?              | 0,05–12 m (weiß), 0,05–6 m (schwarz) | `range_min` 0,15 m, `range_max` 16 m |
| Auflösung              | Welche kleinste Änderung zeigt er an?      | 15 mm, Winkel 0,72°                  | 720 Einträge (Fächer) à 0,5° (≈ 500 Messungen verteilt) |
| Genauigkeit            | Wie weit liegt er systematisch daneben?    | ± 30 mm                              | –                                   |
| Präzision              | Wie stark streuen wiederholte Messungen?   | Messreihe nötig                      | –                                   |
| Abtastrate             | Wie oft misst er?                          | 10 Umdrehungen/s, 5000 Messungen/s   | 10 Scans/s                          |
| Querempfindlichkeit    | Was beeinflusst ihn außerdem?              | Farbe und Glanz des Ziels            | –                                   |

+ Datenblattwerte gelten unter Bedingungen: weißes Ziel, Raumtemperatur, Innenraum

> [!WARNING]
> **Stolperfalle – Nachricht ist nicht Datenblatt:** `range_min`, `range_max` und `angle_increment` beschreiben, wie der Treiber die Nachricht füllt – nicht, was der Sensor kann. Was er leistet, steht im Datenblatt.

    --{{0}}--
Ein Datenblatt beschreibt einen Sensor mit einer Handvoll Kenngrößen. Am RPLIDAR C1 Ihres TurtleBots sehen Sie gleich eine Überraschung: Der Messbereich hängt von der Farbe des Ziels ab. Eine weiße Wand erkennt er bis zwölf Meter, ein schwarzes Ziel nur bis sechs Meter. Dunkle Hindernisse sieht er also nur halb so weit. Die rechte Spalte zeigt, was der Treiber Ihres Roboters in die Nachricht schreibt; die Werte stammen aus einer Aufnahme am Laborroboter. Er verteilt die rund 500 Messungen einer Umdrehung auf einen Fächer aus 720 Einträgen im Abstand von einem halben Grad und trägt als Grenzen 0,15 und 16 Meter ein. Bei Reichweite und Zahl der Einträge verspricht die Nachricht mehr, als der Sensor kann; beim kleinsten Abstand ist sie vorsichtiger als das Datenblatt. Was er wirklich leistet, steht im Datenblatt. Die folgenden Abschnitte gehen die Kenngrößen der Reihe nach durch.

### Messbereich und Auflösung

+ **Messbereich:** Datenblatt ab 5 cm; der Treiber setzt `range_min` = 0,15 m – darunter und ohne Echo steht `inf`
+ **Auflösung im Abstand:** 15 mm
+ **Auflösung im Winkel:** $\Delta\varphi = 360° / 500 = 0{,}72°$ (5000 Messungen/s bei 10 Umdrehungen/s)
+ seitlicher Abstand zweier Strahlen: $b = r \cdot \Delta\varphi$
+ Winkel im Bogenmaß: $0{,}72° \cdot \pi/180° \approx 0{,}0126$ rad

<!-- data-type="none" -->
| Entfernung $r$          | 1 m     | 2 m     | 5 m     | 10 m     |
| :---------------------- | ------: | ------: | ------: | -------: |
| Strahlabstand $b$       | 12,6 mm | 25 mm   | 63 mm   | 126 mm   |

    {{1}}
************************************************************

**Auflösung digitaler Werte:** $n$ Bit → $2^n$ Stufen über den Messbereich

+ Gyroskop: ± 2000 °/s, 16 Bit → $4000 / 65\,536 \approx 0{,}061$ °/s je Stufe – kommt in der Live-Demo wieder

************************************************************

    --{{0}}--
Unterhalb von fünf Zentimetern und jenseits der Reichweite liefert der LiDAR keinen gültigen Wert; laut Datenblatt gilt der Bereich ab fünf Zentimetern, der Treiber trägt als range_min aber 0,15 Meter ein und als range_max 16 Meter. Die Auflösung ist die kleinste Änderung, die der Sensor anzeigen kann. Beim LiDAR gibt es zwei: im Abstand 15 Millimeter und im Winkel 0,72 Grad, weil er bei zehn Umdrehungen pro Sekunde 500 Messungen je Umdrehung macht. Die Winkelauflösung hat eine Folge, die man leicht übersieht: Je weiter das Ziel entfernt ist, desto weiter liegen zwei benachbarte Strahlen auseinander: Der Abstand ist eine Bogenlänge, also Radius mal Winkel im Bogenmaß. Ein schmales Hindernis kann deshalb in größerer Entfernung zwischen zwei Strahlen verschwinden; die Tabelle zeigt, wie schnell der Abstand wächst.

    --{{1}}--
Auch ein digitaler Wert hat eine Auflösung: Ein 16-Bit-Wandler teilt den Messbereich in gut 65 000 Stufen. Beim Gyroskop mit plus minus 2000 Grad pro Sekunde ist eine Stufe 0,061 Grad pro Sekunde breit; diese Zahl sehen Sie in der Live-Demo wieder.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Wie weit liegen zwei benachbarte Strahlen des C1 in 3 m Entfernung auseinander? Antwort in Millimetern, gerundet.

[[38]]
***
$b = 3\,\text{m} \cdot 0{,}72° \cdot \frac{\pi}{180°} = 0{,}0377\,\text{m} \approx 38\,\text{mm}$. Ein 3 cm breiter Pfosten kann also zwischen zwei Strahlen liegen.
***

</details>

### Genauigkeit und Präzision

![Vier Zielscheiben: Messungen eng um die Mitte, eng neben der Mitte, weit gestreut um die Mitte, weit gestreut neben der Mitte](images/genauigkeit_praezision.svg "Genauigkeit: Wie weit liegt der Mittelwert vom wahren Wert? Präzision: Wie eng liegen die Messungen beieinander? (erzeugte Darstellung)")

+ **Genauigkeit:** systematische Abweichung des Mittelwerts vom wahren Wert
+ **Präzision:** Streuung wiederholter Messungen um ihren Mittelwert
+ C1 laut Datenblatt: Auflösung 15 mm, Genauigkeit ± 30 mm
+ Norm (DIN 1319, ISO 5725): systematischer Anteil = **Richtigkeit**; Genauigkeit = Richtigkeit + Präzision

<!-- data-type="none" -->
|               | Ursache (Beispiel)                | erkennen                     | verringern                  |
| :------------ | :-------------------------------- | :--------------------------- | :-------------------------- |
| systematisch  | Offset, falscher Maßstab          | Vergleich mit einer Referenz | kalibrieren, abziehen       |
| zufällig      | Rauschen                          | Wiederholmessung, σ          | mitteln, filtern            |

+ Laborroboter im Stillstand: IMU misst $|a| = 10{,}09$ m/s² statt 9,81 → knapp 3 % systematisch

> [!IMPORTANT]
> **Merke:** Auflösung ist nicht Genauigkeit. Ein Sensor kann sehr fein anzeigen und trotzdem systematisch danebenliegen.

    --{{0}}--
Zwei Begriffe werden im Alltag oft gleich verwendet, bezeichnen aber Verschiedenes. Genauigkeit beschreibt, wie weit der Mittelwert vieler Messungen vom wahren Wert entfernt liegt. Präzision beschreibt, wie eng die einzelnen Messungen beieinanderliegen. Die zweite Zielscheibe zeigt den gefährlichen Fall: Die Messungen sind sehr präzise, aber alle falsch. Wer nur auf die Streuung schaut, merkt davon nichts. Beim C1 sehen Sie den Unterschied schon im Datenblatt: Das Datenblatt nennt 15 Millimeter Auflösung, erlaubt aber 30 Millimeter Abweichung. Die Nachricht selbst ist sogar noch feiner gestuft, wie Sie gleich bei der Messung sehen; auch das macht den Sensor nicht genauer. Die beiden Fehlerarten verlangen verschiedene Gegenmittel. Einen systematischen Fehler erkennt man nur mit einer Referenz, etwa einem Maßband; dann kann man ihn abziehen. Zufällige Fehler erkennt man an der Streuung und verringert sie durch Mitteln. Ein Beispiel vom Laborroboter: Im Stillstand müsste die IMU genau die Erdbeschleunigung messen, sie zeigt aber 10,09 statt 9,81 Meter pro Quadratsekunde. Kein noch so langes Mitteln bringt diesen Wert auf 9,81.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Der LiDAR steht 1,000 m vor einer Wand. Vier Messreihen mit je 100 Scans ergeben Mittelwert und Streuung. Welche Reihe ist **präzise, aber nicht genau**?

[( )] Mittelwert 1,002 m, Streuung 3 mm
[(X)] Mittelwert 1,041 m, Streuung 3 mm
[( )] Mittelwert 1,001 m, Streuung 25 mm
[( )] Mittelwert 1,038 m, Streuung 24 mm
***
Kleine Streuung heißt präzise; ein Mittelwert 41 mm neben dem wahren Wert heißt nicht genau – mehr Messungen ändern daran nichts.
***

</details>

### Rauschen: Mittelwert und Standardabweichung

$$
\bar{x} = \frac{1}{N}\sum_{i=1}^{N} x_i
\qquad
\sigma = \sqrt{\frac{1}{N-1}\sum_{i=1}^{N} \left(x_i - \bar{x}\right)^2}
$$

+ $N-1$: $\bar{x}$ stammt aus denselben Werten, das kostet einen Freiheitsgrad
+ bei normalverteiltem Rauschen: ≈ 68 % der Werte innerhalb $\bar{x} \pm \sigma$, ≈ 95 % innerhalb $\pm 2\sigma$
+ Mittelwert aus $N$ Messungen streut nur noch mit $\sigma/\sqrt{N}$ – eine systematische Abweichung bleibt

**Echt: ein Eintrag des Laborroboter-Scans über 302 Scans** (Roboter steht, Wand in 2,80 m)

    {{1}}
************************************************************

![Links: Histogramm aller Werte eines Eintrags im LiDAR-Scan, fast alle bei 2,80 m, wenige zwischen 1,0 und 1,5 m. Rechts: Ausschnitt um den Mittelwert, ein schmaler Kern von etwa ±4 mm mit einzelnen Werten bis +70 mm; eine Normalverteilung mit σ = 5,6 mm ist zu breit, eine mit robustem σ = 1,9 mm passt zum Kern.](images/scan_histogramm.svg "RPLIDAR C1, Eintrag 508 (74,6°), Laboraufnahme vom 25.9.2026; robustes σ aus dem Median der absoluten Abweichungen vom Median (MAD).")

+ Kern: σ ≈ 2 mm – die ersten drei Scans (+70, +44, +27 mm) treiben σ auf 5,6 mm → erst einschwingen lassen, dann messen
+ **robustes σ (MAD):** $1{,}4826 \cdot$ Median der Abstände zum Median – entfernt keine Werte, Ausreißer ändern es kaum

<!-- data-type="none" -->
| Eintrag 508                    | Werte | σ          | robustes σ |
| :----------------------------- | ----: | ---------: | ---------: |
| alle gültigen                  | 297   | 461 mm     | 2,2 mm     |
| ohne Werte > 10 cm vom Median  | 270   | 5,6 mm     | 1,9 mm     |
| ohne Werte > 1 cm vom Median (= ohne die ersten 3 Scans) | 267   | 1,9 mm     | –          |

+ erst Ausreißer entfernen, dann σ: Die gewählte Schwelle bestimmt das Ergebnis – immer angeben
+ 27 Werte bei 1,0–1,5 m: zwei zusammenhängende Blöcke von je ≈ 1,5 s → etwas ging durch den Strahl, kein Rauschen
+ Werte in 0,25-mm-Stufen – das Datenblatt nennt 15 mm Auflösung und keine Angabe zum Rauschen

************************************************************

<details>
<summary>Zum Nachschlagen: σ in Python (für Ü 3)</summary>

`numpy.mean(x)` und `numpy.std(x, ddof=1)`. Ohne `ddof=1` teilt NumPy durch $N$ statt $N-1$ und unterschätzt σ bei kleinen Reihen.

</details>

    --{{0}}--
Die zufälligen Schwankungen einer Messreihe nennt man Rauschen. Man beschreibt sie mit zwei Zahlen. Der Mittelwert sagt, wo die Messungen im Schnitt liegen. Die Standardabweichung Sigma sagt, wie weit eine einzelne Messung typischerweise davon abweicht. Für Sigma summiert man die quadrierten Abweichungen vom Mittelwert, teilt durch die Anzahl minus eins und zieht die Wurzel. Mittelt man viele Messungen, wird der Mittelwert ruhiger: Seine Streuung ist Sigma geteilt durch die Wurzel aus der Anzahl. Eine systematische Abweichung verschwindet dadurch aber nicht. Sigma brauchen Sie wieder in Übung 3 und in der Sensorfusion: Dort heißt sein Quadrat Varianz und steht in den Kovarianzfeldern der ROS-Nachrichten.

    --{{1}}--
So sieht Rauschen bei Ihrem LiDAR aus. Der Roboter stand still, und wir haben einen einzelnen Eintrag des Scans über alle Scans einer Aufnahme betrachtet. Fast alle Werte liegen in einem schmalen Kern von wenigen Millimetern um 2,80 Meter. Drei Werte liegen mehrere Zentimeter daneben, und es sind die ersten drei Scans der Aufnahme: Der Sensor schwingt noch ein. Schon diese drei treiben Sigma auf das Dreifache. Ohne sie passt eine Normalverteilung mit knapp zwei Millimetern gut. Die Lehre: Ein einziger Block systematischer Abweichungen genügt, und das gewöhnliche Sigma beschreibt den Kern nicht mehr; ein robustes Maß, das solche Werte weniger gewichtet, beschreibt ihn weiterhin. Das robuste Sigma rechnet mit dem Median statt mit dem Mittelwert: Man bestimmt den Median der Messwerte, dann den Median der Abstände aller Werte zu ihm, und multipliziert mit 1,4826, damit bei normalverteiltem Rauschen dasselbe herauskommt wie beim gewöhnlichen Sigma. Es entfernt keinen einzigen Wert, und trotzdem ändern Ausreißer es kaum. Die Tabelle zeigt den Unterschied zum naheliegenden anderen Weg, erst Ausreißer zu entfernen und dann Sigma zu berechnen: Dort entscheidet die selbst gewählte Schwelle über das Ergebnis, zwischen 5,6 und 1,9 Millimetern. Wer so vorgeht, muss die Schwelle angeben und begründen. Links sehen Sie noch etwas anderes: Werte bei gut einem Meter, die in zwei geschlossenen Blöcken auftreten. Das ist kein Rauschen, da ist etwas durch den Strahl gegangen. Wer seine Messszene nicht kennt, hält solche Ereignisse leicht für Sensorfehler.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Der Eintrag 508 streut im Kern mit $\sigma \approx 1{,}9$ mm. Sie mitteln jeweils 100 Scans. Wie stark streut dieser Mittelwert?

[( )] 1,9 mm – Mitteln ändert nichts
[(X)] 0,19 mm
[( )] 0,019 mm
***
$\sigma/\sqrt{N} = 1{,}9\,\text{mm}/\sqrt{100} = 0{,}19$ mm; eine systematische Abweichung bliebe erhalten, ebenso die Ausreißer, wenn man sie mitmittelt. Übrigens: $N-1$ in $\sigma$, weil $\bar{x}$ aus denselben Werten stammt.
***

</details>

### Querempfindlichkeit

**Der Messwert hängt auch von Größen ab, die nicht gemessen werden sollen**

<!-- data-type="none" -->
| Sensor           | Störgröße        | Wirkung                                                   |
| :--------------- | :--------------- | :-------------------------------------------------------- |
| Ultraschall      | Lufttemperatur   | Schall: 331 m/s bei 0 °C, 349 m/s bei 30 °C → ≈ 5 %        |
| LiDAR            | Farbe, Glanz     | schwarz: halbe Reichweite; Spiegel, Glas: falsche Werte   |
| Gyroskop (MEMS)  | Temperatur       | Nullpunkt verschiebt sich, z. B. BMI270: bis 0,015 °/s je K |
| Magnetometer     | Motoren, Akku, Stahl | Laborroboter: ≈ 330 µT statt ≈ 49 µT Erdfeld          |

+ Abhilfe 1: Störgröße mitmessen und herausrechnen (Temperaturfühler im Chip)
+ Abhilfe 2: Bedingungen festhalten (Kalibrierung bei Betriebstemperatur)
+ Abhilfe 3: Messwert nicht für die Schätzung verwenden (Magnetometer im Orientierungsfilter des TurtleBots)

    --{{0}}--
Ein Ultraschallsensor misst eigentlich eine Laufzeit und rechnet sie mit einer angenommenen Schallgeschwindigkeit in einen Abstand um. Die Schallgeschwindigkeit hängt aber von der Lufttemperatur ab. Zwischen null und dreißig Grad ändert sie sich um etwa fünf Prozent, und genau um diesen Anteil liegt der Abstand daneben, wenn der Sensor die Temperatur nicht kennt. Beim LiDAR ist es die Oberfläche des Ziels. Und beim Gyroskop verschiebt die Temperatur den Nullpunkt. Zehn Grad Erwärmung können beim BMI270 den Nullpunkt um 0,15 Grad pro Sekunde verschieben. Was das für die Orientierung bedeutet, sehen Sie gleich bei der IMU. Am stärksten ist die Querempfindlichkeit beim Magnetometer des Laborroboters: Motoren, Akku und Stahl überlagern das Erdfeld um ein Vielfaches. Gegen Querempfindlichkeit hilft entweder, die Störgröße mitzumessen und herauszurechnen, oder unter festen Bedingungen zu kalibrieren. Hilft beides nicht, lässt man den Messwert aus der Schätzung heraus, wie die Firmware des TurtleBots das Magnetometer im Orientierungsfilter. Veröffentlicht wird das Magnetfeld trotzdem.

## Abtastung und Zeitstempel

**Ein Sensor misst nicht ständig, sondern in Abständen**

+ Abtastrate $f_a$ in Hz, Abtastabstand $T_a = 1/f_a$
+ Abtasttheorem: $f_a > 2 \cdot f_{max}$ ($f_{max}$: höchste Frequenz im Signal)
+ sonst **Aliasing:** eine scheinbare, falsche Frequenz

<!-- data-type="none" -->
| TurtleBot        | $f_a$   | $T_a$   | Weg je Messung bei 0,22 m/s |
| :--------------- | ------: | ------: | --------------------------: |
| LiDAR `/scan`    | 10 Hz   | 100 ms  | 2,2 cm                      |
| IMU, `/odom`     | 20 Hz   | 50 ms   | 1,1 cm                      |
| Kamera           | ≈ 20 Hz | ≈ 50 ms | 1,1 cm                      |

**Vorhersage:** Eine LED blinkt 29-mal pro Sekunde, die Kamera nimmt 30 Bilder pro Sekunde auf. Was sehen Sie im Video?

    --{{0}}--
Kein Sensor misst ununterbrochen. Der LiDAR liefert zehn Scans pro Sekunde; dazwischen weiß der Roboter nichts Neues über seine Umgebung. Bei Höchstgeschwindigkeit fährt er von einem Scan zum nächsten gut zwei Zentimeter. Schwieriger wird es, wenn sich das Gemessene selbst schnell ändert. Das Abtasttheorem sagt: Man muss mehr als doppelt so oft abtasten wie die schnellste Änderung im Signal. Sonst entsteht Aliasing, eine scheinbare Frequenz, die es in Wirklichkeit nicht gibt. Überlegen Sie, was die Kamera bei der blinkenden LED aufnimmt.

### Aliasing an der LED-Ampel

![Rechtecksignal einer LED mit 29 Hz und die Abtastpunkte einer Kamera mit 30 Bildern pro Sekunde, die nur einen langsamen Wechsel im Abstand von etwa einer halben Sekunde zeigen](images/aliasing.svg "Die Kamera sieht die LED etwa eine halbe Sekunde lang an und eine halbe Sekunde lang aus – scheinbar 1 Hz statt 29 Hz (erzeugte Darstellung).")

+ Beispielkamera mit 30 Bildern/s (Laborkamera: ≈ 20)
+ scheinbare Frequenz: $f_{alias} = |f - k \cdot f_a|$ mit der ganzen Zahl $k$, für die das Ergebnis ≤ $f_a/2$ wird
+ hier: $k = 1$, $|29 - 30|\,\text{Hz} = 1\,\text{Hz}$
+ gedimmte LED-Ampeln (PWM): LED wird schnell ein- und ausgeschaltet, die Helligkeit folgt aus der Einschaltdauer
+ Gegenmittel: schneller abtasten, vor dem Abtasten glätten (längere Belichtung), Ampelzustand über mehrere Bilder entscheiden

    --{{0}}--
Die Kamera erwischt die LED bei jedem Bild ein kleines Stück später in ihrem Blinkzyklus. Über eine halbe Sekunde fällt jedes Bild in die An-Phase, danach eine halbe Sekunde in die Aus-Phase. Im Video blinkt die LED deshalb gemächlich einmal pro Sekunde, obwohl sie in Wirklichkeit 29-mal blinkt. Dasselbe passiert mit LED-Ampeln, die per Pulsweitenmodulation gedimmt werden. Für Ihre Ampelerkennung heißt das: Eine Ampel, die in einem einzelnen Bild dunkel ist, muss nicht wirklich aus sein.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Eine Kamera nimmt 30 Bilder/s auf. Welches Blinken kann sie noch sicher erkennen?

[(X)] 10 Hz
[( )] 20 Hz
[( )] 29 Hz
***
Nach dem Abtasttheorem muss $f_a > 2 f$ gelten: $30 > 2 \cdot 10$. 29 Hz erscheint als 1 Hz, 20 Hz als $|20 - 30| = 10$ Hz. Streng gilt das für die Grundfrequenz; ein hartes Ein-Aus-Blinken enthält auch höhere Frequenzen.
***

</details>

### Zeitstempel: Messzeit oder Empfangszeit?

```text
header:
  stamp:            # wann gemessen? – setzt der Treiber
    sec: …
    nanosec: …
  frame_id: laser   # beim Laborroboter
```

+ drei Zeitpunkte: **Messung** (Chip) → **Stempel** (Treiber) → **Empfang** (Ihr Knoten)
+ `header.stamp` soll der Messung möglichst nahe kommen
+ Empfang: später – Netz, WLAN, QoS-Puffer
+ Differenz = **Latenz** – nur wenn beide Uhren gleich gehen
+ selbst messen: `ros2 topic delay /scan` (Empfang minus `header.stamp`)

**Aufnahme am Laborroboter**

    {{1}}
************************************************************

+ erste 23 s: Stempel 69,4 s neben der Empfangszeit – Uhr des Pi noch nicht abgeglichen
+ danach, mit abgeglichener Uhr:

<!-- data-type="none" -->
| Topic                              | Empfang − Stempel (Median) |
| :--------------------------------- | -------------------------: |
| `/imu`, `/odom`                    | ≈ 50 ms                    |
| `/scan`                            | ≈ 140 ms                   |
| `/camera/image_compressed`         | ≈ 400 ms                   |

************************************************************

> [!WARNING]
> **Stolperfalle – Zeitstempel:** Wer mit der Empfangszeit rechnet statt mit `header.stamp`, ordnet Messungen verschiedener Sensoren falsch zueinander – besonders über WLAN.

    --{{0}}--
Jede Sensornachricht trägt im Header einen Zeitstempel. Er soll sagen, wann gemessen wurde, nicht wann die Nachricht angekommen ist. Zwischen beidem liegt die Latenz: Der Treiber braucht Zeit, das Netz zwischen Roboter und Ihrem Rechner braucht Zeit, und eine Nachricht kann in einem Puffer warten. Wenn Sie später Kamera und LiDAR zusammenführen, müssen Sie Messungen aus demselben Moment kombinieren. Das geht nur über den Zeitstempel.

    --{{1}}--
Die Differenz aus Empfangszeit und Stempel ist allerdings nur dann die Latenz, wenn die Uhr des Roboters und die Ihres Rechners gleich gehen. In einer Aufnahme am Laborroboter lagen die Stempel zunächst 69,4 Sekunden neben der Empfangszeit. Nach gut zwanzig Sekunden sprang die Differenz auf fünf Hundertstelsekunden: Der Raspberry Pi hatte seine Uhr erst während der Aufnahme mit der Netzzeit abgeglichen. Bis dahin passten seine Stempel zu keiner anderen Uhr. Nach dem Abgleich zeigt die Tabelle, wie verschieden lang die Wege sind: Die IMU-Werte kommen nach etwa fünfzig Millisekunden an, ein Scan nach gut einer Zehntelsekunde, ein Kamerabild erst nach fast einer halben Sekunde. Ein Bild und ein Scan, die gleichzeitig ankommen, zeigen also verschiedene Momente. Wie gut ein Stempel ist, hängt außerdem davon ab, wo er entsteht. Das sehen Sie später an den Treibern von Nano und TurtleBot.

## Inertialsensorik (IMU)

**IMU** (_Inertial Measurement Unit_): je drei Achsen

+ **Beschleunigungssensor:** $a_x, a_y, a_z$ – misst die Stützkraft gegen die Schwerkraft: liegt still $a_z \approx +9{,}81$ m/s², freier Fall 0
+ **Gyroskop:** Drehraten $\omega_x, \omega_y, \omega_z$
+ oft dazu **Magnetometer:** Magnetfeld $B_x, B_y, B_z$
+ Bauform: MEMS, ein Chip von wenigen Millimetern

<!-- data-type="none" -->
| Feld in `sensor_msgs/msg/Imu` | Einheit   | Laborroboter im Stillstand     |
| :---------------------------- | :-------- | :----------------------------- |
| `linear_acceleration`         | m/s²      | (0,19; 0,21; 10,09)            |
| `angular_velocity`            | rad/s     | (0; 0; 0) – Totzone der Firmware, s. TurtleBot-Treiber |
| `orientation`                 | Quaternion | geschätzt, nicht gemessen     |

Achsen nach REP 103: x vorn, y links, z oben; $\omega_z > 0$ = Drehung nach links

!?[MEMS-Beschleunigungssensor](https://www.youtube.com/watch?v=swCTbz5sIQM)

    --{{0}}--
Eine IMU misst die Bewegung des Roboters, ohne nach außen zu schauen. Der Beschleunigungssensor ist ein winziges Feder-Masse-System aus Silizium. Wird der Chip beschleunigt, verschiebt sich die Masse, und eine Kapazität ändert sich. Auch im Stillstand misst er etwas: 9,81 Meter pro Quadratsekunde nach oben. Er misst nämlich die Kraft, mit der die Unterlage die Masse gegen die Schwerkraft hält; im freien Fall zeigt er null. Das Gyroskop misst Drehraten, also wie schnell sich der Chip um jede Achse dreht. Viele IMUs enthalten zusätzlich ein Magnetometer als Kompass. In Gebäuden stören Stahlträger, Kabel und Motoren das Erdmagnetfeld aber so stark, dass man sich darauf nicht verlassen kann. In ROS landen die Werte in einer Imu-Nachricht, immer in SI-Einheiten und in den Achsen von REP 103: x zeigt nach vorn, y nach links, z nach oben. Eine positive Drehrate um z ist eine Linksdrehung. Die rechte Spalte stammt vom stehenden Laborroboter. Dass die Drehrate dort exakt null ist, ist kein besonders guter Sensor, sondern eine Eigenschaft der Firmware, die Sie später beim TurtleBot-Treiber kennenlernen.

### Was im IMU-Chip passiert

![Blockschaltbild des MPU-9255: je Achse ein MEMS-Element für Beschleunigung und Drehrate mit eigenem A/D-Wandler, Temperatursensor, Signalaufbereitung, Register, FIFO, Digital Motion Processor und ein Magnetometer auf eigenem Chip](images/MPU-9255.png "Aufbau des MPU-9255, Variante des MPU9250 auf dem OpenCR. Quelle: Datenblatt MPU-9255, InvenSense; Datenblatt des MPU9250 auf der [Produktseite von TDK InvenSense](https://invensense.tdk.com/products/motion-tracking/9-axis/mpu-9250/)")

<!-- data-type="none" -->
| Block                         | Aufgabe                                          | Bezug heute               |
| :---------------------------- | :----------------------------------------------- | :------------------------ |
| X/Y/Z Accel, X/Y/Z Gyro + ADC | je Achse ein MEMS-Element, 16-Bit-Wandler        | Auflösung 0,061 °/s       |
| Self test                     | lenkt die Masse künstlich aus: Chip prüft sich   | –                         |
| Temp Sensor                   | Chiptemperatur                                   | Querempfindlichkeit       |
| Signal Conditioning           | Messbereich, digitaler Tiefpass, Abtastrate      | Abtastung                 |
| FIFO, Interrupt               | puffert Messungen, meldet „neue Daten“           | Zeitstempel               |
| **Digital Motion Processor**  | kann die Orientierung schon im Chip schätzen     | gemessen oder geschätzt?  |
| X/Y/Z Compass                 | Magnetometer, eigener Chip im Gehäuse            | im Roboter gestört        |

+ OpenCR nutzt den DMP **nicht**: Es liest Rohwerte und schätzt die Orientierung selbst (Madgwick-Filter)
+ Schätzen kann also an drei Stellen passieren: im Chip, auf dem Board, im Treiber

    --{{0}}--
So sieht der Chip von innen aus. Für jede der drei Achsen gibt es ein eigenes MEMS-Element für Beschleunigung und eines für Drehrate, jedes mit eigenem Analog-Digital-Wandler. Daneben sitzt ein Temperatursensor; mit ihm lässt sich die Temperaturdrift ausgleichen, die Sie bei der Querempfindlichkeit gesehen haben. Die Signalaufbereitung legt Messbereich, Tiefpass und Abtastrate fest. Ein Pufferspeicher sammelt Messungen, und ein Interrupt meldet, wann neue Daten bereitliegen. Besonders interessant ist der Digital Motion Processor: Er kann die Orientierung schon im Chip aus Drehrate und Beschleunigung berechnen. Das OpenCR-Board verwendet ihn nicht, sondern liest die Rohwerte und rechnet selbst. Bei einem anderen Board könnte die Orientierung also schon geschätzt aus dem Chip kommen. Deshalb gehört zu jedem Sensor die Frage: Was ist gemessen, was geschätzt, und wo?

### Integration macht aus einem Bias eine Drift

```mermaid @mermaid
flowchart LR
  W["Drehrate ω<br/>+ Bias b"] -->|"∫ dt"| PSI["Winkel ψ<br/>Fehler b·t"]
  A["Beschleunigung a<br/>+ Bias b"] -->|"∫ dt"| V["Geschwindigkeit v<br/>Fehler b·t"]
  V -->|"∫ dt"| S["Weg s<br/>Fehler ½·b·t²"]
  style PSI fill:#ffe9b3,stroke:#b37400,color:#000
  style S fill:#ffa600,stroke:#b37400,color:#000
```

+ **Bias:** konstanter Fehler, auch im Stillstand
+ Beispiel BMI270 (Chip des Nano, Demo folgt): bis ± 0,5 °/s laut Datenblatt
+ $\psi(t) = \psi_0 + \int \omega\,dt$ → Fehler wächst linear: $\Delta\psi = b \cdot t$
+ Weg aus Beschleunigung: zweimal integrieren → $\Delta s = \tfrac12\, b \cdot t^2$

<!-- data-type="none" -->
| Zeit $t$                              | 10 s   | 1 min  | 10 min  |
| :------------------------------------ | -----: | -----: | ------: |
| Winkel, Bias 0,1 °/s                  | 1°     | 6°     | 60°     |
| Weg, Bias 0,01 m/s² (≈ 1 ‰ von $g$)   | 0,5 m  | 18 m   | 1800 m  |
+ Beispiel: [Fahrstuhlfahrt mit Handysensorik (HU Berlin)](https://blogs.hu-berlin.de/didaktikdigital/2016/11/20/zurckgelegter-weg-einer-fahrstuhlfahrt-mit-handysensorik/)

> [!IMPORTANT]
> **Merke:** Integrieren macht aus einem kleinen Bias eine wachsende Drift – beim Winkel linear, beim Weg aus der Beschleunigung quadratisch.

    --{{0}}--
Um aus einer IMU eine Orientierung oder einen Weg zu bekommen, muss man integrieren, also in jedem Zeitschritt den Messwert mal Zeitschritt aufsummieren. Hat das Gyroskop einen kleinen konstanten Fehler, einen Bias, wird auch dieser Fehler in jedem Schritt aufsummiert. Der Winkelfehler wächst dann gleichmäßig mit der Zeit. Bei der Beschleunigung ist es schlimmer: Man integriert zweimal, und der Fehler im Weg wächst mit dem Quadrat der Zeit. Die Tabelle zeigt den Unterschied: Ein Bias von einem Tausendstel der Erdbeschleunigung ergibt nach einer Minute schon achtzehn Meter Fehler. Deshalb kann man aus einer IMU allein keine Position bestimmen. Ein Beispiel ist die Fahrstuhlfahrt mit dem Smartphone: Nach dem Halt ist die integrierte Geschwindigkeit nicht null, und der Weg läuft weiter.

### Warum zwei Messketten?

**Wir bauen selbst nach, was im TurtleBot versteckt passiert – dann wissen Sie, welche Fragen Sie jedem Sensortreiber stellen müssen.**

<!-- data-type="none" -->
|              | Arduino Nano 33 BLE Sense                 | TurtleBot: OpenCR + `turtlebot3_node`      |
| :----------- | :---------------------------------------- | :----------------------------------------- |
| Rolle        | **Glaskasten:** jeder Schritt offen       | **Ihr Roboter:** damit arbeiten Sie im Projekt |
| Firmware     | selbst geschrieben, änderbar              | fest, im Betrieb nicht einsehbar           |
| Treiber      | ~150 Zeilen Python                        | C++, Teil des TurtleBot-Pakets             |

**Fünf Fragen an jeden Treiber**

1. Wie oft liefert er Werte? → `ros2 topic hz`
2. Wann setzt er den Zeitstempel? → Quelltext, `ros2 topic delay`
3. Welche Einheit, welcher Frame? → REP 103, `header.frame_id`
4. Was ist gemessen, was geschätzt? → Quelltext, Dokumentation
5. Wie unsicher sind die Werte? → Kovarianzfelder, eigene Messreihe

> [!IMPORTANT]
> **Merke:** Bevor Sie Daten eines Sensors verwenden, stellen Sie seinem Treiber diese fünf Fragen. Die Antworten stehen selten im Datenblatt, aber im Code und in einer kurzen Messung.

    --{{0}}--
Bevor Sie einen Messwert sehen, hat ein Treiber schon Entscheidungen über ihn getroffen: wie oft gemessen wird, welche Zeit im Stempel steht, was umgerechnet und was geschätzt wird. Am TurtleBot sind diese Entscheidungen versteckt, die Firmware des OpenCR-Boards sehen Sie im Betrieb nicht. Deshalb schauen wir zweimal hin. Zuerst an einem Arduino Nano, auf dem ein MEMS-Chip derselben Bauart sitzt, aber ein anderer als auf dem OpenCR, und dessen Firmware und Treiber wir selbst geschrieben haben. Dort ist jeder Schritt sichtbar, und wir können zeigen, was schiefgehen kann. Danach stellen wir dieselben fünf Fragen dem echten Treiber Ihres TurtleBots. Die Antworten stehen in keinem Datenblatt, nur im Code. Diese fünf Fragen sind das, was Sie aus diesem Abschnitt mitnehmen sollen: Sie gelten genauso für den Kameratreiber in VL 05, dort als erste Stufe der Bildverarbeitung, und für den LiDAR-Treiber in VL 07. Und später stellen Sie dieselben fünf Fragen an jede Verarbeitungsstufe, die Sie selbst schreiben.

### Messkette am Nano: vom Chip zur ROS-Nachricht

    {{0-1}}
************************************************************

```mermaid @mermaid
flowchart LR
  C["BMI270 / BMM150<br/>MEMS-Chip"] --> F["Firmware<br/>auf dem Mikrocontroller"]
  F -->|"USB, seriell"| T["ROS-Treiber<br/>auf dem Rechner"]
  T -->|"/imu"| V["Verarbeitung<br/>Bias, Integration"]
  style C fill:#ffa600,stroke:#b37400,color:#000
```

**1 · Chip:** Rohwerte in g, °/s, µT – mit Bias und Rauschen

+ BMI270: Beschleunigung und Drehrate, BMM150: Magnetfeld
+ Drehrate ± 2000 °/s, 16 Bit → 0,061 °/s je Stufe

************************************************************

    {{1-2}}
************************************************************

```mermaid @mermaid
flowchart LR
  C["BMI270 / BMM150<br/>MEMS-Chip"] --> F["Firmware<br/>auf dem Mikrocontroller"]
  F -->|"USB, seriell"| T["ROS-Treiber<br/>auf dem Rechner"]
  T -->|"/imu"| V["Verarbeitung<br/>Bias, Integration"]
  style F fill:#ffa600,stroke:#b37400,color:#000
```

**2 · Firmware:** legt die Abtastrate fest, schickt je Messung eine Textzeile (→ Frage 1)

```text
I,<ms seit Start>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>
```

+ Chip: von der Bibliothek auf 100 Hz eingestellt – erste Firmware: nur 56 Hz
+ ms-Feld = Uhr des Boards, nicht synchron zum Rechner

************************************************************

    {{2-3}}
************************************************************

```mermaid @mermaid
flowchart LR
  C["BMI270 / BMM150<br/>MEMS-Chip"] --> F["Firmware<br/>auf dem Mikrocontroller"]
  F -->|"USB, seriell"| T["ROS-Treiber<br/>auf dem Rechner"]
  T -->|"/imu"| V["Verarbeitung<br/>Bias, Integration"]
  style T fill:#ffa600,stroke:#b37400,color:#000
```

**3 · Treiber:** macht aus der Zeile eine Nachricht (→ Fragen 2–5)

```python
msg.header.stamp = jetzt                  # Empfangszeit auf dem Rechner
msg.header.frame_id = 'imu_link'
msg.angular_velocity.z = gz * math.pi / 180   # °/s  → rad/s
msg.linear_acceleration.z = az * 9.80665      # g    → m/s²
msg.orientation_covariance[0] = -1.0          # keine Orientierung
```

************************************************************

    {{3}}
************************************************************

```mermaid @mermaid
flowchart LR
  C["BMI270 / BMM150<br/>MEMS-Chip"] --> F["Firmware<br/>auf dem Mikrocontroller"]
  F -->|"USB, seriell"| T["ROS-Treiber<br/>auf dem Rechner"]
  T -->|"/imu"| V["Verarbeitung<br/>Bias, Integration"]
  style V fill:#ffa600,stroke:#b37400,color:#000
```

**4 · Verarbeitung:** Bias im Stillstand schätzen, Gierwinkel integrieren

$$
\hat{b} = \frac{1}{N}\sum \omega_{z,i} \qquad \psi_{k+1} = \psi_k + (\omega_{z,k} - \hat{b})\,\Delta t_k
$$

+ Kalibrierung: 10 s Stillstand bei 100 Hz → $N \approx 1000$ Werte
+ $\Delta t_k$ aus den Zeitstempeln, nicht aus der Soll-Rate

************************************************************

    --{{0}}--
Wir verfolgen eine Messung vom Chip bis zur Nachricht. Der Chip liefert Rohwerte in den Einheiten seiner Bibliothek: Beschleunigung in g, Drehrate in Grad pro Sekunde, Magnetfeld in Mikrotesla. Bias und Rauschen sind von Anfang an darin enthalten.

    --{{1}}--
Die Firmware auf dem Mikrocontroller entscheidet, wie oft gemessen wird, und schickt jede Messung als Textzeile über USB. Das zweite Feld enthält die Millisekunden seit dem Einschalten des Boards; diese Uhr läuft nicht synchron zur Uhr Ihres Rechners. Wie viel die Firmware ausmacht, haben wir beim Vorbereiten selbst erlebt: Die Bibliothek stellt den Chip auf hundert Messungen pro Sekunde ein, unsere erste Firmware hat aber nur 56 Zeilen pro Sekunde geschickt. Der interne Bus zum Chip war zu langsam eingestellt. Ohne Nachmessen mit ros2 topic hz wäre das niemandem aufgefallen.

    --{{2}}--
Der Treiber auf dem Rechner ist ein gewöhnlicher ROS-Knoten. Er rechnet in die Einheiten um, die ROS vorschreibt, nämlich Meter pro Quadratsekunde und Radiant pro Sekunde. Er legt die frame_id fest und setzt den Zeitstempel. Hier ist es die Empfangszeit, also eine Notlösung: Die Uhr des Boards wäre näher an der Messung, läuft aber nicht synchron zum Rechner. Bei wenigen Millisekunden USB-Verzögerung ist das vertretbar; über WLAN wäre es das nicht. Und er trägt minus eins in das erste Feld der Orientierungs-Kovarianz ein. Das bedeutet: Diese Nachricht enthält keine Orientierung.

    --{{3}}--
Erst danach beginnt die Verarbeitung. Liegt das Board still, ist der Mittelwert der Drehrate eine Schätzung des Bias. Diesen Wert zieht man ab und integriert den Rest zum Gierwinkel. Weil der Bias aber nie genau bekannt ist und sich mit der Temperatur verschiebt, driftet auch der korrigierte Winkel, nur langsamer.

### Live-Demo: Arduino Nano 33 BLE Sense

```bash
ros2 launch nano_imu_demo demo.launch.py port:=/dev/ttyACM0
ros2 topic echo /imu --once
ros2 topic hz /imu
ros2 topic hz /imu/mag
ros2 run rqt_plot rqt_plot /drift/winkel_roh/data /drift/winkel_korrigiert/data
```

1. Board liegt still: Bias und σ der Drehrate
2. Drift im Plot – obwohl sich nichts dreht
3. Board um 90° drehen und zurück: Wie gut trifft der Winkel?
+ Raten und Kennwerte: siehe nächste Folie
+ Code (Firmware, Treiber, Verarbeitung) und ausführliche Beschreibung der Messkette: [`04_Sensorik/nano_imu_demo`](https://github.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/tree/master/04_Sensorik/nano_imu_demo)

    --{{0}}--
Jetzt sehen wir uns die Kette in Betrieb an. Der Treiber und die Verarbeitung starten mit einer Launch-Datei. Zuerst muss das Board zehn Sekunden still liegen; in dieser Zeit schätzt der Knoten Bias und Standardabweichung der Drehrate. Im Plot läuft der unkorrigierte Winkel davon, obwohl das Board ruhig liegt. Zum Schluss drehe ich das Board um 90 Grad und wieder zurück. Ob der Winkel danach wieder bei null landet, entscheidet allein die Integration.

### Live-Demo: Ergebnis einer Aufnahme

![Gierwinkel über der Zeit: roh integriert fällt gleichmäßig von etwa −2,5° auf −5,6°, mit abgezogenem Bias bleibt er nahe 0°](images/nano_drift.svg "Nano 33 BLE Sense Rev2, Board liegt still, aufgenommen am 30.11.2026 (Ausschnitt 24–53 s nach der Kalibrierung).")

<!-- data-type="none" -->
| Größe            | Ergebnis                                                   |
| :--------------- | :--------------------------------------------------------- |
| Wie oft?         | `/imu` 100,7 Hz, `/imu/mag` 9,9 Hz                          |
| Bias, σ von ω_z  | −0,106 °/s, σ = 0,042 °/s                                   |
| nach 53 s        | roh −5,6°, Bias abgezogen −0,06°                            |
| kleinster Schritt | 0,061 °/s (1 Bit des Chips)                               |

+ Bias abziehen: Drift nach 53 s rund 100-mal kleiner
+ σ < 1 Bit: hier begrenzt die Auflösung, nicht das Rauschen
+ σ steht nicht in der Nachricht – Kovarianz fehlt (Frage 5)

    --{{0}}--
So sah die Demo bei der Vorbereitung aus. Der Bias von gut einem Zehntel Grad pro Sekunde ist klein, liegt aber deutlich innerhalb der halben Grad pro Sekunde, die das Datenblatt erlaubt. Integriert man ihn, fehlen nach knapp einer Minute schon fast sechs Grad. Zieht man den geschätzten Bias ab, bleibt der Winkel fast stehen. Der Chip zeigt die Drehrate in Schritten von 0,061 Grad pro Sekunde an, das ist seine Auflösung. Die Streuung im Stillstand ist sogar kleiner als ein Schritt. Hier begrenzt also die Auflösung, nicht das Rauschen. Und obwohl wir Sigma jetzt kennen, steht es nicht in der Nachricht, denn der Treiber trägt keine Kovarianz ein. Das ist Frage fünf.

### Dieselben Fragen an den TurtleBot-Treiber

```cpp
// turtlebot3_node (Jazzy), Timer alle 50 ms
rclcpp::Time now = this->now();          // erst der Stempel …
dxl_sdk_wrapper_->read_data_set();       // … dann alle Werte vom OpenCR lesen
imu_msg->header.stamp = now;             // derselbe Stempel für alle Sensoren
```

    {{1}}
<!-- data-type="none" -->
| Frage                       | Nano (Demo)                        | TurtleBot                                    |
| :-------------------------- | :--------------------------------- | :------------------------------------------- |
| Wie oft liefert er Werte?   | 100 Hz                             | 20 Hz (Timer 50 ms)                          |
| Wann gestempelt?            | beim Empfang am Rechner            | beim Timer auf dem Pi, **vor** dem Auslesen   |
| Einheit, Frame?             | rad/s, m/s², `imu_link`            | rad/s, m/s², `imu_link`                       |
| Gemessen oder geschätzt?    | keine Orientierung (−1)            | `orientation` auf dem OpenCR **geschätzt**   |
| Wie unsicher?               | Kovarianz 0 = unbekannt; σ² wäre (0,042 °/s in rad/s)² ≈ 5·10⁻⁷ | Kovarianz 0 = unbekannt |

    {{1}}
+ Firmware OpenCR: Bias aus 512 Werten beim Start, **Totzone** $|\omega| < 0{,}18$ °/s → 0
+ Folge: im Stillstand $\omega = 0$ (Laborroboter: 543 von 543 Nachrichten), Drift nur, wenn er sich dreht oder ruckelt
+ Filter ohne Magnetometer (obwohl der MPU9250 eins hat) → Gierwinkel ohne Referenz
+ Stempel auf dem Pi, vor dem WLAN → besser als die Empfangszeit am Laptop

> [!WARNING]
> **Stolperfalle – Orientierung:** `orientation` in `/imu` ist keine Messung, sondern eine Schätzung aus Drehrate und Beschleunigung – mit allen Fehlern der Integration.

    --{{0}}--
Jetzt dieselben fünf Fragen an den Treiber Ihres TurtleBots, den Knoten turtlebot3_node. Er fragt alle fünfzig Millisekunden das OpenCR-Board ab, die IMU kommt also mit zwanzig Hertz, nicht mit der Rate des Chips. Den Zeitstempel setzt er zu Beginn jedes Durchlaufs, noch bevor er die Werte vom OpenCR liest, und alle Sensoren dieses Durchlaufs bekommen denselben Stempel. Das ist weder die Messzeit noch die Empfangszeit, aber er entsteht auf dem Roboter, vor dem WLAN, und ist deshalb für Ihren Rechner viel besser als die eigene Empfangszeit.

    --{{1}}--
Die Orientierung schätzt die Firmware des OpenCR-Boards, der Treiber liest nur das fertige Quaternion. Für das Gieren arbeitet sie im Kern wie unsere Verarbeitung am Nano: Bias beim Start abziehen, dann integrieren. Zusätzlich setzt sie sehr kleine Drehraten auf null, damit der Winkel im Stillstand nicht wegläuft. Sobald sich der Roboter dreht oder ruckelt, liegt die Drehrate über dieser Schwelle, und der Rest-Bias wird wieder mitintegriert. Das Magnetometer lässt sie weg, weil Motoren und Stahl im Roboter das Erdfeld überlagern; im Labor misst es rund das Siebenfache. Die Kovarianz ist eine 3-mal-3-Matrix; auf ihrer Diagonalen stünde je Achse das Quadrat des Sigmas. Lauter Nullen heißt nach der Konvention von ROS: unbekannt. Welche Werte hineingehören, bestimmen Sie in der Sensorfusion selbst.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Ein fremder Treiber für einen Ultraschallsensor enthält diese Zeilen:

```python
d = sensor.read_distance_cm()                 # dauert ca. 30 ms
msg.header.stamp = self.get_clock().now()
msg.range = d                                 # sensor_msgs/Range, Einheit laut ROS: m
```

Ordnen Sie zu.

- [[in Ordnung] [Problem]]
- [    [ ]          [X]    ]  Zeitstempel: nach dem Messen gesetzt, ca. 30 ms zu spät
- [    [ ]          [X]    ]  Einheit: cm statt m
- [    [X]          [ ]    ]  Wert ist gemessen, nicht geschätzt
***
Der Stempel kommt erst nach der Messung, und `Range` erwartet Meter: Der Treiber müsste durch 100 teilen. Gemessen ist der Abstand tatsächlich – nur eben in der falschen Einheit.
***

</details>

## Radencoder (Raddrehzahlgeber)

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 1; min-width: 200px;">

![Foto: Schlitzscheibe auf einer Motorwelle, die durch eine schwarze Gabellichtschranke läuft](images/Gabellichtschranke.png "Inkrementalgeber mit Gabellichtschranke. Foto: Tycho, [Wikimedia Commons](https://commons.wikimedia.org/wiki/File:Inkrementalgeber_mit_gabellichtschranke.JPG), CC BY-SA 3.0")

</div>

<div style="flex: 2; min-width: 300px;">

![Zwei Rechtecksignale A und B, um ein Viertel der Periode gegeneinander verschoben](images/encoder_kanaele.svg "Zwei-Kanal-Encoder: Aus der Reihenfolge der Flanken folgt die Drehrichtung, jede Flanke ist ein Zählschritt (erzeugte Darstellung).")

</div>

</section>

**Prinzip Inkrementalgeber** (Bilder)

+ Schlitzscheibe auf der Welle unterbricht eine Lichtschranke → ein Puls je Schlitz
+ zählt Schritte, kennt keine absolute Lage
+ zwei um 90° versetzte Kanäle: Drehrichtung, vierfache Zählrate

**TurtleBot (DYNAMIXEL XL430):** anderes Prinzip

+ magnetischer Absolutgeber: 4096 Stufen je Umdrehung, die Firmware zählt die Umdrehungen mit
+ `/joint_states`: Radwinkel in rad; ein Schritt ≈ $2\pi r / 4096 \approx 0{,}05$ mm Radweg
+ rohe Zählerstände: `/sensor_state` (`left_encoder`, `right_encoder`), beim Start nicht null
+ Radweg: $\Delta s = r \cdot \Delta\varphi$ mit $r = 0{,}033$ m

    --{{0}}--
Das Foto zeigt den klassischen Aufbau: Auf der Motorwelle sitzt eine Scheibe mit Schlitzen, die durch eine Gabellichtschranke läuft. Jeder Schlitz lässt einen Lichtpuls durch, jeder Steg unterbricht ihn. So liefert ein Inkrementalencoder bei jedem Teilschritt der Scheibe einen Zählschritt, einen Tick. Mit einem Kanal allein weiß man nicht, in welche Richtung sich das Rad dreht. Deshalb gibt es zwei Kanäle, um eine Viertelperiode versetzt. Wechselt A vor B, dreht das Rad vorwärts, sonst rückwärts. Nebenbei liefert jede Flanke beider Kanäle einen Zählschritt. Die DYNAMIXEL-Motoren des TurtleBots messen anders, nämlich berührungslos mit einem Magneten: 4096 Schritte je Umdrehung, und die Firmware zählt die Umdrehungen mit. Der Treiber veröffentlicht daraus den Winkel jedes Rads in Radiant auf joint_states. Bei einem Radradius von 3,3 Zentimetern entspricht ein Schritt einem Radweg von einem zwanzigstel Millimeter.

### Fünf Fragen an den Encoder

<!-- data-type="none" -->
| Frage                       | TurtleBot: `/joint_states`                                   |
| :-------------------------- | :----------------------------------------------------------- |
| Wie oft liefert er Werte?   | 20 Hz – derselbe Timer wie `/imu`                            |
| Wann gestempelt?            | beim Timer auf dem Pi, derselbe Stempel wie `/imu`           |
| Einheit, Frame?             | rad, `base_link`; Namen `wheel_left_joint`, `wheel_right_joint` |
| Gemessen oder geschätzt?    | **gemessen:** Drehwinkel der Motorwelle                      |
| Wie unsicher?               | `JointState` hat gar kein Kovarianzfeld                      |

**Was der Encoder misst – und was nicht**

+ misst: wie weit sich das **Rad** gedreht hat – in Schritten von 0,05 mm Radweg (Auflösung)
+ misst nicht: ob das Rad dabei auf dem Boden abrollt (Schlupf), wie groß das Rad wirklich ist, ob der Boden eben ist
+ diese Fehler entstehen erst in der **Odometrie**, wenn aus der Drehung ein Weg wird

    --{{0}}--
Auch dem Encoder stellen wir die fünf Fragen; die Antworten stammen aus der Aufnahme am Laborroboter und aus dem Treiber. Die Radwinkel kommen mit derselben Rate und demselben Zeitstempel wie die IMU, weil derselbe Treiber beide in einem Durchlauf vom OpenCR-Board liest. Anders als die Orientierung der IMU ist der Radwinkel wirklich gemessen. Eine Unsicherheit kann die Nachricht gar nicht ausdrücken, JointState hat kein Kovarianzfeld. Wichtig ist die Grenze dieses Sensors: Er misst die Drehung des Rads sehr fein, aber nicht die Bewegung des Roboters. Ob das Rad durchrutscht oder einen anderen Durchmesser hat als angenommen, sieht er nicht. Diese Fehler entstehen erst im nächsten Schritt, wenn die Odometrie aus Drehung einen Weg macht.

## Odometrie: aus Encodern und IMU zur Pose

**Odometrie:** kein Sensor, sondern eine Rechnung – Bewegung aus den Messungen der Radencoder (und der IMU) aufsummieren

```mermaid @mermaid
flowchart LR
  R["Räder<br/>Winkel φ_L, φ_R<br/>/joint_states"] --> S["Weg Δs"]
  I["IMU<br/>geschätzter Gierwinkel"] --> D["Drehung Δθ"]
  S --> P["Pose-Update<br/>x, y, θ"]
  D --> P
  P --> O["/odom<br/>tf odom → base_footprint"]
  style I fill:#ffe9b3,stroke:#b37400,color:#000
  style D fill:#ffe9b3,stroke:#b37400,color:#000
```

+ **Koppelnavigation:** Weg aus den Rädern, Richtung aus der IMU
+ TurtleBot: Standard in `burger.yaml` – `odometry.use_imu: true`
+ Stärke: 20 Hz, glatt, braucht keine Umgebung
+ Schwäche: summiert jeden Fehler auf – Schlupf, Radradius, Drift der IMU

> [!NOTE]
> **Hinweis – Odometrie ist ein Verfahren, kein Sensor:** Rad-Odometrie nutzt die Encoder, **visuelle Odometrie** die Verschiebung von Bildmerkmalen zwischen zwei Kamerabildern, LiDAR-Odometrie den Vergleich zweier Scans. Alle summieren Bewegungsschritte auf – und alle driften.

    --{{0}}--
Erinnern Sie sich an die erste Beobachtung: eine Runde gefahren, wieder am Start, und /odom meldet eine andere Pose. Woher kommt diese Zahl überhaupt? Die Odometrie ist kein eigener Sensor, sondern eine Rechnung. Die Encoder melden, wie weit sich jedes Rad gedreht hat, daraus folgt der Weg. Die Richtung nimmt der TurtleBot in der Standardeinstellung von der IMU. Weg aus den Rädern, Richtung aus einem Kreisel: Das ist Koppelnavigation. Und egal, welcher Sensor die Schritte liefert, auch bei der visuellen Odometrie mit Kamerabildern: Wer Schritte aufsummiert, driftet. Wir rechnen jetzt nach, wie aus zwei Radwinkeln eine Pose wird, und sehen dann, wo dabei die Fehler entstehen.

### Differentialantrieb: Herleitung

    {{0-1}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 1; min-width: 280px;">

![Draufsicht des TurtleBots: zwei Räder im Abstand L auf einer Achse, das linke mit kürzerem, das rechte mit längerem Geschwindigkeitspfeil](images/odo_icr_1.svg "Schritt 1: Jedes Rad hat seine eigene Geschwindigkeit (erzeugte Darstellung).")

</div>

<div style="flex: 1; min-width: 280px;">

**1 · Vom Radwinkel zur Radgeschwindigkeit**

$$
v_L = r\,\dot{\varphi}_L \qquad v_R = r\,\dot{\varphi}_R
$$

+ $\dot{\varphi}$: Drehrate des Rads aus dem Encoder, Radradius $r = 0{,}033$ m, Spurweite $L = 0{,}160$ m
+ Annahme 1: Das Rad rollt ab, ohne durchzurutschen
+ Annahme 2: Das Rad rutscht nicht seitlich
+ gesucht: $v$ und $\omega$ des Roboters

**Frage an Sie:** Ein Rad kann nur rollen. Um welchen Punkt kann sich der Roboter dann überhaupt drehen?

</div>

</section>

************************************************************

    {{1-2}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 1; min-width: 280px;">

![Wie Schritt 1, zusätzlich eine gestrichelte Gerade durch beide Pfeilspitzen, die die verlängerte Radachse im Momentanpol schneidet, Abstand R zur Robotermitte](images/odo_icr_2.svg "Schritt 2: Die Gerade durch die Pfeilspitzen trifft die Achse im Momentanpol (erzeugte Darstellung).")

</div>

<div style="flex: 1; min-width: 280px;">

**2 · Der Momentanpol**

+ jede Bewegung eines starren Körpers in der Ebene ist in diesem Moment eine **Drehung um einen Punkt**: den Momentanpol (engl. *instantaneous center of rotation*, ICR); reine Verschiebung: Pol im Unendlichen
+ Räder rutschen nicht seitlich → der Pol liegt auf der verlängerten **Radachse**
+ bei einer Drehung wächst die Geschwindigkeit linear mit dem Abstand zum Pol
+ → die Gerade durch beide Pfeilspitzen schneidet die Achse im Pol

</div>

</section>

************************************************************

    {{2}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 1; min-width: 280px;">

![Wie Schritt 2, zusätzlich die Kreisbögen beider Räder und der Robotermitte um den Momentanpol sowie die Geschwindigkeit v der Mitte und die Drehrate omega](images/odo_icr_3.svg "Schritt 3: Alle Punkte des Roboters drehen sich mit derselben Drehrate um den Pol (erzeugte Darstellung).")

</div>

<div style="flex: 1; min-width: 280px;">

**3 · Gleichungen aufstellen und lösen**

$$
v_L = \omega \left(R - \tfrac{L}{2}\right) \qquad v_R = \omega \left(R + \tfrac{L}{2}\right)
$$

subtrahieren: $v_R - v_L = \omega L$

$$
\boxed{\omega = \frac{v_R - v_L}{L}}
$$

addieren: $v_R + v_L = 2\,\omega R = 2v$, denn die Mitte liegt im Abstand $R$ zum Pol: $v = \omega R$

$$
\boxed{v = \frac{v_R + v_L}{2}} \qquad R = \frac{v}{\omega}
$$

+ Vorzeichen: $\omega > 0$ Linksdrehung, Pol links ($R > 0$)
+ Beispiel: $v_L = 0{,}10$, $v_R = 0{,}14$ m/s → $\omega = 0{,}25$ rad/s, $R = 0{,}48$ m
+ Sonderfälle: $v_R = v_L$ → geradeaus ($R \to \infty$); $v_R = -v_L$ → auf der Stelle ($R = 0$)
+ TurtleBot im Standard (`use_imu: true`): $v$ aus den Rädern, $\omega$ bzw. $\Delta\theta$ aus der IMU – die Rad-Formel für $\omega$ gilt mit `use_imu: false`

</div>

</section>

************************************************************

    --{{0}}--
Die Encoder liefern uns zwei Zahlen: wie schnell sich das linke und das rechte Rad drehen. Multipliziert mit dem Radradius wird daraus die Geschwindigkeit, mit der jedes Rad über den Boden rollt. Die beiden Räder sitzen 16 Zentimeter auseinander, das ist die Spurweite L. Was wir aber wissen wollen, ist etwas anderes: Wie schnell fährt der Roboter, und wie schnell dreht er sich? Für die Antwort brauchen wir zwei Annahmen, und beide sollten Sie sich merken, weil genau sie später verletzt werden. Erstens: Das Rad rollt ab, ohne durchzurutschen. Zweitens: Es rutscht nicht seitlich weg. Bevor wir weiterrechnen, überlegen Sie kurz: Wenn ein Rad nur rollen kann, um welchen Punkt kann sich der ganze Roboter dann drehen?

    --{{1}}--
Jetzt kommt der Trick, der die Rechnung einfach macht. Wie auch immer sich ein starrer Körper in der Ebene bewegt, in jedem Augenblick dreht er sich um einen Punkt. Diesen Punkt nennt man Momentanpol. Wo liegt er beim TurtleBot? Ein Rad kann sich nur in Rollrichtung bewegen, also muss der Pol irgendwo auf der verlängerten Radachse liegen; sonst müsste das Rad seitlich rutschen. Und weil bei einer Drehung die Geschwindigkeit mit dem Abstand zum Drehpunkt wächst, finden wir den Pol mit dem Lineal: Wir zeichnen beide Pfeile im selben Maßstab, verbinden die Pfeilspitzen, und wo diese Gerade die Achse schneidet, liegt der Pol.

    --{{2}}--
Beide Räder drehen sich mit derselben Drehrate Omega um den Pol, das linke auf dem Radius R minus L halbe, das rechte auf R plus L halbe. Zwei Gleichungen, zwei Unbekannte. Ziehen wir sie voneinander ab, fällt R heraus: Die Drehrate ist die Differenz der Radgeschwindigkeiten durch die Spurweite. Addieren wir sie, bekommen wir zweimal Omega R, und das ist zweimal die Geschwindigkeit der Mitte, denn auch sie fährt auf einem Kreis um den Pol. Also ist v der Mittelwert der Räder. Zum Gefühl für die Größen: Ist das rechte Rad nur vier Zentimeter pro Sekunde schneller, fährt der Roboter einen Kreis von fast einem Meter Durchmesser. Kleine Unterschiede zwischen den Rädern haben große Wirkung auf die Richtung. Der TurtleBot nimmt die Drehung in der Standardeinstellung ohnehin nicht aus den Rädern, sondern aus der IMU; aus den Rädern kommt nur der Weg. Die Formel für Omega brauchen Sie trotzdem: wenn die IMU abgeschaltet ist, und später als Bewegungsmodell in der Sensorfusion.

<details>
<summary>Zum Nachlesen: Lage des Pols in drei Fällen, Weg zurück zu <code>/cmd_vel</code></summary>

![Drei Draufsichten: gleich lange Pfeile, Fahrt geradeaus; rechter Pfeil länger, Momentanpol links neben dem Roboter; Pfeile entgegengesetzt, Momentanpol in der Robotermitte](images/odo_sonderfaelle.svg "Lage des Momentanpols in drei Fällen (erzeugte Darstellung).")

+ Lage des Pols allgemein: $R = \dfrac{L}{2} \cdot \dfrac{v_R + v_L}{v_R - v_L}$
+ steht das linke Rad, liegt der Pol unter ihm: $R = L/2 = 8$ cm
+ umgekehrt aus einem Fahrbefehl (VL 01): $v_{L,R} = v \mp \omega \tfrac{L}{2}$ – das rechnet die Firmware des OpenCR aus `/cmd_vel`
+ TurtleBot: ω aus den Rädern nur mit `use_imu: false`; Standard: ω aus der IMU

</details>

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Das linke Rad fährt 0,10 m/s, das rechte 0,14 m/s. Wie schnell fährt der TurtleBot? Antwort in cm/s.

[[12]]
***
$v = (0{,}14 + 0{,}10)/2 = 0{,}12$ m/s.
***

Und wie groß ist seine Drehrate?

[( )] 0,04 rad/s
[(X)] 0,25 rad/s
[( )] 1,5 rad/s
***
$\omega = (0{,}14 - 0{,}10)/0{,}160 = 0{,}25$ rad/s, positiv, also eine Linkskurve. 0,04 wäre nur die Differenz ohne Spurweite.
***

</details>

### Ein Zeitschritt: vom Bogen zur Pose

    {{0-1}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 1; min-width: 280px;">

![Kreisbogen von Pose k mit Richtung theta zu Pose k+1 mit Richtung theta plus delta theta, um den Momentanpol mit dem Winkel delta theta](images/odo_schritt_1.svg "Schritt 1: Innerhalb eines Zeitschritts fährt der Roboter ein Stück Kreisbogen (erzeugte Darstellung).")

</div>

<div style="flex: 1; min-width: 280px;">

**1 · Von $\Delta s$ und $\Delta\theta$ zur Pose**

$$
\Delta s = \frac{\Delta s_R + \Delta s_L}{2} \qquad \Delta\theta = \frac{\Delta s_R - \Delta s_L}{L} \qquad \Delta s_{L,R} = r\,\Delta\varphi_{L,R}
$$

+ TurtleBot: alle $\Delta t = 50$ ms (20 Hz); im Standard $\Delta\theta$ aus dem IMU-Gierwinkel
+ Ausrichtung: geschenkt

$$
\theta_{k+1} = \theta_k + \Delta\theta
$$

+ Position: $\Delta s$ in eine Richtung $\alpha$ auftragen, im Frame `odom`

$$
x_{k+1} = x_k + \Delta s\cos\alpha \qquad y_{k+1} = y_k + \Delta s\sin\alpha
$$

+ Annahme: $v$, $\omega$ während $\Delta t$ konstant → **Kreisbogen** um den Momentanpol

**Frage an Sie:** Welches $\alpha$ – die alte Richtung $\theta_k$, die neue $\theta_k + \Delta\theta$ oder etwas dazwischen?

</div>

</section>

************************************************************

    {{1-2}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 1; min-width: 280px;">

![Wie Schritt 1, zusätzlich die Sehne von Pose k nach Pose k+1; sie schließt mit der alten Richtung den Winkel delta theta halbe ein](images/odo_schritt_2.svg "Schritt 2: Die Sehne zeigt genau in die Richtung in der Mitte des Schritts (erzeugte Darstellung).")

</div>

<div style="flex: 1; min-width: 280px;">

**2 · Die Sehne liefert $\alpha$**

+ Dreieck Pol – Pose $k$ – Pose $k{+}1$: zwei Seiten $R$, Winkel $\Delta\theta$ → **gleichschenklig**
+ halbe Sehne: $R\sin\frac{\Delta\theta}{2}$ → Länge $2R\sin\frac{\Delta\theta}{2}$
+ Fahrtrichtung = Tangente; die Sehne liegt symmetrisch zwischen $\theta$ und $\theta + \Delta\theta$
+ → Richtung der Sehne: **Mittelwinkel** $\alpha = \theta + \frac{\Delta\theta}{2}$ (Richtung in der Mitte des Schritts)

$$
\Delta x = 2R\sin\tfrac{\Delta\theta}{2}\,\cos\!\left(\theta + \tfrac{\Delta\theta}{2}\right)
\qquad
\Delta y = 2R\sin\tfrac{\Delta\theta}{2}\,\sin\!\left(\theta + \tfrac{\Delta\theta}{2}\right)
$$

+ Problem: geradeaus ist $\Delta\theta = 0$, also $R = \Delta s / 0 \to \infty$ – die Formel wird zu „$\infty \cdot 0$“, so nicht rechenbar

</div>

</section>

************************************************************

    {{2}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 1; min-width: 280px;">

![Wie Schritt 2, zusätzlich ein Endpunkt: Weg der Länge delta s in Richtung des Mittelwinkels, er landet fast auf Pose k+1](images/odo_schritt_3.svg "Schritt 3: Bogenlänge statt Sehnenlänge – selbst bei übertrieben großer Drehung landet der Punkt fast auf Pose k+1 (erzeugte Darstellung).")

</div>

<div style="flex: 1; min-width: 280px;">

**3 · Näherung: Länge der Sehne ≈ Länge des Bogens**

$2R\sin\frac{\Delta\theta}{2} \approx R\,\Delta\theta = \Delta s$ → $R$ fällt heraus, die Richtung bleibt exakt

$$
\begin{aligned}
x_{k+1} &= x_k + \Delta s \cos\!\left(\theta_k + \tfrac{\Delta\theta}{2}\right)\\
y_{k+1} &= y_k + \Delta s \sin\!\left(\theta_k + \tfrac{\Delta\theta}{2}\right)\\
\theta_{k+1} &= \theta_k + \Delta\theta
\end{aligned}
$$

+ funktioniert auch geradeaus
+ Sehne/Bogen bei 20 Hz und maximaler Drehrate (2,84 rad/s): 99,92 %

</div>

</section>

************************************************************

    --{{0}}--
Die Formeln für v und Omega gelten für einen Augenblick. Der Treiber bekommt aber alle fünfzig Millisekunden neue Radwinkel und muss daraus die neue Pose machen. Aus den Winkeländerungen werden wie eben der Weg der Mitte, Delta s, und die Drehung, Delta Theta. Beim TurtleBot kommt die Drehung im Standard sogar aus der IMU. Die Frage ist jetzt: Wie kommen wir von diesen beiden Zahlen zur Pose? Die Ausrichtung ist geschenkt, wir addieren einfach Delta Theta. Für die Position müssen wir den Weg Delta s in x und y zerlegen, und dafür brauchen wir eine Richtung, nennen wir sie Alpha. Nur: Der Roboter hat sich während des Schritts gedreht. Nehmen wir an, dass Geschwindigkeit und Drehrate in den fünfzig Millisekunden konstant bleiben, dann fährt er ein Stück Kreisbogen um den Momentanpol. Welche Richtung nehmen wir also: die alte, die neue oder etwas dazwischen?

    --{{1}}--
Die Antwort steckt in einem Dreieck. Pol, alte Pose und neue Pose bilden ein Dreieck mit zwei gleich langen Seiten, beide sind der Radius R. Es ist also gleichschenklig und damit symmetrisch. Die halbe Sehne ist R mal Sinus des halben Drehwinkels, die ganze Sehne das Doppelte. Und die Richtung? Die Fahrtrichtung ist immer die Tangente an den Kreis. Am Anfang zeigt sie in Richtung Theta, am Ende in Richtung Theta plus Delta Theta. Wegen der Symmetrie liegt die Sehne genau in der Mitte dazwischen: Theta plus der halbe Drehwinkel. Das ist unser Alpha. Wir nennen ihn Mittelwinkel, die Richtung in der Mitte des Schritts. Damit können wir die neue Position exakt ausrechnen. Einen Haken hat die Formel aber: Sie braucht den Radius, und beim Geradeausfahren ist Delta Theta null, der Radius also unendlich groß, und die Formel multipliziert unendlich mit null. So kann der Rechner das nicht ausrechnen.

    --{{2}}--
Deshalb nähert man nur die Länge: Statt der Sehne nimmt man die Bogenlänge Delta s, die wir aus den Rädern ohnehin kennen. Bei kleinen Drehungen sind beide fast gleich lang, und der Radius verschwindet aus der Rechnung. Die Richtung bleibt exakt der Mittelwinkel. Wie gut ist diese Näherung? Selbst wenn sich der TurtleBot mit seiner höchsten Drehrate dreht, ist die Sehne in einem Schritt nur acht Zehntausendstel kürzer als der Bogen. Die Rechnung ist also nicht das Problem der Odometrie. Das Problem sind die beiden Annahmen vom Anfang.

<details>
<summary>Zum Nachlesen: Euler oder Mittelwinkel?</summary>

Wer die Odometrie nicht über den Bogen, sondern über die Geschwindigkeiten aufschreibt, landet fast automatisch bei dieser Schleife:

```cpp
x     += v * cos(theta) * dt;   // Position mit der Richtung von vor der Drehung
y     += v * sin(theta) * dt;
theta += omega * dt;            // gedreht wird erst danach
```

So rechnet auch das ROS-Tutorial „Publishing Odometry Information over ROS“ ([`odometry_publisher.cpp`](https://github.com/ros-planning/navigation_tutorials/blob/indigo-devel/odometry_publisher_tutorial/src/odometry_publisher.cpp)). Numerisch ist das das explizite Euler-Verfahren: Für den ganzen Schritt gilt die alte Richtung $\theta_k$, als würde der Roboter erst geradeaus fahren und sich am Ende drehen. Diese Richtung hinkt der Sehne in jedem Schritt um $\Delta\theta/2$ hinterher. Bei konstanter Drehrate wirkt das wie ein fester Richtungsfehler: Die ganze Bahn ist um $\Delta\theta/2$ verdreht, der Fehler wächst mit dem Abstand vom Start. Nach dem Halbkreis sind das $30\,\text{cm} \cdot 0{,}025\,\text{rad} = 7{,}5$ mm:

<!-- data-type="none" -->
| Halbkreis, $R$ = 15 cm, $v$ = 0,15 m/s ($\omega$ = 1 rad/s), 20 Hz | Fehler am Ende |
| :------------------------------------------------------------------ | -------------: |
| Mittelwinkel $\theta_k + \Delta\theta/2$                            | 0,03 mm        |
| Euler $\theta_k$                                                    | 7,5 mm         |

Die bessere Formel kostet nur ein `+ delta_theta / 2.0` – deshalb steht es im TurtleBot-Treiber. Wer in den Projekten selbst Posen aufsummiert, sollte die Reihenfolge im eigenen Code prüfen.


</details>

### Pose-Update im TurtleBot-Treiber

```cpp
// turtlebot3_node: Odometry::calculate_odometry (gekürzt)
delta_s = wheels_radius_ * (wheel_r + wheel_l) / 2.0;      // Weg aus den Rädern
if (use_imu_) {
  delta_theta = imu_angle_ - last_theta;                    // Drehung aus der IMU
} else {
  delta_theta = wheels_radius_ * (wheel_r - wheel_l) / wheels_separation_;
}
robot_pose_[0] += delta_s * cos(robot_pose_[2] + delta_theta / 2.0);
robot_pose_[1] += delta_s * sin(robot_pose_[2] + delta_theta / 2.0);
robot_pose_[2] += delta_theta;                              // [0] = x, [1] = y, [2] = θ
```

+ C++: `_` am Namensende = Variable des Objekts
+ `wheel_l`, `wheel_r`: Drehwinkel der Räder seit dem letzten Schritt (rad)
+ `imu_angle_`, `last_theta`: Gierwinkel der IMU jetzt und im vorigen Schritt
+ jede Zeile kennen Sie jetzt: $\Delta s$ und $\Delta\theta$ wie in der Herleitung, Mittelwinkel aus der Sehne
+ **keine Fusion:** jede Größe aus genau einer Quelle (`if use_imu_`), keine Gewichtung, keine Kovarianz → echte Fusion (EKF) in VL 10/11
+ gefiltert wird nur auf dem OpenCR: Drehrate + Beschleunigung → Rollen/Nicken gestützt, Gieren **ohne** Referenz

> [!IMPORTANT]
> **Merke:** Odometrie misst Bewegung, nicht Position. Die Pose ist eine Summe – jeder Fehler eines Schritts bleibt in allen folgenden enthalten.

    --{{0}}--
Jetzt lohnt der Blick in den echten Treiber, denn Sie erkennen jede Zeile wieder: Weg als Mittelwert der Radwege, Position mit dem Mittelwinkel. Nur die Drehung holt er in der Standardeinstellung nicht aus den Rädern, sondern aus der IMU. Ist das Sensorfusion? Nein. Der Treiber schaltet nur um, woher eine Größe kommt, er wägt nicht ab; dafür bräuchte er Kovarianzen, und die lässt er leer. Und merken Sie sich: Die Pose ist eine Summe. Was in einem Schritt falsch ist, bleibt für immer drin.

<details>
<summary>Zum Nachrechnen: ein Schritt in Zahlen</summary>

**Gegeben:** In 50 ms zählt der linke Encoder 160 Schritte, der rechte 200. Start in $(0;\ 0;\ 0)$.

+ ein Encoderschritt: $2\pi r / 4096 = 2\pi \cdot 33\,\text{mm} / 4096 = 0{,}0506$ mm Radweg

**1 · Radwege, Weg, Drehung**

$$
\Delta s_L = 8{,}10\,\text{mm} \quad \Delta s_R = 10{,}12\,\text{mm} \quad
\Delta s = 9{,}11\,\text{mm} \quad
\Delta\theta = \frac{2{,}02\,\text{mm}}{160\,\text{mm}} = 0{,}0127\,\text{rad} \approx 0{,}73°
$$


**2 · Pose-Update mit dem Mittelwinkel** $\theta + \Delta\theta/2 = 0{,}0063$ rad

$$
x = 9{,}11 \cdot \cos 0{,}0063 \approx 9{,}11\,\text{mm} \qquad
y = 9{,}11 \cdot \sin 0{,}0063 \approx 0{,}06\,\text{mm} \qquad
\theta = 0{,}0127\,\text{rad}
$$

+ 9 mm in 50 ms: 0,18 m/s, leichte Linkskurve
+ das Ganze 20-mal pro Sekunde, jedes Ergebnis ist der Start des nächsten Schritts

</details>

### Fehlerquellen der Odometrie

<!-- data-type="none" -->
|                     | Weg $\Delta s$ (Räder)        | Richtung $\Delta\theta$ (IMU, Standard) |
| :------------------ | :---------------------------- | :-------------------------------------- |
| systematisch        | Radradius falsch angenommen   | Bias des Gierwinkels → Drift            |
| zufällig            | Schlupf, Fugen im Boden       | Rauschen der Drehrate                   |
| mit `use_imu: false` | wie oben                     | Spurweite falsch, Schlupf in Kurven     |

+ konstante systematische Fehler (Radradius, Spurweite): einmal messen und im Treiber korrigieren; der Bias der IMU wandert und braucht eine Referenz
+ zufällige Fehler: bleiben – nur eine absolute Referenz begrenzt sie

> [!TIP]
> **Tipp – Odometrie prüfen:** Fahren Sie 1 m geradeaus und vergleichen Sie `/odom` mit dem Maßband (Weg), dann eine volle Drehung auf der Stelle gegen eine Markierung am Boden (Richtung).

**Vorhersage:** Der Treiber rechnet mit einem Radradius, der 1 % zu klein ist. Wie weit liegt `/odom` nach 10 m daneben?

    {{1}}
+ `/odom` meldet 9,9 m: 10 cm Fehler, wächst mit der Strecke

    --{{0}}--
Wo entstehen also die Fehler? Sortieren wir nach der Herkunft. Der Weg kommt aus den Rädern: Ist der Radradius falsch eingetragen, ist jeder Weg um denselben Anteil falsch; rutscht ein Rad durch, fehlt ein Stück. Die Richtung kommt aus der IMU und erbt deren Drift, genau die, die Sie am Nano gesehen haben. Systematische Fehler kann man kalibrieren, zufällige nicht. Erinnern Sie sich an Übung 2: Abgespielte Fahrbefehle haben den Roboter nicht ans Ziel gebracht. Odometrie ist besser, weil sie misst, was der Roboter wirklich getan hat. Aber auch sie driftet.

    --{{1}}--
Zur Vorhersage: Jeder Schritt wird als ein Prozent zu kurzer Weg gezählt. Nach zehn Metern meldet die Odometrie 9,9 Meter, nach hundert Metern einen ganzen Meter zu wenig. Ein systematischer Fehler mittelt sich nicht heraus, er wächst mit der Strecke.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Angenommen (Beispielwert), die IMU hat einen Bias von 0,05 °/s. Der TurtleBot fährt 2 Minuten lang Kurven, seine Drehrate liegt also über der Totzone. Um wie viel Grad liegt die Richtung in `/odom` danach daneben?

[[6]]
***
$0{,}05\,°/\text{s} \cdot 120\,\text{s} = 6°$ – unabhängig davon, wie genau die Räder messen. Mit `use_imu: true` kommt die Richtung von der IMU. Beim Geradeausfahren auf glattem Boden schneidet die Totzone einen so kleinen Bias ab.
***

</details>

### Wie ein Richtungsfehler wächst

**Vorhersage:** Der Roboter fährt 5 m geradeaus, die Richtung kommt aus den Rädern (`use_imu: false`). Bei jedem Schritt rutscht ein Rad ein wenig. Wächst der Fehler stärker längs oder quer zur Fahrtrichtung?

    {{1}}
************************************************************

![Simulation von 300 Geradeausfahrten über 5 m: Endpunkte bei 1 bis 5 m als orange Punktwolken, die quer zur Fahrtrichtung immer breiter werden; quer sigma 2, 6, 12, 18, 26 cm, Fehler der Weglänge nur 0,20 bis 0,43 cm](images/odo_fehlerwolke.svg "Simulation der Rad-Odometrie (use_imu: false), angenommene Werte: 1-cm-Schritte, je Schritt 2 % Wegrauschen und 0,22° Richtungsrauschen durch Schlupf; 12 Fahrten als Linien (erzeugte Darstellung).")

+ fester Richtungsfehler $\delta\theta$ → quer $\approx d \cdot \delta\theta$: 1° nach 5 m sind 8,7 cm
+ Weglänge: Fehler addieren sich nur → $\sigma \propto \sqrt{d}$ (0,20 → 0,43 cm)
+ Richtung: Irrfahrt, $\sigma_\theta \propto \sqrt{s}$; quer wirkt jeder Richtungsfehler auf den ganzen restlichen Weg → $\sigma_\text{quer} \propto d^{3/2}$ (2 → 26 cm)
+ die **Richtung** ist die teure Größe → im Standard kommt sie aus der IMU: kein Schlupf mehr, dafür Bias in Kurven

************************************************************

    --{{0}}--
Wir haben gesehen, dass die Rechnung selbst fast nichts kostet. Jetzt lassen wir die Annahmen fallen. Stellen Sie sich vor, der Roboter fährt fünf Meter geradeaus und nimmt die Richtung aus den Rädern. Bei jedem Schritt rutscht mal das eine, mal das andere Rad ein wenig, an einer Fuge, auf etwas Staub. Wo wird der Fehler am Ende größer sein, in Fahrtrichtung oder quer dazu?

    --{{1}}--
Wir haben das simuliert, mit angenommenen, aber plausiblen Größenordnungen. Die gefahrene Strecke kennt die Odometrie nach fünf Metern auf etwa einen halben Zentimeter genau. Quer zur Fahrtrichtung liegt der Endpunkt dagegen bis zu einem Viertelmeter daneben; selbst längs ist er mit gut einem Zentimeter etwas schlechter als die Weglänge, weil die verdrehte Richtung den Weg nach vorn verkürzt. Warum? Ein Fehler im Weg geht einmal in die Summe ein. Ein Fehler in der Richtung lenkt dagegen den ganzen restlichen Weg ab, ein Grad macht nach fünf Metern fast neun Zentimeter, und die Richtungsfehler summieren sich auch noch auf. Rechnet man das sauber mit Varianzen, wirkt der Richtungsfehler aus Schritt j auf alle folgenden Schritte, die Varianz quer wächst mit der Summe der Quadratzahlen, also mit n hoch drei, und die Streuung mit d hoch drei Halbe. Mit den Werten der Simulation ergibt die Formel knapp fünfundzwanzig Zentimeter nach fünf Metern, die Simulation sechsundzwanzig. Die Richtung ist also die teure Größe. Deshalb nimmt der TurtleBot sie aus der IMU; dann verdreht kein rutschendes Rad sie mehr, dafür wird in jeder Kurve der Bias mitintegriert. Ganz los wird man die Drift nur mit einer Referenz von außen.

### `/odom` und der Frame `odom`

```mermaid @mermaid
flowchart LR
  ODOM["odom<br/>Startpunkt der Odometrie"] -->|"Odometrie: driftet"| BF["base_footprint"]
  BF --> BL["base_link"]
  BL --> BS["base_scan"]
  BS -.->|"statisch, von den Betreuern bereitgestellt"| LA["laser<br/>frame_id von /scan"]
  BL --> IMU["imu_link"]
  style ODOM fill:#ffe9b3,stroke:#b37400,color:#000
```

+ `nav_msgs/msg/Odometry`: Pose im Frame `odom`, Geschwindigkeit, je mit Kovarianz
+ dieselbe Pose als tf `odom → base_footprint`
+ `odom` ist der Ort, an dem der Roboter gestartet ist – nicht die Karte
+ Kovarianz im TurtleBot-Treiber: noch nicht gesetzt (`TODO` im Code)
+ REP 105: `map` → `odom` → `base_link` – `map` korrigiert später die Drift

    --{{0}}--
Der Treiber veröffentlicht das Ergebnis zweimal: als Nachricht auf dem Topic odom und als Transformation von odom nach base_footprint im tf-Baum, den Sie aus VL 03 kennen. Der Frame odom liegt dort, wo der Roboter beim Start stand. In ihm ist die Pose über kurze Zeit glatt und ohne Sprünge, auf Dauer aber driftet sie. Auch hier bleiben die Kovarianzfelder leer; im Quelltext steht dazu ein Vermerk, dass noch bessere Werte gesucht werden. Deshalb gibt es später einen weiteren Frame map, in dem eine absolute Referenz die Drift korrigiert. Wie man dazu Odometrie, IMU und weitere Sensoren verbindet, lernen Sie in der Sensorfusion.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Nach drei Runden steht der Roboter wirklich wieder am Start. `/odom` meldet $(0{,}18\ \text{m};\ 0{,}05\ \text{m};\ 4°)$. Was stimmt?

[(X)] Die Pose im Frame `odom` ist glatt, aber driftet; korrigiert wird erst über eine absolute Referenz (`map`).
[( )] `odom` springt nach jeder Runde auf null zurück, der Wert ist also falsch angezeigt.
[( )] Der Fehler liegt in der festen Transformation `base_link → base_scan`.
***
`odom` ist der Startpunkt der Odometrie; alle Fehler aus Weg und Richtung summieren sich dort auf. Die Transformation zum LiDAR ist fest und hat damit nichts zu tun.
***

</details>

## Zusammenfassung und Ausblick

**Zurück zur Leitfrage**

<!-- data-type="none" -->
| Beobachtung                         | Kenngröße                            | wächst mit der Zeit? |
| :---------------------------------- | :----------------------------------- | :------------------- |
| `/odom` nach der Runde daneben      | Drift: Weg aus Rädern, Richtung aus IMU | ja                |
| Abstand zur Wand schwankt           | Rauschen, Präzision                  | nein                 |
| LED flackert im Kamerabild          | Abtastung, Aliasing                  | nein                 |

**Das Wichtigste**

+ Auflösung ist nicht Genauigkeit; Präzision ist die Streuung
+ Abtasten mit mehr als der doppelten Signalfrequenz
+ `header.stamp` soll die Messzeit sein – wie nah, entscheidet der Treiber
+ Integrieren macht aus einem kleinen Bias eine wachsende Drift
+ Querempfindlichkeit: Störgröße mitmessen, unter festen Bedingungen kalibrieren oder den Wert nicht verwenden
+ Odometrie misst Bewegung, nicht Position; `odom` ist glatt, aber driftet – `map` korrigiert später
+ Differentialantrieb: $v$ und $\omega$ aus dem Momentanpol; Richtungsfehler wachsen quer zur Fahrt am stärksten
+ `orientation` der IMU und `/odom` sind Schätzungen
+ an jeden Treiber fünf Fragen: Rate, Stempel, Einheit/Frame, gemessen oder geschätzt, Unsicherheit

    --{{0}}--
Zurück zur Leitfrage. Wem glaubt der Roboter? Kurzfristig der Odometrie und der IMU, denn sie liefern glatte, häufige Werte. Langfristig keiner von beiden allein, denn beide integrieren und driften; beim TurtleBot kommt die Richtung der Odometrie sogar direkt aus der IMU. Das Rauschen des LiDAR wird mit der Zeit nicht größer, und das Flackern der Ampel ist ein Problem der Abtastung, nicht der Ampel; auch das wächst nicht mit der Zeit. Die Antwort auf die Drift heißt: eine absolute Referenz hinzunehmen und die Sensoren zu fusionieren.

    {{1}}
************************************************************

**Ausblick: ein Grundschema für jeden Sensor**

```mermaid @mermaid
flowchart LR
  G1["1 Messen<br/>Treiber, 5 Fragen"] --> G2["2 Korrigieren<br/>Kalibrierung"]
  G2 --> G3["3 Einheit<br/>und Frame"]
  G3 --> G4["4 Filtern,<br/>auswählen"]
  G4 --> G5["5 Zusammenfassen,<br/>Modell"]
  G5 --> G6["6 Größe für<br/>den Roboter"]
  P["Prüfen"] -.-> G4
  P -.-> G5
  P -.-> G6
```

+ **Odometrie heute:** Radwinkel → Radradius, Spurweite → $v$, $\omega$ → Integration → `/odom`
+ **VL 05–07:** Kamera und LiDAR als Pipeline nach demselben Schema – Stufe 1 ist jedes Mal die Messkette von heute
+ **VL 05, VL 06:** die Kamera – Bildverarbeitung, Kalibrierung
+ **VL 07:** der LiDAR – Laufzeitmessung, Scanpunkte
+ an jeden Treiber dieselben fünf Fragen – und an jede eigene Verarbeitungsstufe
+ **Ü 3:** Messreihen auswerten – Kenngrößen von heute
+ **VL 10/11:** Sensorfusion – die Drift wieder einfangen
+ **Ü 7, P 5:** Odometrie als Bewegungsmodell, σ als Kovarianz

************************************************************

    --{{1}}--
In den nächsten Vorlesungen nehmen wir uns die beiden exterozeptiven Sensoren vor: zuerst die Kamera, dann den LiDAR, der seine Abstände über die Laufzeit des Lichts misst. Beide behandeln wir als Pipeline, als Kette von Verarbeitungsstufen, und zwar nach demselben Grundschema, das die Odometrie heute schon hatte: messen, korrigieren, in Einheit und Frame des Roboters bringen, filtern, zu einem Modell zusammenfassen und eine Größe für den Roboter ableiten. Bei der Odometrie hieß das: Radwinkel, Radradius und Spurweite, Geschwindigkeit, Integration, odom. Die erste Stufe ist jedes Mal die Messkette von heute: Bevor wir ein Pixel oder einen Scanpunkt verarbeiten, stellen wir dem Treiber die fünf Fragen. Und dieselben fünf Fragen stellen Sie danach an jede Stufe, die Sie selbst schreiben: Wie lange rechnet sie, reicht sie den Zeitstempel weiter, in welcher Einheit und welchem Frame liefert sie, ist ihr Ergebnis gemessen oder geschätzt, und wie unsicher ist es? In Übung 3 werten Sie Messreihen mit den Kenngrößen von heute aus. In der Sensorfusion im Sommersemester bringen Sie Odometrie und IMU so zusammen, dass die Drift in Grenzen bleibt. In Übung 7 und Praktikum 5 dient die Odometrie dann als Bewegungsmodell, und aus Sigma wird die Kovarianz.

## Aufgabe der Woche

**Optional (Rechnen üben):**

1. **Seitliche Auflösung:** Wie breit muss ein Hindernis in 2 m Entfernung mindestens sein, damit es sicher von zwei Strahlen des C1 getroffen wird?
2. **Gyro-Drift:** Bias kalt geschätzt, dann sofort 15 K wärmer (vereinfacht); Nullpunkt wandert 0,015 °/s je K. Winkelfehler nach 10 min?
3. **Ticks → Pose (ohne IMU):** In einem Zeitschritt von 50 ms zählt der linke Encoder 180 Schritte, der rechte 140. Berechnen Sie $\Delta s$, $\Delta\theta$ und die Pose nach dem Schritt, Start in $(0;\ 0;\ 0)$.

<details>
<summary>Lösungshinweise anzeigen</summary>

1. Zwei Strahlen liegen $2\,\text{m} \cdot 0{,}72° \cdot \pi/180° \approx 25$ mm auseinander. Ab etwa 5 cm treffen sicher zwei Strahlen; ab 2,5 cm sicher einer.
2. Zusätzlicher Bias $15 \cdot 0{,}015 = 0{,}225\,°/\text{s}$; nach 600 s: $135°$. Weil sich der Chip in Wirklichkeit langsam erwärmt, ist das eine obere Schranke.
3. Je Schritt 0,0506 mm: $\Delta s_L = 9{,}11$ mm, $\Delta s_R = 7{,}09$ mm; $\Delta s = 8{,}10$ mm, $\Delta\theta = -2{,}02\,\text{mm} / 160\,\text{mm} = -0{,}0127$ rad $\approx -0{,}73°$ (Rechtskurve). Pose: $x \approx 8{,}10$ mm, $y = 8{,}10 \cdot \sin(-0{,}0063) \approx -0{,}05$ mm, $\theta = -0{,}0127$ rad.

</details>

**Vorbereitung auf Ü 3:**

4. Öffnen Sie Ihre P-1-Aufnahme: Welche Raten haben `/scan` und `/odom`? Notieren Sie, ob die Raten schwanken.
5. Selbstkontrolle auf der letzten Folie bearbeiten.

    --{{0}}--
Die drei Rechenaufgaben üben die Formeln von heute; die Lösungen können Sie aufklappen. Die vierte Aufgabe bereitet Übung 3 vor: Mit ros2 bag info und ros2 bag play zusammen mit ros2 topic hz sehen Sie, wie gleichmäßig die Daten in Ihrer eigenen Aufnahme ankommen.

**Zum Weiterlesen**

+ [SLAMTEC: RPLIDAR C1, Datenblatt und Kennwerte](https://www.slamtec.com/en/C1/Spec)
+ [ROBOTIS: TurtleBot3 – Spezifikationen](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/)
+ [REP 145: Konventionen für IMU-Treiber](https://www.ros.org/reps/rep-0145.html)
+ [REP 105: Koordinatensysteme mobiler Roboter](https://www.ros.org/reps/rep-0105.html) — `map`, `odom` und `base_link`

### Selbstkontrolle: Sensoren, Kenngrößen und Drift

Ein Kollege sagt: „Unser neuer LiDAR zeigt Millimeter an, also misst er millimetergenau.“ Was stimmt?

[( )] Ja, die Auflösung legt die Genauigkeit fest.
[(X)] Nein, die Auflösung sagt nichts über die systematische Abweichung.
[( )] Nein, LiDAR messen grundsätzlich nur auf Zentimeter.
***
Auflösung ist die kleinste anzeigbare Änderung. Ob der Mittelwert am wahren Wert liegt, zeigt erst ein Vergleich mit einer Referenz.
***

Ihre Hinderniserkennung verbindet Kamera und LiDAR. Am Laborroboter hat die Kamera ≈ 400 ms Latenz, der LiDAR ≈ 140 ms. Womit ordnen Sie zusammengehörige Messungen zu?

[(X)] Mit `header.stamp` der beiden Nachrichten.
[( )] Mit der Empfangszeit im eigenen Knoten.
[( )] Mit der Reihenfolge, in der die Nachrichten ankommen.
***
Empfangszeit und Reihenfolge enthalten die unterschiedlichen Latenzen. Der Zeitstempel kommt der Messzeit am nächsten – umso besser, je näher am Sensor der Treiber ihn setzt.
***

Ein Nano-Board wie in der Demo liegt still. In `/imu` steht `angular_velocity.z: 0.0052` (rad/s, ≈ 0,3 °/s, angenommener Wert). Was folgt daraus?

[( )] Der Roboter dreht sich langsam.
[(X)] Das Gyroskop hat einen Bias; integriert ergibt er 18° Winkelfehler pro Minute.
[( )] Nichts, denn der Treiber zieht den Bias schon ab.
***
Im Stillstand ist jede Drehrate ein Fehler. $0{,}3\,°/\text{s} \cdot 60\,\text{s} = 18°$. Der Nano-Treiber zieht nichts ab; erst die Verarbeitung schätzt den Bias, und wer ohne sie integriert, erbt die Drift.
***

Die OpenCR-Firmware setzt Drehraten unter etwa 0,18 °/s auf null (Totzone). `/odom` nimmt die Richtung von der IMU. Was folgt daraus?

[(X)] Im Stillstand läuft die Richtung nicht weg, aber sehr langsame Drehungen gehen verloren.
[( )] Die IMU hat damit keinen Bias mehr, `/odom` driftet nicht.
[( )] Die Totzone betrifft nur die Räder, nicht die Richtung.
***
Die Totzone schneidet alles unter 0,18 °/s ab – den Rest-Bias, aber auch echte langsame Drehungen. Sobald sich der Roboter dreht oder ruckelt, liegt die Drehrate über der Schwelle und der Bias wird mitintegriert: Die Richtung driftet weiter.
***

    --{{0}}--
Vier Fragen zur Selbstkontrolle: zu Auflösung und Genauigkeit, zum Zeitstempel, zum Bias der IMU und zur Totzone und Richtung in /odom.

<!-- kurslandkarte:ausblick-start -->

--------------------------------------------------------------------------------

**🗺️ Nächster Halt:** VL 05 · Bildverarbeitung (Mi 9.12. · 11:30–13:00) – Sie lernen je Stufe der Kamera-Pipeline mehrere Verfahren kennen und vergleichen Varianten an Testfällen – die Bausteine Ihrer eigenen Spurerkennung. [Auf der Kurslandkarte ansehen](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=05)

<!-- kurslandkarte:ausblick-ende -->
