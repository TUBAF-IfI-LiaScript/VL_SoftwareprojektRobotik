<!--

author:   Sebastian Zug & Georg Jäger & Claude Code (Opus 5.5) mit LiaScript Teaching-Agent
email:    sebastian.zug@informatik.tu-freiberg.de & Georg.Jaeger@informatik.tu-freiberg.de
version:  0.5.4
language: de
narrator: Deutsch Female

import:  https://github.com/liascript/CodeRunner
         https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/refs/heads/master/config.md
         https://raw.githubusercontent.com/liaTemplates/mermaid_template/master/README.md

@opencv: @LIA.eval(`["hilfe.py", "main.py"]`, `none`, `python3 main.py`, `*`)
@python: @LIA.eval(`["main.py"]`, `none`, `python3 main.py`)

-->

[![LiaScript](https://raw.githubusercontent.com/LiaScript/LiaScript/master/badges/course.svg)](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/refs/heads/master/05_Bildverarbeitung/05_Bildverarbeitung.md)

# Bildverarbeitung

| Parameter            | Kursinformationen                                                                                                     |
| -------------------- | --------------------------------------------------------------------------------------------------------------------- |
| **Veranstaltung:**   | @config.lecture                                                                                                       |
| **Semester**         | @config.semester                                                                                                      |
| **Hochschule:**      | `Technische Universität Freiberg`                                                                                     |
| **Inhalte:**         | `Grundschema der Sensorverarbeitung, Kamera-Pipeline, fünf Fragen an den Kameratreiber, Bild als Matrix, Schwellwert, Kanten, Morphologie, Zusammenhangskomponenten, Formmerkmale, Ausgleichsgerade, die eigene Kette testen` |
| **Link auf GitHub:** | https://github.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/blob/master/05_Bildverarbeitung/05_Bildverarbeitung.md |
| **Autoren**          | @author                                                                                                               |

--------------------------------------------------------------------------------

**Zielstellung der heutigen Veranstaltung** — nach dieser Vorlesung können Sie

+ die Verarbeitung von Encoder, IMU, Kamera und LiDAR demselben Grundschema aus sechs Stufen zuordnen und den Unterschied zwischen Zusammenfassen über die Zeit und über den Raum erklären,
+ der Laborkamera die fünf Treiberfragen aus VL 04 stellen und dieselben Fragen als Prüfraster an jede eigene Verarbeitungsstufe anlegen,
+ ein Kamerabild als NumPy-Array lesen: `CompressedImage` dekodieren, `shape` und `dtype` angeben, `bild[zeile, spalte]` und Ausschnitte `bild[z0:z1, s0:s1]` richtig einsetzen und von OpenCV-Punkten `(x, y) = (spalte, zeile)` und BGR unterscheiden,
+ ein Bild segmentieren – mit einem am Histogramm begründeten Schwellwert (Otsu) oder mit Kanten (Sobel, Canny) – und das Versagen beider bei Lichtwechsel, Schatten und Reflexen vorhersagen,
+ Erosion, Dilatation, Opening und Closing unterscheiden und die Kerngröße aus den Maßen der Fahrbahn begründen,
+ eine Maske in Zusammenhangskomponenten zerlegen, Formmerkmale (Fläche, Länge, Breite, Winkel über die Hauptachse) berechnen und eine eigene Einteilungsregel aufstellen und begründen,
+ durch die Pixel einer Linie eine Ausgleichsgerade legen und die Wirkung von Ausreißern abschätzen,
+ je Stufe der Pipeline Verfahren nach Stärken und Schwächen auswählen und Varianten mit Kontrollbild, Testfällen und einer Kennzahl vergleichen.

<!-- kurslandkarte:knopf-start -->

<a href="https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=05" style="display: inline-block; padding: 0.5em 1.1em; background-color: #00718A; color: #ffffff; text-decoration: none; font-family: 'IBM Plex Sans', 'Segoe UI', system-ui, sans-serif; font-weight: 600;">🗺️ Diese Vorlesung in der Kurslandkarte →</a>

<!-- kurslandkarte:knopf-ende -->

--------------------------------------------------------------------------------

<!-- kurslandkarte:wo-start -->

## Wo stehen wir?

    --{{0}}--
Kurz zur Orientierung. Wir sind in Block 2, Termin 9 von 32. Sie lernen je Stufe der Kamera-Pipeline mehrere Verfahren kennen und vergleichen Varianten an Testfällen – die Bausteine Ihrer eigenen Spurerkennung. Neu sind heute: Grundschema der Sensorverarbeitung, Schwellwertoperation, Morphologische Operationen, Zusammenhangskomponenten, Formmerkmale, Ausgleichsgerade.

**Ziel im Projekt:** Sie lernen je Stufe der Kamera-Pipeline mehrere Verfahren kennen und vergleichen Varianten an Testfällen – die Bausteine Ihrer eigenen Spurerkennung.

**Block 2 · Sensorgrundlagen** – Termin 9 von 32, heute farbig markiert

<!-- data-type="none" -->
| Woche | Vorlesung | Übung | Praktikum |
| :-- | :-- | :-- | :-- |
| KW 49 · 30.11.–4.12. | [VL 04 Sensorik + Odometrie](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/04_Sensorik/04_Sensorik.md) · Mi 2.12. |  |  |
| **KW 50 · 7.–11.12.**<!-- style="background-color: rgba(255, 166, 0, 0.35); padding: 2px 6px; border-radius: 4px;" --> | **[VL 05 Bildverarbeitung](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/05_Bildverarbeitung.md)**<!-- style="background-color: rgba(255, 166, 0, 0.35); padding: 2px 6px; border-radius: 4px;" --> · Mi 9.12.<br>[VL 06 Kamera + Draufsicht](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/06_Kamera/06_Kamera.md) · Do 10.12. |  |  |
| KW 51 · 14.–18.12. | [VL 07 LiDAR](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/07_LiDAR/07_LiDAR.md) · Mi 16.12. |  |  |
| KW 1 · 4.–8.1. |  | Ü 3 Sensordaten prüfen & visualisieren · Mi 6.1.<br>Ü 4 Kameradaten · Do 7.1. |  |
| KW 2 · 11.–15.1. |  |  | P 2 Bildkorrektur · Mi 13.1. |
| KW 3 · 18.–22.1. |  |  | P 3 Spurerkennung · Mi 20.1. |

- **Sie brauchen:** [Publisher/Subscriber-API](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=pubsub) (VL 01) · [Topics des TurtleBot](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=tbtopics) (VL 01) · [QoS-Verträglichkeit](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=qoscompat) (VL 03) · [Header & frame\_id](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=frameid) (VL 03) · [ros2 bag](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=rosbag) (Ü 2) · [Abtastrate und Aliasing](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=abtastung) (VL 04)
- **Heute neu:** [Grundschema der Sensorverarbeitung](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=sensorpipeline) · [Schwellwertoperation](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=thresholding) · [Morphologische Operationen](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=morphologie) · [Zusammenhangskomponenten](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=komponenten) · [Formmerkmale](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=formmerkmale) · [Ausgleichsgerade](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=ausgleichsgerade)

> [!TIP]
> **Tipp – Kurslandkarte:** [Ganze Kurslandkarte öffnen](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=05) – dort finden Sie jeden Begriff mit Erklärung, typischer Stolperfalle, Link auf die passende Folie und die roten Fäden durch die Veranstaltung.

<!-- kurslandkarte:wo-ende -->

**Heute zuerst:** der Rest der Odometrie aus [VL 04](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/04_Sensorik/04_Sensorik.md) – die Folien bleiben dort.

## Ein Grundschema für jeden Sensor

```mermaid @mermaid
flowchart LR
  G1["1 Messen<br/>Treiber, 5 Fragen"] --> G2["2 Korrigieren<br/>Kalibrierung"]
  G2 --> G3["3 Einheit<br/>und Frame"]
  G3 --> G4["4 Filtern,<br/>auswählen"]
  G4 --> G5["5 Zusammenfassen,<br/>Modell"]
  G5 --> G6["6 Größe für<br/>den Roboter"]
  P["Prüfen: Kontrollbild,<br/>Testfälle, 5 Fragen je Stufe"] -.-> G4
  P -.-> G5
  P -.-> G6
```

<!-- data-type="none" -->
| Stufe | Encoder (VL 04) | IMU (VL 04) | Kamera (VL 05/06) | LiDAR (VL 07) |
| :---- | :-------------- | :---------- | :---------------- | :------------ |
| 1 Messen | Radwinkel | Drehrate, Beschleunigung | Aufnahme | Scan lesen |
| 2 Korrigieren | Radradius, Spurweite | Bias, Skalierung | Entzerren | Montage, ungültige Werte |
| 3 Einheit, Frame | $v$, $\omega$ in `base_link` | `imu_link` → `base_link` | Draufsicht | Polar → kartesisch |
| 4 Filtern | – | Tiefpass | Segmentieren, Bereinigen | Filtern |
| 5 Modell | Integration zur Pose | Integration zum Winkel | Komponenten, Linie | Segmente, Merkmale |
| 6 Ergebnis | `/odom` | Orientierung | Lage in der Spur | Hindernis |

    {{1}}
+ Encoder, IMU: Stufe 5 **integriert** über die Zeit (summiert Schritte) – daher die Drift
+ Kamera, LiDAR: Stufe 5 fasst über den **Raum** zusammen, je Bild bzw. Scan
+ eine Stufe darf leer bleiben – wenn Sie das bewusst entscheiden

    --{{0}}--
Bevor wir zur Kamera kommen, ein Schritt zurück. Was wir mit der Odometrie gemacht haben, war schon eine Verarbeitungskette: Der Treiber misst Radwinkel, mit Radradius und Spurweite wird daraus eine Geschwindigkeit im Frame des Roboters, die Integration fasst sie zur Pose zusammen, und heraus kommt odom. Dasselbe Grundschema hat jeder Sensor, den wir behandeln: messen, korrigieren, in Einheit und Frame des Roboters bringen, filtern, zu einem Modell zusammenfassen und daraus eine Größe ableiten, mit der der Roboter etwas anfangen kann. Quer dazu steht das Prüfen. Die Kamera unterteilt diese Stufen hier und in VL 06 feiner, der LiDAR in VL 07 ebenso. Die Tabelle ist Ihre Landkarte für die nächsten drei Vorlesungen.

    --{{1}}--
Zwei Unterschiede sollten Sie im Kopf behalten. Bei Encoder und IMU fasst Stufe fünf Werte über die Zeit zusammen, und zwar durch Aufsummieren von Schritten, also Integration. Darum wachsen dort Fehler, das war die Drift. Mitteln über die Zeit wäre etwas anderes, das macht Rauschen kleiner, wie in VL 04. Bei Kamera und LiDAR fasst Stufe fünf die Pixel oder Punkte eines einzigen Bilds oder Scans zusammen. Ein Fehler bleibt dann in diesem Bild und wächst nicht weiter. Und manche Stufen sind fast leer: Den Radwinkel filtert beim Encoder niemand. Das ist in Ordnung, solange es eine Entscheidung ist und kein Versehen.

## Leitfrage: Welche Pixel gehören zur Mittellinie?

**Frage an Sie:** Alle Linien sind gleich weiß. Woran erkennt Ihr Programm, welche Pixel zur Mittellinie gehören?

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: flex-start;">

<div style="flex: 1; min-width: 280px;">

![Kamerabild schräg nach vorn auf eine Fahrbahn: rechte Randlinie zum Bildrand hin gebogen, gestrichelte Mittellinie, deren Striche nach oben kleiner werden, quer eine Haltelinie, ein Lichtreflex, ein großes Papierschnipsel unten und Staubkörner](images/szene_roh.png "Was die Kamera liefert: Rohbild, 480 Zeilen × 640 Spalten (erzeugt, Kamera wie in VL 06 und im Praktikum).")

</div>

<div style="flex: 1; min-width: 280px;">

![Draufsicht derselben Fahrbahn: zwei durchgezogene Randlinien, gestrichelte Mittellinie, eine Haltelinie quer, ein heller Lichtreflex, ein Papierschnipsel und Staubkörner auf dunklem Boden](images/szene_draufsicht.png "Woran wir heute rechnen: dieselbe Szene als Draufsicht, 200 Zeilen × 280 Spalten, 1 px = 2,5 mm (erzeugt; idealisiert, die echte Kamera sieht nah am Roboter nur einen schmalen Streifen).")

</div>

</section>

    --{{0}}--
Ihr TurtleBot schaut schräg nach vorn auf die Fahrbahn. Links sehen Sie, was seine Kamera liefert: zwei Randlinien, eine gestrichelte Mittellinie, quer eine Haltelinie, dazu ein Lichtreflex, ein Papierschnipsel und Staub. Ihr Programm sieht nur Zahlen, und alle Linien sind gleich hell. Woran soll es die Mittellinie erkennen? Besprechen Sie das kurz mit Ihrem Nachbarn; wir lösen es in der Mitte der Vorlesung auf.

    {{1}}
************************************************************

**Das Problem im Rohbild**

+ Linse: gerade Linien erscheinen gebogen, am Rand am stärksten
+ Perspektive: nach oben schmaler und kürzer
+ → jede Größe in Pixeln hängt von der Lage im Bild ab, vor allem von der Zeile
+ Draufsicht: Linien gerade, parallel, überall gleich breit

************************************************************

    --{{1}}--
Im Rohbild ist das schwerer, als es aussieht. Die Linse biegt gerade Linien, am Bildrand am stärksten: Die rechte Randlinie ist in Wirklichkeit gerade. Die Perspektive macht alles, was weiter weg liegt, schmaler und kürzer. Ein Strich der Mittellinie ist unten im Bild viel größer als oben, und das Papierschnipsel wirkt länger als ein Strich, obwohl es in Wirklichkeit kürzer ist. In Fahrtrichtung schrumpfen Längen sogar schneller als Breiten. Jede Breite oder Länge in Pixeln hinge also von der Lage im Bild ab. Rechts sehen Sie dieselbe Szene von oben: Die Linien sind gerade, parallel und überall gleich breit. Daran rechnen wir heute. Diese Draufsicht ist allerdings idealisiert. Nah am Roboter sieht die echte Kamera nur einen schmalen Streifen, direkt vor den Rädern womöglich gar nichts; die Ecken bleiben dort schwarz. Das sehen Sie in VL 06.

    {{2}}
************************************************************

**Die Kamera-Pipeline** – heute 1, 4–7 und Prüfen (orange), 2, 3 und 8 in VL 06 (blau)

```mermaid @mermaid
flowchart LR
  subgraph PX["in Pixeln"]
    direction LR
    A["1 Aufnahme"] --> E["2 Entzerren"]
    E --> V["3 Ansicht<br/>Draufsicht"]
    V --> S["4 Segmentieren"]
    S --> B["5 Bereinigen"]
    B --> Z["6 Zerlegen und<br/>auswählen"]
    Z --> M["7 Linienmodell"]
  end
  subgraph MM["in Metern"]
    L["8 Lage in<br/>der Spur"]
  end
  M --> L
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> S
  P -.-> Z
  P -.-> M
  style PX fill:#f4f4f4,stroke:#666,stroke-dasharray: 4 3
  style MM fill:#eef6e9,stroke:#4a7c2c,stroke-dasharray: 4 3
  style A fill:#ffa600,stroke:#b37400,color:#000
  style S fill:#ffa600,stroke:#b37400,color:#000
  style B fill:#ffa600,stroke:#b37400,color:#000
  style Z fill:#ffa600,stroke:#b37400,color:#000
  style M fill:#ffa600,stroke:#b37400,color:#000
  style P fill:#ffa600,stroke:#b37400,color:#000
  style E fill:#cde7ee,stroke:#00718A,color:#000
  style V fill:#cde7ee,stroke:#00718A,color:#000
  style L fill:#cde7ee,stroke:#00718A,color:#000
```

+ 2 + 3 machen aus dem Rohbild die Draufsicht – in VL 06
+ bis Stufe 7 in Pixeln der Draufsicht; Stufe 8 rechnet in Meter um – nur mit Maßstab und Lage des Roboters im Bild, die 2 + 3 aus $K$, $D$, $H$ festlegen
+ das Grundschema, feiner unterteilt: 1 ≙ Messen, 2 + 3 ≙ Korrigieren und Frame (Einheit noch Pixel), 4 + 5 ≙ Filtern, 6 + 7 ≙ Modell, 8 ≙ Größe für den Roboter
+ je Stufe mehrere Verfahren – einige heute im Detail, andere mit Stärken und Schwächen

************************************************************

    --{{2}}--
Der Weg vom Rohbild zur Lage in der Spur führt über eine Pipeline. Die Stufen zwei und drei machen aus dem Rohbild die Draufsicht; wie das geht, ist Thema von VL 06. Heute geht es um die Stufen eins und vier bis sieben. Achten Sie auf die beiden Kästen: Bis Stufe sieben rechnen wir in Pixeln. Erst Stufe acht gibt eine Lage in Metern aus. Dafür muss sie die Kamera nicht mehr kennen: Verzeichnung und Homographie haben die Stufen zwei und drei schon angewendet. Stufe acht braucht nur das Format der Draufsicht, also wie viele Millimeter ein Pixel ist und wo der Roboter im Bild steht. Für jede Stufe gibt es mehrere Verfahren. Einige rechnen wir genau durch, andere ordnen wir nur nach Stärken und Schwächen ein. Welche Sie in Ihrer Spurerkennung verwenden, entscheiden Sie selbst.

## Stufe 1: Fünf Fragen an den Kameratreiber

```mermaid @mermaid
flowchart LR
  subgraph PX["in Pixeln"]
    direction LR
    A["1 Aufnahme"] --> E["2 Entzerren"]
    E --> V["3 Ansicht<br/>Draufsicht"]
    V --> S["4 Segmentieren"]
    S --> B["5 Bereinigen"]
    B --> Z["6 Zerlegen und<br/>auswählen"]
    Z --> M["7 Linienmodell"]
  end
  subgraph MM["in Metern"]
    L["8 Lage in<br/>der Spur"]
  end
  M --> L
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> S
  P -.-> Z
  P -.-> M
  style PX fill:#f4f4f4,stroke:#666,stroke-dasharray: 4 3
  style MM fill:#eef6e9,stroke:#4a7c2c,stroke-dasharray: 4 3
  style A fill:#ffa600,stroke:#b37400,color:#000
```

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 1:** Bilder, deren Takt, Alter und Format wir kennen

+ Eingang: Kamera → Ausgang: Bild als NumPy-Array mit `header` (Zeit, Frame)
+ gut, wenn: die fünf Fragen beantwortet sind

</div>

<!-- data-type="none" -->
| Frage (VL 04) | Laborkamera: `/camera/image_compressed` | woher |
| :------------ | :-------------------------------------- | :---- |
| Wie oft? | ≈ 20 Hz (gemessen 20,5 Hz), JPEG 640 × 480, ≈ 100 kB je Bild | `ros2 topic hz`, Laboraufnahme |
| Wann gestempelt? | Stempel im 33-ms-Raster, 41 von 644 laufen rückwärts; Empfang − Stempel ≈ 400 ms (nur bei abgeglichenen Uhren) | `header.stamp`, `ros2 topic delay` |
| Einheit, Frame? | Pixel, `frame_id: camera` – kein `_optical_frame`; Pixel → Meter erst mit $K$, $D$, $H$ (VL 06) | `header.frame_id`, tf-Baum |
| gemessen oder geschätzt? | Belichtung, Weißabgleich und JPEG entscheidet die Kamera selbst (Integrationsebene) | Kameraeinstellungen |
| Wie unsicher? | kein Unsicherheitsfeld im Bild; `/camera/camera_info` leer ($K = 0$) | `ros2 topic echo --once` |

+ roh $640 \cdot 480 \cdot 3\,\text{B} \cdot 20\,\text{Hz} \approx 147\,\text{Mbit/s}$ – als JPEG ≈ 16 Mbit/s
+ `cv_bridge` dekodiert zum bekannten Array; Ergebnisse übernehmen `msg.header` – den Knoten bauen Sie in der Übung

    --{{0}}--
Die Odometrie war eine Schätzung, die als Messung aussah. Bevor wir Pixel verarbeiten, stellen wir der Kamera dieselben fünf Fragen wie in VL 04 jedem Treiber. Die Laborkamera liefert etwa zwanzig Bilder pro Sekunde als JPEG, roh wären es knapp hundertfünfzig Megabit pro Sekunde, komprimiert etwa ein Neuntel. Die Zeitstempel liegen in einem Raster von dreiunddreißig Millisekunden, und einige laufen sogar rückwärts. Beim Empfang ist ein Bild rund vierhundert Millisekunden alt, sofern die Uhren abgeglichen sind. Der Frame heißt einfach camera und steht vermutlich nicht im URDF, wie beim laser des LiDAR. Die Einheit ist das Pixel; Meter werden daraus erst mit der Kalibrierung in VL 06. Gemessen ist weniger, als es scheint: Belichtung, Weißabgleich und Kompression entscheidet die Kamera selbst, bevor ein Byte das Topic erreicht. Und eine Unsicherheit steht nirgends, selbst camera_info ist leer. cv_bridge packt das Bild zum bekannten Array aus, und Ergebnisse tragen den Header des Eingangsbilds. Den Knoten bauen Sie in Übung 4; das Gerüst steht schon hier zum Aufklappen.

<details>
<summary>🔧 <b>Für die Übung:</b> Bildknoten, Nachrichtentypen, Werkzeuge (zum Aufklappen)</summary>

```python
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from cv_bridge import CvBridge
import cv2
import numpy as np


class Bildknoten(Node):
    def __init__(self):
        super().__init__('bildknoten')
        self.bridge = CvBridge()
        self.create_subscription(CompressedImage, '/camera/image_compressed',
                                 self.bild_cb, qos_profile_sensor_data)   # QoS: siehe VL 03
        # Kontrollbild ebenfalls als JPEG – roh wären es wieder 147 Mbit/s
        self.pub_dbg = self.create_publisher(CompressedImage, '/bildknoten/kontrollbild/compressed', 1)

    def bild_cb(self, msg):
        bild = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')     # (480, 640, 3) uint8
        grau = cv2.cvtColor(bild, cv2.COLOR_BGR2GRAY)
        _, maske = cv2.threshold(grau, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)   # ein mögliches Verfahren
        dbg = bild.copy()
        dbg[maske > 0] = (0, 165, 255)                               # helle Pixel orange
        aus = self.bridge.cv2_to_compressed_imgmsg(dbg, dst_format='jpg')
        aus.header = msg.header                                      # Zeitstempel und frame_id übernehmen
        self.pub_dbg.publish(aus)


def main():
    rclpy.init()
    rclpy.spin(Bildknoten())
```

<!-- data-type="none" -->
| `sensor_msgs/msg/Image` | `sensor_msgs/msg/CompressedImage` |
| :---------------------- | :-------------------------------- |
| `header`                | `header`                          |
| `height`, `width`       | –                                 |
| `encoding`, z. B. `bgr8` | `format`, z. B. `jpeg`           |
| `is_bigendian`, `step` (Bytes je Zeile) | –                 |
| `data`: `step · height` Bytes, roh | `data`: JPEG-Datei    |

```bash
ros2 topic hz /camera/image_compressed     # ≈ 20 Hz
ros2 topic bw /camera/image_compressed     # ≈ 2 MB/s
```

+ ohne cv_bridge: `cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)`
+ rqt Image View braucht für `/camera/image_compressed` `image_transport republish` (Übung); das Kontrollbild oben folgt dem Namensmuster `<basis>/compressed`
+ Laboraufnahme vom 25.9.: 644 Bilder in 31 s, im Mittel 100 kB je Bild

</details>

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Warum setzt der Knoten `aus.header = msg.header` und nicht einen neuen Zeitstempel mit `self.get_clock().now()`?

[( )] Weil `get_clock()` in Callbacks nicht erlaubt ist.
[(X)] Das Ergebnis beschreibt den Moment der Aufnahme; ein neuer Stempel wäre um Übertragung und Rechenzeit zu spät und die `frame_id` ginge verloren.
[( )] Weil `CompressedImage` keinen eigenen Header hat.
***
Wer Ergebnisse mit anderen Sensoren verknüpft, braucht die Aufnahmezeit. Das Bild ist beim Empfang schon einige hundert Millisekunden alt.
***

Wie viel Mbit/s bräuchte die Kamera roh (640 × 480, 3 Byte je Pixel, 20 Hz)? Auf ganze Zahlen gerundet.

[[147]]
***
$640 \cdot 480 \cdot 3 = 921\,600$ Byte je Bild, mal 20 Hz = 18,4 MB/s, mal 8 = 147 Mbit/s.
***

Sie stellen der Laborkamera die fünf Fragen aus VL 04. Welche Antwort auf Frage 4 – gemessen oder geschätzt? – überrascht?

[( )] Die Grauwerte sind reine Rohmessungen des Bildsensors.
[(X)] Belichtung, Weißabgleich und JPEG-Kompression hat die Kamera schon selbst entschieden – das Bild ist bereits verarbeitet.
[( )] Die Kamera schätzt die Pixel aus den Bildern davor.
***
Wie die IMU-Orientierung in VL 04: Was wie eine Messung aussieht, enthält Entscheidungen des Geräts. Ändert die Kamera die Belichtung, ändern sich alle Grauwerte – eine feste Schwelle merkt das zuerst.
***

</details>

## Das Bild als Matrix

```mermaid @mermaid
flowchart LR
  subgraph PX["in Pixeln"]
    direction LR
    A["1 Aufnahme"] --> E["2 Entzerren"]
    E --> V["3 Ansicht<br/>Draufsicht"]
    V --> S["4 Segmentieren"]
    S --> B["5 Bereinigen"]
    B --> Z["6 Zerlegen und<br/>auswählen"]
    Z --> M["7 Linienmodell"]
  end
  subgraph MM["in Metern"]
    L["8 Lage in<br/>der Spur"]
  end
  M --> L
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> S
  P -.-> Z
  P -.-> M
  style PX fill:#f4f4f4,stroke:#666,stroke-dasharray: 4 3
  style MM fill:#eef6e9,stroke:#4a7c2c,stroke-dasharray: 4 3
  style A fill:#ffa600,stroke:#b37400,color:#000
```

![Links die ganze Draufsicht mit Achsen Spalte 0 bis 279 und Zeile 0 bis 199, Ursprung oben links; rechts ein vergrößerter Ausschnitt von 8 mal 8 Pixeln über der Kante der rechten Randlinie mit den Grauwerten als Zahlen, ein Pixel orange markiert](images/matrix_ausschnitt.png "Jedes Pixel ist eine Zahl: Ausschnitt an der Kante der rechten Randlinie (erzeugte Darstellung).")

**Ausführbar:** Code ändern, ▶ drücken – Ausgabe und Bilder erscheinen darunter

+ eingeklappter Hilfsblock: `lade()` holt eine erzeugte Draufsicht (`szene_hell.png`, `szene_dunkel.png`, `szene_streulicht.png`), `zeige()` setzt Bilder mit Titel nebeneinander – lesen müssen Sie ihn nicht
+ am eigenen Rechner: `grau = cv2.imread("bild.png", cv2.IMREAD_GRAYSCALE)` statt `lade()`

```python -hilfe.py
import urllib.request
import numpy as np
import cv2

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/daten/"

def lade(name="szene_hell.png"):
    """Erzeugte Draufsicht als Graubild laden: 200 Zeilen x 280 Spalten, uint8."""
    roh = urllib.request.urlopen(QUELLE + name).read()
    return cv2.imdecode(np.frombuffer(roh, np.uint8), cv2.IMREAD_GRAYSCALE)

def zeige(name, *kacheln):
    """Bilder mit Titel als eine PNG-Datei speichern, höchstens drei je Reihe:
    zeige("x.png", ("Titel", bild), ("Titel 2", bild2), ...)"""
    teile = []
    for titel, b in kacheln:
        b = np.asarray(b)
        if b.dtype != np.uint8:                               # z. B. float, bool, int32
            b = b.astype(np.float64)
            b = (255 * (b - b.min()) / max(b.max() - b.min(), 1e-9)).astype(np.uint8)
        if b.ndim == 2:
            b = cv2.cvtColor(b, cv2.COLOR_GRAY2BGR)
        if b.shape[1] <= 300:                                 # kleine Bilder vergrößern
            b = cv2.resize(b, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        kopf = np.full((26, b.shape[1], 3), 255, np.uint8)
        text = titel.translate(str.maketrans({"ä": "ae", "ö": "oe", "ü": "ue", "ß": "ss", "Ä": "Ae", "Ö": "Oe", "Ü": "Ue"}))
        cv2.putText(kopf, text, (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        teile.append(np.vstack([kopf, b]))
    reihen = []
    for i in range(0, len(teile), 3):
        reihe = teile[i:i + 3]
        h = max(t.shape[0] for t in reihe)
        reihe = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 8, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for t in reihe]
        reihen.append(np.hstack(reihe))
    w = max(r.shape[1] for r in reihen)
    reihen = [cv2.copyMakeBorder(r, 0, 8, 0, w - r.shape[1], cv2.BORDER_CONSTANT, value=(255, 255, 255)) for r in reihen]
    cv2.imwrite(name, np.vstack(reihen))
```
```python matrix.py
from hilfe import lade, zeige

grau = lade("szene_hell.png")
print(grau.shape, grau.dtype)    # (Zeilen, Spalten), Datentyp
print(grau[123, 190])            # Zeile 123, Spalte 190: an der rechten Randlinie
print(grau.min(), grau.max())

vorn = grau[0:100, :]            # obere Hälfte = weiter vor dem Roboter; ausprobieren: untere Hälfte
print(vorn.shape)

zeige("matrix.png", ("ganzes Bild", grau), ("grau[0:100, :]", vorn))
```
@opencv

**Ausprobieren:** Schneiden Sie die untere Hälfte aus. Welche Zeilen sind das, und was liegt dort – nah am oder fern vom Roboter?

    {{1}}
************************************************************

```python
bild.shape                                          # Farbbild: (200, 280, 3), Kanäle B, G, R
cv2.circle(dbg, (190, 123), 4, (0, 165, 255), -1)   # OpenCV-Punkt (x, y) = (Spalte, Zeile)
```

**Frage an Sie:** Jemand schreibt `grau[190, 123]`. Was passiert?

************************************************************

    {{2}}
************************************************************

+ liest Zeile 190, Spalte 123 – **kein Fehler, nur ein falsches Pixel**
+ ein Fehler erst außerhalb des Bildes: `grau[250, 10]` → `IndexError`

> [!IMPORTANT]
> **Merke:** NumPy adressiert `bild[zeile, spalte]`, `shape` ist (Höhe, Breite). OpenCV-Punkte sind `(x, y) = (spalte, zeile)`, OpenCV-Größen `(breite, höhe)`.

************************************************************

    --{{0}}--
Für den Rechner ist das Bild eine Tabelle mit 200 Zeilen und 280 Spalten, in jeder Zelle ein Byte. An der rechten Randlinie sehen wir links Boden um vierzig, rechts Linie um hundertsiebzig. Der Ursprung liegt oben links, und NumPy fragt immer zuerst nach der Zeile.

    --{{1}}--
Ein Farbbild hat eine dritte Achse, bei OpenCV in der Reihenfolge Blau, Grün, Rot. Und zum Zeichnen erwartet OpenCV einen Punkt als x und y, also erst die Spalte. Was passiert, wenn jemand die beiden Konventionen vertauscht?

    --{{2}}--
Nichts Auffälliges: Zeile 190 und Spalte 123 gibt es, NumPy liefert brav einen Wert, nur von einer anderen Stelle. Bemerken werden Sie das erst, wenn der Roboter der falschen Linie folgt. Nennen Sie Ihre Variablen deshalb zeile und spalte statt x und y.

### Masken und `np.nonzero`

```python -hilfe.py
import urllib.request
import numpy as np
import cv2

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/daten/"

def lade(name="szene_hell.png"):
    """Erzeugte Draufsicht als Graubild laden: 200 Zeilen x 280 Spalten, uint8."""
    roh = urllib.request.urlopen(QUELLE + name).read()
    return cv2.imdecode(np.frombuffer(roh, np.uint8), cv2.IMREAD_GRAYSCALE)

def zeige(name, *kacheln):
    """Bilder mit Titel als eine PNG-Datei speichern, höchstens drei je Reihe:
    zeige("x.png", ("Titel", bild), ("Titel 2", bild2), ...)"""
    teile = []
    for titel, b in kacheln:
        b = np.asarray(b)
        if b.dtype != np.uint8:                               # z. B. float, bool, int32
            b = b.astype(np.float64)
            b = (255 * (b - b.min()) / max(b.max() - b.min(), 1e-9)).astype(np.uint8)
        if b.ndim == 2:
            b = cv2.cvtColor(b, cv2.COLOR_GRAY2BGR)
        if b.shape[1] <= 300:                                 # kleine Bilder vergrößern
            b = cv2.resize(b, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        kopf = np.full((26, b.shape[1], 3), 255, np.uint8)
        text = titel.translate(str.maketrans({"ä": "ae", "ö": "oe", "ü": "ue", "ß": "ss", "Ä": "Ae", "Ö": "Oe", "Ü": "Ue"}))
        cv2.putText(kopf, text, (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        teile.append(np.vstack([kopf, b]))
    reihen = []
    for i in range(0, len(teile), 3):
        reihe = teile[i:i + 3]
        h = max(t.shape[0] for t in reihe)
        reihe = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 8, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for t in reihe]
        reihen.append(np.hstack(reihe))
    w = max(r.shape[1] for r in reihen)
    reihen = [cv2.copyMakeBorder(r, 0, 8, 0, w - r.shape[1], cv2.BORDER_CONSTANT, value=(255, 255, 255)) for r in reihen]
    cv2.imwrite(name, np.vstack(reihen))
```
```python maske.py
import numpy as np
import cv2
from hilfe import lade, zeige

grau = lade()
hell = grau > 110                        # ausprobieren: 60 statt 110
print("helle Pixel:", hell.sum())        # Boolesche Maske, gleiche Form wie grau
zeilen, spalten = np.nonzero(hell)       # erst Zeilen, dann Spalten
print("erste drei (Zeile, Spalte):", list(zip(zeilen[:3].tolist(), spalten[:3].tolist())))

dbg = cv2.cvtColor(grau, cv2.COLOR_GRAY2BGR)
dbg[hell] = (0, 165, 255)                # alle hellen Pixel orange färben (BGR)
maske = hell.astype(np.uint8) * 255      # bool → 0/1 (uint8) → 0/255: OpenCV kennt kein bool
zeige("maske.png", ("Maske", maske), ("Kontrollbild", dbg))
```
@opencv

**Ausprobieren:** Schwelle 60 statt 110 – was wird zusätzlich hell? Erst vermuten, dann prüfen.

**Datentyp `uint8`:** rechnet modulo 256

```python uint8.py
import numpy as np

wert = np.array([200], np.uint8)
print(wert + 60)                                               # uint8 rechnet modulo 256
print(np.clip(wert.astype(np.int16) + 60, 0, 255).astype(np.uint8))   # erst größer rechnen, dann begrenzen
```
@python

**Ausprobieren:** Was ergibt `250 + 10` in `uint8`? Erst rechnen, dann einsetzen.

    --{{0}}--
Ein Vergleich fragt alle Pixel zugleich, heraus kommt eine Boolesche Maske. Wir zählen sie, färben mit ihr ein, und np.nonzero liefert die Koordinaten, wieder erst die Zeilen. Und der Datentyp: Ein Byte zählt nur bis zweihundertfünfundfünfzig, zweihundert plus sechzig ergibt vier, ohne Warnung. Rechnen Sie in einem größeren Typ und begrenzen Sie danach.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Welcher Aufruf liest das Pixel in Spalte 140, Zeile 128?

[( )] `grau[140, 128]`
[(X)] `grau[128, 140]`
[( )] `grau[(140, 128)]`
***
NumPy fragt zuerst nach der Zeile. `grau[140, 128]` wäre Zeile 140, Spalte 128 – kein Fehler, aber das falsche Pixel.
***

Sie brauchen nur die unteren 50 Zeilen der Draufsicht (200 × 280), also den Boden direkt vor dem Roboter. Welcher Ausschnitt stimmt?

[(X)] `grau[150:200, :]`
[( )] `grau[:, 150:200]`
[( )] `grau[0:50, :]`
***
Zeilen kommen zuerst, und unten im Bild liegen die großen Zeilennummern. `grau[0:50, :]` wäre der Boden weit vorn.
***

`zeilen, spalten = np.nonzero(maske)`. Sie wollen um das erste gefundene Pixel einen Kreis zeichnen. Welcher Aufruf stimmt?

[( )] `cv2.circle(dbg, (zeilen[0], spalten[0]), 4, (0, 165, 255), -1)`
[(X)] `cv2.circle(dbg, (spalten[0], zeilen[0]), 4, (0, 165, 255), -1)`
***
OpenCV-Punkte sind `(x, y) = (Spalte, Zeile)`, `np.nonzero` liefert aber zuerst die Zeilen. Also tauschen.
***

Was liefert `np.array([250], np.uint8) + 10`? Geben Sie die Zahl im Array an.

[[4]]
***
260 passt nicht in ein Byte, uint8 rechnet modulo 256: 260 − 256 = 4.
***

</details>

## Farbe und Helligkeit

```mermaid @mermaid
flowchart LR
  subgraph PX["in Pixeln"]
    direction LR
    A["1 Aufnahme"] --> E["2 Entzerren"]
    E --> V["3 Ansicht<br/>Draufsicht"]
    V --> S["4 Segmentieren"]
    S --> B["5 Bereinigen"]
    B --> Z["6 Zerlegen und<br/>auswählen"]
    Z --> M["7 Linienmodell"]
  end
  subgraph MM["in Metern"]
    L["8 Lage in<br/>der Spur"]
  end
  M --> L
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> S
  P -.-> Z
  P -.-> M
  style PX fill:#f4f4f4,stroke:#666,stroke-dasharray: 4 3
  style MM fill:#eef6e9,stroke:#4a7c2c,stroke-dasharray: 4 3
  style S fill:#ffa600,stroke:#b37400,color:#000
```

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 4:** Welche Pixel gehören zu einer Markierung?

+ Eingang: Draufsicht → Ausgang: Maske, weiß = Markierung
+ gut, wenn: Linien vollständig, Boden schwarz – auch bei wenig Licht und Streulicht

</div>

$$
\text{Grau} = 0{,}299\,R + 0{,}587\,G + 0{,}114\,B
$$

```python
grau = cv2.cvtColor(bild, cv2.COLOR_BGR2GRAY)
```

+ **Punktoperation:** jedes Pixel für sich, ohne Nachbarn
+ weiße Linie: alle drei Kanäle hoch → für Weiß und Schwarz genügt das Graubild
+ Farbstich = falsche Verstärkung einzelner Kanäle; für weiße Linien fast egal, für Ampeln nicht

<details>
<summary>Zum Nachlesen: Farbstich und Weißabgleich</summary>

![Drei Draufsichten: neutral grau; mit Grünstich, die Linien erscheinen hellgrün; ausgeglichen, wieder neutral. Darunter die mittleren Kanalwerte der Linien: mit Stich B 170, G 236, R 184, ausgeglichen alle 196](images/farbstich.png "Farbstich: Kanäle falsch verstärkt (B × 0,85, G × 1,18, R × 0,92) gegenüber dem neutralen Bild; Ausgleich an den weißen Linien (erzeugte Darstellung).")

$$
f_c = \frac{\bar m}{m_c}, \qquad m = (170;\ 236;\ 184) \ \Rightarrow\ f = (1{,}16;\ 0{,}83;\ 1{,}07)
$$

+ $m_c$: Mittelwert der Linienpixel im Kanal $c$ (B, G, R), $\bar m$: Mittel der drei
+ Graubild Linie/Boden: neutral 200/60, mit Stich 212/64
+ im Labor zentral in der Kamera einstellen

</details>

    --{{0}}--
Die Kamera liefert Farbbilder, für weiße Linien auf schwarzem Boden genügt aber das Graubild, denn Weiß ist in allen Kanälen hell. Das Graubild ist eine gewichtete Summe, Grün zählt am meisten, weil unser Auge es am hellsten empfindet. Eine solche Rechnung, die jedes Pixel für sich behandelt, heißt Punktoperation. Sie ist die erste von drei Operationsarten, die uns heute begegnen. Ein Farbstich, also ein falsch verstärkter Kanal, stört weiße Linien kaum; wichtig wird er bei Ampeln.

## Schwellwert

```mermaid @mermaid
flowchart LR
  subgraph PX["in Pixeln"]
    direction LR
    A["1 Aufnahme"] --> E["2 Entzerren"]
    E --> V["3 Ansicht<br/>Draufsicht"]
    V --> S["4 Segmentieren"]
    S --> B["5 Bereinigen"]
    B --> Z["6 Zerlegen und<br/>auswählen"]
    Z --> M["7 Linienmodell"]
  end
  subgraph MM["in Metern"]
    L["8 Lage in<br/>der Spur"]
  end
  M --> L
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> S
  P -.-> Z
  P -.-> M
  style PX fill:#f4f4f4,stroke:#666,stroke-dasharray: 4 3
  style MM fill:#eef6e9,stroke:#4a7c2c,stroke-dasharray: 4 3
  style S fill:#ffa600,stroke:#b37400,color:#000
```

$$
\text{maske}(z, s) = \begin{cases} 255 & \text{wenn } \text{grau}(z, s) > T \\ 0 & \text{sonst} \end{cases}
$$

    {{0-1}}
************************************************************

![Histogramm der Draufsicht: ein hoher, abgeschnittener Gipfel des Bodens um 36, ein flacher Bereich und ein zweiter, breiter Gipfel der hellen Flächen um 180; eine gestrichelte Linie bei 110](images/histogramm_1.svg "Histogramm: wie viele Pixel welchen Grauwert haben (erzeugte Darstellung).")

************************************************************

    {{1}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 3; min-width: 300px;">

![Wie zuvor, darunter die Kurve der Varianz zwischen den Klassen über der Schwelle: steiler Anstieg ab 40, breites Plateau, Maximum bei 109](images/histogramm_2.svg "Otsu probiert jede Schwelle aus und nimmt die, bei der die Varianz zwischen den Klassen am größten ist (erzeugte Darstellung).")

</div>

<div style="flex: 2; min-width: 260px;">

**Otsu:** Schwelle $T$ teilt in dunkel (0) und hell (1)

$$
\sigma^2_\text{gesamt} = \sigma^2_\text{innerhalb}(T) + \sigma^2_\text{zwischen}(T)
$$

$$
\sigma^2_\text{zwischen}(T) = \omega_0\,\omega_1\,(\mu_0 - \mu_1)^2 \to \max
$$

+ $\omega_0, \omega_1$: Anteil der Pixel je Klasse
+ $\mu_0, \mu_1$: mittlerer Grauwert je Klasse

</div>

</section>

```python -hilfe.py
import urllib.request
import numpy as np
import cv2

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/daten/"

def lade(name="szene_hell.png"):
    """Erzeugte Draufsicht als Graubild laden: 200 Zeilen x 280 Spalten, uint8."""
    roh = urllib.request.urlopen(QUELLE + name).read()
    return cv2.imdecode(np.frombuffer(roh, np.uint8), cv2.IMREAD_GRAYSCALE)

def zeige(name, *kacheln):
    """Bilder mit Titel als eine PNG-Datei speichern, höchstens drei je Reihe:
    zeige("x.png", ("Titel", bild), ("Titel 2", bild2), ...)"""
    teile = []
    for titel, b in kacheln:
        b = np.asarray(b)
        if b.dtype != np.uint8:                               # z. B. float, bool, int32
            b = b.astype(np.float64)
            b = (255 * (b - b.min()) / max(b.max() - b.min(), 1e-9)).astype(np.uint8)
        if b.ndim == 2:
            b = cv2.cvtColor(b, cv2.COLOR_GRAY2BGR)
        if b.shape[1] <= 300:                                 # kleine Bilder vergrößern
            b = cv2.resize(b, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        kopf = np.full((26, b.shape[1], 3), 255, np.uint8)
        text = titel.translate(str.maketrans({"ä": "ae", "ö": "oe", "ü": "ue", "ß": "ss", "Ä": "Ae", "Ö": "Oe", "Ü": "Ue"}))
        cv2.putText(kopf, text, (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        teile.append(np.vstack([kopf, b]))
    reihen = []
    for i in range(0, len(teile), 3):
        reihe = teile[i:i + 3]
        h = max(t.shape[0] for t in reihe)
        reihe = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 8, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for t in reihe]
        reihen.append(np.hstack(reihe))
    w = max(r.shape[1] for r in reihen)
    reihen = [cv2.copyMakeBorder(r, 0, 8, 0, w - r.shape[1], cv2.BORDER_CONSTANT, value=(255, 255, 255)) for r in reihen]
    cv2.imwrite(name, np.vstack(reihen))
```
```python schwellwert.py
import cv2
from hilfe import lade, zeige

grau = lade("szene_hell.png")
T_fest, fest = cv2.threshold(grau, 110, 255, cv2.THRESH_BINARY)   # ausprobieren: 90, 130
T_otsu, otsu = cv2.threshold(grau, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
print("feste Schwelle:", T_fest, "  Otsu:", T_otsu)

zeige("schwellwert.png", ("Graubild", grau), (f"Schwelle {T_fest:.0f}", fest), (f"Otsu: T = {T_otsu:.0f}", otsu))
```
@opencv

**Ausprobieren:** Feste Schwelle 90 und 130 – was verschwindet zuerst, Reflex oder Linien? Erst schätzen, dann prüfen.

> [!WARNING]
> **Stolperfalle – zwei Rückgabewerte:** `cv2.threshold` liefert `(T, maske)`. Wer `maske = cv2.threshold(...)` schreibt, bekommt ein Tupel und erst in der nächsten Funktion einen rätselhaften Fehler.

************************************************************

    --{{0}}--
Das erste Verfahren für Stufe vier ist der Schwellwert: Alles heller als T wird weiß. Auch das ist eine Punktoperation. Wo setzen wir T? Das Histogramm zählt, wie oft jeder Grauwert vorkommt. Sie kennen es aus VL 04, dort für einen Eintrag des Scans über die Zeit, hier für alle Pixel eines Bildes. Links der Boden, rechts Linien, Papier und Reflex, dazwischen ein flacher Bereich aus Randpixeln, die halb Boden und halb Linie sehen, und dem Hof des Reflexes. Wohin würden Sie die Schwelle legen?

    --{{1}}--
Vermutlich ins Tal, und Otsu macht daraus ein Verfahren. Jede Schwelle teilt die Pixel in zwei Klassen. Die Gesamtstreuung ist fest und zerfällt in die Streuung innerhalb der Klassen und die zwischen ihnen. Eine gute Schwelle macht die Klassen in sich einheitlich, also die Streuung zwischen ihnen groß: Anteil mal Anteil mal Abstand der Mittelwerte zum Quadrat. Das Maximum liegt bei 109, nah an den von Hand gewählten 110, und das breite Plateau zeigt, dass dieses Bild gutmütig ist. Der erste Rückgabewert verrät die gewählte Schwelle.

### Wenn das Licht nachlässt

**Frage an Sie:** Die Schwelle bleibt bei 110. Abends sinkt das Licht auf 65 %. Was passiert mit der Maske?

    {{1}}
************************************************************

![Drei Bilder: die dunklere Draufsicht; ihre Maske mit Schwelle 110, in der die rechte Randlinie oben fehlt und unten in Bruchstücke zerfällt und die Haltelinie rechts ausfranst; die Maske mit der Otsu-Schwelle 71, in der alles wieder vollständig ist](images/schwelle_dunkel.png "Dieselbe Szene bei 65 % Licht: feste Schwelle 110 gegenüber Otsu (erzeugte Darstellung).")

+ rechte Randlinie: $0{,}65 \cdot 170 \approx 110$ → genau auf der Schwelle
+ übrig bleiben Bruchstücke – kurz und schmal wie Striche der Mittellinie
+ Otsu rechnet je Bild neu: $T = 71$ → Maske vollständig

************************************************************

    --{{0}}--
Sie haben die Schwelle am Vormittag auf hundertzehn gesetzt. Am Abend sinken alle Grauwerte auf fünfundsechzig Prozent. Was passiert?

    --{{1}}--
Die rechte Randlinie lag bei etwa hundertsiebzig, mal null Komma fünfundsechzig sind rund hundertzehn, genau die Schwelle. Mit dem Rauschen zerfällt die Linie in Bruchstücke, kurz und schmal wie Striche der Mittellinie. Diesen Gedanken treffen wir wieder. Otsu sucht die Schwelle in jedem Bild neu und findet einundsiebzig. Das ist die Querempfindlichkeit aus VL 04: Die Beleuchtung ist eine Störgröße. Otsu rechnet sie heraus, das ist Abhilfe eins. Eine feste Laborbeleuchtung hält die Bedingungen fest, Abhilfe zwei. Und eine Maske oder ein Bildausschnitt lässt gestörte Bereiche einfach weg, Abhilfe drei.

## Kanten: Sobel und Canny

```mermaid @mermaid
flowchart LR
  subgraph PX["in Pixeln"]
    direction LR
    A["1 Aufnahme"] --> E["2 Entzerren"]
    E --> V["3 Ansicht<br/>Draufsicht"]
    V --> S["4 Segmentieren"]
    S --> B["5 Bereinigen"]
    B --> Z["6 Zerlegen und<br/>auswählen"]
    Z --> M["7 Linienmodell"]
  end
  subgraph MM["in Metern"]
    L["8 Lage in<br/>der Spur"]
  end
  M --> L
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> S
  P -.-> Z
  P -.-> M
  style PX fill:#f4f4f4,stroke:#666,stroke-dasharray: 4 3
  style MM fill:#eef6e9,stroke:#4a7c2c,stroke-dasharray: 4 3
  style S fill:#ffa600,stroke:#b37400,color:#000
```

![Oben das Grauwertprofil der Zeile 120 von Spalte 150 bis 230: flach um 40, ein Plateau um 170 von Spalte 190 bis 196; darunter seine Ableitung mit einem positiven Ausschlag bei Spalte 189/190 und einem negativen bei 196/197](images/kanten_profil.svg "Eine Zeile quer durch die rechte Randlinie und ihre Ableitung (erzeugte Darstellung).")

$$
\frac{\partial I}{\partial s} \approx \frac{I(z, s+1) - I(z, s-1)}{2}
$$

+ Kante = starke Änderung der Helligkeit = großer Betrag der Ableitung
+ eine Linie hat **zwei** Kanten: dunkel → hell (+50) und hell → dunkel (−52)
+ zweites Verfahren für Stufe 4: nicht „wie hell?“, sondern „wie stark ändert es sich?“

    --{{0}}--
Das zweite Verfahren für Stufe vier fragt nicht, wie hell ein Pixel ist, sondern wie stark sich die Helligkeit ändert. Legen wir eine Zeile quer durch die rechte Randlinie: flacher Boden, dann ein Sprung auf hundertsiebzig, ein Plateau, ein Sprung zurück. Eine Änderung ist eine Ableitung. Im Bild gibt es keine unendlich kleinen Schritte, also nehmen wir die Differenz der beiden Nachbarn. Sie schlägt genau an den Rändern der Linie aus, einmal positiv, einmal negativ. Eine Linie liefert also zwei Kanten.

### Der Sobel-Kern

$$
I_\text{aus}(z, s) = \sum_{i=-1}^{1} \sum_{j=-1}^{1} I(z+i,\ s+j)\cdot K(i, j) \qquad \text{(Faltung}^{*}\text{)}
$$

$$
K_s = \begin{pmatrix}1\\2\\1\end{pmatrix} \cdot \begin{pmatrix}-1 & 0 & 1\end{pmatrix} = \begin{pmatrix}-1 & 0 & 1\\-2 & 0 & 2\\-1 & 0 & 1\end{pmatrix}
\qquad
G_s = I * K_s
\qquad
|\nabla I| = \sqrt{G_s^2 + G_z^2}
$$

+ Zeile $(-1\ 0\ 1)$: Differenz quer → Ableitung nach der Spalte
+ Spalte $(1\ 2\ 1)$: Mittelung über drei Zeilen → weniger Rauschen
+ $K_z$: dasselbe gedreht, liefert $G_z$; Betrag und Richtung $\operatorname{atan2}(G_z, G_s)$
+ erste **Nachbarschaftsoperation**: das Ergebnis hängt vom 3 × 3-Umfeld ab
+ Skala: `cv2.Sobel` liefert ≈ 8 × die Ableitung von oben – hier ≈ ±400 statt ±50
+ Canny vergleicht seine Schwellen 50/150 mit $|G_s| + |G_z|$ (L1-Norm, Standard)

```python -hilfe.py
import urllib.request
import numpy as np
import cv2

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/daten/"

def lade(name="szene_hell.png"):
    """Erzeugte Draufsicht als Graubild laden: 200 Zeilen x 280 Spalten, uint8."""
    roh = urllib.request.urlopen(QUELLE + name).read()
    return cv2.imdecode(np.frombuffer(roh, np.uint8), cv2.IMREAD_GRAYSCALE)

def zeige(name, *kacheln):
    """Bilder mit Titel als eine PNG-Datei speichern, höchstens drei je Reihe:
    zeige("x.png", ("Titel", bild), ("Titel 2", bild2), ...)"""
    teile = []
    for titel, b in kacheln:
        b = np.asarray(b)
        if b.dtype != np.uint8:                               # z. B. float, bool, int32
            b = b.astype(np.float64)
            b = (255 * (b - b.min()) / max(b.max() - b.min(), 1e-9)).astype(np.uint8)
        if b.ndim == 2:
            b = cv2.cvtColor(b, cv2.COLOR_GRAY2BGR)
        if b.shape[1] <= 300:                                 # kleine Bilder vergrößern
            b = cv2.resize(b, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        kopf = np.full((26, b.shape[1], 3), 255, np.uint8)
        text = titel.translate(str.maketrans({"ä": "ae", "ö": "oe", "ü": "ue", "ß": "ss", "Ä": "Ae", "Ö": "Oe", "Ü": "Ue"}))
        cv2.putText(kopf, text, (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        teile.append(np.vstack([kopf, b]))
    reihen = []
    for i in range(0, len(teile), 3):
        reihe = teile[i:i + 3]
        h = max(t.shape[0] for t in reihe)
        reihe = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 8, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for t in reihe]
        reihen.append(np.hstack(reihe))
    w = max(r.shape[1] for r in reihen)
    reihen = [cv2.copyMakeBorder(r, 0, 8, 0, w - r.shape[1], cv2.BORDER_CONSTANT, value=(255, 255, 255)) for r in reihen]
    cv2.imwrite(name, np.vstack(reihen))
```
```python sobel.py
import numpy as np
import cv2
from hilfe import lade, zeige

grau = lade()
gs = cv2.Sobel(grau, cv2.CV_64F, 1, 0, ksize=3)   # Ableitung nach der Spalte; CV_64F: negative Werte erlaubt
gz = cv2.Sobel(grau, cv2.CV_64F, 0, 1, ksize=3)   # Ableitung nach der Zeile; ausprobieren: ksize=5
betrag = np.hypot(gs, gz)
print("gs in Zeile 120, Spalten 186 bis 199:")
print(np.round(gs[120, 186:200]).astype(int))      # eine Linie, zwei Kanten

zeige("sobel.png", ("gs (grau = 0)", gs), ("gz (grau = 0)", gz), ("Betrag", betrag))
```
@opencv

**Ausprobieren:** Welches Vorzeichen hat `gs` an der linken Kante einer hellen Linie, welches an der rechten – und warum? Mit `ksize=5`: Wie ändern sich die Zahlen?

$^{*}$ streng genommen eine Korrelation: Bei der Faltung wird der Kern gespiegelt; bei Sobel kehrt das nur das Vorzeichen um.

    --{{0}}--
Eine Differenz von Nachbarn reagiert auch auf jedes Rauschkorn. Sobel nimmt deshalb die Differenz nicht nur in einer Zeile, sondern in drei Zeilen und mittelt sie, die mittlere doppelt gewichtet. Als drei mal drei Kern ist das das Produkt aus einer Glättung senkrecht und einer Differenz waagerecht. Angewendet wird der Kern als Faltung: Er wandert über das Bild, und jedes Ergebnis ist eine gewichtete Summe der Nachbarschaft. Für die andere Richtung drehen wir den Kern, und aus beiden Ableitungen wird ein Betrag. Das ist unsere erste Nachbarschaftsoperation: Das Ergebnis eines Pixels hängt von seinem Umfeld ab. Vorsicht beim Vergleich der Zahlen: Durch die Gewichte eins, zwei, eins und die fehlende Halbierung liefert cv2.Sobel etwa das Achtfache unserer Ableitung, hier also rund vierhundert. Daran messen sich auch die Schwellen von Canny. Achten Sie auf den Datentyp: Ableitungen sind auch negativ, uint8 würde sie abschneiden.

### Canny

![Drei Bilder: das Graubild; der Gradientenbetrag nach Sobel, an jeder Linie zwei helle Ränder, der Reflex nur als schwacher Schimmer; das Canny-Ergebnis mit dünnen, ein Pixel breiten Kantenlinien um jede Markierung, vom Reflex nur ein kurzer Bogen](images/kanten_canny.png "Gradientenbetrag und Canny an der Draufsicht (erzeugte Darstellung).")

1. glätten (Gauß) – Rauschen dämpfen; `cv2.Canny` macht das **nicht** selbst
2. Gradient mit Sobel – Betrag und Richtung
3. **Non-Maximum-Suppression:** quer zur Kante nur das Maximum behalten → 1 px breit

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 1.2; min-width: 320px;">

![Drei übereinander liegende Diagramme zu Zeile 120 der Draufsicht, Spalten 182 bis 203: oben ein vergrößerter Bildausschnitt mit einer hellen, etwa sieben Pixel breiten Linie, deren beide Ränder orange markiert sind; in der Mitte die Helligkeit als Balken, flach um 35, auf der Linie um 170; unten der Sobel-Betrag als Balken mit zwei Gipfeln, je vier Pixel breit, Werte 143, 403, 383, 120 und 140, 397, 395, 135; nur die Gipfelwerte 403 in Spalte 189 und 397 in Spalte 196 sind orange und bleiben, alle anderen sind grau und werden unterdrückt](images/nms_querschnitt.png "Non-Maximum-Suppression an Zeile 120 der Draufsicht, Gradientenbetrag √(G_s² + G_z²) (erzeugte Darstellung).")

</div>

<div style="flex: 1; min-width: 260px;">

+ Sobel-Betrag quer zur Kante: Kamm von ≈ 4 px Breite
+ jedes Pixel mit seinen zwei Nachbarn **in Gradientenrichtung** vergleichen (gerundet auf 0°, 45°, 90°, 135°) – kleiner als einer davon → 0
+ längs der Kante wird nichts unterdrückt, die Kante bleibt zusammenhängend
+ eine helle Linie hat **zwei** Kanten → zwei 1-px-Konturen im Abstand der Linienbreite, innen nichts

</div>

</section>

4. **Hysterese:** über 150 sicher Kante, 50–150 nur, wenn an einer sicheren Kante hängend

```python -hilfe.py
import urllib.request
import numpy as np
import cv2

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/daten/"

def lade(name="szene_hell.png"):
    """Erzeugte Draufsicht als Graubild laden: 200 Zeilen x 280 Spalten, uint8."""
    roh = urllib.request.urlopen(QUELLE + name).read()
    return cv2.imdecode(np.frombuffer(roh, np.uint8), cv2.IMREAD_GRAYSCALE)

def zeige(name, *kacheln):
    """Bilder mit Titel als eine PNG-Datei speichern, höchstens drei je Reihe:
    zeige("x.png", ("Titel", bild), ("Titel 2", bild2), ...)"""
    teile = []
    for titel, b in kacheln:
        b = np.asarray(b)
        if b.dtype != np.uint8:                               # z. B. float, bool, int32
            b = b.astype(np.float64)
            b = (255 * (b - b.min()) / max(b.max() - b.min(), 1e-9)).astype(np.uint8)
        if b.ndim == 2:
            b = cv2.cvtColor(b, cv2.COLOR_GRAY2BGR)
        if b.shape[1] <= 300:                                 # kleine Bilder vergrößern
            b = cv2.resize(b, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        kopf = np.full((26, b.shape[1], 3), 255, np.uint8)
        text = titel.translate(str.maketrans({"ä": "ae", "ö": "oe", "ü": "ue", "ß": "ss", "Ä": "Ae", "Ö": "Oe", "Ü": "Ue"}))
        cv2.putText(kopf, text, (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        teile.append(np.vstack([kopf, b]))
    reihen = []
    for i in range(0, len(teile), 3):
        reihe = teile[i:i + 3]
        h = max(t.shape[0] for t in reihe)
        reihe = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 8, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for t in reihe]
        reihen.append(np.hstack(reihe))
    w = max(r.shape[1] for r in reihen)
    reihen = [cv2.copyMakeBorder(r, 0, 8, 0, w - r.shape[1], cv2.BORDER_CONSTANT, value=(255, 255, 255)) for r in reihen]
    cv2.imwrite(name, np.vstack(reihen))
```
```python canny.py
import cv2
from hilfe import lade, zeige

grau = lade()
# echte Bilder vorher glätten, z. B. grau = cv2.GaussianBlur(grau, (5, 5), 1.0)
kacheln = []
for unten, oben in [(50, 150), (20, 60), (150, 400)]:
    kanten = cv2.Canny(grau, unten, oben)
    print(f"Schwellen {unten}/{oben}: {cv2.countNonZero(kanten)} Kantenpixel")
    kacheln.append((f"Canny {unten}/{oben}", kanten))
zeige("canny.png", *kacheln)
```
@opencv

**Ausprobieren:** Bei welchen Schwellen erscheint der Rand des Reflexes als Kante? Mit vorgeschaltetem Gauß: mehr oder weniger Kantenpixel?

    --{{0}}--
Der Gradientenbetrag zeigt breite, helle Säume um jede Markierung. Canny macht daraus saubere Kantenlinien in vier Schritten. Erst glätten, dann den Gradienten mit Sobel. Das Glätten gehört zum Verfahren, die OpenCV-Funktion erledigt es aber nicht selbst; bei echten Bildern gehört deshalb ein Gaußfilter davor. Unsere erzeugte Draufsicht ist bereits weich, deshalb fehlt er hier. Dann die Non-Maximum-Suppression. Der Querschnitt durch Zeile hundertzwanzig zeigt, warum sie nötig ist: Die Helligkeit steigt nicht in einem Schritt, sondern über zwei, drei Pixel, und der Sobel-Betrag bildet an jeder Kante einen Kamm von etwa vier Pixeln Breite. Jedes Pixel wird nun mit seinen beiden Nachbarn in Gradientenrichtung verglichen, also quer zur Kante. Ist es kleiner als einer von beiden, fällt es weg. Übrig bleibt der Gipfel, vierhundertdrei in Spalte hundertneunundachtzig und dreihundertsiebenundneunzig in Spalte hundertsechsundneunzig: die Stelle, an der die Helligkeit am steilsten ansteigt. Längs der Kante wird nichts unterdrückt, deshalb bleibt die Kante eine zusammenhängende Linie. Und achten Sie darauf: Aus einer hellen Linie werden zwei Kanten, eine an jedem Rand, dazwischen nichts. Canny liefert den Umriss eines Strichs, nicht seine Mitte. Zuletzt zwei Schwellen. Was über der oberen liegt, ist sicher eine Kante. Was zwischen beiden liegt, zählt nur, wenn es an einer sicheren Kante hängt. So bleiben schwache Stücke einer echten Linie erhalten, einzelne Rauschpunkte nicht. Und der Reflex? Sein Rand ist weich, die Ableitung klein, Canny findet fast nichts.

### Schwellwert oder Kanten?

<!-- data-type="none" -->
|                      | Schwellwert (Otsu)          | Kanten (Canny)                         |
| :------------------- | :-------------------------- | :------------------------------------- |
| eine Linie ist …     | eine Fläche                 | zwei Kantenlinien                      |
| fragt nach           | absoluter Helligkeit        | Helligkeitsunterschied                 |
| Licht ändert sich    | Otsu passt $T$ je Bild an   | Unterschiede schrumpfen mit, Schwellen fest |
| Streulicht, Schatten | eine Schwelle für alles     | lokal – wirkt nur an Rändern           |
| weicher Reflex       | helle Fläche                | kaum Kanten                            |
| harte Schattengrenze, Glanzrand | ganze Fläche fällt unter $T$ | falsche Kante an der Grenze |
| danach               | Komponenten direkt          | Kanten zur Fläche schließen (Closing)  |

    --{{0}}--
Beide Verfahren haben ihre Stärken. Der Schwellwert liefert Flächen, mit denen wir gleich weiterrechnen; er fragt aber nach absoluter Helligkeit. Kanten fragen nach Unterschieden, sie sind deshalb gegen Streulicht unempfindlicher und übersehen weiche Reflexe. Dafür zerfällt jede Linie in zwei Kanten, und die müssen wir wieder zu einer Fläche schließen. Welche Wahl besser ist, prüfen wir am Ende an Testfällen.

### Weitere Verfahren: Segmentieren

<!-- data-type="none" -->
| Verfahren – so funktioniert’s | Stärke | Schwäche | wann sinnvoll |
| :-------- | :----- | :------- | :------------ |
| **fester Schwellwert** – eine Schwelle für alle Pixel (`cv2.threshold`) | einfach, vorhersagbar | versagt bei Lichtwechsel | gleichbleibendes Licht |
| **adaptiver Schwellwert** – vergleicht jedes Pixel mit dem Mittel seines Fensters (`cv2.adaptiveThreshold`) | robust gegen Lichtgefälle und weiche Schatten | Fenster und $C$ wählen; im Inneren breiter heller Flächen ist das Umfeld selbst hell → Inneres fällt weg | Schatten, Streulicht |
| **Farbe (HSV)** – Bereiche in H, S, V auswählen (`cv2.cvtColor`, `cv2.inRange`) | Weiß = S klein und V groß: trennt Weiß von hellen bunten Flächen | V hängt vom Licht ab; S unzuverlässig bei sehr dunklen, überbelichteten Pixeln und bei Farbstich | farbige Markierungen, Ampeln (Block 3) |
| **lernbasiert** – ein Netz ordnet jedes Pixel einer Klasse zu | lernt auch schwierige Fälle | braucht gelabelte Bilder und Rechenzeit, schwer nachzuprüfen | wenn Regeln nicht reichen (VL 08) |

<details>
<summary>Zum Nachlesen: HSV in OpenCV</summary>

![Farbtonskala H von 0 bis 179 wie in OpenCV, Rot an beiden Enden markiert: 0 bis 10 und 170 bis 179, dazwischen Gelb bei 30, Grün bei 60, Blau bei 120](images/hsv_farbton.png "Der Farbton H in OpenCV: Grad durch zwei, Rot liegt an beiden Enden (erzeugte Darstellung).")

```python
hsv = cv2.cvtColor(bild, cv2.COLOR_BGR2HSV)      # H 0–179 (Grad / 2), S und V 0–255
rot = cv2.inRange(hsv, (0, 100, 100), (10, 255, 255)) | cv2.inRange(hsv, (170, 100, 100), (179, 255, 255))
```

</details>

**Frage an Sie:** Links fällt Gegenlicht auf den glänzenden Boden, rechts liegt Schatten. Welche Segmentierung wählen Sie?

    {{1}}
************************************************************

![Drei Bilder: Draufsicht mit hellem Streulicht links und Schatten rechts; die globale Otsu-Maske mit Schwelle 95, in der im linken Drittel fast der ganze Boden weiß ist; die adaptive Maske, in der alle Linien sauber erscheinen und vom Reflex nur ein Ring bleibt](images/schwelle_adaptiv.png "Streulicht links, Schatten rechts: eine Schwelle für das ganze Bild gegenüber einer Schwelle je Umgebung (erzeugte Darstellung).")

```python -hilfe.py
import urllib.request
import numpy as np
import cv2

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/daten/"

def lade(name="szene_hell.png"):
    """Erzeugte Draufsicht als Graubild laden: 200 Zeilen x 280 Spalten, uint8."""
    roh = urllib.request.urlopen(QUELLE + name).read()
    return cv2.imdecode(np.frombuffer(roh, np.uint8), cv2.IMREAD_GRAYSCALE)

def zeige(name, *kacheln):
    """Bilder mit Titel als eine PNG-Datei speichern, höchstens drei je Reihe:
    zeige("x.png", ("Titel", bild), ("Titel 2", bild2), ...)"""
    teile = []
    for titel, b in kacheln:
        b = np.asarray(b)
        if b.dtype != np.uint8:                               # z. B. float, bool, int32
            b = b.astype(np.float64)
            b = (255 * (b - b.min()) / max(b.max() - b.min(), 1e-9)).astype(np.uint8)
        if b.ndim == 2:
            b = cv2.cvtColor(b, cv2.COLOR_GRAY2BGR)
        if b.shape[1] <= 300:                                 # kleine Bilder vergrößern
            b = cv2.resize(b, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        kopf = np.full((26, b.shape[1], 3), 255, np.uint8)
        text = titel.translate(str.maketrans({"ä": "ae", "ö": "oe", "ü": "ue", "ß": "ss", "Ä": "Ae", "Ö": "Oe", "Ü": "Ue"}))
        cv2.putText(kopf, text, (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        teile.append(np.vstack([kopf, b]))
    reihen = []
    for i in range(0, len(teile), 3):
        reihe = teile[i:i + 3]
        h = max(t.shape[0] for t in reihe)
        reihe = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 8, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for t in reihe]
        reihen.append(np.hstack(reihe))
    w = max(r.shape[1] for r in reihen)
    reihen = [cv2.copyMakeBorder(r, 0, 8, 0, w - r.shape[1], cv2.BORDER_CONSTANT, value=(255, 255, 255)) for r in reihen]
    cv2.imwrite(name, np.vstack(reihen))
```
```python adaptiv.py
import cv2
from hilfe import lade, zeige

grau = lade("szene_streulicht.png")
T, otsu = cv2.threshold(grau, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
adaptiv = cv2.adaptiveThreshold(grau, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY,
                                25, -15)   # Fenster 25 × 25, Pixel muss mehr als 15 über dem Fenstermittel liegen
print("Otsu-Schwelle:", T)                 # ausprobieren: Fenster 5 statt 25, C = 0 statt -15

zeige("adaptiv.png", ("Graubild", grau), (f"Otsu: T = {T:.0f}", otsu), ("adaptiv 25 / -15", adaptiv))
```
@opencv

**Ausprobieren:** Fenster 5 statt 25 – was bleibt von breiten Flächen übrig? C = 0 statt −15 – was passiert auf dem gleichmäßigen Boden?

+ lokal entscheiden: adaptiver Schwellwert oder Kanten – Otsu macht im linken Drittel fast den ganzen Boden weiß

************************************************************

    --{{0}}--
Neben den beiden Verfahren im Detail gibt es weitere, die Sie kennen sollten, um selbst zu wählen. Eine feste Schwelle ist einfach, aber lichtempfindlich. Der adaptive Schwellwert vergleicht jedes Pixel mit seiner Umgebung. Farbe im HSV-Raum brauchen wir für Ampeln; bei weißen Linien hilft sie nur über Sättigung und Helligkeit. Und lernbasierte Verfahren kommen in VL 08. Jetzt eine Situation: links Gegenlicht auf glänzendem Boden, rechts Schatten. Welche Segmentierung nehmen Sie?

    --{{1}}--
Eine globale Schwelle kann das nicht, denn der Boden links ist heller als die Linie rechts; Otsu macht im linken Drittel fast den ganzen Boden weiß. Helfen kann alles, was lokal entscheidet: der adaptive Schwellwert mit einem Fenster, das breiter ist als eine Linie, oder Kanten.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

`T, maske = cv2.threshold(grau, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)`. Was steht in `T`?

[( )] immer 0, die übergebene Schwelle
[(X)] die Schwelle, die Otsu aus dem Histogramm gewählt hat
[( )] die Anzahl der weißen Pixel
***
Mit `THRESH_OTSU` wird die übergebene Schwelle ignoriert. `T` verrät, welche Schwelle tatsächlich verwendet wurde – nützlich für das Log.
***

Warum liefert eine Kantensuche zwei Linien, wo im Bild nur eine weiße Fahrbahnlinie ist?

[( )] Canny verdoppelt jede Kante zur Sicherheit.
[(X)] Die Helligkeit ändert sich an beiden Rändern der Linie – einmal hell werdend, einmal dunkel werdend.
[( )] Sobel rechnet in zwei Richtungen.
***
Die Ableitung schlägt an jedem Rand aus, mit entgegengesetztem Vorzeichen. Im Inneren der Linie ist sie null.
***

Woraus besteht der Sobel-Kern $K_s$?

[(X)] aus einer Differenz quer zur Kante und einer Glättung entlang der Kante
[( )] aus zwei Glättungen
[( )] aus einem Mittelwert über alle neun Pixel
***
Zeile $(-1\ 0\ 1)$ bildet die Differenz, Spalte $(1\ 2\ 1)$ mittelt über drei Zeilen und dämpft so das Rauschen.
***

Ordnen Sie jedem Bildinhalt seine Lage im HSV-Raum zu.

<!-- data-randomize -->
- [[S klein, V groß] [V klein] [H bei 0–10 oder 170–179, S und V groß]]
- [       (X)            ( )                ( )                  ]  weiße Linie
- [       ( )            (X)                ( )                  ]  schwarzer Boden
- [       ( )            ( )                (X)                  ]  rote Ampel
***
Weiß und Schwarz haben keinen Farbton, sie unterscheiden sich nur in V. Rot braucht zwei H-Bereiche, weil es an beiden Enden des Farbkreises liegt.
***

</details>

## Morphologie

```mermaid @mermaid
flowchart LR
  subgraph PX["in Pixeln"]
    direction LR
    A["1 Aufnahme"] --> E["2 Entzerren"]
    E --> V["3 Ansicht<br/>Draufsicht"]
    V --> S["4 Segmentieren"]
    S --> B["5 Bereinigen"]
    B --> Z["6 Zerlegen und<br/>auswählen"]
    Z --> M["7 Linienmodell"]
  end
  subgraph MM["in Metern"]
    L["8 Lage in<br/>der Spur"]
  end
  M --> L
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> S
  P -.-> Z
  P -.-> M
  style PX fill:#f4f4f4,stroke:#666,stroke-dasharray: 4 3
  style MM fill:#eef6e9,stroke:#4a7c2c,stroke-dasharray: 4 3
  style B fill:#ffa600,stroke:#b37400,color:#000
```

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 5:** eine saubere Maske

+ Eingang: Maske mit Staub und Lücken → Ausgang: etwa eine Fläche je Markierung
+ gut, wenn: feiner Staub weg, Linien in Form und Breite erhalten – größere Reste entfernt Stufe 6 über die Fläche

</div>

+ Maske nach dem Schwellwert: **30** zusammenhängende Flächen – erwartet etwa **9**
+ **Nachbarschaftsoperation:** jedes Pixel mit seinem Umfeld

$$
\text{Erosion: } \min_{(i,j) \in \text{Kern}} m(z+i,\ s+j) \qquad
\text{Dilatation: } \max_{(i,j) \in \text{Kern}} m(z+i,\ s+j)
$$

![Drei Pixelraster 13 mal 13: die Maske mit einer drei Pixel breiten Linie mit einer Lücke, einem einzelnen Störpixel und einem kleinen Quadrat; nach der Erosion bleiben nur dünne Reste der Linie und ein Pixel des Quadrats, das Störpixel ist weg; nach der Dilatation sind alle Formen um ein Pixel gewachsen, die Lücke ist zu](images/morph_raster_1.png "Erosion und Dilatation mit einem 3 × 3-Kern: Minimum und Maximum über das Fenster (erzeugte Darstellung).")

    --{{0}}--
Die Maske hat dreißig Flächen statt neun, der Rest ist Staub. Stufe fünf räumt auf, wieder mit einer Nachbarschaftsoperation wie beim Sobel-Kern: Ein Fenster wandert über das Bild, nur nehmen wir jetzt keine gewichtete Summe. Die Erosion nimmt das Minimum: Ist ein Nachbar schwarz, wird das Pixel schwarz, jede Form verliert eine Randschicht. Die Dilatation nimmt das Maximum, jede Form wächst. Was bleibt nach einer Erosion mit drei mal drei von einem Staubkorn aus zwei mal zwei Pixeln, und was von einer sieben Pixel breiten Linie?

### Opening und Closing

![Zwei Reihen mit je drei Pixelrastern. Oben Opening: Maske, nach der Erosion bleiben nur die Mittelspalte der Linie und der Mittelpunkt des Quadrats, das Störpixel ist entfernt; nach der Dilatation haben Linie und Quadrat wieder ihre Form, die Lücke ist offen. Unten Closing: nach der Dilatation sind alle Formen gewachsen, die Lücke ist gefüllt, das Störpixel ist ein 3 mal 3-Quadrat; nach der Erosion haben die Formen wieder ihre Größe, die Lücke bleibt zu, das Störpixel ist wieder ein Pixel. Entfernte Pixel hellrot, hinzugekommene orange markiert](images/morph_raster_2.png "Opening und Closing Schritt für Schritt, Kern 3 × 3, beide von derselben Maske aus; hellrot: im Schritt entfernt, orange: hinzugekommen (erzeugte Darstellung).")

```python -hilfe.py
import urllib.request
import numpy as np
import cv2

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/daten/"

def lade(name="szene_hell.png"):
    """Erzeugte Draufsicht als Graubild laden: 200 Zeilen x 280 Spalten, uint8."""
    roh = urllib.request.urlopen(QUELLE + name).read()
    return cv2.imdecode(np.frombuffer(roh, np.uint8), cv2.IMREAD_GRAYSCALE)

def zeige(name, *kacheln):
    """Bilder mit Titel als eine PNG-Datei speichern, höchstens drei je Reihe:
    zeige("x.png", ("Titel", bild), ("Titel 2", bild2), ...)"""
    teile = []
    for titel, b in kacheln:
        b = np.asarray(b)
        if b.dtype != np.uint8:                               # z. B. float, bool, int32
            b = b.astype(np.float64)
            b = (255 * (b - b.min()) / max(b.max() - b.min(), 1e-9)).astype(np.uint8)
        if b.ndim == 2:
            b = cv2.cvtColor(b, cv2.COLOR_GRAY2BGR)
        if b.shape[1] <= 300:                                 # kleine Bilder vergrößern
            b = cv2.resize(b, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        kopf = np.full((26, b.shape[1], 3), 255, np.uint8)
        text = titel.translate(str.maketrans({"ä": "ae", "ö": "oe", "ü": "ue", "ß": "ss", "Ä": "Ae", "Ö": "Oe", "Ü": "Ue"}))
        cv2.putText(kopf, text, (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        teile.append(np.vstack([kopf, b]))
    reihen = []
    for i in range(0, len(teile), 3):
        reihe = teile[i:i + 3]
        h = max(t.shape[0] for t in reihe)
        reihe = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 8, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for t in reihe]
        reihen.append(np.hstack(reihe))
    w = max(r.shape[1] for r in reihen)
    reihen = [cv2.copyMakeBorder(r, 0, 8, 0, w - r.shape[1], cv2.BORDER_CONSTANT, value=(255, 255, 255)) for r in reihen]
    cv2.imwrite(name, np.vstack(reihen))
```
```python morphologie.py
import numpy as np
import cv2
from hilfe import lade, zeige

grau = lade()
_, maske = cv2.threshold(grau, 110, 255, cv2.THRESH_BINARY)

k = 3                                         # ausprobieren: 5, 7, 9
kern = np.ones((k, k), np.uint8)
offen = cv2.morphologyEx(maske, cv2.MORPH_OPEN, kern)    # erst erodieren, dann dilatieren
zu    = cv2.morphologyEx(maske, cv2.MORPH_CLOSE, kern)   # erst dilatieren, dann erodieren
beide = cv2.morphologyEx(offen, cv2.MORPH_CLOSE, kern)   # Opening, danach Closing

for name, m in [("Maske", maske), ("Opening", offen), ("Closing", zu), ("beide", beide)]:
    print(f"{name:8s} {cv2.connectedComponents(m)[0] - 1:3d} Flächen")
zeige("morphologie.png", ("Maske", maske), (f"Opening {k}x{k}", offen), (f"Closing {k}x{k}", zu), ("Opening, dann Closing", beide))
```
@opencv

**Ausprobieren:** Ab welchem k verschwinden Fahrbahnlinien? Erst schätzen, dann k = 5, 7, 9 einsetzen. Bei k = 7 – genau die Linienbreite – steigt die Zahl der Flächen: Warum?

+ Opening entfernt helle Flecken, in die der Kern nicht passt
+ Closing schließt dunkle Lücken, schmaler als der Kern – auch die Lücke zwischen zwei Kanten
+ Closing entfernt nichts – Störpixel bleiben; für beides: erst Opening, dann Closing

<details>
<summary>Zum Nachlesen: Opening und Closing Schritt für Schritt</summary>

Die Tabellen lesen die Grafik oben Zeile für Zeile, Kern 3 × 3: Linie 3 px breit mit 1 px Lücke, ein Störpixel, ein Quadrat 3 × 3.

**Opening = erst Erosion, dann Dilatation**

<!-- data-type="none" -->
| Schritt | Linie | Lücke | Störpixel | Quadrat |
| :-- | :-- | :-- | :-- | :-- |
| Maske | 3 px breit | 1 px | 1 Pixel | 3 × 3 |
| ① Erosion (Minimum) | nur die Mittelspalte, je 2 Pixel | 3 px | **weg** | nur der Mittelpunkt |
| ② Dilatation (Maximum) | wieder 3 px breit | wieder 1 px – **bleibt offen** | bleibt weg | wieder 3 × 3 |

+ Erosion löscht alles, worin der Kern keinen Platz hat; Dilatation baut nur auf, was übrig ist

**Closing = erst Dilatation, dann Erosion**

<!-- data-type="none" -->
| Schritt | Linie | Lücke | Störpixel | Quadrat |
| :-- | :-- | :-- | :-- | :-- |
| Maske | 3 px breit | 1 px | 1 Pixel | 3 × 3 |
| ① Dilatation | 5 px breit | **zu** | 3 × 3 | 5 × 5 |
| ② Erosion | wieder 3 px breit | **bleibt zu** – liegt jetzt im Inneren | wieder 1 Pixel | wieder 3 × 3 |

+ Dilatation füllt schmale Lücken; Erosion trägt nur den äußeren Rand wieder ab

**Reihenfolge: erst Opening, dann Closing**

+ übliche Kette zum Bereinigen einer Maske: erst Staub weg, dann Lücken zu
+ umgekehrt kann das Closing nahe Störpixel zu einem Fleck verbinden, den das Opening nicht mehr entfernt:

![Vier Pixelraster: Maske mit vier einzelnen Störpixeln im Abstand von 2 Pixeln; Opening und dann Closing entfernt alle; erst Closing verbindet sie zu einem 3 mal 3-Fleck; das anschließende Opening lässt diesen Fleck stehen](images/morph_reihenfolge.png "Reihenfolge mit Kern 3 × 3: Opening → Closing entfernt den Staub, Closing → Opening macht daraus einen Fleck (erzeugte Darstellung).")

+ Closing zuerst nur, wenn Lücken wichtiger sind als Staub, etwa Kanten zu Flächen schließen
+ in der Fahrbahnszene: Opening → Closing 3 × 3: 9 Flächen; die Reihenfolge ändert hier nur 3 Pixel

</details>

    --{{0}}--
Das Staubkorn ist weg, die Linie nur schmaler. Dilatieren wir danach mit demselben Kern, bekommen die Formen ihre Größe zurück, Verschwundenes bleibt weg. Das ist das Opening. Umgekehrt heißt es Closing: Es schließt schmale Lücken, etwa eine abgeriebene Stelle oder den Raum zwischen den beiden Kanten einer Linie. Beide Reihen gehen von derselben Maske aus. Oben das Opening: Die Erosion entfernt das Störpixel ganz, die Dilatation baut nur auf, was übrig ist, deshalb bleibt es weg und die Lücke offen. Unten das Closing: Die Dilatation füllt die Lücke und macht aus dem Störpixel ein Quadrat, die Erosion trägt nur den Rand wieder ab. Die Lücke liegt jetzt innen und bleibt zu, das Störpixel wird wieder ein einzelnes Pixel. Ein Closing fügt nur hinzu, es entfernt nie etwas. Wer Staub und Lücken loswerden will, schaltet beides hintereinander: erst Opening, dann Closing.

### Die Kerngröße wählen

+ Opening: Störung < Kern ≪ Linienbreite (7 px; schräge Linien schmaler für den Kern) → hier 3 × 3
+ Closing: Kern < Lücke, die erhalten bleiben soll – Strichlücke 40 px
+ Closing für Kanten: Kantenlücke der Linie (6 px) < Kern ≤ Lücke Haltelinie–Randlinie (6 px) → unmöglich
+ die geschlossene Fläche ist 8–9 px breit statt 7 – Breitenregel daran anpassen

**Frage an Sie:** Jemand flickt Lücken mit einem Closing, dessen Kern 45 Pixel hoch ist. Was passiert mit der Mittellinie?

    {{1}}
************************************************************

![Vier Masken: nach dem Schwellwert mit Staub; nach Opening 3 mal 3 sauber; nach Opening 9 mal 9 sind alle Fahrbahnlinien verschwunden, nur Haltelinie, Papier und Reflex bleiben; nach Closing mit einem 45 Pixel hohen Kern ist die gestrichelte Mittellinie eine durchgehende Linie](images/morph_maske.png "Die Kerngröße entscheidet: zu kleiner, passender und zu großer Kern (erzeugte Darstellung).")

> [!WARNING]
> **Stolperfalle – zu großer Kern:** Ein Closing, dessen Kern größer ist als die Strichlücke, verbindet die Striche der Mittellinie zu einer langen Linie – Ihr Programm hält sie dann für eine Randlinie. Ein Opening, dessen Kern breiter ist als die Linie, löscht die Linie.

************************************************************

    --{{0}}--
Der Opening-Kern muss größer sein als jede Störung und darf nicht breiter sein als die Linie: hier sieben Pixel Linie, Staubkörner von ein bis zwei Pixeln. Das Klümpchen aus fünf mal fünf Pixeln übersteht das Opening; es fällt später über seine Fläche heraus. Und in die andere Richtung: Jemand flickt Lücken mit einem Closing, dessen Kern fünfundvierzig Pixel hoch ist. Was wird aus der gestrichelten Mittellinie?

    --{{1}}--
Die Strichlücken sind vierzig Pixel lang, der Kern ist länger. Im Closing-Bild ist die Mittellinie durchgehend und sieht aus wie eine Randlinie. Umgekehrt löscht ein Opening mit neun mal neun alle Fahrbahnlinien, übrig bleiben ausgerechnet Haltelinie, Papier und Reflex. Die Kerngröße folgt aus den Maßen der Fahrbahn, im Schrägbild sogar je Zeile verschieden. Wer Kanten zu Flächen schließen will, braucht einen Kern größer als der Abstand der beiden Kanten, etwa sechs Pixel, aber kleiner als jeder Abstand, der erhalten bleiben soll. Die Haltelinie endet aber schon sechs Pixel vor der Randlinie. Beides geht hier nicht zugleich.

### Weitere Verfahren: Bereinigen

<!-- data-type="none" -->
| Verfahren – so funktioniert’s | Stärke | Schwäche | wann sinnvoll |
| :-------- | :----- | :------- | :------------ |
| **Medianfilter vorab** – jedes Pixel wird zum Median seines Fensters (`cv2.medianBlur`) | entfernt einzelne Ausreißerpixel, Kanten bleiben scharf | rechenaufwendiger; dünne Linien leiden bei großem Kern | verrauschte Bilder vor dem Schwellwert |
| **Gaußfilter vorab** – gewichteter Mittelwert, Mitte zählt mehr (`cv2.GaussianBlur`) | dämpft Rauschen, Standard vor Kantensuche | verwischt Kanten | vor Sobel oder Canny |
| **Flächenfilter auf Komponenten** – nach dem Zerlegen alle Komponenten unter einer Mindestfläche verwerfen (`stats[:, cv2.CC_STAT_AREA]`) | entfernt Störungen jeder Form, Linien bleiben unberührt | erst nach dem Zerlegen; kleine echte Stücke gehen mit | Staub, der größer ist als jeder sinnvolle Kern |

    --{{0}}--
Morphologie ist nicht der einzige Weg. Man kann schon vor dem Segmentieren glätten, mit einem Median gegen einzelne Ausreißerpixel oder mit einem Gauß vor der Kantensuche. Oder man lässt den Staub stehen und wirft ihn nach dem Zerlegen über seine Fläche hinaus. Die Filter selbst finden Sie im Selbststudium.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Nach dem Opening sind alle Fahrbahnlinien aus der Maske verschwunden, die Haltelinie ist noch da. Was ist die wahrscheinlichste Ursache?

[( )] Der Schwellwert ist zu niedrig.
[(X)] Der Kern ist breiter als die Fahrbahnlinien, aber schmaler als die Haltelinie.
[( )] Es wurde Closing statt Opening verwendet.
***
Ein Opening behält nur Bereiche, in die der Kern ganz hineinpasst. 7-px-Linien überstehen einen 9 × 9-Kern nicht, die 10 px breite Haltelinie schon.
***

In welcher Reihenfolge arbeitet ein Opening?

[(X)] erst Erosion, dann Dilatation
[( )] erst Dilatation, dann Erosion
***
Die Erosion entfernt kleine helle Flecken, die Dilatation gibt den übrigen Formen ihre Größe zurück.
***

</details>

## Zusammenhangskomponenten und Form

```mermaid @mermaid
flowchart LR
  subgraph PX["in Pixeln"]
    direction LR
    A["1 Aufnahme"] --> E["2 Entzerren"]
    E --> V["3 Ansicht<br/>Draufsicht"]
    V --> S["4 Segmentieren"]
    S --> B["5 Bereinigen"]
    B --> Z["6 Zerlegen und<br/>auswählen"]
    Z --> M["7 Linienmodell"]
  end
  subgraph MM["in Metern"]
    L["8 Lage in<br/>der Spur"]
  end
  M --> L
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> S
  P -.-> Z
  P -.-> M
  style PX fill:#f4f4f4,stroke:#666,stroke-dasharray: 4 3
  style MM fill:#eef6e9,stroke:#4a7c2c,stroke-dasharray: 4 3
  style Z fill:#ffa600,stroke:#b37400,color:#000
```

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 6:** Welche Fläche ist welche Markierung?

+ Eingang: bereinigte Maske → Ausgang: Komponenten mit Klasse, darunter die Striche der Mittellinie
+ gut, wenn: kein Fleck und kein Randstück als Strich durchgeht

</div>

**Zusammenhangskomponente:** alle weißen Pixel, die über weiße Nachbarn miteinander verbunden sind

+ **globale Operation:** ob zwei Pixel zusammengehören, kann vom ganzen Bild abhängen

![Zwei Pixelraster mit derselben treppenförmigen, schrägen Linie aus zehn Pixeln: bei 4er-Nachbarschaft fünf Komponenten, bei 8er-Nachbarschaft eine; daneben je eine Schablone der Nachbarn](images/nachbarschaft.png "Dieselben Pixel, zwei Nachbarschaften (erzeugte Darstellung).")

+ 4er-Nachbarschaft: nur über Kanten verbunden
+ 8er-Nachbarschaft: auch über Ecken – OpenCV-Standard

    --{{0}}--
Stufe sechs macht aus Pixeln Dinge. Zwei Pixel gehören zusammen, wenn man über weiße Nachbarn vom einen zum anderen wandern kann. Das ist die dritte Operationsart: eine globale Operation, denn die Kette kann quer durchs Bild laufen. Wer ist Nachbar? Mit vier Nachbarn zerfällt die schräge Treppe in fünf Stücke, mit acht bleibt sie eine Linie. Wir nehmen acht, wie OpenCV.

### Label-Bild und `stats`

<div style="max-width: 560px;">

![Label-Bild der bereinigten Maske: neun Flächen in verschiedenen Farben mit ihren Nummern 1 bis 9 und gestrichelten Rahmen, der Hintergrund schwarz](images/label_bild.png "Label-Bild nach dem Opening: neun Komponenten (erzeugte Darstellung).")

</div>

```python -hilfe.py
import urllib.request
import numpy as np
import cv2

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/daten/"

def lade(name="szene_hell.png"):
    """Erzeugte Draufsicht als Graubild laden: 200 Zeilen x 280 Spalten, uint8."""
    roh = urllib.request.urlopen(QUELLE + name).read()
    return cv2.imdecode(np.frombuffer(roh, np.uint8), cv2.IMREAD_GRAYSCALE)

def zeige(name, *kacheln):
    """Bilder mit Titel als eine PNG-Datei speichern, höchstens drei je Reihe:
    zeige("x.png", ("Titel", bild), ("Titel 2", bild2), ...)"""
    teile = []
    for titel, b in kacheln:
        b = np.asarray(b)
        if b.dtype != np.uint8:                               # z. B. float, bool, int32
            b = b.astype(np.float64)
            b = (255 * (b - b.min()) / max(b.max() - b.min(), 1e-9)).astype(np.uint8)
        if b.ndim == 2:
            b = cv2.cvtColor(b, cv2.COLOR_GRAY2BGR)
        if b.shape[1] <= 300:                                 # kleine Bilder vergrößern
            b = cv2.resize(b, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        kopf = np.full((26, b.shape[1], 3), 255, np.uint8)
        text = titel.translate(str.maketrans({"ä": "ae", "ö": "oe", "ü": "ue", "ß": "ss", "Ä": "Ae", "Ö": "Oe", "Ü": "Ue"}))
        cv2.putText(kopf, text, (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        teile.append(np.vstack([kopf, b]))
    reihen = []
    for i in range(0, len(teile), 3):
        reihe = teile[i:i + 3]
        h = max(t.shape[0] for t in reihe)
        reihe = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 8, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for t in reihe]
        reihen.append(np.hstack(reihe))
    w = max(r.shape[1] for r in reihen)
    reihen = [cv2.copyMakeBorder(r, 0, 8, 0, w - r.shape[1], cv2.BORDER_CONSTANT, value=(255, 255, 255)) for r in reihen]
    cv2.imwrite(name, np.vstack(reihen))
```
```python komponenten.py
import numpy as np
import cv2
from hilfe import lade, zeige

grau = lade()
_, maske = cv2.threshold(grau, 110, 255, cv2.THRESH_BINARY)
offen = cv2.morphologyEx(maske, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

n, labels, stats, centroids = cv2.connectedComponentsWithStats(offen, connectivity=8)   # ausprobieren: 4
print("Label    x    y    w    h  Fläche  Schwerpunkt (x, y)")
for i in range(1, n):                         # Label 0 ist der Hintergrund
    x, y, w, h, flaeche = stats[i]
    cx, cy = centroids[i]
    print(f"{i:5d} {x:4d} {y:4d} {w:4d} {h:4d} {flaeche:7d}  ({cx:.0f}, {cy:.0f})")

print("Label bei (Zeile 150, Spalte 140):", labels[150, 140])   # das Papier

farbig = cv2.applyColorMap((labels * (255 // (n - 1))).astype(np.uint8), cv2.COLORMAP_JET)
farbig[labels == 0] = 0                       # Hintergrund schwarz
farbig = cv2.resize(farbig, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
for i in range(1, n):                         # Label-Nummer an den Schwerpunkt schreiben
    cx, cy = centroids[i]
    cv2.putText(farbig, str(i), (int(2 * cx) - 6, int(2 * cy) + 6), cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (255, 255, 255), 2, cv2.LINE_AA)
zeige("labels.png", ("Labels", farbig))
```
@opencv

**Ausprobieren:** Zerlegen Sie `maske` statt `offen`. Erst schätzen: Wie viele Flächen?

<!-- data-type="none" -->
| Rückgabe | Form (Szene) | Inhalt |
| :------- | :----------- | :----- |
| `n` | Zahl (10) | Anzahl Labels **mit** Hintergrund → Komponenten 1 … n − 1 |
| `labels` | wie die Maske, 200 × 280, `int32` | je Pixel die Nummer seiner Komponente, 0 = Hintergrund |
| `stats` | n × 5, `int32` | je Label eine Zeile: `x, y, w, h, Fläche` |
| `centroids` | n × 2, `float64` | Schwerpunkt `(x, y)` je Label, mit Nachkommastellen |

+ `stats`-Spalten: `x, y` linke obere Ecke des Rahmens, `w, h` Breite und Höhe, Fläche = Anzahl Pixel – lesbar auch als `stats[i, cv2.CC_STAT_AREA]`
+ Rahmen achsparallel → sagt nichts über die Richtung; Fläche ≤ w · h
+ `x` = Spalte, `y` = Zeile – NumPy indiziert umgekehrt: `labels[y, x]`

    --{{0}}--
OpenCV zerlegt die Maske mit einem Aufruf: Anzahl, Label-Bild, die Tabelle stats und die Schwerpunkte. Label null ist der Hintergrund; wer die Schleife bei null beginnt, hält den Boden für eine riesige Linie. Die Tabelle stats hat eine Zeile je Label: linke obere Ecke des Rahmens, seine Breite und Höhe und die Fläche, also die Zahl der Pixel. Der Rahmen steht immer achsparallel; über die Richtung einer schrägen Linie sagt er nichts, dafür brauchen wir gleich die Hauptachse. Rahmenecke und Schwerpunkt kommen als x und y, also erst Spalte, dann Zeile – genau andersherum als beim Zugriff auf das NumPy-Array. Für eine einzelne Komponente bauen wir wieder eine Maske: labels gleich i.

### Formmerkmale

<!-- data-type="none" -->
| Merkmal | Frage | Herkunft |
| :------ | :---- | :------- |
| Fläche  | groß genug? | `stats[i, cv2.CC_STAT_AREA]` |
| Länge   | wie lang?   | Streuung entlang der Hauptachse |
| Breite  | wie dick?   | Streuung quer dazu |
| Winkel  | längs oder quer zur Fahrtrichtung? | Richtung der Hauptachse |

**Erster Versuch:** Länge = Diagonale aus den Spannweiten

```python
zeilen, spalten = np.nonzero(labels == i)
laenge = np.hypot(np.ptp(zeilen), np.ptp(spalten))   # Strich (Label 7): 40 px · Papier (Label 8): 40 px
```

    --{{0}}--
Hier liegt der Kern der Leitfrage. Alle Komponenten sind gleich weiß, also unterscheiden wir sie an der Form: Wie groß, wie lang, wie dick, längs oder quer? Für die Länge liegt die Diagonale aus den Spannweiten nahe. Dann stutzen wir: Strich und Papier kommen beide auf vierzig Pixel.

### Orientierung einer Komponente

    {{0-1}}
************************************************************

![Links der Strich aus der Szene (Label 7) mit Fläche 279, Rahmen 11 mal 40 und Diagonale 40; rechts das Papier aus der Szene (Label 8) mit Fläche 517, Rahmen 31 mal 27 und Diagonale 40; Rahmen und Diagonale eingezeichnet](images/orientierung_1.png "Schritt 1: Rahmen und Diagonale sehen nur die äußersten Pixel (erzeugte Darstellung).")

**1 · Rahmen und Diagonale versagen**

+ Diagonale: Strich (Label 7) 40 px, Papier (Label 8) 40 px – gleich
+ der Rahmen sieht nur die äußersten Pixel, nicht, wie sie verteilt sind

************************************************************

    {{1-2}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 1; min-width: 300px;">

![Dieselben Flächen, jedes Pixel als Punkt, darüber eine orange Ellipse der Streuung und gestrichelt die Hauptachse: beim Strich lang und schmal, beim Papier fast rund; darüber Varianzen, Kovarianz und Eigenwerte](images/orientierung_2.png "Schritt 2: Pixel als Punktwolke, ihre Streuung als Ellipse (erzeugte Darstellung).")

</div>

<div style="flex: 1; min-width: 280px;">

**2 · Pixel als Punktwolke**

$$
C = \begin{pmatrix} \operatorname{Var}(s) & \operatorname{Kov}(s, z) \\ \operatorname{Kov}(s, z) & \operatorname{Var}(z) \end{pmatrix}
$$

+ $\operatorname{Var}(s)$: wie weit die Pixel seitlich streuen
+ $\operatorname{Var}(z)$: wie weit sie in Fahrtrichtung streuen
+ $\operatorname{Kov}(s, z)$: ob große Zeile mit kleiner oder großer Spalte einhergeht – also die Schräglage
+ Eigenvektor zum größten Eigenwert $\lambda_1$: Richtung der größten Streuung = **Hauptachse**

</div>

</section>

************************************************************

    {{2}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 1; min-width: 300px;">

![Dieselben Flächen mit Hauptachse als orangem und Nebenachse als blauem Doppelpfeil: Strich Länge 40, Breite 7,0, Winkel 6 Grad; Papier Länge 26, Breite 19,9, Winkel 66 Grad](images/orientierung_3.png "Schritt 3: Länge und Breite aus den Eigenwerten (erzeugte Darstellung).")

</div>

<div style="flex: 1; min-width: 280px;">

**3 · Von der Varianz zur Länge**

Pixel gleichmäßig auf einer Strecke der Länge $L$:

$$
\operatorname{Var} = \frac{1}{L}\int_{-L/2}^{L/2} u^2\,du = \frac{L^2}{12}
\ \Rightarrow\ L = \sqrt{12\,\lambda_1},\quad B = \sqrt{12\,\lambda_2}
$$

+ Probe Breite: $\lambda_2 \approx 4{,}1$ → $\sqrt{12 \cdot 4{,}1} \approx 7{,}0$ px ✓

</div>

</section>

```python -hilfe.py
import urllib.request
import numpy as np
import cv2

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/daten/"

def lade(name="szene_hell.png"):
    """Erzeugte Draufsicht als Graubild laden: 200 Zeilen x 280 Spalten, uint8."""
    roh = urllib.request.urlopen(QUELLE + name).read()
    return cv2.imdecode(np.frombuffer(roh, np.uint8), cv2.IMREAD_GRAYSCALE)

def zeige(name, *kacheln):
    """Bilder mit Titel als eine PNG-Datei speichern, höchstens drei je Reihe:
    zeige("x.png", ("Titel", bild), ("Titel 2", bild2), ...)"""
    teile = []
    for titel, b in kacheln:
        b = np.asarray(b)
        if b.dtype != np.uint8:                               # z. B. float, bool, int32
            b = b.astype(np.float64)
            b = (255 * (b - b.min()) / max(b.max() - b.min(), 1e-9)).astype(np.uint8)
        if b.ndim == 2:
            b = cv2.cvtColor(b, cv2.COLOR_GRAY2BGR)
        if b.shape[1] <= 300:                                 # kleine Bilder vergrößern
            b = cv2.resize(b, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        kopf = np.full((26, b.shape[1], 3), 255, np.uint8)
        text = titel.translate(str.maketrans({"ä": "ae", "ö": "oe", "ü": "ue", "ß": "ss", "Ä": "Ae", "Ö": "Oe", "Ü": "Ue"}))
        cv2.putText(kopf, text, (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        teile.append(np.vstack([kopf, b]))
    reihen = []
    for i in range(0, len(teile), 3):
        reihe = teile[i:i + 3]
        h = max(t.shape[0] for t in reihe)
        reihe = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 8, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for t in reihe]
        reihen.append(np.hstack(reihe))
    w = max(r.shape[1] for r in reihen)
    reihen = [cv2.copyMakeBorder(r, 0, 8, 0, w - r.shape[1], cv2.BORDER_CONSTANT, value=(255, 255, 255)) for r in reihen]
    cv2.imwrite(name, np.vstack(reihen))
```
```python hauptachse.py
import numpy as np
import cv2
from hilfe import lade

def hauptachse(labels, i):
    """Länge, Breite (px) und Winkel (Grad, 0 = längs, 90 = quer) der Fläche mit Label i."""
    zeilen, spalten = np.nonzero(labels == i)
    C = np.cov(np.vstack([spalten, zeilen]))  # 2 × 2-Kovarianzmatrix
    ew, ev = np.linalg.eigh(C)                # Eigenwerte aufsteigend, Eigenvektoren als Spalten von ev
    ds, dz = ev[:, 1]                         # Spalte 1: Eigenvektor zum größten Eigenwert
    winkel = np.degrees(np.arctan2(abs(ds), abs(dz)))   # abs: Vorzeichen beliebig, Neigungsrichtung geht verloren
    return np.sqrt(12 * ew[1]), np.sqrt(12 * ew[0]), winkel

grau = lade()
_, maske = cv2.threshold(grau, 110, 255, cv2.THRESH_BINARY)
offen = cv2.morphologyEx(maske, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
n, labels, stats, centroids = cv2.connectedComponentsWithStats(offen, connectivity=8)

for i in [7, 8]:                              # Strich und Papier
    zeilen, spalten = np.nonzero(labels == i)
    diagonale = np.hypot(np.ptp(zeilen), np.ptp(spalten))
    laenge, breite, winkel = hauptachse(labels, i)
    print(f"Label {i}: Diagonale {diagonale:.0f} px | Länge {laenge:.0f} px, "
          f"Breite {breite:.1f} px, Winkel {winkel:.0f}°")
```
@opencv

**Ausprobieren:** Nach der Folie „Einteilen“ die Labels 1–9 durchrechnen und mit der Einteilung dort vergleichen.

************************************************************

    --{{0}}--
Nehmen wir die beiden Komponenten aus unserer Szene, Strich und Papier: Ihre Diagonale ist gleich, denn der Rahmen kennt nur die äußersten Pixel. Wir wollen wissen, in welche Richtung sich die Pixel erstrecken und wie weit sie quer dazu streuen.

    --{{1}}--
Wir betrachten die Pixelkoordinaten als Punktwolke und fassen ihre Streuung in einer zwei mal zwei Matrix zusammen, der Kovarianzmatrix. Auf der Diagonale stehen die Varianzen, seitlich und in Fahrtrichtung. Daneben die Kovarianz: Sie ist betragsmäßig groß, wenn mit wachsender Zeile auch die Spalte wächst oder fällt, sie misst also die Schräglage. Es ist dieselbe Kovarianz wie in den Nachrichtenfeldern aus VL 04, nur beschreibt sie hier die Form der Pixelmenge, nicht die Unsicherheit einer Messung. Die orange Ellipse zeichnet diese Streuung. Ihre lange Achse zeigt in die Richtung der größten Streuung. Mathematisch ist das der Eigenvektor zum größten Eigenwert, und der Eigenwert ist die Varianz in dieser Richtung.

    --{{2}}--
Liegen die Pixel gleichmäßig auf einer Strecke der Länge L, ergibt das Integral L Quadrat durch zwölf. Also ist die Länge die Wurzel aus zwölfmal dem großen Eigenwert, die Breite dasselbe mit dem kleinen. Probe: Zwölf mal vier ist achtundvierzig, die Wurzel knapp sieben, genau die Linienbreite. Jetzt trennen sich die beiden: Strich vierzig mal sieben, Papier sechsundzwanzig mal zwanzig. Die Hauptachse liefert noch den Winkel zur Fahrtrichtung. Die Formel gilt für rechteckige Flächen; für einen runden Fleck wie den Reflex liefert sie etwa siebenundachtzig Prozent des Durchmessers – für das Einteilen genügt das.

### Einteilen: eine mögliche Lösung

**Meine Einteilung** der sechs Komponenten aus unserem Bild (Maße in px)

<!-- data-type="none" -->
| Komponente | Fläche | Länge | Breite | Winkel | → Klasse |
| :--------- | -----: | ----: | -----: | -----: | :------- |
| Haltelinie | 688  | 69  | 10,0 | 84° | Querlinie |
| Strich     | 279  | 40  | 7,0  | 6°  | Strich |
| Reflex     | 901  | 37  | 23,6 | 60° | Fleck |
| Staub      | 21   | 5   | 4,5  | –   | Störung |
| Randlinie  | 1405 | 201 | 7,0  | 6°  | Randlinie |
| Papier     | 517  | 26  | 19,9 | 66° | Fleck |

**Szenenwerte** (nur diese erzeugte Szene): Linienbreite 7 px · Strichlänge 40 px · Mindestfläche 50 px

**Meine Regel** – relativ zu den Fahrbahnmaßen; Stummel = abgeschnittener oder zerfallener Rest, zu unsicher für die Gerade

```mermaid @mermaid
flowchart LR
  Q1{"Fläche <<br/>Mindestfläche?"} -->|nein| Q2{"Breite ><br/>2 × Linienbreite?"}
  Q2 -->|nein| Q3{"Winkel ≥ 45°?"}
  Q3 -->|nein| Q4{"Länge <<br/>0,6 × Strichlänge?"}
  Q4 -->|nein| Q5{"Länge ≤<br/>1,5 × Strichlänge?"}
  Q5 -->|nein| RL["Randlinie"]
  Q1 -->|ja| ST["Störung"]
  Q2 -->|ja| FL["Fleck"]
  Q3 -->|ja| QL["Querlinie"]
  Q4 -->|ja| SM["Stummel"]
  Q5 -->|ja| SR["Strich"]
```

    {{1}}
************************************************************

**Warum so**

+ in Pixeln für diese Szene: Fläche < 50 · Breite > 14 · Länge < 24 · Länge ≤ 60
+ ohne Breite: Papier (66°) und Reflex (60°) wären Querlinien
+ Winkel vor Länge: bei 65 % Licht franst die Haltelinie auf 50 px aus – sonst ein „Strich“

**Andere Lösungen sind genauso richtig**

+ andere Merkmale: Seitenverhältnis Länge/Breite, Lage im Bild, Abstand zur Nachbarkomponente
+ andere Reihenfolge, andere Klassen, andere Schwellen
+ statt Regeln: ein gelernter Klassifikator aus markierten Beispielen
+ Maßstab ist nicht meine Regel: begründet aus den Maßen Ihrer Strecke, geprüft an Ihren Testfällen

> [!IMPORTANT]
> **Merke:** Mittel- und Randlinie unterscheidet man nicht an der Helligkeit, sondern an der Form: Fläche, Länge, Breite und Winkel jeder Zusammenhangskomponente.

************************************************************

    --{{0}}--
So würde ich die Komponenten einteilen. Links stehen sechs Komponenten aus unserem Bild mit ihren Merkmalen und der Klasse, die meine Regel ihnen gibt. Darunter steht die Regel als Entscheidungsbaum. Ihre Schwellen sind relativ zu den Maßen der Fahrbahn formuliert, die Werte dieser erzeugten Szene stehen unter der Tabelle. Zuerst fällt alles heraus, was zu klein ist: der Staub. Dann alles, was breiter ist als zwei Linienbreiten: Reflex und Papier. Die Haltelinie steht fast quer. Was dann noch übrig ist, trennt die Länge: Der Strich ist vierzig mal sieben, die Randlinie zweihundert lang. Reste, die deutlich kürzer sind als ein Strich, etwa am Bildrand abgeschnitten, nenne ich Stummel und lasse sie für die Gerade weg.

    --{{1}}--
Warum gerade so? In Pixeln heißt die Regel für diese Szene: Fläche unter fünfzig, Breite über vierzehn, Stummel unter vierundzwanzig, Strich bis sechzig Pixel. Ohne die Breite wären Papier und Reflex Querlinien, denn beide stehen schräg. Und die Reihenfolge ist nicht beliebig: Bei schwachem Licht franst die Haltelinie auf fünfzig Pixel aus und ginge ohne vorherige Winkelprüfung als Strich durch. Das ist aber meine Lösung, nicht die Lösung. Sie können andere Merkmale nehmen, etwa das Seitenverhältnis oder die Lage im Bild, andere Klassen bilden, die Schwellen anders setzen oder einen Klassifikator aus markierten Beispielen lernen lassen. Für Ihre Kamera und Ihre Ansicht gelten ohnehin andere Zahlen. Gut ist eine Einteilung dann, wenn Sie jede Schwelle aus den Maßen Ihrer Strecke begründen können und sie an Ihren Testfällen besteht. Damit ist die Leitfrage beantwortet: Die Helligkeit trennt Markierung und Boden, unterscheiden können wir die Markierungen nur an ihrer Form.

### Weitere Verfahren: Zerlegen und auswählen

<!-- data-type="none" -->
| Verfahren – so funktioniert’s | Stärke | Schwäche | wann sinnvoll |
| :-------- | :----- | :------- | :------------ |
| **Konturen** – Umriss jeder Fläche als Punktfolge (`cv2.findContours`, mit Hierarchie) | daraus Umfang und umschließende Formen | Umriss statt Pixelmenge; eine Fläche mit Loch hat zwei Umrisse, die Hierarchie sagt, welcher innen liegt | Form über den Umriss beschreiben |
| **Sliding Window** – Startspalte aus dem Spaltenhistogramm des unteren Bildteils, dann Fenster für Fenster nach oben, jedes um den Schwerpunkt seiner Pixel | folgt Kurven, verträgt Lücken | braucht einen guten Start; kann auf die Nachbarlinie springen | gekrümmte Linien in der Draufsicht |
| **Hough-Transformation** – jedes Kantenpixel stimmt für alle Geraden durch sich ab (`cv2.HoughLinesP`) | zerlegt und liefert das Linienmodell in einem Schritt; robust gegen Lücken | nur einfache Formen; Raster und Rechenzeit; unterscheidet Strich und Rand nicht | gerade Linien im Kantenbild |

    --{{0}}--
Komponenten sind ein Weg, die Maske zu zerlegen. Konturen beschreiben jede Fläche über ihren Umriss. Ein Sliding Window sucht unten im Bild den Anfang einer Linie und folgt ihr dann Fenster für Fenster nach oben, das verträgt Lücken und Kurven. Die Hough-Transformation lässt jedes Kantenpixel für alle Geraden abstimmen, die durch es hindurchgehen; die Gerade mit den meisten Stimmen gewinnt. Sie zerlegt und liefert zugleich das Linienmodell, überspringt also Stufe sechs und sieben in einem Schritt.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

`n, labels, stats, centroids = cv2.connectedComponentsWithStats(maske)`. Was beschreibt `stats[0]`?

[( )] die größte Linie im Bild
[( )] die zuerst gefundene Komponente
[(X)] den Hintergrund
***
Label 0 ist alles Schwarze. Schleifen über die Komponenten beginnen deshalb bei 1.
***

Eine Komponente hat Fläche 600, Länge 75, Breite 8, Winkel 4°. Was ergibt die Regel von der Folie „Einteilen“?

[( )] Strich
[(X)] Randlinie
[( )] Querlinie
***
Groß genug, schmal, längs und länger als 1,5 × Strichlänge – in dieser Szene 60 px. Stammt sie aus zwei verschmolzenen Strichen, sieht die Regel das nicht – siehe Closing.
***

Für die Länge nehmen wir $\sqrt{12\,\lambda_1}$. Woher kommt die 12?

[( )] aus der 3 × 3-Nachbarschaft
[(X)] aus der Varianz einer gleichmäßig belegten Strecke: $L^2/12$
[( )] ein Erfahrungswert
***
$\frac{1}{L}\int_{-L/2}^{L/2} u^2\,du = L^2/12$. Nach $L$ aufgelöst: $L = \sqrt{12 \cdot \text{Varianz}}$.
***

Warum verbindet OpenCV standardmäßig auch über Ecken (8er-Nachbarschaft)?

[(X)] Schräge, dünne Linien hängen oft nur an Ecken zusammen und würden sonst zerfallen.
[( )] Weil das schneller zu berechnen ist.
[( )] Weil die 4er-Nachbarschaft mehr Störpixel liefert.
***
Mit vier Nachbarn zerfällt eine treppenförmige Linie in kurze Stücke, die wie Striche aussehen.
***

</details>

## Von Pixeln zur Linie

```mermaid @mermaid
flowchart LR
  subgraph PX["in Pixeln"]
    direction LR
    A["1 Aufnahme"] --> E["2 Entzerren"]
    E --> V["3 Ansicht<br/>Draufsicht"]
    V --> S["4 Segmentieren"]
    S --> B["5 Bereinigen"]
    B --> Z["6 Zerlegen und<br/>auswählen"]
    Z --> M["7 Linienmodell"]
  end
  subgraph MM["in Metern"]
    L["8 Lage in<br/>der Spur"]
  end
  M --> L
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> S
  P -.-> Z
  P -.-> M
  style PX fill:#f4f4f4,stroke:#666,stroke-dasharray: 4 3
  style MM fill:#eef6e9,stroke:#4a7c2c,stroke-dasharray: 4 3
  style M fill:#ffa600,stroke:#b37400,color:#000
```

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 7:** Wo liegt die Mittellinie im Bild?

+ Eingang: Pixel der Striche → Ausgang: Gerade in Hesse-Form $(\theta, d)$ – $\theta$ in Grad, $d$ in px zur Bildmitte unten
+ gut, wenn: die Gerade auf der Linie liegt, auch wenn ein falsches Stück dabei ist – das schafft die Hauptachse allein nicht (Ausreißer-Folie)
+ in Metern, bezogen auf den Roboter und die Spurmitte: Stufe 8, VL 06

</div>

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: flex-start;">

<div style="flex: 1; min-width: 300px;">

![Draufsicht mit den blau markierten Strichpixeln und der orangen Geraden durch sie; der Ursprung liegt in der Bildmitte am unteren Rand, x zeigt nach vorn, y nach links; ein roter Pfeil, die Normale, führt vom Ursprung senkrecht zur Geraden, beschriftet d gleich 44 Pixel, der Winkel theta gleich 84 Grad ist zwischen x-Achse und Normale eingezeichnet](images/gerade_hesse.png "Die Mittellinie in Hesse-Form, Ursprung Bildmitte unten (erzeugte Darstellung).")

</div>

<div style="flex: 1; min-width: 280px;">

**Hesse-Form**

$$
x\cos\theta + y\sin\theta = d
$$

+ Normale $n = (\cos\theta, \sin\theta)$ steht senkrecht auf der Geraden
+ $\theta$ = Winkel der **Normalen**, nicht der Linie – Linie zur Bildsenkrechten: $\theta - 90°$ = −6°
+ $d$ = Abstand zum Ursprung – hier 44 px, Linie links
+ Konvention: $n_y \ge 0$ (Normale nie nach rechts), also $0° \le \theta < 180°$ – das Vorzeichen von $d$ sagt die Seite

</div>

</section>

    {{1}}
<section>

**Warum diese Form** und nicht $y = m x + n$?

+ jede Richtung darstellbar – $y = m x + n$ scheitert an Linien parallel zur $y$-Achse
+ $\theta$ und $d$ sind direkt Richtung und seitlicher Abstand – genau die Lage, die Stufe 8 braucht
+ Ursprung verschieben ändert nur $d$, nie $\theta$ – heute Bildmitte unten
+ Fehler senkrecht zur Geraden: $\sum_k \big(x_k\cos\theta + y_k\sin\theta - d\big)^2 \to \min$ – Lösung ist die Hauptachse aller Strichpixel, $n$ = Eigenvektor zum kleinsten Eigenwert, $d = n^\top \bar p$ (nächste Folie)

</section>

    --{{0}}--
Wozu das Ganze? Am Ende wollen wir wissen, wo die Mittellinie vor dem Roboter liegt: wie weit seitlich und wie schräg zur Fahrtrichtung. Stufe sieben macht dafür aus Pixeln eine Gerade, und zwar in der Hesse-Form. Sie beschreibt eine Gerade durch ihre Normale und ihren Abstand zum Ursprung. Die Normale steht senkrecht auf der Geraden, theta ist ihr Winkel zur x-Achse, d der Abstand. Unser Ursprung ist die Bildmitte am unteren Rand, ein Punkt, den wir ohne jedes Wissen über den Roboter kennen. d ist hier vierundvierzig Pixel: So weit liegt die Mittellinie links dieses Punkts. Theta minus neunzig Grad ist der Winkel der Linie zur Bildsenkrechten, hier minus sechs Grad; schaut die Kamera geradeaus, ist das der Winkel zur Fahrtrichtung. Eine Kleinigkeit ist zu vereinbaren: theta und d beschreiben dieselbe Gerade wie theta plus hundertachtzig Grad und minus d. Wir lassen die Normale nie nach rechts zeigen; dann sagt das Vorzeichen von d, auf welcher Seite die Linie liegt.

    --{{1}}--
Warum diese Form und nicht y gleich m x plus n? Erstens kann sie jede Richtung darstellen, auch eine Linie genau längs der Fahrtrichtung oder quer durchs Bild. Zweitens sind ihre beiden Parameter direkt das, was Stufe acht braucht: Richtung und seitlicher Abstand. Drittens ändert ein anderer Ursprung nur d, die Richtung bleibt. Wir legen ihn heute in die Bildmitte unten; wie weit das vom Roboter entfernt ist und was daraus folgt, sehen wir in VL 06. Und viertens misst sie Fehler senkrecht zur Linie. Die Gerade mit der kleinsten Summe dieser Fehlerquadrate liefert die Hauptachse, die Sie von der Orientierung einer Komponente kennen. Das rechnen wir auf der nächsten Folie aus.

<details>
<summary>Zum Nachlesen: warum nicht $y = m x + n$?</summary>

![Zwei Draufsichten einer geraden Fahrbahn mit denselben blau markierten Strichpixeln: links die Gerade spalte gleich f von zeile, sie liegt genau auf den Strichen; rechts die Gerade zeile gleich f von spalte, sie liegt waagerecht quer über dem Bild](images/gerade_richtung.png "Roboter fährt genau geradeaus: dieselben Pixel, zwei Ansätze mit np.polyfit (erzeugte Darstellung).")

+ $y = m x + n$ kann keine Gerade parallel zur $y$-Achse darstellen ($m \to \infty$)
+ `np.polyfit(a, b, 1)` misst Fehler nur in $b$ – rechts liegt die Linie parallel zur $b$-Achse, heraus kommt die Waagerechte
+ geht nur, wenn man die Achsen passend zur Linie wählt: `spalte = a · zeile + b` für Linien längs der Fahrtrichtung – Querlinien fallen dann heraus
+ Kurven kann keine Gerade beschreiben, auch die Hesse-Form nicht → stückweise Geraden oder Polynom („Weitere Verfahren“)

</details>

### Die Gerade berechnen

```python -hilfe.py
import urllib.request
import numpy as np
import cv2

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/daten/"

def lade(name="szene_hell.png"):
    """Erzeugte Draufsicht als Graubild laden: 200 Zeilen x 280 Spalten, uint8."""
    roh = urllib.request.urlopen(QUELLE + name).read()
    return cv2.imdecode(np.frombuffer(roh, np.uint8), cv2.IMREAD_GRAYSCALE)

def zeige(name, *kacheln):
    """Bilder mit Titel als eine PNG-Datei speichern, höchstens drei je Reihe:
    zeige("x.png", ("Titel", bild), ("Titel 2", bild2), ...)"""
    teile = []
    for titel, b in kacheln:
        b = np.asarray(b)
        if b.dtype != np.uint8:                               # z. B. float, bool, int32
            b = b.astype(np.float64)
            b = (255 * (b - b.min()) / max(b.max() - b.min(), 1e-9)).astype(np.uint8)
        if b.ndim == 2:
            b = cv2.cvtColor(b, cv2.COLOR_GRAY2BGR)
        if b.shape[1] <= 300:                                 # kleine Bilder vergrößern
            b = cv2.resize(b, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        kopf = np.full((26, b.shape[1], 3), 255, np.uint8)
        text = titel.translate(str.maketrans({"ä": "ae", "ö": "oe", "ü": "ue", "ß": "ss", "Ä": "Ae", "Ö": "Oe", "Ü": "Ue"}))
        cv2.putText(kopf, text, (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        teile.append(np.vstack([kopf, b]))
    reihen = []
    for i in range(0, len(teile), 3):
        reihe = teile[i:i + 3]
        h = max(t.shape[0] for t in reihe)
        reihe = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 8, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for t in reihe]
        reihen.append(np.hstack(reihe))
    w = max(r.shape[1] for r in reihen)
    reihen = [cv2.copyMakeBorder(r, 0, 8, 0, w - r.shape[1], cv2.BORDER_CONSTANT, value=(255, 255, 255)) for r in reihen]
    cv2.imwrite(name, np.vstack(reihen))
```
```python gerade.py
import numpy as np
import cv2
from hilfe import lade, zeige

grau = lade()
_, maske = cv2.threshold(grau, 110, 255, cv2.THRESH_BINARY)     # 110 und 3 × 3 gelten nur für diese Szene
offen = cv2.morphologyEx(maske, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
anzahl, labels, stats, centroids = cv2.connectedComponentsWithStats(offen, connectivity=8)

striche = [3, 7]                       # von Hand gewählt – im Praktikum liefert Ihre Einteilung diese Liste
zeilen, spalten = np.nonzero(np.isin(labels, striche))

# Ursprung Bildmitte unten: x nach vorn (Zeile nimmt ab), y nach links, in Pixeln
x = 199 - zeilen                       # unterste Zeile 199
y = 140 - spalten                      # mittlere Spalte 140
punkte = np.column_stack([x, y]).astype(float)

# Hauptachse: die Normale der Geraden ist die Richtung der kleinsten Streuung
mitte = punkte.mean(axis=0)
werte, vektoren = np.linalg.eigh(np.cov((punkte - mitte).T))
n = vektoren[:, 0]                     # Eigenvektor zum kleinsten Eigenwert
if n[1] < 0:                           # Konvention: n_y ≥ 0, Normale nie nach rechts
    n = -n
theta = np.arctan2(n[1], n[0])
d = n @ mitte                          # Gerade: x·cos θ + y·sin θ = d
print(f"θ = {np.degrees(theta):.1f}°, d = {d:+.1f} px (d > 0: Linie links der Bildmitte)")
print(f"Winkel der Linie zur Bildsenkrechten: {np.degrees(theta) - 90:+.1f}°")

def bildpunkt(px, py):                 # (x vorn, y links) → (Spalte, Zeile) fürs Zeichnen
    return int(140 - py), int(199 - px)

dbg = cv2.cvtColor(grau, cv2.COLOR_GRAY2BGR)
dbg[np.isin(labels, striche)] = (138, 113, 0)     # Striche blau (BGR) wie im Folienbild
fuss = d * n                           # Punkt der Geraden, der dem Ursprung am nächsten liegt
richtung = np.array([-n[1], n[0]])     # Richtung der Geraden, senkrecht zu n
cv2.line(dbg, bildpunkt(*(fuss - 400 * richtung)), bildpunkt(*(fuss + 400 * richtung)), (0, 166, 255), 1)   # Gerade orange
o = bildpunkt(0, 0)                                                          # Ursprung: Bildmitte unten
cv2.arrowedLine(dbg, o, bildpunkt(30, 0), (255, 255, 255), 1, tipLength=0.25)  # x-Achse (vorn)
cv2.arrowedLine(dbg, o, bildpunkt(*fuss), (60, 60, 230), 2, tipLength=0.15)    # Normale, Länge d
cv2.circle(dbg, o, 4, (255, 255, 255), -1)
cv2.putText(dbg, f"theta={np.degrees(theta):.0f} d={d:.0f}px", (150, 180), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (60, 60, 230), 1)
zeige("kontrollbild.png", ("Striche, Gerade, Normale", dbg))
```
@opencv

**Ausprobieren:** Nehmen Sie das Papier (Label 8) dazu. Erst schätzen: Wie ändern sich $d$ und $\theta$?

+ Ursprung Bildmitte unten: `x = 199 - zeile`, `y = 140 - spalte`
+ Querlinien liegen an der Naht der Konvention: Haltelinie $\theta$ = 174°, $d$ = −112 px (gleichwertig: $\theta$ = −6°, $d$ = +112 px – liegt aber außerhalb von 0°…180°) – für ihre Lage genügt meist der Schwerpunkt

    --{{0}}--
Jetzt die Rechnung. Den Roboter kennen wir heute noch nicht, nur das Bild. Wir legen den Ursprung deshalb in die Bildmitte am unteren Rand: x ist hundertneunundneunzig minus Zeile, nach vorn, y ist hundertvierzig minus Spalte, nach links. Dann die Hauptachse aller Strichpixel, dieselbe Rechnung wie bei der Orientierung einer Komponente, nur für alle Striche zusammen. Der Eigenvektor zum kleinsten Eigenwert ist die Normale, das Skalarprodukt mit dem Schwerpunkt der Abstand. Heraus kommen theta gleich vierundachtzig Grad und d gleich vierundvierzig Pixel, im Kontrollbild sehen Sie Ursprung und Normale. Wo der Roboter relativ zu diesem Ursprung steht und wie viel ein Pixel in Metern ist, legt erst die Draufsicht fest, in VL 06.

### Ein Ausreißer kippt die Gerade

**Frage an Sie:** Ein Stück der Randlinie (rot) wurde fälschlich als Strich eingeteilt. Wohin wandert die Gerade?

    {{0-1}}
************************************************************

![Draufsicht mit blau markierten Strichpixeln der Mittellinie und einem rot markierten Stück der rechten Randlinie](images/gerade_ausreisser_1.png "Zwei Striche, ein Stummel und ein falsch eingeteiltes Randlinienstück (erzeugte Darstellung).")

************************************************************

    {{1}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 3; min-width: 300px;">

![Wie zuvor mit zwei Geraden: gestrichelt blau nur durch die Striche, sie liegt auf der Mittellinie; orange mit dem Randlinienstück, sie liegt fast quer über der Fahrbahn und verbindet Mittellinie und Randstück](images/gerade_ausreisser_2.png "Ein falsches Stück kippt die Gerade fast quer: θ von 84° auf 14° (erzeugte Darstellung).")

</div>

<div style="flex: 2; min-width: 260px;">

+ im Fit: 837 Pixel = 555 Strichpixel + 282 vom Randstück, 88 px = 22 cm daneben
+ Streuung im Fit: längs der Striche ≈ 35 px, quer zum Randstück ≈ 42 px → quer gewinnt
+ $\theta$: 84° → 14°, die Gerade liegt fast quer
+ `polyfit` (Richtung fest nach vorn): verschoben um 26–32 px – kleiner, aber ebenso falsch
+ **Konsens zählen:** Pixel senkrecht höchstens 4 px neben der Geraden
  + gekippte Gerade: 60 von 837, nur Pixel des Randstücks
  + Kandidat durch nur einen Strich: 555, alle Strichpixel

</div>

</section>

************************************************************

    --{{0}}--
Erinnern Sie sich an die Bruchstücke der Randlinie bei schwachem Licht? Nehmen wir an, ein solches Stück ist als Strich durchgegangen. Es hat halb so viele Pixel wie beide Striche zusammen und liegt zweiundzwanzig Zentimeter weiter rechts. Wohin wandert die Gerade?

    --{{1}}--
Sie kippt fast quer, theta springt von vierundachtzig auf vierzehn Grad. Die Hauptachse sucht die Richtung der größten Streuung. Quer liegt ein Drittel der Pixel achtundachtzig Pixel daneben, das ergibt eine Streuung von knapp zweiundvierzig Pixeln. Längs der Striche sind es nur noch rund fünfunddreißig, denn das Randstück liegt mitten im Längsbereich und drückt die Streuung dort. Die Querrichtung gewinnt deutlich, und die Gerade verbindet Mittellinie und Randstück. polyfit hätte die Gerade nur um sechsundzwanzig bis zweiunddreißig Pixel verschoben, weil es die Richtung nach vorn fest vorgibt: kleiner, aber ebenso falsch. Die Freiheit, jede Richtung darzustellen, hat ihren Preis. Beide sind Mittelwerte, und wie beim Sigma in VL 04 ziehen wenige weite Werte mit. Robust wird es, wenn wir zählen statt mitteln: Wir legen eine Kandidatengerade zum Beispiel durch nur einen Strich und zählen die Pixel, die höchstens vier Pixel daneben liegen. Dieser Kandidat sammelt fünfhundertfünfundfünfzig Unterstützer, alle Strichpixel. Die gekippte Gerade sammelt sechzig, und das sind Pixel des Randstücks.

### Weitere Verfahren: Linienmodell

<!-- data-type="none" -->
| Verfahren – so funktioniert’s | Stärke | Schwäche | wann sinnvoll |
| :-------- | :----- | :------- | :------------ |
| **RANSAC** – zufällige Minimalstichproben, Kandidat mit dem größten Konsens gewinnt | ignoriert Ausreißer | zufällig; Toleranz und Zahl der Versuche wählen | wenn Fehleinteilungen vorkommen (VL 09) |
| **Hough-Gerade** – siehe Stufe 6, liefert direkt Geraden (`cv2.HoughLines`) | mehrere Geraden zugleich, robust gegen Lücken | nur Geraden; Genauigkeit hängt vom Winkelraster ab | Kantenbild mit mehreren Linien |
| **Explizite Gerade** – `spalte = a · zeile + b` mit `np.polyfit(zeilen, spalten, 1)` | einfach; Richtung nach vorn fest, Ausreißer verschieben nur | keine Querlinien; Fehler nur in der Spalte gemessen | Linien längs der Fahrtrichtung |
| **Stückweise Geraden** – mehrere kurze Abschnitte, je eine Hesse-Gerade (Split-and-Merge, VL 07) | folgt Kurven, jede Richtung | mehr Modelle, Übergänge wählen | Kurven |
| **Parabel oder Spline** – Polynom höheren Grades (`np.polyfit(zeilen, spalten, 2)`) | folgt Kurven | braucht lange Stücke, schwingt an den Enden; nur solange die Linie nach vorn läuft | sanfte Kurven |
| **Tracking** – Modell des letzten Bildes als Startwert und Suchbereich, später mit Kalman-Filter (VL 10/11) | glättet, überbrückt Lücken | reagiert träge, ein Fehler kann sich festsetzen | Fahrt: bei ≈ 20 Hz und 0,22 m/s ≈ 1,1 cm je Bild (VL 04) |

**Brücke zu Stufe 8**

+ die Gerade beschreibt die Mittellinie, nicht die Spurmitte – welche Linie zur eigenen Spur gehört und wie daraus die Lage folgt: Stufe 8, VL 06
+ in einer Strichlücke das Modell auswerten, nicht Pixel ablesen

    --{{0}}--
Aus der Konsens-Idee wird in VL 09 RANSAC. Daneben gibt es die Hough-Gerade, die ebenfalls mit Winkel und Abstand arbeitet, die explizite Gerade mit polyfit, stückweise Geraden, Parabeln oder Splines für Kurven und das Verfolgen der Linie über mehrere Bilder. Bei zwanzig Bildern pro Sekunde und 0,22 Metern pro Sekunde fährt der Roboter rund 1,1 Zentimeter je Bild, das kennen Sie aus VL 04. Die Linie ändert sich von Bild zu Bild also kaum, das letzte Ergebnis ist eine gute Vorhersage. Und noch eine Brücke: Unsere Gerade beschreibt die Mittellinie, nicht die Spurmitte. Welche Linie zu Ihrer Spur gehört und wie daraus die Lage folgt, ist Stufe acht in VL 06. Wo gerade eine Strichlücke ist, werten Sie dafür das Modell aus, statt nach Pixeln zu suchen.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Die Mittellinie steht im Bild genau senkrecht, 40 px links der Bildmitte. Welche Hesse-Parameter hat sie (Ursprung Bildmitte unten, Normale nach links)?

[(X)] $\theta = 90°$, $d = +40$ px
[( )] $\theta = 0°$, $d = +40$ px
[( )] $\theta = 90°$, $d = -40$ px
***
Die Normale steht senkrecht auf der Linie und zeigt nach links, also in $y$-Richtung: $\theta = 90°$. Die Linie liegt auf dieser Seite, $d$ ist positiv. $\theta = 0°$ wäre eine Linie quer durchs Bild.
***

Ein falsch eingeteiltes Stück der Randlinie geht in die Ausgleichsgerade ein. Was passiert?

[( )] fast nichts, ein Stück unter vielen fällt kaum ins Gewicht
[(X)] die Gerade wird zum Ausreißer hingezogen – verschoben, gedreht, im Extremfall quer gelegt
[( )] `np.polyfit` erkennt den Ausreißer und ignoriert ihn
***
Kleinste Quadrate mitteln: Weit entfernte Pixel ziehen sogar besonders stark, weil ihr Abstand quadriert eingeht.
***

</details>

## Die eigene Kette testen

```mermaid @mermaid
flowchart LR
  subgraph PX["in Pixeln"]
    direction LR
    A["1 Aufnahme"] --> E["2 Entzerren"]
    E --> V["3 Ansicht<br/>Draufsicht"]
    V --> S["4 Segmentieren"]
    S --> B["5 Bereinigen"]
    B --> Z["6 Zerlegen und<br/>auswählen"]
    Z --> M["7 Linienmodell"]
  end
  subgraph MM["in Metern"]
    L["8 Lage in<br/>der Spur"]
  end
  M --> L
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> S
  P -.-> Z
  P -.-> M
  style PX fill:#f4f4f4,stroke:#666,stroke-dasharray: 4 3
  style MM fill:#eef6e9,stroke:#4a7c2c,stroke-dasharray: 4 3
  style P fill:#ffa600,stroke:#b37400,color:#000
```

**Fünf praktische Schritte**

1. **Testbilder:** aus Ihrer Aufnahme, ein Ordner je Fall – normal, wenig Licht, Streulicht, Schatten, Reflex, Haltelinie, Papier
2. **Referenz:** je Testbild die Mittellinie von Hand markieren – oder Bilder mit bekannter Linie erzeugen
3. **Stufe für Stufe:** jede Stufe als eigene Funktion, Zwischenbilder ansehen, Kontrollbild als Topic
4. **Parameter statt Konstanten:** Schwelle, Kerngröße, Mindestfläche als ROS-Parameter – im Betrieb änderbar
5. **Automatisch bewerten:** ein Testskript über alle Bilder, eine Metrik, nach jeder Änderung

> [!TIP]
> **Tipp – Kontrollbild:** Veröffentlichen Sie zu jeder Bildverarbeitung ein Kontrollbild als eigenes Topic. Eine falsche Einteilung sehen Sie dort sofort; in den Zahlen Ihres Ergebnis-Topics sehen Sie sie nie.

    {{1}}
************************************************************

**Prüfraster je Stufe: die fünf Treiberfragen aus VL 04**

1. Rechenzeit je Bild gegen ≈ 49 ms Budget – Otsu + Opening ≈ 2 ms, Canny + Closing ≈ 6 ms
2. `header` weiterreichen
3. Pixel oder Meter, welcher Frame?
4. gemessen oder geschätzt – ab Stufe 4 alles geschätzt
5. Unsicherheit – z. B. kippt ein einziger Ausreißer die Gerade um 70°

************************************************************

    --{{0}}--
Wie finden Sie heraus, ob Ihre Kette taugt, und welche von zwei Varianten besser ist? Nicht nach Gefühl, sondern mit fünf praktischen Schritten. Erstens Testbilder aus Ihrer eigenen Aufnahme, sortiert nach Fällen, auch den unangenehmen. Zweitens eine Referenz: Wo liegt die Linie wirklich? Drittens testen Sie Stufe für Stufe und schauen sich die Zwischenbilder an, statt nur das Endergebnis. Viertens gehören Schwellen und Kerngrößen nicht als Zahl in den Code, sondern als Parameter, die Sie im Betrieb ändern können. Und fünftens bewertet ein Skript alle Testbilder mit einer Metrik, nach jeder Änderung. Die folgenden Folien zeigen zu jedem Schritt das Werkzeug.

    --{{1}}--
Noch ein Werkzeug zum Prüfen kennen Sie schon: die fünf Fragen an jeden Treiber. Stellen Sie sie an jede Stufe, die Sie selbst schreiben. Wie lange rechnet sie? Bei zwanzig Bildern pro Sekunde bleiben knapp fünfzig Millisekunden je Bild, für die ganze Kette. Reicht sie den Header weiter? Liefert sie Pixel oder Meter, in welchem Frame? Ist ihr Ergebnis gemessen oder geschätzt? Ab der Segmentierung ist alles eine Schätzung, auch wenn es als Zahl sehr genau aussieht. Und wie unsicher ist es? Ein einziger Ausreißer verschiebt oder kippt die Gerade.

### Testbilder und Referenz

+ Bilder aus der Aufnahme holen: Hilfe in der „Aufgabe der Woche“ (`rosbag2_py`)
+ je Fall ein Ordner, auch Fälle, die die Vorlesung nicht zeigt – Ihre Strecke, Ihr Licht
+ Referenz: je Bild zwei Punkte auf der Mittellinie markieren (Bildbetrachter oder `cv2.setMouseCallback`) → `referenz.csv`
+ aus den zwei Punkten die Referenzgerade in Hesse-Form:

```python
import numpy as np

def hesse_aus_punkten(p1, p2, hoehe=200, breite=280):
    """Zwei Punkte (Spalte, Zeile) → (θ in rad, d in px), Ursprung Bildmitte unten."""
    z0, s0 = hoehe - 1, breite // 2                      # Draufsicht: Zeile 199, Spalte 140
    a = np.array([z0 - p1[1], s0 - p1[0]], float)        # (x vorn, y links)
    b = np.array([z0 - p2[1], s0 - p2[0]], float)
    t = (b - a) / np.linalg.norm(b - a)                   # Richtung der Linie
    n = np.array([-t[1], t[0]])                           # Normale
    if n[1] < 0:
        n = -n                                            # Konvention: n_y ≥ 0
    return np.arctan2(n[1], n[0]), n @ a
```

+ eigenes Bild 640 × 480: `hesse_aus_punkten(p1, p2, 480, 640)` – gleicher Ursprung wie Ihre Kette
+ **erzeugte Bilder** mit bekannter Linie (wie in dieser Vorlesung): Wahrheit exakt bekannt, Fälle gezielt einstellbar – aber idealisiert; echte Bilder ersetzen sie nicht

    --{{0}}--
Testbilder holen Sie aus Ihrer Aufnahme, das Werkzeug dafür steht in der Aufgabe der Woche. Sortieren Sie sie nach Fällen und nehmen Sie auch Fälle auf, die in der Vorlesung nicht vorkommen, denn Ihre Strecke und Ihr Licht kennen nur Sie. Für jedes Bild brauchen Sie eine Referenz. Zwei Punkte auf der Mittellinie reichen; ein Bildbetrachter zeigt die Pixelkoordinaten an, oder Sie schreiben sich ein kleines Klickwerkzeug mit OpenCV. Aus den zwei Punkten wird dieselbe Hesse-Form wie in Stufe sieben, damit Sie Ergebnis und Referenz direkt vergleichen können. In dieser Vorlesung haben wir Bilder erzeugt, bei denen die wahre Linie bekannt ist. Das ist bequem und erlaubt gezielte Fälle, bleibt aber idealisiert.

### Stufe für Stufe

+ jede Stufe eine Funktion: Eingang → Ausgang, wie in den orangen Zielkästen
+ dieselben Funktionen im ROS-Knoten und im Testskript – der Knoten ruft sie nur auf
+ Zwischenbilder speichern oder veröffentlichen: Maske, bereinigte Maske, Labels, Gerade
+ Fehler dort suchen, wo das Zwischenbild zum ersten Mal falsch aussieht

```python
def segmentieren(grau, schwelle):      ...   # → Maske
def bereinigen(maske, kern):           ...   # → Maske
def zerlegen(maske, regeln):           ...   # → Pixel der Striche
def linienmodell(zeilen, spalten):     ...   # → (θ, d) oder None
```

+ **Stufe ≠ Knoten:** Knotengrenze nur, wo die Schnittstelle klein und stabil ist oder andere das Ergebnis brauchen – jede Grenze kostet Kopie, Latenz und Header-Pflege

```mermaid @mermaid
flowchart LR
  K["Kameratreiber<br/>/camera/image_compressed"] --> D["Knoten Draufsicht<br/>Stufen 2–3"]
  D -->|"/draufsicht (Image)"| S["Knoten Spurerkennung<br/>Stufen 4–7 als Funktionen"]
  S -->|"Linie (θ, d) + Header"| L["Knoten Lage / Regler<br/>Stufe 8, Block 5"]
  S -.->|"Kontrollbild, per Parameter abschaltbar"| R["rqt_image_view"]
```

Eine mögliche Aufteilung – keine Vorgabe.


<details>
<summary>Zum Nachlesen: ein Kontrollbild zeichnen</summary>

```python
dbg = cv2.cvtColor(grau, cv2.COLOR_GRAY2BGR)
for i, k in klasse.items():
    dbg[labels == i] = FARBE[k]                              # Komponente nach Klasse einfärben (BGR)
    x, y = stats[i, :2]                                      # linke obere Rahmenecke (Spalte, Zeile)
    cv2.putText(dbg, k.replace('ö', 'oe'), (int(x), int(y) + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
    if k == 'Querlinie':
        cx, cy = centroids[i]                                # Schwerpunkt (Spalte, Zeile)
        cv2.circle(dbg, (int(cx), int(cy)), 4, (255, 255, 255), 1)
fuss, richtung = d * n, np.array([-n[1], n[0]])           # Gerade aus dem Block „Die Gerade berechnen“
cv2.line(dbg, bildpunkt(*(fuss - 400 * richtung)), bildpunkt(*(fuss + 400 * richtung)), (255, 255, 255), 1)
```

+ Punkte immer als (Spalte, Zeile); `putText` kennt keine Umlaute

![Kontrollbild der Draufsicht: Randlinien orange, Striche blau, Haltelinie violett mit weißem Kreis im Schwerpunkt, Papier und Reflex rot als Fleck, Stummel und Staub grau, eine weiße Ausgleichsgerade durch die Striche; jede Fläche beschriftet](images/kontrollbild.png "Kontrollbild der Variante A bei normalem Licht (erzeugte Darstellung, dreifach vergrößert).")

</details>

    --{{0}}--
Bauen Sie Ihre Kette so, dass jede Stufe eine eigene Funktion ist, mit genau dem Eingang und Ausgang aus den orangen Kästen. Dann kann der ROS-Knoten die Funktionen aufrufen, und Ihr Testskript ruft dieselben Funktionen ohne ROS auf, direkt auf den Testbildern. Läuft etwas schief, sehen Sie sich die Zwischenbilder der Reihe nach an. Der Fehler sitzt in der ersten Stufe, deren Bild falsch aussieht, nicht dort, wo die falsche Zahl herauskommt. Und nicht jede Stufe braucht einen eigenen Knoten. Jede Knotengrenze kostet eine Kopie des Bildes, Latenz und die Pflege des Headers. Eine Grenze lohnt sich dort, wo die Schnittstelle klein und stabil ist oder andere das Ergebnis brauchen: etwa die Draufsicht als Bild, die auch eine Schilderkennung nutzen könnte, oder die Linie als zwei Zahlen mit Header für den Regler. Die Skizze ist eine Möglichkeit, die Aufteilung entscheiden Sie im Team.

### Parameter statt Konstanten

```python
self.declare_parameter("schwelle", 110)
self.declare_parameter("kern", 3)
self.declare_parameter("mindestflaeche", 50)
...
schwelle = self.get_parameter("schwelle").value   # in jedem Callback lesen → Änderungen wirken sofort
```

```bash
ros2 param set /spurerkennung schwelle 90                  # im Betrieb ändern
ros2 run rqt_reconfigure rqt_reconfigure                   # Schieberegler für alle Parameter
ros2 param dump /spurerkennung > spur.yaml                 # gute Werte sichern
ros2 run spur spurerkennung --ros-args --params-file spur.yaml
```

+ ROS 2 hat keinen zentralen Parameterserver wie ROS 1 – jeder Knoten hält seine Parameter selbst
+ Werte aus der Datei, nicht aus dem Code: dieselbe Kette mit anderen Werten für anderes Licht

    --{{0}}--
Schwellen, Kerngrößen und Mindestflächen hängen von Ihrer Strecke und Ihrem Licht ab. Schreiben Sie sie deshalb nicht als Zahl in den Code, sondern als Parameter des Knotens. In ROS 2 hält jeder Knoten seine Parameter selbst, einen zentralen Parameterserver wie in ROS 1 gibt es nicht. Lesen Sie den Wert in jedem Callback, dann wirkt eine Änderung mit ros2 param set sofort. rqt_reconfigure zeigt alle Parameter als Schieberegler, so sehen Sie im Kontrollbild direkt, was eine andere Schwelle bewirkt. Gute Werte sichern Sie mit param dump in einer YAML-Datei und laden sie beim Start.

### Automatisch bewerten

```python
import csv, time
import cv2, numpy as np
from spur import kette                    # Ihre Stufen 4–7 als eine Funktion: Graubild → (θ, d) oder None

with open("testbilder/referenz.csv") as f:              # Spalten: bild, theta_rad, d_px
    referenz = list(csv.DictReader(f))

for z in referenz:
    grau = cv2.imread("testbilder/" + z["bild"], cv2.IMREAD_GRAYSCALE)
    t0 = time.perf_counter()
    ergebnis = kette(grau)
    ms = (time.perf_counter() - t0) * 1000
    if ergebnis is None:
        print(f"{z['bild']:20s} keine Linie")
        continue
    dth = np.degrees(ergebnis[0] - float(z["theta_rad"]))
    dd = ergebnis[1] - float(z["d_px"])
    print(f"{z['bild']:20s} Δθ = {dth:+5.1f}°  Δd = {dd:+5.1f} px  {ms:4.1f} ms")
```

+ Metrik: $\Delta\theta$, $\Delta d$; Treffer z. B. $|\Delta d| < 4$ px (Draufsicht: 1 cm; im Rohbild hängt das von der Zeile ab) – dazu „keine Linie“ und Rechenzeit
+ nur für Linien fern von $\theta$ ≈ 0°/180°: dort kann dieselbe Gerade als $(\theta + 180°, -d)$ herauskommen
+ nach jeder Änderung alle Bilder – so fällt auf, wenn eine Verbesserung einen anderen Fall verschlechtert

**Beispiel:** zwei Varianten an erzeugten Bildern; Metrik hier in Metern: seitlicher Abstand zur wahren Mittellinie, Treffer < 1 cm

<!-- data-type="none" -->
| 20 erzeugte Bilder je Fall, Fahrbahn −8° … 8° gedreht | A: Otsu + Opening | B: Canny + Closing 7 × 7 |
| :---------------------- | :-----------------: | :-----------------: |
| normal                  | 20 / 20 (0,1 mm)    | 19 / 20 (0,9 mm)    |
| Licht 65 %              | 20 / 20 (0,1 mm)    | 20 / 20 (0,6 mm)    |
| Streulicht + weicher Schatten | 13 / 20 (0,4 mm) | 20 / 20 (1,1 mm)    |
| harter Schatten         | 16 / 20 (0,1 mm)    | 19 / 20 (0,9 mm)    |
| Rechenzeit je Bild (Median, Laptop) | 2 ms    | 6 ms                |

Treffer, in Klammern Median des Abstands · danach jeweils dieselben Stufen 6 und 7

+ keine Variante gewinnt überall – genau das sollen Ihre Testfälle zeigen
+ harter Schatten: B verschmilzt Haltelinie und Randlinie – die Metrik misst nur die Mittellinie und sieht es nicht, das Kontrollbild schon
+ 0,1 mm an erzeugten Bildern = Rechnung unter Idealbedingungen; am Roboter begrenzen Kalibrierung und $H$ (VL 06)

![Zwei Kontrollbilder der Szene mit Streulicht: links Variante A, der helle Boden links ist eine große rote Fläche, die rechte Randlinie im Schatten nur teilweise erkannt; rechts Variante B, beide Randlinien und die Striche erkannt, die Haltelinie aber mit der rechten Randlinie zu einem roten Fleck verschmolzen; in beiden die gefundene Gerade weiß und die wahre Mittellinie gestrichelt](images/varianten_streulicht.png "Streulicht und Schatten: Kontrollbilder beider Varianten (erzeugte Darstellung).")

    --{{0}}--
Der letzte Schritt macht den Vergleich ehrlich. Ein Skript lädt jedes Testbild, ruft Ihre Kette auf und vergleicht mit der Referenz: Winkelfehler, Abstandsfehler, keine Linie gefunden, Rechenzeit. Lassen Sie es nach jeder Änderung laufen. So merken Sie, wenn eine Verbesserung bei Streulicht den Schatten-Fall verschlechtert. Wie das aussieht, zeigt unser Beispiel mit zwei Varianten an je zwanzig erzeugten Bildern. Bei normalem und schwachem Licht sind beide gut, der Schwellwert sogar genauer und schneller. Bei Streulicht findet er in sieben von zwanzig Bildern keine Mittellinie, die Kanten-Variante trifft immer. Bei hartem Schatten verbindet ihr Closing aber Haltelinie, Schattenkante und Randlinie zu einem Fleck. Die Metrik misst nur die Mittellinie und sieht davon nichts, das zeigt allein das Kontrollbild. Und eine Warnung zu den kleinen Zahlen: Ein Zehntel Millimeter an erzeugten Bildern sagt nur, dass die Rechnung selbst fast nichts verfälscht. Wie genau der Roboter die Linie findet, begrenzen Kalibrierung und Homographie.

## Zusammenfassung und Ausblick

**Zurück zur Leitfrage:** Welche Pixel gehören zur Mittellinie?

```mermaid @mermaid
flowchart LR
  subgraph PX["in Pixeln"]
    direction LR
    A["1 Aufnahme"] --> E["2 Entzerren"]
    E --> V["3 Ansicht<br/>Draufsicht"]
    V --> S["4 Segmentieren"]
    S --> B["5 Bereinigen"]
    B --> Z["6 Zerlegen und<br/>auswählen"]
    Z --> M["7 Linienmodell"]
  end
  subgraph MM["in Metern"]
    L["8 Lage in<br/>der Spur"]
  end
  M --> L
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> S
  P -.-> Z
  P -.-> M
  style PX fill:#f4f4f4,stroke:#666,stroke-dasharray: 4 3
  style MM fill:#eef6e9,stroke:#4a7c2c,stroke-dasharray: 4 3
  style A fill:#ffa600,stroke:#b37400,color:#000
  style S fill:#ffa600,stroke:#b37400,color:#000
  style B fill:#ffa600,stroke:#b37400,color:#000
  style Z fill:#ffa600,stroke:#b37400,color:#000
  style M fill:#ffa600,stroke:#b37400,color:#000
  style P fill:#ffa600,stroke:#b37400,color:#000
  style E fill:#cde7ee,stroke:#00718A,color:#000
  style V fill:#cde7ee,stroke:#00718A,color:#000
  style L fill:#cde7ee,stroke:#00718A,color:#000
```

<!-- data-type="none" -->
| Stufe | Verfahren heute im Detail | Alternativen |
| :---- | :------------------------ | :----------- |
| 1 Aufnahme | fünf Fragen an den Treiber, `CompressedImage` dekodieren, Bild als Matrix | Rohbild `Image`, kleinere Auflösung |
| 4 Segmentieren | Schwellwert mit Otsu; Kanten mit Sobel und Canny | fest, adaptiv, HSV, lernbasiert |
| 5 Bereinigen | Opening, Closing, Kerngröße | Median/Gauß vorab, Flächenfilter |
| 6 Zerlegen und auswählen | Komponenten, Formmerkmale über die Hauptachse, eine Regel | Konturen, Sliding Window, Hough |
| 7 Linienmodell | Gerade in Hesse-Form über die Hauptachse, Wirkung von Ausreißern | `polyfit`, RANSAC, Hough-Gerade, stückweise Geraden, Parabel, Tracking |
| Prüfen | Kontrollbild, Testfälle, Kennzahl | – |

**Das Wichtigste**

+ NumPy adressiert `bild[zeile, spalte]`, `shape` ist (Höhe, Breite); OpenCV-Punkte sind `(x, y) = (spalte, zeile)`
+ Mittel- und Randlinie unterscheidet man nicht an der Helligkeit, sondern an der Form: Fläche, Länge, Breite und Winkel
+ `cv2.threshold` liefert zwei Werte; Schwellwert fragt nach Helligkeit, Kanten nach Unterschieden
+ Kerngröße: größer als die Störung, kleiner als Linienbreite bzw. Strichlücke
+ jedes Verfahren hat Stärken und Schwächen – entscheiden Sie mit Testfällen und Kennzahl
+ Encoder, IMU, Kamera, LiDAR: ein Grundschema – Encoder/IMU integrieren über die Zeit (Drift), Kamera/LiDAR über den Raum
+ die fünf Treiberfragen sind das Prüfraster jeder eigenen Stufe: Rechenzeit, Stempel, Pixel oder Meter, gemessen oder geschätzt, Unsicherheit

    --{{0}}--
Zurück zur Leitfrage. Die Helligkeit trennt Markierung und Boden, die Mittellinie erkennen wir an ihrer Form. Auf dem Weg dorthin haben wir für jede Pipeline-Stufe ein Verfahren genau durchgerechnet und weitere kennengelernt, dabei drei Operationsarten: Punktoperationen wie den Schwellwert, Nachbarschaftsoperationen wie Sobel und Opening und die globale Zerlegung in Komponenten. Aus diesen Bausteinen stellen Sie in den Praktika Ihre eigene Kette zusammen, und welche besser ist, entscheiden Testfälle. An jede Stufe, die Sie selbst schreiben, stellen Sie dabei dieselben fünf Fragen wie zu Beginn an den Kameratreiber.

    {{1}}
************************************************************

**Abschluss-Check:** Welches Werkzeug hilft?

1. Staubkörner erscheinen als eigene Komponenten
2. Die Haltelinie wird als Randlinie gemeldet
3. Bei Streulicht findet die Kette keine Mittellinie
4. Der Reflex geht als Strich durch

************************************************************

    {{2}}
************************************************************

1 Opening oder Mindestfläche · 2 Winkel prüfen · 3 lokal segmentieren (adaptiv oder Kanten) · 4 Breite prüfen

**Ausblick**

+ **VL 06:** Stufen 2, 3 und 8 – Entzerren, Draufsicht, Lage in der Spur
+ **Übung und Praktikum:** Bildknoten an Ihrer eigenen Aufnahme, Varianten ausprobieren, eigene Bildkorrektur und Spurerkennung zusammenstellen
+ **VL 08:** Objekterkennung, lernbasierte Verfahren
+ **VL 09:** RANSAC im Detail

************************************************************

    --{{1}}--
Vier Fälle zum Abschluss. Überlegen Sie für jeden, welches Werkzeug von heute hilft.

    --{{2}}--
Staub verschwindet mit einem Opening oder über die Mindestfläche. Die Haltelinie als Randlinie: Da fehlt die Winkelprüfung. Bei Streulicht hilft nur, was lokal entscheidet, adaptiv oder über Kanten. Und den Reflex entlarvt die Breite. In VL 06 geht es um die Stufen zwei, drei und acht: Woher kommt ein Bild, in dem eine Länge überall gleich lang ist, und wie weit steht der Roboter neben der Spurmitte?

## Aufgabe der Woche

**Brücke über Weihnachten – zwei Varianten an Ihrer eigenen Aufnahme vergleichen (Ergebnis für die Übung):**

1. Holen Sie Bilder aus Ihrer P-1-Aufnahme (`/camera/image_compressed`), darunter mindestens einen **selbst gewählten Testfall, den die Vorlesung nicht zeigt**.
2. Entwerfen Sie zwei Varianten für die Stufen 4 bis 6; mindestens eine verwendet ein Verfahren aus einer Tabelle „Weitere Verfahren“.
3. Wählen Sie alle Parameter (Schwellen, Kerngrößen, Merkmale) selbst und begründen Sie sie aus Ihren Bildern.
4. Markieren Sie je Bild eine Referenz, bewerten Sie beide Varianten mit einem Testskript und einer Metrik und sehen Sie sich je Variante und Bild das Kontrollbild an.
5. Selbstkontrolle auf der nächsten Folie bearbeiten.

+ Ihr Bild ist **keine** Draufsicht: Linien werden nach oben schmaler – woran das liegt, zeigt VL 06
+ Linienbreite messen: eine Bildzeile plotten (`plt.plot(grau[400, :])`) oder die Pixel über der Schwelle in `maske[400, :]` zählen – einmal unten, einmal oben im Bild; der Opening-Kern muss zur **schmalsten** Stelle passen

<details>
<summary>Hilfe: ein Bild aus der Aufnahme holen</summary>

```python
import sys
import numpy as np
import cv2
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage

ordner, nummer = sys.argv[1], int(sys.argv[2])          # Bag-Ordner, das wievielte Bild
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=ordner), rosbag2_py.ConverterOptions('', ''))
reader.set_filter(rosbag2_py.StorageFilter(topics=['/camera/image_compressed']))
n = 0
while reader.has_next():
    topic, daten, zeit = reader.read_next()
    n += 1
    if n == nummer:
        msg = deserialize_message(daten, CompressedImage)
        bild = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        cv2.imwrite('bild.png', bild)
        break
```

Aufruf nach `source /opt/ros/jazzy/setup.bash`: `python3 bild_aus_bag.py <bag-ordner> 100`

</details>

    --{{0}}--
Zwischen heute und Übung 4 liegen vier Wochen und Weihnachten. Entwerfen Sie deshalb an Ihrer eigenen Aufnahme zwei eigene Varianten, mindestens eine mit einem Verfahren, das wir heute nur benannt haben, und prüfen Sie sie an einem Testfall, den Sie sich selbst ausdenken. Ihr Bild ist noch keine Draufsicht; messen Sie die Linienbreite deshalb unten und oben im Bild. Bringen Sie Ihre Tabelle in Übung 4 mit.

**Zum Weiterlesen**

+ [OpenCV: Image Thresholding](https://docs.opencv.org/4.x/d7/d4d/tutorial_py_thresholding.html)
+ [OpenCV: Canny Edge Detection](https://docs.opencv.org/4.x/da/d22/tutorial_py_canny.html)
+ [OpenCV: Morphological Transformations](https://docs.opencv.org/4.x/d9/d61/tutorial_py_morphological_ops.html)
+ [OpenCV: Structural Analysis – `connectedComponentsWithStats`](https://docs.opencv.org/4.x/d3/dc0/group__imgproc__shape.html)
+ [OpenCV: Changing Colorspaces](https://docs.opencv.org/4.x/df/d9d/tutorial_py_colorspaces.html)
+ [NumPy: `linalg.eigh`](https://numpy.org/doc/stable/reference/generated/numpy.linalg.eigh.html) · [NumPy: `polyfit`](https://numpy.org/doc/stable/reference/generated/numpy.polyfit.html)
+ [vision_opencv: `cv_bridge`](https://github.com/ros-perception/vision_opencv)

### Selbstkontrolle: Von der Maske zur Linie

Ihr Knoten zeichnet den Schwerpunkt jeder Komponente mit `cv2.circle(dbg, (int(cz), int(cs)), 4, farbe)`, wobei `cz` die Zeile und `cs` die Spalte ist. Was sehen Sie im Kontrollbild?

[( )] eine Fehlermeldung, weil die Reihenfolge nicht stimmt
[(X)] Kreise an falschen Stellen, gespiegelt an der Geraden zeile = spalte – ohne Fehlermeldung
[( )] die Kreise an der richtigen Stelle, OpenCV ordnet die Werte selbst
***
OpenCV erwartet `(x, y) = (Spalte, Zeile)`. Vertauschte Werte sind gültige Zahlen und landen an der gespiegelten Stelle; liegen sie außerhalb, wird nichts gezeichnet.
***

Abends meldet Ihr Knoten fünf Striche statt zwei, und die Gerade der Mittellinie liegt deutlich daneben. Am Vormittag war alles richtig. Was ist die wahrscheinlichste Kette?

[(X)] feste Schwelle → Randlinie zerfällt in kurze Stücke → Stücke gelten als Striche → Gerade kippt
[( )] Opening zu klein → Staub gilt als Strich → Gerade kippt
[( )] JPEG-Kompression → Striche werden länger → Randlinie gilt als Strich
***
Weniger Licht senkt die Linie unter die feste Schwelle. Bruchstücke sind so kurz und schmal wie Striche und ziehen die Ausgleichsgerade zur Seite.
***

Ihre Kette mit Canny und Closing meldet die rechte Randlinie als „Fleck“, aber nur in Bildern mit Haltelinie. Was ist die wahrscheinlichste Ursache?

[( )] Canny findet die Randlinie nicht.
[(X)] Das Closing verbindet Haltelinie und Randlinie zu einer breiten Komponente.
[( )] Die Haltelinie verdeckt die Randlinie im Bild.
***
Die Haltelinie endet wenige Pixel vor der Randlinie. Ein Closing, dessen Kern größer ist als dieser Abstand, verschmilzt beide; die Komponente ist dann zu breit für eine Linie.
***

Im Vergleich der Varianten trifft B die Mittellinie fast immer, verschmilzt aber Haltelinie und Randlinie. Welche zusätzliche Kennzahl hätte das aufgedeckt?

[( )] die Rechenzeit je Bild
[(X)] ob die rechte Randlinie als eigene, schmale Komponente gefunden wird (z. B. Abstand ihrer Geraden zur wahren Randlinie)
[( )] der Median des Abstands zur wahren Mittellinie
***
Eine Kennzahl prüft nur, was sie misst. Wer nur die Mittellinie bewertet, sieht nicht, was mit Randlinie und Haltelinie geschieht.
***

Eine helle Komponente hat Fläche 820, Länge 38, Breite 22 und Winkel 10°. Ohne Breitenprüfung wäre sie ein Strich. Was ist sie vermutlich, und welches Merkmal entlarvt sie?

[( )] ein Strich, die Breite ist bei Strichen beliebig
[(X)] ein Fleck wie ein Reflex – die Breite ist dreimal so groß wie die einer Linie
[( )] eine Querlinie – die Fläche ist zu groß für einen Strich
***
Ein Strich ist etwa 7 px breit. 22 px Breite bei 38 px Länge ist kompakt: ein Reflex oder Papier.
***

    --{{0}}--
Fünf Fragen zur Selbstkontrolle: zur Reihenfolge der Koordinaten beim Zeichnen, zu einer Fehlerkette vom Licht bis zur Geraden, zu einer Schwäche der Kanten-Variante, zur Wahl einer Kennzahl und zur Breite als Merkmal.

## Zum Selbststudium: Glättungsfilter

Nicht Teil des Vortrags. Kanten (Sobel, Canny) stehen im Vortrag; VL 08 knüpft an beides an.

+ **Rauschen:** gaußsches Rauschen (jedes Pixel ein wenig daneben) und Salz-und-Pfeffer-Rauschen (einzelne Pixel ganz weiß oder schwarz)
+ **Faltung** wie beim Sobel-Kern, Beispiel Mittelwertfilter 3 × 3:

$$
\frac{1}{9}\left(\begin{matrix} 10 & 20 & 30 \\ 15 & 25 & 35 \\ 20 & 30 & 40 \end{matrix}\right) \rightarrow \frac{225}{9} = 25
$$

+ am Rand fehlen Nachbarn: Bild verkleinern, mit Nullen auffüllen oder spiegeln

$$
K_\text{Gauß} = \frac{1}{16}\left(\begin{matrix} 1 & 2 & 1 \\ 2 & 4 & 2 \\ 1 & 2 & 1 \end{matrix}\right)
$$

```python -hilfe.py
import urllib.request
import numpy as np
import cv2

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/daten/"

def lade(name="szene_hell.png"):
    """Erzeugte Draufsicht als Graubild laden: 200 Zeilen x 280 Spalten, uint8."""
    roh = urllib.request.urlopen(QUELLE + name).read()
    return cv2.imdecode(np.frombuffer(roh, np.uint8), cv2.IMREAD_GRAYSCALE)

def zeige(name, *kacheln):
    """Bilder mit Titel als eine PNG-Datei speichern, höchstens drei je Reihe:
    zeige("x.png", ("Titel", bild), ("Titel 2", bild2), ...)"""
    teile = []
    for titel, b in kacheln:
        b = np.asarray(b)
        if b.dtype != np.uint8:                               # z. B. float, bool, int32
            b = b.astype(np.float64)
            b = (255 * (b - b.min()) / max(b.max() - b.min(), 1e-9)).astype(np.uint8)
        if b.ndim == 2:
            b = cv2.cvtColor(b, cv2.COLOR_GRAY2BGR)
        if b.shape[1] <= 300:                                 # kleine Bilder vergrößern
            b = cv2.resize(b, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        kopf = np.full((26, b.shape[1], 3), 255, np.uint8)
        text = titel.translate(str.maketrans({"ä": "ae", "ö": "oe", "ü": "ue", "ß": "ss", "Ä": "Ae", "Ö": "Oe", "Ü": "Ue"}))
        cv2.putText(kopf, text, (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        teile.append(np.vstack([kopf, b]))
    reihen = []
    for i in range(0, len(teile), 3):
        reihe = teile[i:i + 3]
        h = max(t.shape[0] for t in reihe)
        reihe = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 8, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for t in reihe]
        reihen.append(np.hstack(reihe))
    w = max(r.shape[1] for r in reihen)
    reihen = [cv2.copyMakeBorder(r, 0, 8, 0, w - r.shape[1], cv2.BORDER_CONSTANT, value=(255, 255, 255)) for r in reihen]
    cv2.imwrite(name, np.vstack(reihen))
```
```python glaetten.py
import numpy as np
import cv2
from hilfe import lade, zeige

grau = lade()
rng = np.random.default_rng(0)
rauschen = "gauss"                                         # ausprobieren: "salz"
if rauschen == "gauss":
    verrauscht = np.clip(grau + rng.normal(0, 25, grau.shape), 0, 255).astype(np.uint8)
else:                                                      # 2 % der Pixel zufällig schwarz oder weiß
    verrauscht = grau.copy()
    p = rng.random(grau.shape)
    verrauscht[p < 0.01] = 0
    verrauscht[p > 0.99] = 255

box    = cv2.blur(verrauscht, (5, 5))                      # Mittelwert
gauss  = cv2.GaussianBlur(verrauscht, (5, 5), sigmaX=1.0)  # Mitte zählt mehr
median = cv2.medianBlur(verrauscht, 5)                     # Median statt Mittelwert
bilat  = cv2.bilateralFilter(verrauscht, d=9, sigmaColor=75, sigmaSpace=75)   # glättet, schont Kanten

zeige("glaetten.png", (f"verrauscht ({rauschen})", verrauscht), ("Box 5x5", box), ("Gauss 5x5", gauss),
      ("Median 5", median), ("bilateral", bilat))
```
@opencv

**Ausprobieren:** `rauschen = "salz"` – welcher Filter entfernt die Punkte, welcher verschmiert sie nur?

<!-- data-type="none" -->
| Filter | gegen gaußsches Rauschen | gegen Salz und Pfeffer | Kanten |
| :----- | :----------------------- | :--------------------- | :----- |
| Box, Gauß | gut                   | mäßig                  | verwischt |
| Median | gut                      | sehr gut               | bleiben scharf |
| bilateral | gut                   | mäßig                  | bleiben scharf |

+ Median: Werte 10 15 20 20 **30** 30 40 50 255 → 30, der Ausreißer 255 fällt heraus
+ bilateral: Nachbar zählt nur, wenn er nah **und** ähnlich hell ist

    --{{0}}--
Jedes Kamerabild ist verrauscht. Glättungsfilter sind Faltungen wie der Sobel-Kern, nur mit positiven Gewichten. Der Gaußfilter gewichtet die Mitte stärker und verwischt weniger als der einfache Mittelwert, aber er verwischt. Der Medianfilter sortiert die Nachbarschaft und nimmt den mittleren Wert; ein einzelner Ausreißer fällt heraus. Der bilaterale Filter mittelt nur über Nachbarn, die nah und zugleich ähnlich hell sind, und erhält so die Kanten.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Ein Bild enthält vereinzelte ganz weiße Pixel (Salz-und-Pfeffer-Rauschen). Welcher Filter entfernt sie, ohne die Linienkanten zu verwischen?

[( )] Gaußfilter 5 × 5
[(X)] Medianfilter 5 × 5
[( )] Mittelwertfilter 5 × 5
***
Der Median sortiert die Nachbarschaft; ein einzelner Ausreißer landet am Rand der Liste. Gauß und Mittelwert verteilen ihn auf die Umgebung.
***

</details>

<!-- kurslandkarte:ausblick-start -->

--------------------------------------------------------------------------------

**🗺️ Nächster Halt:** VL 06 · Kamera + Draufsicht (Do 10.12. · 16:15–17:45) – Sie schließen von einem Pixel auf eine Richtung in der Welt – dafür muss die Kamera kalibriert sein. [Auf der Kurslandkarte ansehen](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=06)

<!-- kurslandkarte:ausblick-ende -->
