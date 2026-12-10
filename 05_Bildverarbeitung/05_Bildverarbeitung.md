<!--

author:   Sebastian Zug & Georg Jäger & Claude Code (Opus 5.5) mit LiaScript Teaching-Agent
email:    sebastian.zug@informatik.tu-freiberg.de & Georg.Jaeger@informatik.tu-freiberg.de
version:  0.5.1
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
| **Inhalte:**         | `Grundschema der Sensorverarbeitung, Kamera-Pipeline, fünf Fragen an den Kameratreiber, Bild als Matrix, Schwellwert, Kanten, Morphologie, Zusammenhangskomponenten, Formmerkmale, Ausgleichsgerade, Varianten vergleichen` |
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
Bevor wir zur Kamera kommen, ein Schritt zurück. Was wir mit der Odometrie gemacht haben, war schon eine Verarbeitungskette: Der Treiber misst Radwinkel, mit Radradius und Spurweite wird daraus eine Geschwindigkeit im Frame des Roboters, die Integration fasst sie zur Pose zusammen, und heraus kommt odom. Dasselbe Grundschema hat jeder Sensor, den wir behandeln: messen, korrigieren, in Einheit und Frame des Roboters bringen, filtern, zu einem Modell zusammenfassen und daraus eine Größe ableiten, mit der der Roboter etwas anfangen kann. Quer dazu steht das Prüfen. Die Kamera unterteilt diese Stufen heute und morgen feiner, der LiDAR in VL 07 ebenso. Die Tabelle ist Ihre Landkarte für die nächsten drei Vorlesungen.

    --{{1}}--
Zwei Unterschiede sollten Sie im Kopf behalten. Bei Encoder und IMU fasst Stufe fünf Werte über die Zeit zusammen, und zwar durch Aufsummieren von Schritten, also Integration. Darum wachsen dort Fehler, das war die Drift. Mitteln über die Zeit wäre etwas anderes, das macht Rauschen kleiner, wie in VL 04. Bei Kamera und LiDAR fasst Stufe fünf die Pixel oder Punkte eines einzigen Bilds oder Scans zusammen. Ein Fehler bleibt dann in diesem Bild und wächst nicht weiter. Und manche Stufen sind fast leer: Den Radwinkel filtert beim Encoder niemand. Das ist in Ordnung, solange es eine Entscheidung ist und kein Versehen.

## Leitfrage: Welche Pixel gehören zur Mittellinie?

**Frage an Sie:** Alle Linien sind gleich weiß. Woran erkennt Ihr Programm, welche Pixel zur Mittellinie gehören?

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: flex-start;">

<div style="flex: 1; min-width: 280px;">

![Kamerabild schräg nach vorn auf eine Fahrbahn: rechte Randlinie zum Bildrand hin gebogen, gestrichelte Mittellinie, deren Striche nach oben kleiner werden, quer eine Haltelinie, ein Lichtreflex, ein großes Papierschnipsel unten und Staubkörner](images/szene_roh.png "Was die Kamera liefert: Rohbild, 480 Zeilen × 640 Spalten (erzeugt, Kamera wie in VL 06, P 2 und P 3).")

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
Im Rohbild ist das schwerer, als es aussieht. Die Linse biegt gerade Linien, am Bildrand am stärksten: Die rechte Randlinie ist in Wirklichkeit gerade. Die Perspektive macht alles, was weiter weg liegt, schmaler und kürzer. Ein Strich der Mittellinie ist unten im Bild viel größer als oben, und das Papierschnipsel wirkt länger als ein Strich, obwohl es in Wirklichkeit kürzer ist. In Fahrtrichtung schrumpfen Längen sogar schneller als Breiten. Jede Breite oder Länge in Pixeln hinge also von der Lage im Bild ab. Rechts sehen Sie dieselbe Szene von oben: Die Linien sind gerade, parallel und überall gleich breit. Daran rechnen wir heute. Diese Draufsicht ist allerdings idealisiert. Nah am Roboter sieht die echte Kamera nur einen schmalen Streifen, direkt vor den Rädern womöglich gar nichts; die Ecken bleiben dort schwarz. Das sehen Sie morgen.

    {{2}}
************************************************************

**Die Kamera-Pipeline** – heute 1, 4–7 und Prüfen (orange), 2, 3 und 8 morgen in VL 06 (blau)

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

+ 2 + 3 machen aus dem Rohbild die Draufsicht – morgen in VL 06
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

<!-- data-type="none" -->
| Frage (VL 04) | Laborkamera: `/camera/image_compressed` | woher |
| :------------ | :-------------------------------------- | :---- |
| Wie oft? | ≈ 20 Hz (gemessen 20,5 Hz), JPEG 640 × 480, ≈ 100 kB je Bild | `ros2 topic hz`, Laboraufnahme |
| Wann gestempelt? | Stempel im 33-ms-Raster, 41 von 644 laufen rückwärts; Empfang − Stempel ≈ 400 ms (nur bei abgeglichenen Uhren) | `header.stamp`, `ros2 topic delay` |
| Einheit, Frame? | Pixel, `frame_id: camera` – kein `_optical_frame`; Pixel → Meter erst mit $K$, $D$, $H$ (VL 06) | `header.frame_id`, tf-Baum |
| gemessen oder geschätzt? | Belichtung, Weißabgleich und JPEG entscheidet die Kamera selbst (Integrationsebene) | Kameraeinstellungen |
| Wie unsicher? | kein Unsicherheitsfeld im Bild; `/camera/camera_info` leer ($K = 0$) | `ros2 topic echo --once` |

+ roh $640 \cdot 480 \cdot 3\,\text{B} \cdot 20\,\text{Hz} \approx 147\,\text{Mbit/s}$ – als JPEG ≈ 16 Mbit/s
+ `cv_bridge` dekodiert zum bekannten Array; Ergebnisse übernehmen `msg.header` – den Knoten bauen Sie in Ü 4

    --{{0}}--
Die Odometrie war eine Schätzung, die als Messung aussah. Bevor wir Pixel verarbeiten, stellen wir der Kamera dieselben fünf Fragen wie in VL 04 jedem Treiber. Die Laborkamera liefert etwa zwanzig Bilder pro Sekunde als JPEG, roh wären es knapp hundertfünfzig Megabit pro Sekunde, komprimiert etwa ein Neuntel. Die Zeitstempel liegen in einem Raster von dreiunddreißig Millisekunden, und einige laufen sogar rückwärts. Beim Empfang ist ein Bild rund vierhundert Millisekunden alt, sofern die Uhren abgeglichen sind. Der Frame heißt einfach camera und steht vermutlich nicht im URDF, wie beim laser des LiDAR. Die Einheit ist das Pixel; Meter werden daraus erst mit der Kalibrierung von morgen. Gemessen ist weniger, als es scheint: Belichtung, Weißabgleich und Kompression entscheidet die Kamera selbst, bevor ein Byte das Topic erreicht. Und eine Unsicherheit steht nirgends, selbst camera_info ist leer. cv_bridge packt das Bild zum bekannten Array aus, und Ergebnisse tragen den Header des Eingangsbilds. Den Knoten bauen Sie in Übung 4; das Gerüst steht schon hier zum Aufklappen.

<details>
<summary>🔧 <b>Für Ü 4:</b> Bildknoten, Nachrichtentypen, Werkzeuge (zum Aufklappen)</summary>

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
+ rqt Image View braucht für `/camera/image_compressed` `image_transport republish` (Ü 4); das Kontrollbild oben folgt dem Namensmuster `<basis>/compressed`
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
maske = hell.astype(np.uint8) * 255      # OpenCV erwartet Masken als uint8 mit 0 und 255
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
Der Gradientenbetrag zeigt breite, helle Säume um jede Markierung. Canny macht daraus saubere Kantenlinien in vier Schritten. Erst glätten, dann den Gradienten mit Sobel. Das Glätten gehört zum Verfahren, die OpenCV-Funktion erledigt es aber nicht selbst; bei echten Bildern gehört deshalb ein Gaußfilter davor. Unsere erzeugte Draufsicht ist bereits weich, deshalb fehlt er hier. Dann die Non-Maximum-Suppression: Quer zur Kante behalten wir nur das Pixel mit dem größten Betrag, die Kante wird ein Pixel dünn. Zuletzt zwei Schwellen. Was über der oberen liegt, ist sicher eine Kante. Was zwischen beiden liegt, zählt nur, wenn es an einer sicheren Kante hängt. So bleiben schwache Stücke einer echten Linie erhalten, einzelne Rauschpunkte nicht. Und der Reflex? Sein Rand ist weich, die Ableitung klein, Canny findet fast nichts.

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

+ Maske nach dem Schwellwert: **30** zusammenhängende Flächen – erwartet etwa **9**
+ **Nachbarschaftsoperation:** jedes Pixel mit seinem Umfeld

$$
\text{Erosion: } \min_{(i,j) \in \text{Kern}} m(z+i,\ s+j) \qquad
\text{Dilatation: } \max_{(i,j) \in \text{Kern}} m(z+i,\ s+j)
$$

![Drei Pixelraster 11 mal 13: die Maske mit einer drei Pixel breiten Linie mit einer Lücke, einem einzelnen Störpixel und einem kleinen Quadrat; nach der Erosion bleiben nur dünne Reste der Linie und ein Pixel des Quadrats, das Störpixel ist weg; nach der Dilatation sind alle Formen um ein Pixel gewachsen, die Lücke ist zu](images/morph_raster_1.png "Erosion und Dilatation mit einem 3 × 3-Kern: Minimum und Maximum über das Fenster (erzeugte Darstellung).")

    --{{0}}--
Die Maske hat dreißig Flächen statt neun, der Rest ist Staub. Stufe fünf räumt auf, wieder mit einer Nachbarschaftsoperation wie beim Sobel-Kern: Ein Fenster wandert über das Bild, nur nehmen wir jetzt keine gewichtete Summe. Die Erosion nimmt das Minimum: Ist ein Nachbar schwarz, wird das Pixel schwarz, jede Form verliert eine Randschicht. Die Dilatation nimmt das Maximum, jede Form wächst. Was bleibt nach einer Erosion mit drei mal drei von einem Staubkorn aus zwei mal zwei Pixeln, und was von einer sieben Pixel breiten Linie?

### Opening und Closing

![Drei Pixelraster: die Maske; nach dem Opening ist das Störpixel verschwunden, Linie und Quadrat haben ihre alte Form; nach dem Closing ist die Lücke in der Linie geschlossen, das Störpixel aber noch da](images/morph_raster_2.png "Opening und Closing mit 3 × 3: Erosion und Dilatation hintereinander (erzeugte Darstellung).")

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

for name, m in [("Maske", maske), ("Opening", offen), ("Closing", zu)]:
    print(f"{name:8s} {cv2.connectedComponents(m)[0] - 1:3d} Flächen")
zeige("morphologie.png", ("Maske", maske), (f"Opening {k}x{k}", offen), (f"Closing {k}x{k}", zu))
```
@opencv

**Ausprobieren:** Ab welchem k verschwinden Fahrbahnlinien? Erst schätzen, dann k = 5, 7, 9 einsetzen. Bei k = 7 – genau die Linienbreite – steigt die Zahl der Flächen: Warum?

+ Opening entfernt helle Flecken, in die der Kern nicht passt
+ Closing schließt dunkle Lücken, schmaler als der Kern – auch die Lücke zwischen zwei Kanten

    --{{0}}--
Das Staubkorn ist weg, die Linie nur schmaler. Dilatieren wir danach mit demselben Kern, bekommen die Formen ihre Größe zurück, Verschwundenes bleibt weg. Das ist das Opening. Umgekehrt heißt es Closing: Es schließt schmale Lücken, etwa eine abgeriebene Stelle oder den Raum zwischen den beiden Kanten einer Linie.

### Die Kerngröße wählen

+ Opening: Störung < Kern, deutlich kleiner als die Linienbreite (7 px; schräge Linien sind in Pixeln schmaler) → hier 3 × 3
+ Closing: Kern < Lücke, die erhalten bleiben soll – Strichlücke 40 px
+ Closing für Kanten: Lücke zwischen den beiden Kanten einer Linie (6 px) < Kern ≤ Lücke Haltelinie–Randlinie (6 px) – gefordert 6 < k ≤ 6: unmöglich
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

**Ausprobieren:** Mit `connectivity=4` – mehr oder weniger Flächen? Wo trennt sich etwas?

    --{{0}}--
OpenCV zerlegt die Maske mit einem Aufruf: Anzahl, Label-Bild, die Tabelle stats und die Schwerpunkte. Label null ist der Hintergrund; wer die Schleife bei null beginnt, hält den Boden für eine riesige Linie. In stats stehen Rahmen und Fläche, Rahmenecke und Schwerpunkt kommen als x und y. Für eine einzelne Komponente bauen wir wieder eine Maske: labels gleich i.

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

**Ausprobieren:** Nach der Hörsaalaufgabe die Labels 1–9 durchrechnen und Ihre Zuordnung prüfen.

************************************************************

    --{{0}}--
Nehmen wir die beiden Komponenten aus unserer Szene, Strich und Papier: Ihre Diagonale ist gleich, denn der Rahmen kennt nur die äußersten Pixel. Wir wollen wissen, in welche Richtung sich die Pixel erstrecken und wie weit sie quer dazu streuen.

    --{{1}}--
Wir betrachten die Pixelkoordinaten als Punktwolke und fassen ihre Streuung in einer zwei mal zwei Matrix zusammen, der Kovarianzmatrix. Auf der Diagonale stehen die Varianzen, seitlich und in Fahrtrichtung. Daneben die Kovarianz: Sie ist betragsmäßig groß, wenn mit wachsender Zeile auch die Spalte wächst oder fällt, sie misst also die Schräglage. Es ist dieselbe Kovarianz wie in den Nachrichtenfeldern aus VL 04, nur beschreibt sie hier die Form der Pixelmenge, nicht die Unsicherheit einer Messung. Die orange Ellipse zeichnet diese Streuung. Ihre lange Achse zeigt in die Richtung der größten Streuung. Mathematisch ist das der Eigenvektor zum größten Eigenwert, und der Eigenwert ist die Varianz in dieser Richtung.

    --{{2}}--
Liegen die Pixel gleichmäßig auf einer Strecke der Länge L, ergibt das Integral L Quadrat durch zwölf. Also ist die Länge die Wurzel aus zwölfmal dem großen Eigenwert, die Breite dasselbe mit dem kleinen. Probe: Zwölf mal vier ist achtundvierzig, die Wurzel knapp sieben, genau die Linienbreite. Jetzt trennen sich die beiden: Strich vierzig mal sieben, Papier sechsundzwanzig mal zwanzig. Die Hauptachse liefert noch den Winkel zur Fahrtrichtung. Die Formel gilt für rechteckige Flächen; für einen runden Fleck wie den Reflex liefert sie etwa siebenundachtzig Prozent des Durchmessers – für das Einteilen genügt das.

### Einteilen: Aufgabe im Hörsaal

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: flex-start;">

<div style="flex: 3; min-width: 300px;">

**Aufgabe:** Teilen Sie die sechs Komponenten ein. Was ist was?

<!-- data-type="none" -->
| Komponente | Fläche (px) | Länge (px) | Breite (px) | Winkel |
| :--------: | ----------: | ---------: | ----------: | -----: |
| A          | 688         | 69         | 10,0        | 84°    |
| B          | 279         | 40         | 7,0         | 6°     |
| C          | 901         | 37         | 23,6        | 60°    |
| D          | 21          | 5          | 4,5         | –      |
| E          | 1405        | 201        | 7,0         | 6°     |
| F          | 517         | 26         | 19,9        | 66°    |

Zur Auswahl: Strich · Randlinie · Haltelinie · Papier · Reflex · Staub

**Szenenwerte** (nur diese erzeugte Szene): Linienbreite 7 px · Strichlänge 40 px · Mindestfläche 50 px

**Klassen dieser Regel**

+ Störung: zu klein · Fleck: zu breit für eine Linie
+ Querlinie: quer zur Fahrtrichtung · Stummel: am Bildrand abgeschnittener oder zerfallener Rest, zu unsicher für die Gerade

</div>

<div style="flex: 2; min-width: 240px;">

**Eine mögliche Regel** – relativ zu den Fahrbahnmaßen

```mermaid @mermaid
flowchart TD
  Q1{"Fläche < Mindestfläche?"} -->|ja| ST["Störung"]
  Q1 -->|nein| Q2{"Breite > 2 × Linienbreite?"}
  Q2 -->|ja| FL["Fleck"]
  Q2 -->|nein| Q3{"Winkel ≥ 45°?"}
  Q3 -->|ja| QL["Querlinie"]
  Q3 -->|nein| Q4{"Länge < 0,6 × Strichlänge?"}
  Q4 -->|ja| SM["Stummel"]
  Q4 -->|nein| Q5{"Länge ≤ 1,5 × Strichlänge?"}
  Q5 -->|ja| SR["Strich"]
  Q5 -->|nein| RL["Randlinie"]
```

</div>

</section>

    {{1}}
************************************************************

<!-- data-type="none" -->
| A | B | C | D | E | F |
| :-: | :-: | :-: | :-: | :-: | :-: |
| Haltelinie → Querlinie | Strich | Reflex → Fleck | Staub → Störung | Randlinie | Papier → Fleck |

+ für diese erzeugte Szene: Fläche < 50 px · Breite > 14 px · Länge < 24 px · Länge ≤ 60 px
+ ohne Breite: Papier (66°) und Reflex (60°) wären Querlinien
+ Winkel vor der Länge: bei 65 % Licht franst die Haltelinie auf 50 px aus – sonst ein „Strich“

> [!IMPORTANT]
> **Merke:** Mittel- und Randlinie unterscheidet man nicht an der Helligkeit, sondern an der Form: Fläche, Länge, Breite und Winkel jeder Zusammenhangskomponente.

************************************************************

    --{{0}}--
Jetzt Sie, drei Minuten, gern zu zweit. Vor Ihnen stehen die Merkmale von sechs Komponenten aus unserem Bild. Ordnen Sie zu. Daneben steht eine mögliche Regel. Ihre Schwellen sind relativ zu den Maßen der Fahrbahn formuliert; die Werte dieser erzeugten Szene stehen unter der Tabelle. Prüfen Sie, ob die Regel zu denselben Antworten kommt wie Ihr Auge.

    --{{1}}--
D ist zu klein, Staub. C und F sind breiter als jede Linie, Reflex und Papier. A steht fast quer, die Haltelinie. B ist vierzig mal sieben, ein Strich, E zweihundert lang und längs, die Randlinie. In Pixeln heißt die Regel für diese erzeugte Szene: Fläche unter fünfzig, Breite über vierzehn, Stummel unter vierundzwanzig, Strich bis sechzig Pixel. Für Ihre Kamera und Ihre Ansicht gelten andere Zahlen. Die Reihenfolge ist nicht beliebig: Bei schwachem Licht franst die Haltelinie auf fünfzig Pixel aus und ginge ohne vorherige Winkelprüfung als Strich durch. Damit ist die Leitfrage beantwortet: Die Helligkeit trennt Markierung und Boden, unterscheiden können wir die Markierungen nur an ihrer Form.

### Einteilung als Code

```python
laenge, breite, winkel = hauptachse(labels, i)          # Funktion aus dem Block „Orientierung“
if winkel >= 45:                                         # eine Regel: quer zur Fahrtrichtung
    klasse[i] = 'Querlinie'
```

+ Merkmale, Reihenfolge und Schwellen wählen Sie selbst – und begründen sie
+ Schwellen hängen von Maßstab und Ansicht ab: in der Draufsicht fest, im Schrägbild je Zeile
+ prüfen an Testfällen statt raten → „Varianten vergleichen“

    --{{0}}--
Im Code wird aus jeder Frage des Entscheidungswegs eine Bedingung, hier nur die Winkelprüfung. Welche Merkmale Sie nehmen, in welcher Reihenfolge und mit welchen Schwellen, entscheiden Sie in Ihrem Team. Begründen Sie die Werte aus den Maßen der Strecke und prüfen Sie sie an Testfällen; wie das geht, zeigen wir gleich.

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

Eine Komponente hat Fläche 600, Länge 75, Breite 8, Winkel 4°. Was ergibt die Regel aus der Hörsaalaufgabe?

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
n, labels, stats, centroids = cv2.connectedComponentsWithStats(offen, connectivity=8)

striche = [3, 7]                       # von Hand gewählt – in P 3 liefert Ihre Einteilung diese Liste
zeilen, spalten = np.nonzero(np.isin(labels, striche))
a, b = np.polyfit(zeilen, spalten, 1)  # spalte = a · zeile + b
print(f"spalte = {a:.3f} · zeile + {b:.1f}")
print(f"direkt vor dem Roboter (Zeile 199): Spalte {np.polyval([a, b], 199):.1f}")

dbg = cv2.cvtColor(grau, cv2.COLOR_GRAY2BGR)
dbg[np.isin(labels, striche)] = (0, 165, 255)
oben, unten = (int(np.polyval([a, b], 0)), 0), (int(np.polyval([a, b], 199)), 199)
cv2.line(dbg, oben, unten, (255, 255, 255), 1)   # Punkte als (Spalte, Zeile)
zeige("kontrollbild.png", ("Striche + Gerade", dbg))
```
@opencv

**Ausprobieren:** Nehmen Sie das Papier (Label 8) dazu. Erst schätzen: Wie weit wandert die Gerade direkt vor dem Roboter?

+ kleinste Fehlerquadrate: $\sum_k \big(s_k - (a\,z_k + b)\big)^2 \to \min$
+ Querlinie: Gerade sinnlos → Schwerpunkt aus `centroids`

    --{{0}}--
Stufe sieben macht aus Pixeln eine Linie. np.polyfit legt eine Ausgleichsgerade durch alle Strichpixel, so dass die Summe der quadrierten Abweichungen am kleinsten wird. Für die Haltelinie genügt der Schwerpunkt. Auffällig ist nur: Wir machen die Spalte zur Funktion der Zeile.

### Warum `spalte = f(zeile)`?

![Zwei Draufsichten einer geraden Fahrbahn mit denselben blau markierten Strichpixeln: links die Gerade spalte gleich f von zeile, sie liegt genau auf den Strichen; rechts die Gerade zeile gleich f von spalte, sie liegt waagerecht quer über dem Bild](images/gerade_richtung.png "Roboter fährt genau geradeaus: dieselben Pixel, zwei Ansätze (erzeugte Darstellung).")

+ zu jeder Zeile **eine** Spalte – `polyfit` misst Abstände nur in der abhängigen Größe
+ Zeile wächst nach hinten, Spalte nach rechts (VL 06): $x = 0{,}62\,\text{m} - \text{zeile} \cdot 2{,}5\,\text{mm}$, $y = (140 - \text{spalte}) \cdot 2{,}5\,\text{mm}$
+ → `spalte = f(zeile)` ist $y = f(x)$ in `base_footprint`

    --{{0}}--
Fährt der Roboter geradeaus, stehen die Striche senkrecht. Zu jeder Zeile gehört eine Spalte, zu einer Spalte aber die ganze Linie, und polyfit liefert dann eine waagerechte Gerade quer durchs Bild. polyfit misst Fehler nur in der abhängigen Größe, die muss quer zur Linie liegen. In Roboterkoordinaten ist das y als Funktion von x, die Abweichung zur Seite über dem Weg nach vorn.

### Ein Ausreißer verschiebt die Gerade

**Frage an Sie:** Ein Stück der Randlinie (rot) wurde fälschlich als Strich eingeteilt. Wohin wandert die Gerade?

    {{0-1}}
************************************************************

![Draufsicht mit blau markierten Strichpixeln der Mittellinie und einem rot markierten Stück der rechten Randlinie](images/gerade_ausreisser_1.png "Zwei Striche, ein Stummel und ein falsch eingeteiltes Randlinienstück (erzeugte Darstellung).")

************************************************************

    {{1}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 3; min-width: 300px;">

![Wie zuvor mit zwei Geraden: gestrichelt blau nur durch die Striche, sie liegt auf der Mittellinie; orange mit dem Randlinienstück, sie liegt etwa ein Drittel des Wegs zur Randlinie daneben](images/gerade_ausreisser_2.png "Ein falsches Stück zieht die Gerade um 26 bis 32 px zur Seite (erzeugte Darstellung).")

</div>

<div style="flex: 2; min-width: 260px;">

+ Mittel- und Randlinie: 88 px = 22 cm auseinander
+ Versatz 26–32 px = 6,5–8 cm – ein Drittel des Wegs zur Randlinie
+ im Fit: 837 Pixel = 555 Strichpixel + 282 vom Randstück
+ **Konsens zählen:** Pixel senkrecht höchstens 4 px neben der Geraden
  + verschobene Gerade: 0 von 837
  + Kandidat durch nur einen Strich: 548

</div>

</section>

************************************************************

    --{{0}}--
Erinnern Sie sich an die Bruchstücke der Randlinie bei schwachem Licht? Nehmen wir an, ein solches Stück ist als Strich durchgegangen. Es hat halb so viele Pixel wie beide Striche zusammen und liegt zweiundzwanzig Zentimeter weiter rechts. Wohin wandert die Gerade?

    --{{1}}--
Sie wandert sechseinhalb bis acht Zentimeter nach rechts, ein Drittel des Wegs zur Randlinie, und liegt auf keiner Linie mehr. Die Ausgleichsgerade ist ein gewichteter Mittelwert, jedes Pixel zieht mit: 282 von 837 Pixeln liegen 88 Pixel daneben, 282 durch 837 mal 88 sind knapp dreißig Pixel. Weil das Randstück fast parallel liegt, verschiebt sich die Gerade nur; läge der Ausreißer an einem Ende, würde sie sich auch drehen. Wie beim Sigma in VL 04 ziehen wenige weite Werte den Mittelwert, und robust wird es, wenn wir zählen statt mitteln: Wir legen eine Kandidatengerade zum Beispiel durch nur einen Strich und zählen die Pixel, die höchstens vier Pixel daneben liegen. Dieser Kandidat sammelt fünfhundertachtundvierzig Unterstützer, die verschobene Gerade keinen.

### Weitere Verfahren: Linienmodell

<!-- data-type="none" -->
| Verfahren – so funktioniert’s | Stärke | Schwäche | wann sinnvoll |
| :-------- | :----- | :------- | :------------ |
| **RANSAC** – zufällige Minimalstichproben, Kandidat mit dem größten Konsens gewinnt | ignoriert Ausreißer | zufällig; Toleranz und Zahl der Versuche wählen | wenn Fehleinteilungen vorkommen (VL 09) |
| **Hough-Gerade** – siehe Stufe 6, liefert direkt Geraden (`cv2.HoughLines`) | mehrere Geraden zugleich, robust gegen Lücken | nur Geraden; Genauigkeit hängt vom Winkelraster ab | Kantenbild mit mehreren Linien |
| **Parabel oder Spline** – Polynom höheren Grades (`np.polyfit(..., 2)`) | folgt Kurven | braucht lange Stücke, schwingt an den Enden | Kurven |
| **Tracking** – Modell des letzten Bildes als Startwert und Suchbereich, später mit Kalman-Filter (VL 10/11) | glättet, überbrückt Lücken | reagiert träge, ein Fehler kann sich festsetzen | Fahrt: bei ≈ 20 Hz und 0,22 m/s ≈ 1,1 cm je Bild (VL 04) |

**Brücke zu Stufe 8**

+ die Gerade beschreibt die Mittellinie, nicht die Spurmitte – welche Linie zur eigenen Spur gehört und wie daraus die Lage folgt: Stufe 8, morgen
+ in einer Strichlücke das Modell auswerten (`np.polyval`), nicht Pixel ablesen

    --{{0}}--
Aus der Konsens-Idee wird in VL 09 RANSAC. Daneben gibt es die Hough-Gerade, Parabeln oder Splines für Kurven und das Verfolgen der Linie über mehrere Bilder. Bei zwanzig Bildern pro Sekunde und 0,22 Metern pro Sekunde fährt der Roboter rund 1,1 Zentimeter je Bild, das kennen Sie aus VL 04. Die Linie ändert sich von Bild zu Bild also kaum, das letzte Ergebnis ist eine gute Vorhersage. Und noch eine Brücke: Unsere Gerade beschreibt die Mittellinie, nicht die Spurmitte. Welche Linie zu Ihrer Spur gehört und wie daraus die Lage folgt, ist Stufe acht, morgen. Wo gerade eine Strichlücke ist, werten Sie dafür das Modell aus, statt nach Pixeln zu suchen.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Der Roboter fährt genau geradeaus, die Mittellinie steht senkrecht in der Draufsicht. Welcher Aufruf liefert eine brauchbare Gerade?

[(X)] `np.polyfit(zeilen, spalten, 1)`
[( )] `np.polyfit(spalten, zeilen, 1)`
***
Zu jeder Zeile gehört eine Spalte, aber nicht umgekehrt. `polyfit` misst Abweichungen in der abhängigen Größe; die muss quer zur Linie liegen.
***

Ein falsch eingeteiltes Stück der Randlinie geht in die Ausgleichsgerade ein. Was passiert?

[( )] fast nichts, ein Stück unter vielen fällt kaum ins Gewicht
[(X)] die Gerade wird deutlich zum Ausreißer hingezogen – verschoben, und gedreht, wenn er an einem Ende liegt
[( )] `np.polyfit` erkennt den Ausreißer und ignoriert ihn
***
Kleinste Quadrate mitteln: Weit entfernte Pixel ziehen sogar besonders stark, weil ihr Abstand quadriert eingeht.
***

</details>

## Varianten vergleichen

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

+ **Kontrollbild:** was der Knoten erkannt hat, als eigenes Topic
+ **Testfälle:** normal, Licht 65 %, Streulicht + weicher Schatten, harter Schatten – Reflex, Haltelinie, Papier in jedem Bild
+ **Kennzahl:** seitlicher Abstand zur wahren Mittellinie, gemittelt über alle Zeilen; Treffer, wenn unter 4 px (1 cm)

<!-- data-type="none" -->
| 20 erzeugte Bilder je Fall, Fahrbahn −8° … 8° gedreht | A: Otsu + Opening | B: Canny + Closing 7 × 7 |
| :---------------------- | :-----------------: | :-----------------: |
| normal                  | 20 / 20 (0,1 mm)    | 19 / 20 (0,9 mm)    |
| Licht 65 %              | 20 / 20 (0,2 mm)    | 20 / 20 (0,6 mm)    |
| Streulicht + weicher Schatten | 13 / 20 (0,4 mm) | 20 / 20 (1,1 mm)    |
| harter Schatten         | 16 / 20 (0,1 mm)    | 19 / 20 (0,9 mm)    |
| Rechenzeit je Bild (Median, Laptop) | 2 ms    | 6 ms                |

Treffer, in Klammern Median des Abstands · danach jeweils dieselben Stufen 6 und 7

+ Streulicht: A findet in 7 von 20 Bildern gar keine Mittellinie – die übrigen 13 sind Treffer
+ harter Schatten: B findet an der Schattengrenze eine Kante; sie verschmilzt mit Haltelinie und Randlinie – die Mittellinie bleibt, die Randlinie ist weg
+ eine Kennzahl prüft nur, was sie misst – solche Verschmelzungen zeigt nur das Kontrollbild
+ echte Bilder: je Testbild 2–3 Punkte der Linie von Hand markieren → Referenz
+ Abstand ≈ 0,1 mm an erzeugten Bildern = Genauigkeit der Rechnung **unter Idealbedingungen** – am Roboter begrenzen Kalibrierung und $H$ die Genauigkeit (VL 06)

![Zwei Kontrollbilder der Szene mit Streulicht: links Variante A, der helle Boden links ist eine große rote Fläche, die rechte Randlinie im Schatten nur teilweise erkannt; rechts Variante B, beide Randlinien und die Striche erkannt, die Haltelinie aber mit der rechten Randlinie zu einem roten Fleck verschmolzen; in beiden die gefundene Gerade weiß und die wahre Mittellinie gestrichelt](images/varianten_streulicht.png "Streulicht und Schatten: Kontrollbilder beider Varianten (erzeugte Darstellung).")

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
cv2.line(dbg, (int(np.polyval([a, b], 0)), 0), (int(np.polyval([a, b], 199)), 199), (255, 255, 255), 1)
```

+ Punkte immer als (Spalte, Zeile); `putText` kennt keine Umlaute

![Kontrollbild der Draufsicht: Randlinien orange, Striche blau, Haltelinie violett mit weißem Kreis im Schwerpunkt, Papier und Reflex rot als Fleck, Stummel und Staub grau, eine weiße Ausgleichsgerade durch die Striche; jede Fläche beschriftet](images/kontrollbild.png "Kontrollbild der Variante A bei normalem Licht (erzeugte Darstellung, dreifach vergrößert).")

</details>

> [!TIP]
> **Tipp – Kontrollbild:** Veröffentlichen Sie zu jeder Bildverarbeitung ein Kontrollbild als eigenes Topic. Eine falsche Einteilung sehen Sie dort sofort; in den Zahlen Ihres Ergebnis-Topics sehen Sie sie nie.

    {{1}}
************************************************************

**Prüfraster je Stufe: die fünf Treiberfragen aus VL 04**

1. Rechenzeit je Bild gegen ≈ 49 ms Budget – A ≈ 2 ms, B ≈ 6 ms
2. `header` weiterreichen
3. Pixel oder Meter, welcher Frame?
4. gemessen oder geschätzt – ab Stufe 4 alles geschätzt
5. Unsicherheit – z. B. Versatz 6,5–8 cm durch einen Ausreißer

************************************************************

    --{{0}}--
Wie entscheiden Sie zwischen Verfahren? Nicht nach Geschmack, sondern mit drei Werkzeugen. Ein Kontrollbild zeigt, was der Knoten erkannt hat. Testfälle legen fest, woran sich eine Lösung messen lassen muss: normales Licht, wenig Licht, Streulicht mit Schatten, dazu Reflex, Haltelinie und Papier. Und eine Kennzahl macht den Vergleich ehrlich, hier der mittlere Abstand der gefundenen zur wahren Mittellinie. Zwei Varianten haben wir je zwanzig Mal laufen lassen. Bei normalem und schwachem Licht sind beide gut, der Schwellwert sogar etwas genauer und schneller. Bei Streulicht findet die Schwellwert-Variante in sieben von zwanzig Bildern gar keine Mittellinie, die übrigen dreizehn sind Treffer; die Kanten-Variante trifft immer. Bei einem harten Schatten findet sie aber an der Schattengrenze eine Kante, und ihr Closing verbindet Haltelinie, Schattenkante und Randlinie zu einem Fleck. Unsere Kennzahl misst nur die Mittellinie und sieht davon nichts; das zeigt allein das Kontrollbild. Bei echten Bildern kennen wir die wahre Linie nicht, dann markieren wir je Testbild zwei, drei Punkte von Hand. Keine Variante gewinnt überall, und genau das sollen Ihre Testfälle sichtbar machen. Eine Warnung zu den kleinen Zahlen: Ein Zehntel Millimeter an erzeugten Bildern sagt nur, dass die Rechnung selbst fast nichts verfälscht, wenn die Geometrie perfekt ist. Wie genau der Roboter die Linie findet, begrenzen Kalibrierung und Homographie.

    --{{1}}--
Noch ein Werkzeug zum Prüfen kennen Sie schon: die fünf Fragen an jeden Treiber. Stellen Sie sie an jede Stufe, die Sie selbst schreiben. Wie lange rechnet sie? Bei zwanzig Bildern pro Sekunde bleiben knapp fünfzig Millisekunden je Bild, für die ganze Kette. Reicht sie den Header weiter? Liefert sie Pixel oder Meter, in welchem Frame? Ist ihr Ergebnis gemessen oder geschätzt? Ab der Segmentierung ist alles eine Schätzung, auch wenn es als Zahl sehr genau aussieht. Und wie unsicher ist es? Ein einziger Ausreißer verschiebt die Gerade um mehrere Zentimeter.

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
| 7 Linienmodell | Ausgleichsgerade, Wirkung von Ausreißern | RANSAC, Hough-Gerade, Parabel, Tracking |
| Prüfen | Kontrollbild, Testfälle, Kennzahl | – |

**Das Wichtigste**

+ NumPy adressiert `bild[zeile, spalte]`, `shape` ist (Höhe, Breite); OpenCV-Punkte sind `(x, y) = (spalte, zeile)`
+ Mittel- und Randlinie unterscheidet man nicht an der Helligkeit, sondern an der Form: Fläche, Länge, Breite und Winkel
+ `cv2.threshold` liefert zwei Werte; Schwellwert fragt nach Helligkeit, Kanten nach Unterschieden
+ Kerngröße: größer als die Störung, kleiner als Linienbreite bzw. Strichlücke
+ jedes Verfahren hat Stärken und Schwächen – entscheiden Sie mit Testfällen und Kennzahl
+ Encoder, IMU, Kamera und LiDAR folgen demselben Grundschema; Encoder und IMU integrieren über die Zeit und driften, Kamera und LiDAR fassen über den Raum zusammen
+ die fünf Treiberfragen sind das Prüfraster jeder eigenen Stufe: Rechenzeit, Stempel, Pixel oder Meter, gemessen oder geschätzt, Unsicherheit

    --{{0}}--
Zurück zur Leitfrage. Die Helligkeit trennt Markierung und Boden, die Mittellinie erkennen wir an ihrer Form. Auf dem Weg dorthin haben wir für jede Pipeline-Stufe ein Verfahren genau durchgerechnet und weitere kennengelernt, dabei drei Operationsarten: Punktoperationen wie den Schwellwert, Nachbarschaftsoperationen wie Sobel und Opening und die globale Zerlegung in Komponenten. Aus diesen Bausteinen stellen Sie in den Praktika Ihre eigene Kette zusammen, und welche besser ist, entscheiden Testfälle. An jede Stufe, die Sie selbst schreiben, stellen Sie dabei dieselben fünf Fragen wie heute früh an den Kameratreiber.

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

+ **VL 06 morgen:** Stufen 2, 3 und 8 – Entzerren, Draufsicht, Lage in der Spur
+ **Ü 4:** Bildknoten an Ihrer eigenen Aufnahme, Varianten selbst ausprobieren
+ **P 2, P 3:** Bausteine, aus denen Sie Ihre eigene Bildkorrektur und Spurerkennung zusammenstellen
+ **VL 08:** Objekterkennung, lernbasierte Verfahren
+ **VL 09:** RANSAC im Detail

************************************************************

    --{{1}}--
Vier Fälle zum Abschluss. Überlegen Sie für jeden, welches Werkzeug von heute hilft.

    --{{2}}--
Staub verschwindet mit einem Opening oder über die Mindestfläche. Die Haltelinie als Randlinie: Da fehlt die Winkelprüfung. Bei Streulicht hilft nur, was lokal entscheidet, adaptiv oder über Kanten. Und den Reflex entlarvt die Breite. Morgen geht es um die Stufen zwei, drei und acht: Woher kommt ein Bild, in dem eine Länge überall gleich lang ist, und wie weit steht der Roboter neben der Spurmitte?

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Ordnen Sie jedem Problem ein Werkzeug zu, das es behebt.

<!-- data-randomize -->
- [[Opening] [Winkel prüfen] [lokal segmentieren] [Breite prüfen]]
- [   (X)          ( )               ( )                ( )       ]  Staubkörner als eigene Komponenten
- [   ( )          (X)               ( )                ( )       ]  Haltelinie wird als Randlinie gemeldet
- [   ( )          ( )               (X)                ( )       ]  bei Streulicht keine Mittellinie
- [   ( )          ( )               ( )                (X)       ]  Reflex geht als Strich durch
***
Staub ist kleiner als der Kern, die Haltelinie liegt quer, Streulicht verlangt eine Entscheidung je Umgebung (adaptiv oder Kanten), ein Reflex ist breiter als jede Linie.
***

</details>

## Aufgabe der Woche

**Brücke über Weihnachten – zwei Varianten an Ihrer eigenen Aufnahme vergleichen (Ergebnis für Ü 4):**

1. Holen Sie Bilder aus Ihrer P-1-Aufnahme (`/camera/image_compressed`), darunter mindestens einen **selbst gewählten Testfall, den die Vorlesung nicht zeigt**.
2. Entwerfen Sie zwei Varianten für die Stufen 4 bis 6; mindestens eine verwendet ein Verfahren aus einer Tabelle „Weitere Verfahren“.
3. Wählen Sie alle Parameter (Schwellen, Kerngrößen, Merkmale) selbst und begründen Sie sie aus Ihren Bildern.
4. Erzeugen Sie je Variante und Bild ein Kontrollbild, legen Sie eine Kennzahl fest und tragen Sie die Ergebnisse in eine Tabelle ein.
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
+ [NumPy: `polyfit`](https://numpy.org/doc/stable/reference/generated/numpy.polyfit.html)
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
