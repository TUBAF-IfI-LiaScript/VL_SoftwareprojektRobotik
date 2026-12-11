<!--

author:   Sebastian Zug & Claude.ai & Claude Code (Opus 5.5) mit LiaScript Teaching-Agent
email:    sebastian.zug@informatik.tu-freiberg.de & Georg.Jaeger@informatik.tu-freiberg.de
version:  0.4.0
language: de
narrator: Deutsch Female

import:   https://github.com/liascript/CodeRunner
          https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/refs/heads/master/config.md
          https://raw.githubusercontent.com/liaTemplates/mermaid_template/master/README.md
          https://raw.githubusercontent.com/LiaTemplates/Wikimedia/0.0.2/README.md

@opencv: @LIA.eval(`["hilfe.py", "main.py"]`, `none`, `python3 main.py`, `*`)
@python: @LIA.eval(`["main.py"]`, `none`, `python3 main.py`)

-->

[![LiaScript](https://raw.githubusercontent.com/LiaScript/LiaScript/master/badges/course.svg)](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/refs/heads/master/06_Kamera/06_Kamera.md)

# Kamera: Modell, Kalibrierung, Draufsicht

| Parameter            | Kursinformationen                                                                                                     |
| -------------------- | --------------------------------------------------------------------------------------------------------------------- |
| **Veranstaltung:**   | @config.lecture                                                                                                       |
| **Semester**         | @config.semester                                                                                                      |
| **Hochschule:**      | `Technische Universität Freiberg`                                                                                     |
| **Inhalte:**         | `Pipeline-Stufen Entzerren, Ansicht, Lage in der Spur: Lochkameramodell, Verzeichnung, Kalibrierung, Homographie, Draufsicht, Vorausschau – je Stufe mit Alternativen` |
| **Link auf GitHub:** | https://github.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/blob/master/06_Kamera/06_Kamera.md |
| **Autoren**          | @author                                                                                                               |

--------------------------------------------------------------------------------

**Zielstellung der heutigen Veranstaltung** — nach dieser Vorlesung können Sie

+ mit der Kamera-Matrix $K$ berechnen, auf welchem Pixel ein Punkt vor der Kamera landet, und erklären, warum dabei die Tiefe verloren geht,
+ die Verzeichnung einer Linse an ihren Koeffizienten erkennen und erklären, warum sie am Bildrand am größten ist,
+ den Ablauf einer Kalibrierung mit dem Schachbrett beschreiben und ihr Ergebnis (`ost.yaml`) auf Plausibilität prüfen,
+ ein Bild mit vorab berechneten Tabellen entzerren und begründen, warum man die Tabellen nur einmal berechnet,
+ mit einer Homographie aus Punktpaaren eine maßstäbliche Draufsicht auf den Boden erzeugen, ihre Grenzen benennen und aus einem Linienmodell darin die Abweichung von der Spurmitte mit Vorausschau bestimmen,
+ für Entzerren, Ansicht und Lage Verfahren abwägen, Ihre Wahl begründen und jede gewählte Stufe mit den fünf Treiberfragen (VL 04) prüfen.

<!-- kurslandkarte:knopf-start -->

<a href="https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=06" style="display: inline-block; padding: 0.5em 1.1em; background-color: #00718A; color: #ffffff; text-decoration: none; font-family: 'IBM Plex Sans', 'Segoe UI', system-ui, sans-serif; font-weight: 600;">🗺️ Diese Vorlesung in der Kurslandkarte →</a>

<!-- kurslandkarte:knopf-ende -->

--------------------------------------------------------------------------------

<!-- kurslandkarte:wo-start -->

## Wo stehen wir?

    --{{0}}--
Kurz zur Orientierung. Wir sind in Block 2, Termin 10 von 32. Sie schließen von einem Pixel auf eine Richtung in der Welt – dafür muss die Kamera kalibriert sein. Neu sind heute: Kamera-Matrix K, Verzeichnung, Kamerakalibrierung, Homographie, Draufsicht (Vogelperspektive).

**Ziel im Projekt:** Sie schließen von einem Pixel auf eine Richtung in der Welt – dafür muss die Kamera kalibriert sein.

**Block 2 · Sensorgrundlagen** – Termin 10 von 32, heute farbig markiert

<!-- data-type="none" -->
| Woche | Vorlesung | Übung | Praktikum |
| :-- | :-- | :-- | :-- |
| KW 49 · 30.11.–4.12. | [VL 04 Sensorik + Odometrie](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/04_Sensorik/04_Sensorik.md) · Mi 2.12. |  |  |
| **KW 50 · 7.–11.12.**<!-- style="background-color: rgba(255, 166, 0, 0.35); padding: 2px 6px; border-radius: 4px;" --> | [VL 05 Bildverarbeitung](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/05_Bildverarbeitung.md) · Mi 9.12.<br>**[VL 06 Kamera + Draufsicht](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/06_Kamera/06_Kamera.md)**<!-- style="background-color: rgba(255, 166, 0, 0.35); padding: 2px 6px; border-radius: 4px;" --> · Do 10.12. |  |  |
| KW 51 · 14.–18.12. | [VL 07 LiDAR](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/07_LiDAR/07_LiDAR.md) · Mi 16.12. |  |  |
| KW 1 · 4.–8.1. |  | Ü 3 Sensordaten prüfen & visualisieren · Mi 6.1.<br>Ü 4 Kameradaten · Do 7.1. |  |
| KW 2 · 11.–15.1. |  |  | P 2 Bildkorrektur · Mi 13.1. |
| KW 3 · 18.–22.1. |  |  | P 3 Spurerkennung · Mi 20.1. |

- **Sie brauchen:** [Bezugskoordinatensystem](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=frame) (VL 03) · [Homogene Koordinaten](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=homtrafo) (VL 03) · [Verkettung](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=verkettung) (VL 03) · [Bild als Pixelmatrix](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=bildmatrix) (VL 05)
- **Heute neu:** [Kamera-Matrix K](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=kmatrix) · [Verzeichnung](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=verzerrung) · [Kamerakalibrierung](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=kalibrierung) · [Homographie](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=homographie) · [Draufsicht (Vogelperspektive)](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=draufsicht)

> [!TIP]
> **Tipp – Kurslandkarte:** [Ganze Kurslandkarte öffnen](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=06) – dort finden Sie jeden Begriff mit Erklärung, typischer Stolperfalle, Link auf die passende Folie und die roten Fäden durch die Veranstaltung.

<!-- kurslandkarte:wo-ende -->

## Leitfrage: Wo steht der Roboter auf der Fahrbahn?

    --{{0}}--
In P 3 soll Ihr TurtleBot eine einzige Zahl liefern: wie weit er neben der Mitte seiner Fahrspur steht. Gestern in VL 05 haben Sie in einer Draufsicht die Mittellinie gefunden. Die Kamera liefert aber keine Draufsicht. Messen Sie in diesem Kamerabild einmal die Spurbreite in Pixeln: Unten im Bild sind es fast sechshundert, oben nur gut hundertfünfzig. Und die rechte Randlinie ist gebogen, obwohl die Straße hier schnurgerade ist.

Kamerabild des TurtleBots, **gerades** Straßenstück:

![Kamerabild einer geraden Fahrbahn mit weißer Randlinie rechts und gestrichelter Mittellinie, perspektivisch verjüngt; die Randlinie ist zum Bildrand hin gekrümmt](./images/fahrbahn_roh.png "Rohbild der Kamera — berechnet mit derselben Kamera wie in den Testdaten von P 2 und P 3. Die Straße ist gerade.")<!-- style="width: 50%;" -->

**Frage an Sie:** Wie breit ist die Fahrspur in diesem Bild – und warum lässt sich das in Pixeln nicht beantworten?

    --{{1}}--
Zwei Effekte stehen im Weg. Die Perspektive lässt die Spur nach oben schmaler werden, und die Linse krümmt gerade Linien zum Rand hin. Im mittleren Bild ist die Randlinie nach dem Entzerren gerade. Rechts sehen Sie das Ziel der heutigen Vorlesung, die Draufsicht. Dort ist die Spur überall gleich breit, und ein Kästchen des Rasters sind zehn Zentimeter.

{{1}}
****

<!-- data-type="none" -->
| Effekt                     | Was man sieht                                         | Heute                                 |
| :------------------------- | :---------------------------------------------------- | :------------------------------------ |
| **Perspektive**            | Spurbreite nimmt nach oben ab, Linien laufen zusammen | Lochkameramodell, Homographie         |
| **Verzeichnung der Linse** | Gerade Linien am Bildrand sind gekrümmt               | Verzeichnung, Kalibrierung, Entzerren |

Das Ziel von heute — Rohbild, entzerrt, Draufsicht:

![Drei Bilder nebeneinander: Rohbild mit gekrümmter Randlinie, entzerrtes Bild mit gerader Randlinie, Draufsicht mit 10-cm-Raster und paralleler Fahrspur](./images/fahrbahn_kette.png "Rohbild → entzerrt → Draufsicht. Nach dem Entzerren ist die Randlinie gerade, in der Draufsicht sind die Linien parallel. Das Raster hat 10 cm Abstand, die rote Linie ist die Mittelachse des Roboters.")

****

### Die Pipeline: gestern und heute

    --{{0}}--
Die Spurerkennung ist eine Kette von Stufen. Gestern in VL 05 ging es um die Mitte: Linie und Boden trennen, aufräumen, zerlegen, ein Linienmodell anpassen. Heute folgen die Stufen davor und dahinter: entzerren, in die Draufsicht umrechnen und am Ende die Lage in der Spur bestimmen. Je Stufe leiten wir ein Verfahren im Detail her und ordnen weitere nach Stärken und Schwächen ein. Daraus bauen Sie in P 2 und P 3 Ihre eigene Kette und begründen Ihre Wahl. Achten Sie auf die beiden Kästen: Gestern haben wir durchgehend in Pixeln gerechnet. Heute klären wir, was man über die Kamera wissen muss, um daraus Meter zu machen: die Verzeichnung, die Homographie und den Maßstab. Erst damit kann Stufe acht eine Lage in Metern ausgeben.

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
  style E fill:#ffa600,stroke:#b37400,color:#000
  style V fill:#ffa600,stroke:#b37400,color:#000
  style L fill:#ffa600,stroke:#b37400,color:#000
  style A fill:#cde7ee,stroke:#00718A,color:#000
  style S fill:#cde7ee,stroke:#00718A,color:#000
  style B fill:#cde7ee,stroke:#00718A,color:#000
  style Z fill:#cde7ee,stroke:#00718A,color:#000
  style M fill:#cde7ee,stroke:#00718A,color:#000
  style P fill:#cde7ee,stroke:#00718A,color:#000
```

+ **heute** (orange): 2 Entzerren · 3 Ansicht · 8 Lage in der Spur
+ bis Stufe 7 in Pixeln; 2 + 3 liefern $K$, $D$, $H$ und Maßstab, damit Stufe 8 in Metern rechnet
+ gestern in VL 05 (blau): 1, 4–7 und Prüfen
+ je Stufe: ein Verfahren im Detail, weitere mit Stärken und Schwächen
+ P 2 und P 3: Bausteine wählen, eigene Kette bauen, Wahl begründen

## Das Lochkameramodell

    --{{0}}--
Bevor wir in die Stufen einsteigen, brauchen wir ein Modell der Kamera; auf ihm bauen Entzerren und Draufsicht auf. Beginnen wir mit der einfachsten Kamera, die es gibt: einer Kiste mit einem Loch. Jeder Lichtstrahl von einem Punkt der Welt geht durch dieses Loch und trifft hinten auf die Bildebene. Für die Rechnung legen wir die Bildebene gedanklich vor das Loch, im Abstand der Brennweite f. Dann steht das Bild nicht auf dem Kopf, und die Gleichungen werden einfacher. Das Koordinatensystem der Kamera richten OpenCV und ROS nach den Zeilen und Spalten eines Bildes aus: Z zeigt in Blickrichtung, X nach rechts und Y nach unten.

<div style="max-width: 420px; margin: auto;">

@Wikimedia.embed(File:Pinhole-camera.svg)

</div>

+ Bildebene gedanklich **vor** das Loch, Abstand $f$ (Brennweite)
+ Kamera-System (*optical frame*, VL 03): Ursprung im optischen Zentrum
+ $Z$ in Blickrichtung, $X$ nach rechts, $Y$ nach **unten**

> [!WARNING]
> **Stolperfalle:** Das ist ein anderes Achsensystem als `base_link` und `base_footprint` des Roboters ($x$ vorn, $y$ links, $z$ oben). In ROS endet sein Frame-Name meist auf `_optical_frame`; die Umrechnung übernimmt tf2 (VL 03). Unsere Laborkamera meldet nur `camera`.

### Vom 3D-Punkt zum Pixel

    --{{0}}--
Ein Punkt im Abstand Z vor der Kamera, X nach rechts versetzt. Sein Strahl geht durch das Zentrum und trifft die Bildebene. Die beiden Dreiecke sind ähnlich, also verhält sich x zu f wie X zu Z. Daraus folgt sofort: Je weiter weg, desto näher an der Bildmitte. Lässt man f weg, bleiben die normierten Koordinaten, die Lage auf einer gedachten Bildebene im Abstand eins; sie brauchen wir gleich bei der Verzeichnung. Und alle Punkte auf demselben Strahl landen auf demselben Bildpunkt. Ein einzelnes Bild verrät deshalb nicht, ob ein Objekt klein und nah oder groß und fern ist.

<div style="max-width: 520px; margin: auto;">

@Wikimedia.embed(File:Pinhole.svg)

</div>

$$
x = f \cdot \frac{X}{Z}, \qquad y = f \cdot \frac{Y}{Z}, \qquad x_n = \frac{X}{Z},\ y_n = \frac{Y}{Z}\ \text{(normiert)}
$$

**Die Tiefe geht verloren:** $(X, Y, Z)$, $(2X, 2Y, 2Z)$, … → derselbe Bildpunkt

    --{{1}}--
Das hat eine Folge, die wir gleich nutzen: Wenn wir zusätzlich wissen, dass ein Punkt auf dem Boden liegt, ist er wieder eindeutig. Der Strahl trifft den Boden nur an einer Stelle.

{{1}}
> [!IMPORTANT]
> **Merke:** Aus *einem* Bild allein bekommt man keine Tiefe. Mit einer *Zusatzannahme* — „der Punkt liegt auf dem Boden“ — schon. Darauf baut die Draufsicht auf.

### Die Kamera-Matrix K

    --{{0}}--
Im Bild rechnen wir nicht in Millimetern, sondern in Pixeln, und der Ursprung liegt oben links, nicht in der Mitte. Beides fasst die Kamera-Matrix K zusammen: Sie rechnet mit der Brennweite in Pixeln um und schiebt den Ursprung zum Hauptpunkt, dort, wo die optische Achse das Bild trifft. Mit homogenen Koordinaten aus VL 03 wird daraus eine einzige Matrixmultiplikation; am Ende teilt man durch die dritte Komponente, und die ist die Tiefe Z. Zur Größenordnung: Die Raspberry-Pi-Kamera hat drei Millimeter Brennweite, ein Pixel ist bei 640 mal 480 knapp sechs Mikrometer breit. Das ergibt etwa 530 Pixel.

$$
\lambda \begin{bmatrix} u \\ v \\ 1 \end{bmatrix}
= K \begin{bmatrix} X \\ Y \\ Z \end{bmatrix},
\qquad
K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix},
\qquad
\lambda = Z:\ u = f_x \frac{X}{Z} + c_x,\ v = f_y \frac{Y}{Z} + c_y
$$

<!-- data-type="none" -->
| Parameter  | Bedeutung                                         | Plausibel, wenn …                     |
| ---------- | ------------------------------------------------- | ------------------------------------- |
| $f_x, f_y$ | Brennweite in Pixeln                              | fast gleich groß (quadratische Pixel) |
| $c_x, c_y$ | Hauptpunkt: wo die optische Achse das Bild trifft | nahe der Bildmitte, selten genau dort |

**Brennweite in Pixeln:** Raspberry-Pi-Kamera v2, $f = 3{,}04$ mm, Pixel bei 640 × 480 ≈ $5{,}7\ \mu\text{m}$ → $f_x \approx 530$ px

**Testkamera:** $f_x = f_y = 530$, $c_x = 318$, $c_y = 243$. Der Punkt $(0{,}1;\ 0{,}05;\ 0{,}5)$ m landet in Spalte $u = 424$.

**Frage an Sie:** In welcher Spalte landet der Punkt $(0{,}2;\ 0{,}1;\ 1{,}0)$ m?

    --{{1}}--
Wieder in Spalte 424. Der Punkt liegt auf demselben Sehstrahl, X durch Z ist unverändert. Genau das meint der Satz: Die Tiefe geht verloren.

{{1}}
****

$u = 530 \cdot \dfrac{0{,}2}{1{,}0} + 318 = 424$ — gleicher Sehstrahl, gleiches Pixel

**Ausführbar:** Code ändern, ▶ drücken – die Ausgabe erscheint darunter

```python projektion.py
import numpy as np

K = np.array([[530.0,   0.0, 318.0],
              [  0.0, 530.0, 243.0],
              [  0.0,   0.0,   1.0]])          # Testkamera

punkte = [(0.1, 0.05, 0.5),                    # X, Y, Z in m im Kamera-Frame
          (0.2, 0.10, 1.0),                    # derselbe Sehstrahl, doppelt so weit weg
          (0.1, 0.05, 1.0)]                    # gleiche Seitenlage, doppelt so weit weg
                                               # ausprobieren: (0.1, 0.05, 0.15) – noch im Bild (640 × 480)?
for P in punkte:
    h = K @ np.array(P)                        # homogene Bildkoordinaten (λu, λv, λ) mit λ = Z
    u, v = h[:2] / h[2]                        # durch die dritte Komponente teilen
    print(f"P = {P} m  ->  u = {u:.1f}, v = {v:.1f}")
```
@python

**Ausprobieren:** Liegt der Punkt $(0{,}1;\ 0{,}05;\ 0{,}15)$ m noch im Bild (640 × 480)? Erst vorhersagen, dann einsetzen.

****

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

**Aus VL 03:** Welcher Bildpunkt $(x, y)$ gehört zum homogenen Vektor $(6,\ 4,\ 2)$?

[( )] $(6, 4)$
[(X)] $(3, 2)$
[( )] $(12, 8)$
***
Man teilt durch die letzte Komponente: $(6/2,\ 4/2) = (3, 2)$. Genau dieses Teilen steckt in der Kamera-Matrix — dort ist die letzte Komponente die Tiefe $Z$.
***

Mit der Testkamera: Auf welcher Spalte $u$ landet der Punkt $X = 0{,}1$ m, $Y = 0{,}05$ m, $Z = 0{,}5$ m?

[[424]]
[[?]] $u = f_x \cdot X / Z + c_x$
***
$u = 530 \cdot 0{,}1 / 0{,}5 + 318 = 106 + 318 = 424$. Für die Zeile gilt entsprechend $v = 530 \cdot 0{,}05 / 0{,}5 + 243 = 296$.
***

</details>

## Reale Linsen: Verzeichnung

    --{{0}}--
Damit beginnt Stufe 2, das Entzerren. Echte Kameras haben kein Loch, sondern eine Linse. Sie sammelt mehr Licht, verbiegt dafür aber die Strahlen, besonders weit außen. Links sehen Sie ein Schachbrett, wie es die Kamera aufnimmt: Die Linien sind tonnenförmig nach außen gewölbt. Rechts dasselbe Bild nach der Entzerrung. Die radiale Verzeichnung verschiebt jeden Punkt abhängig von seinem Abstand zur Bildmitte. Bei der Testkamera ist der Faktor in der Ecke des aufgenommenen Bilds etwa 0,83: Ein Punkt erscheint dort um rund siebzehn Prozent, etwa achtzig Pixel, zur Mitte verschoben. In der Bildmitte ist der Faktor eins. Beachten Sie, dass r in der Formel der Radius des unverzerrten Punkts ist, nicht der des Pixels im Rohbild. Dazu kommt eine kleine tangentiale Verzeichnung, wenn Linse und Sensor nicht genau parallel sitzen. OpenCV und ROS fassen alles im Modell plumb_bob zusammen. Ein negatives k1 staucht den Rand, das Bild wirkt tonnenförmig, typisch für Weitwinkel. Ein positives k1 dehnt ihn, kissenförmig.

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
  style E fill:#ffa600,stroke:#b37400,color:#000
```

![Links ein Schachbrett mit nach außen gewölbten Linien, rechts dasselbe Schachbrett mit geraden Linien](./images/verzeichnung.png "Tonnenförmige Verzeichnung ($k_1 < 0$) und ihre Korrektur")

$$
x_\text{n,verzerrt} = x_n \,(1 + k_1 r^2 + k_2 r^4 + k_3 r^6), \qquad r^2 = x_n^2 + y_n^2 \quad \text{(ebenso } y_n\text{)}
$$

+ Testkamera ($k_1 = -0{,}28$, $k_2 = 0{,}09$), Ecke des Rohbilds: unverzerrt $r^2 \approx 0{,}83$ → Faktor $1 - 0{,}28 \cdot 0{,}828 + 0{,}09 \cdot 0{,}686 \approx 0{,}83$ (−17 %, ≈ 80 px)
+ Bildmitte: $r \approx 0$ → Faktor 1
+ tangential ($p_1, p_2$): Linse und Sensor nicht genau parallel

$$
D = (k_1,\ k_2,\ p_1,\ p_2,\ k_3) \qquad \text{Modell } \texttt{plumb\_bob}
$$

<!-- data-type="none" -->
| Vorzeichen von $k_1$ | Verzeichnung                            | Typisch für                                   |
| :------------------- | :-------------------------------------- | :-------------------------------------------- |
| $k_1 < 0$            | **tonnenförmig** — Rand wird gestaucht  | Weitwinkel, z.B. die Kamera unserer Testdaten |
| $k_1 > 0$            | **kissenförmig** — Rand wird gedehnt    | Teleobjektive                                 |

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Warum ist die Verzeichnung am Bildrand am stärksten?

[( )] Weil dort das Licht schräger einfällt und schwächer ist
[(X)] Weil die Korrektur mit $r^2$, $r^4$, $r^6$ wächst — in der Bildmitte ist $r \approx 0$
[( )] Weil der Sensor am Rand gröber auflöst
***
Der Faktor $1 + k_1 r^2 + \dots$ ist in der Mitte fast 1. Deshalb prüfen Sie eine Entzerrung immer mit einer geraden Kante **nahe am Bildrand**.
***

</details>

### Verzeichnung nachrechnen

    --{{0}}--
Zum Nachrechnen im Selbststudium. Der Code geht rückwärts wie beim Entzerren: Er sucht zu einem Pixel des Rohbilds den unverzerrten Punkt und wertet dort den radialen Faktor aus. Die Zahlen sind dieselben wie auf der Folie davor.

```python verzeichnung.py
import numpy as np
import cv2

K = np.array([[530.0, 0, 318.0], [0, 530.0, 243.0], [0, 0, 1]])   # Testkamera
D = np.array([-0.28, 0.09, 0.0005, -0.0004, 0.0])                # k1, k2, p1, p2, k3; ausprobieren: k2 = 0.0 (rechts mittig)
k1, k2 = D[0], D[1]

for name, (u, v) in {"Ecke oben links": (0, 0), "rechts mittig": (639, 243),
                     "unten mittig": (318, 479), "Bildmitte": (318, 243)}.items():
    # rückwärts wie beim Entzerren: vom Rohbild-Pixel zum idealen (unverzerrten) Punkt, normiert
    x, y = cv2.undistortPoints(np.array([[[u, v]]], np.float64), K, D)[0, 0]
    r2 = x**2 + y**2                                   # r = Radius des unverzerrten Punkts
    faktor = 1 + k1 * r2 + k2 * r2**2                  # radialer Anteil
    u_ideal, v_ideal = K[0, 0] * x + K[0, 2], K[1, 1] * y + K[1, 2]
    versatz = np.hypot(u_ideal - u, v_ideal - v)
    print(f"{name:16s} Faktor {faktor:.3f}  Versatz {versatz:5.1f} px")
```
@python

**Ausprobieren:** Mit $k_2 = 0$ – wird der Faktor *rechts mittig* größer oder kleiner? Erst schätzen, dann prüfen. Warum taugt die Zeile für die Ecke dann nicht mehr? (Tipp: $r\,(1 + k_1 r^2)$ hat ein Maximum.)

## Kamerakalibrierung

    --{{0}}--
Woher kommen K und D? Nicht aus dem Datenblatt. Jede Kamera ist ein wenig anders geschliffen und montiert, deshalb misst man sie aus: mit einem Muster, dessen Geometrie man genau kennt. Das Schachbrett ist dafür ideal, weil seine Ecken scharf sind und automatisch gefunden werden. Erinnern Sie sich an die fünf Fragen an den Kameratreiber. Bei Einheit und Frame und bei der Unsicherheit bleibt er die Antwort schuldig: camera_info ist leer, und als Frame meldet er nur camera, ohne optical frame. Das ist wie die Kovarianz null bei der IMU – das Feld ist da, aber niemand hat es gefüllt. Die Kalibrierung liefert die fehlenden Antworten.

+ Kalibrieren: $K$ und $D$ **einer bestimmten Kamera** messen
+ baugleiche Kameras weichen ab (Fertigung, Montage) → fremde Werte passen nur ungefähr
+ Treiberfragen 3 und 5 (VL 04/05): `camera_info` leer, `frame_id: camera` — wie Kovarianz 0 bei der IMU
+ → die Kalibrierung liefert die fehlenden Antworten

### Ablauf mit dem Schachbrett

    --{{0}}--
Das Schachbrett wird in vielen Lagen vor die Kamera gehalten. In jedem Bild findet OpenCV die inneren Ecken, also die Punkte, an denen sich vier Felder berühren. Von diesen Ecken kennen wir die echte Lage auf dem Brett. Gesucht sind die K und D, mit denen sich alle Ecken in allen Bildern am besten vorhersagen lassen. Zuerst findet findChessboardCorners die Ecken auf etwa ein Pixel genau, dann verfeinert cornerSubPix jede Ecke dort, wo sich die Helligkeitskanten der vier Felder schneiden. Zur Kontrolle rechnet man die Ecken mit K und D zurück ins Bild. Der mittlere Abstand zu den erkannten Ecken ist der Reprojektionsfehler. Ist er groß, waren die Bilder unscharf, das Brett verbogen oder die Lagen zu ähnlich. Ein kleiner Reprojektionsfehler sagt aber nur, dass die Ecken wenig streuen, also etwas über die Präzision. Ob K dem wahren Wert entspricht, ist die Richtigkeit; sie sieht man erst im Vergleich mit einer bekannten Kamera wie unserer Testkamera.

![Schachbrett schräg vor der Kamera, alle 48 inneren Ecken farbig markiert](./images/kalibrierbild_ecken.png "Ein Kalibrierbild: OpenCV hat alle inneren Ecken gefunden.")<!-- style="width: 45%;" -->

+ **innere Ecken:** dort berühren sich vier Felder; $9 \times 7$ Felder → $8 \times 6$ innere Ecken
+ `findChessboardCorners`: Ecken auf ≈ 1 px · `cornerSubPix`: auf Bruchteile eines Pixels
+ **Reprojektionsfehler** (RMS): Ecken mit $K$, $D$ zurückrechnen; gut: einige Zehntel Pixel
+ Reprojektionsfehler ≈ Streuung der Eckpunkte (**Präzision**); Abweichung von $K$ zur Wahrheit = **Richtigkeit** (VL 04)
+ großer Fehler → unscharfe Bilder, verbogenes Brett, zu ähnliche Lagen

```mermaid @mermaid
flowchart LR
    A["Brett in 20–40 Lagen<br/>nah/fern, links/rechts,<br/>gekippt"] --> B["Ecken finden<br/>findChessboardCorners<br/>+ cornerSubPix"]
    B --> C["K, D so wählen, dass<br/>alle Ecken möglichst<br/>genau getroffen werden"]
    C --> D["Reprojektionsfehler<br/>prüfen (≲ 0,5 px)"]
    D --> E["ost.yaml"]
```

    --{{1}}--
Den Code dazu schreiben Sie in Ü 4 an vorgegebenen Bildern selbst. Hier zählt das Ergebnis. Mit dreißig Kalibrierbildern der Testkamera liegt der Reprojektionsfehler bei drei Zehnteln eines Pixels, und K trifft die wahren Werte bis auf wenige Promille. Am Roboter nimmt Ihnen das Werkzeug cameracalibrator die Schleife ab: Es zeigt das Kamerabild live, sammelt selbst geeignete Lagen und speichert das Ergebnis.

{{1}}
****

`cv2.calibrateCamera`, 30 Bilder der Testkamera (wahr: $f_x = f_y = 530$, $c_x = 318$, $c_y = 243$, $k_1 = -0{,}28$, $k_2 = 0{,}09$):

```text
Reprojektionsfehler: 0.31 px
K =
 [[528.7   0.  317. ]
 [  0.  528.6 242.8]
 [  0.    0.    1. ]]
D = [-0.281  0.097  0.001 -0.    -0.012]
```

+ am Roboter: `cameracalibrator` (Paket `camera_calibration`) — Live-Bild, Balken `X`, `Y`, `Size`, `Skew`, dann **CALIBRATE** und **SAVE**
+ Code und Bedienung: Ü 4

****

### Das Ergebnis lesen: ost.yaml

    --{{0}}--
Das Ergebnis landet in einer kleinen Textdatei. Sie stammt hier aus einem eigenen Lauf mit anderen Bildern derselben Testkamera, deshalb weichen die Werte etwas von calibrateCamera ab, beim Hauptpunkt um gut ein halbes Pixel. Zwei Einträge brauchen Sie: die Kamera-Matrix und die Verzerrungskoeffizienten. cameracalibrator schätzt k1, k2, p1 und p2 und hält k3 standardmäßig bei null fest; für normale Objektive genügt das. Daneben steht eine Projektionsmatrix P, die oft verwirrt. Sie gehört zu einem entzerrten Bild, das zusätzlich beschnitten und neu skaliert wurde. Das ROS-Paket image_proc entzerrt mit dieser Matrix. Wer wie heute selbst entzerrt und dabei K als neue Kamera-Matrix angibt, rechnet mit K weiter und lässt P liegen.

`cameracalibrator` schreibt (eigener Lauf, gekürzt):

```yaml
image_width: 640
image_height: 480
camera_matrix:            # K
  rows: 3
  cols: 3
  data: [528.87, 0.0, 317.57, 0.0, 528.85, 243.49, 0.0, 0.0, 1.0]
distortion_model: plumb_bob
distortion_coefficients:  # D = k1, k2, p1, p2, k3
  rows: 1
  cols: 5
  data: [-0.2787, 0.0867, 0.0007, -0.0003, 0.0]   # geschätzt: k1, k2, p1, p2; k3 standardmäßig fest auf 0
projection_matrix:        # P – gehört zum beschnittenen Bild von image_proc, nicht zu K
  rows: 3
  cols: 4
  data: [469.73, 0.0, 316.12, 0.0, 0.0, 495.88, 243.74, 0.0, 0.0, 0.0, 1.0, 0.0]
```

+ $P$: beschnittenes, neu skaliertes Zielbild → $f_x, f_y$ weichen deutlich von $K$ ab
+ $K$ und $P$ nicht mischen — sonst stimmt der Maßstab nicht
+ in ROS 2: `sensor_msgs/msg/CameraInfo`, Felder `k`, `d`, `p`

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Prüfen Sie diese Kalibrierung: Welche Aussagen stimmen?

[[X]] $f_x$ und $f_y$ sind fast gleich — die Pixel sind quadratisch.
[[X]] Der Hauptpunkt liegt nahe der Bildmitte $(320, 240)$.
[[ ]] Die Verzeichnung ist kissenförmig.
[[X]] Für das Entzerren werden `camera_matrix` und `distortion_coefficients` gebraucht.
***
$k_1 = -0{,}28 < 0$: tonnenförmig, typisch für Weitwinkel-Objektive. Die `projection_matrix` beschreibt ein anderes, beschnittenes Zielbild; wer mit $K$ als neuer Matrix entzerrt, rechnet danach mit $K$ weiter.
***

</details>

## Bilder entzerren

    --{{0}}--
Jetzt wollen wir mit K und D ein ganzes Bild gerade rücken. Der Trick ist, rückwärts zu denken: Für jedes Pixel des geraden Zielbilds fragen wir, wo es im verzerrten Rohbild liegt, und holen den Grauwert von dort. Diese Frage hängt nur von K und D ab, nicht vom Bildinhalt. Also berechnen wir die Antwort einmal und schlagen sie dann für jedes Bild nur noch nach. Rückwärts ist es auch einfacher als vorwärts: Vorwärts müssten wir die Verzeichnung umkehren, und dafür gibt es keine Formel, nur eine iterative Näherung. Rückwärts wenden wir die Formel einfach an, und jedes Zielpixel bekommt genau einen Wert. Die Tabelle spart Zeit: cv2.undistort rechnet die Zuordnung bei jedem Bild neu und braucht deutlich länger, je nach Rechner zwei- bis sechsmal so lange. Die Laborkamera liefert etwa zwanzig Bilder pro Sekunde, gemessen 20,5; der ganzen Kette bleiben also knapp fünfzig Millisekunden je Bild.

**Rückwärts denken:** je Zielpixel $(u, v)$ die Stelle $(u', v')$ im Rohbild bestimmen, Grauwert interpolieren

```mermaid @mermaid
flowchart LR
    Z["Pixel (u, v)<br/>im Zielbild"] -->|"K⁻¹"| N["normierte<br/>Koordinaten (x, y)"]
    N -->|"Verzeichnung mit D<br/>anwenden"| NV["verzerrte<br/>Koordinaten"]
    NV -->|"K"| Q["Stelle (u′, v′)<br/>im Rohbild"]
```

Zuordnung hängt **nur von $K$ und $D$** ab → einmal als Tabelle berechnen:

+ eingeklappter Hilfsblock: `lade()` holt ein erzeugtes Rohbild der Testkamera, `zeige()` setzt Bilder mit Titel nebeneinander

```python -hilfe.py
import urllib.request
import numpy as np
import cv2

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/06_Kamera/daten/"

def lade(name="fahrbahn_roh.png"):
    """Erzeugtes Kamerabild als Graubild laden: 480 Zeilen x 640 Spalten, uint8."""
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
```python entzerren.py
import time
import numpy as np
import cv2
from hilfe import lade, zeige

roh = lade("fahrbahn_roh.png")
K = np.array([[528.87, 0, 317.57], [0, 528.85, 243.49], [0, 0, 1]])   # aus ost.yaml
D = np.array([-0.2787, 0.0867, 0.0007, -0.0003, 0.0])

# einmal beim Start: zwei Tabellen, welche Rohbild-Stelle zu welchem Zielpixel gehört
tab1, tab2 = cv2.initUndistortRectifyMap(K, D, None, K, (640, 480), cv2.CV_16SC2)

t0 = time.perf_counter()
for _ in range(50):
    entzerrt = cv2.remap(roh, tab1, tab2, cv2.INTER_LINEAR)    # nur nachschlagen; ausprobieren: cv2.INTER_NEAREST
t1 = time.perf_counter()
for _ in range(50):
    vergleich = cv2.undistort(roh, K, D)                       # rechnet jedes Mal neu
t2 = time.perf_counter()
print(f"remap:     {(t1 - t0) / 50 * 1000:.2f} ms je Bild")
print(f"undistort: {(t2 - t1) / 50 * 1000:.2f} ms je Bild   (Rechner des Servers, nicht der Roboter)")

ausschnitt = entzerrt[300:360, 40:120]                         # Kante der linken Randlinie
ausschnitt = cv2.resize(ausschnitt, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST)   # nur zum Ansehen vergrößert
zeige("entzerren.png", ("Rohbild", roh), ("entzerrt: Randlinie gerade", entzerrt), ("Ausschnitt, 4-fach", ausschnitt))
```
@opencv

**Ausprobieren:** Erst vermuten: Wird die Kante im Ausschnitt mit `cv2.INTER_NEAREST` glatter oder treppiger – und wird `remap` schneller? Dann prüfen.

+ `remap` mit Tabellen: ≈ 1,3 ms je Bild · `cv2.undistort` (rechnet jedes Mal neu): ≈ 2,5 ms (640 × 480, Laborrechner)
+ Laborkamera ≈ 20 Hz (gemessen 20,5 Hz) → ≈ 49 ms je Bild für die **ganze** Kette

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Warum berechnet ein Knoten, der mit `remap` entzerrt, die Tabellen nur einmal beim Start?

[( )] Weil sich das Kamerabild nicht ändert
[(X)] Weil die Zuordnung Zielpixel → Rohbild-Stelle nur von $K$ und $D$ abhängt, nicht vom Bildinhalt
[( )] Weil `remap` die Tabellen sonst überschreibt
***
$K$ und $D$ bleiben gleich, solange die Kamera dieselbe ist. Also ist auch die Nachschlagetabelle für jedes Bild dieselbe — nur der Grauwert, der nachgeschlagen wird, ändert sich.
***

</details>

### Weitere Verfahren zum Entzerren

    --{{0}}--
Das ganze Bild zu entzerren ist der gründlichste Weg, aber nicht der einzige. Entzerrt man nur die wenigen Ergebnispunkte, kostet das fast nichts, aber die Stufen dazwischen sehen gekrümmte Linien. Für sehr weitwinklige Objektive gibt es ein eigenes Fischaugenmodell. Ganz auf das Entzerren zu verzichten spart Rechenzeit, trifft bei uns aber genau den wichtigen Bereich: Der Boden vor dem Roboter liegt unten im Bild. Dort verschiebt die Verzeichnung schon in der Mitte um etwa sechs Prozent, rund fünfzehn Pixel, in den Ecken um siebzehn Prozent. Und ohne Kalibrierung lässt sich dieser Fehler nur grob abschätzen.

<!-- data-type="none" -->
| Verfahren | Stärke | Schwäche | wann sinnvoll |
| :-- | :-- | :-- | :-- |
| ganzes Bild: Tabellen + `remap` (heute im Detail) | jedes Pixel korrigiert, gerade Linien bleiben gerade | ≈ 1,3 ms je Bild; am Rand geht Bildinhalt verloren oder bleibt leer | Standard, Kontrollbild |
| nur Punkte entzerren: `cv2.undistortPoints` | nur wenige Punkte → fast keine Rechenzeit | Stufen 4–7 sehen gekrümmte Linien; ohne `P=K` normierte statt Pixel-Koordinaten | Kette liefert wenige Punkte, Rechenzeit knapp |
| Fischaugenmodell: `cv2.fisheye` | passt bei sehr großem Bildwinkel, wo `plumb_bob` am Rand versagt | eigene Funktionen und Koeffizienten, Kalibrierung empfindlicher | Fischaugen- und starke Weitwinkelobjektive |
| gar nicht entzerren | keine Rechenzeit | Boden vor dem Roboter liegt unten im Bild: unten mittig schon ≈ 6 % (≈ 14 px), Ecken ≈ 17 % (≈ 80 px); ohne Kalibrierung Fehler nur grob abschätzbar | nur wenn der ausgewertete Bereich wirklich nahe der Bildmitte liegt |

## Homographie: vom Bild auf den Boden

    --{{0}}--
Stufe 3 ist die Ansicht: Wir rechnen das Bild in eine Draufsicht um. Ein einzelnes Bild verrät keine Tiefe, aber die Fahrbahnlinien liegen alle auf dem Boden, also auf einer Ebene. Um einen Bodenpunkt ins Bild zu bringen, drückt man ihn zuerst im Kamera-System aus, mit der Drehung R und der Verschiebung t. Das ist die Umkehrung der Transformation, die tf2 für die montierte Kamera liefert, einschließlich der Drehung ins optical frame. Danach wirkt K. Weil der Boden die Ebene z gleich null ist, fällt die dritte Spalte von R weg. Übrig bleibt eine Matrix mit drei mal drei Einträgen, die Homographie. Sie bildet Punkte einer Ebene auf Punkte einer anderen Ebene ab, hier Boden auf Bild, und mit ihrer Inversen zurück. Bestimmen lässt sie sich auf zwei Wegen: gerechnet aus K und der Montage, oder gemessen aus Punktpaaren. Den zweiten sehen wir uns im Detail an.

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
  style V fill:#ffa600,stroke:#b37400,color:#000
```

+ Punkt auf dem **Boden**: Sehstrahl trifft ihn nur einmal → keine Tiefe nötig
+ Boden-System `base_footprint` (VL 03): Boden = Ebene $z = 0$, Bodenpunkt $(x, y)$
+ $\textbf{T}_{\text{cam},\text{base}} = \textbf{T}_{\text{base},\text{cam}}^{-1}$ (aus tf2, inkl. *optical frame*): Drehung $R = [\,r_1\ r_2\ r_3\,]$, Verschiebung $t$

$$
\lambda \begin{bmatrix} u \\ v \\ 1 \end{bmatrix}
= K \begin{bmatrix} r_1 & r_2 & r_3 & t \end{bmatrix} \begin{bmatrix} x \\ y \\ 0 \\ 1 \end{bmatrix}
= \underbrace{K \begin{bmatrix} r_1 & r_2 & t \end{bmatrix}}_{H} \begin{bmatrix} x \\ y \\ 1 \end{bmatrix}
$$

**Homographie** $H$: $3 \times 3$, Ebene → Ebene (hier Boden → Bild, $H^{-1}$ zurück); $r_3$ entfällt, weil $z = 0$

+ $H$ **rechnen**: aus $K$ und Montage ($R$, $t$)
+ $H$ **messen**: `findHomography` aus Punktpaaren — $R$, $t$ und Kamerahöhe müssen nicht bekannt sein (heute im Detail)

### Vier Punktpaare genügen

    --{{0}}--
Überlegen Sie kurz, wie viele Punktpaare man braucht. Ein Hinweis: Bei homogenen Koordinaten teilt man am Ende durch die dritte Komponente. Eine Matrix, die man mit zwei multipliziert, liefert also dieselben Punkte.

**Frage an Sie:** Wie viele Punktpaare „Bodenpunkt ↔ Bildpunkt“ braucht man mindestens, um $H$ zu bestimmen?

    --{{1}}--
Vier. H hat neun Einträge, aber die gemeinsame Skalierung ist beliebig, es bleiben acht Unbekannte. Jedes Punktpaar liefert zwei Gleichungen, eine für u und eine für v. Keine drei der vier Punkte dürfen auf einer Geraden liegen. Solche Punktpaare liefert ein Schachbrett, flach auf dem Boden: Seine Ecken findet OpenCV im Bild, ihre Lage auf dem Boden kennt man aus Feldgröße und gemessenem Abstand. Mit achtundvierzig Ecken statt vier mittelt findHomography Messfehler heraus.

{{1}}
****

+ 9 Einträge, Skalierung beliebig → **8 Unbekannte**
+ je Punktpaar 2 Gleichungen → **4 Punktpaare**, keine drei auf einer Geraden
+ Quelle: **Schachbrett flach auf dem Boden** — 48 Ecken, `findHomography` mittelt Messfehler heraus

****

### Die Draufsicht auf die Fahrbahn

    --{{0}}--
Damit wir in der Draufsicht in Metern messen können, legen wir fest, wie Pixel und Boden zusammenhängen. Dieses Format ist im Kurs bewusst gemeinsam: VL 05, die Testdaten, P 2 und P 3 verwenden dasselbe, damit Testdaten und Ketten zusammenpassen und die Kalibrierung einfach funktioniert. Es ist eine Schnittstelle, keine Lösungsvorgabe. Wie Sie entzerren, wie Sie H bestimmen, ob Sie überhaupt ein Draufsichtbild erzeugen und wie Sie die Lage bestimmen, entscheiden Sie selbst. Vierhundert Pixel pro Meter heißt: Ein Pixel sind zweieinhalb Millimeter. Oben im Bild liegt der Boden weit vor dem Roboter, links liegt, was links vom Roboter ist. Unter zwölf Zentimetern sieht die Kamera keinen Boden, sie schaut über die eigene Radachse hinweg.

**Gemeinsames Format** — Schnittstelle für VL 05, Testdaten, P 2 und P 3, keine Lösungsvorgabe:

<!-- data-type="none" -->
| Festlegung    | Wert                                                              | Folgt daraus                                |
| :------------ | :---------------------------------------------------------------- | :------------------------------------------ |
| Maßstab $s$   | 400 Pixel pro Meter (1 px = 2,5 mm)                               |                                             |
| vorn/hinten   | $x$ von 0,12 m bis $x_\text{max} = 0{,}62$ m                      | Höhe $(0{,}62 - 0{,}12) \cdot 400 = 200$ Zeilen |
| links/rechts  | $y$ von −0,35 m bis $y_\text{max} = 0{,}35$ m                     | Breite $2 \cdot 0{,}35 \cdot 400 = 280$ Spalten |
| Brett für $H$ | $8 \times 6$ innere Ecken, 2,5 cm, mittig, nächste Reihe $x = 0{,}185$ m | gleiche Testdaten für alle Teams     |

**Frei:** Entzerren · Bestimmung von $H$ · Ansicht · Lage in der Spur

$$
\text{Spalte} = (y_\text{max} - y) \cdot s, \qquad \text{Zeile} = (x_\text{max} - x) \cdot s
$$

+ oben = **weit vor** dem Roboter, links = **links** vom Roboter
+ Boden erst ab ≈ 0,15 m im Bild (Blick über die Radachse) – die Zeilen darunter sind ungültig (Maske)

![Links ein Schachbrett flach auf dem Boden im entzerrten Bild, rechts dasselbe Brett in der Draufsicht als Rechteck mit quadratischen Feldern auf einem 10-cm-Raster](./images/brett_boden_draufsicht.png "Das Schachbrett auf dem Boden: im entzerrten Bild perspektivisch verzerrt, in der Draufsicht maßstäblich. Rote Linie: Mittelachse des Roboters. Aus den 48 Ecken lässt sich die Homographie bestimmen.")

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Ein Punkt liegt 0,30 m vor dem Roboter und 0,10 m **rechts** von ihm. In welcher Spalte der Draufsicht landet er?

[[180]]
[[?]] Rechts heißt $y = -0{,}10$ m.
***
$\text{Spalte} = (0{,}35 - (-0{,}10)) \cdot 400 = 0{,}45 \cdot 400 = 180$ — rechts von der Mittelachse, die bei Spalte $0{,}35 \cdot 400 = 140$ liegt.
***

Und in welcher Zeile?

[[128]]
***
$\text{Zeile} = (0{,}62 - 0{,}30) \cdot 400 = 128$. Zeile 128 liegt 0,30 m voraus — dort messen wir am Ende die Lage in der Spur.
***

</details>

### Welche Richtung rechnet der Code?

    --{{0}}--
Achtung, hier stolpern viele. Die Herleitung ging vom Boden in Metern zum Bild. Im Programm wollen wir das Umgekehrte: Wir haben ein Bild und wollen die Draufsicht in Pixeln. Die Umrechnung von Metern in Draufsicht-Pixel ist selbst eine Matrix, wir nennen sie S. Sie vertauscht die Achsen, weil die Spalte zu y gehört und die Zeile zu x. Sie spiegelt beide, weil die Pixel nach rechts und nach hinten zählen. Und sie verschiebt den Ursprung nach oben links. Wir geben findHomography deshalb gleich die richtigen Paare, Bildpixel und Draufsicht-Pixel. Dann enthält die gefundene Matrix S mal H invers in einem Schritt, und warpPerspective erzeugt damit direkt das Bild.

Herleitung: **Boden (in m) → Bild** · Programm: Gegenrichtung, gleich bis in Draufsicht-Pixel

```mermaid @mermaid
flowchart LR
    B["entzerrtes Bild<br/>(u, v)"] -->|"H⁻¹"| M["Boden in m<br/>(x, y)"]
    M -->|"S"| D["Draufsicht<br/>(Spalte, Zeile)"]
    B ==>|"H_code = S · H⁻¹<br/>findHomography"| D
```

$$
\begin{bmatrix} \text{Spalte} \\ \text{Zeile} \\ 1 \end{bmatrix}
= \underbrace{\begin{bmatrix} 0 & -s & s\,y_\text{max} \\ -s & 0 & s\,x_\text{max} \\ 0 & 0 & 1 \end{bmatrix}}_{S\text{: Achstausch, Spiegelung, Versatz}}
\begin{bmatrix} x \\ y \\ 1 \end{bmatrix}
\qquad \text{Beispiel: } S = \begin{bmatrix} 0 & -400 & 140 \\ -400 & 0 & 248 \\ 0 & 0 & 1 \end{bmatrix}
$$

+ Bodenpunkte der Brettecken *vorher* mit $S$ in Draufsicht-Pixel umrechnen
+ `findHomography` mit Paaren **Bildpixel → Draufsicht-Pixel** → Matrix $= S \cdot H^{-1}$, direkt für `warpPerspective`

> [!WARNING]
> **Stolperfalle:** OpenCV schreibt Bildpunkte immer als $(x, y) = (\text{Spalte}, \text{Zeile})$ — also *erst* die Spalte. NumPy-Bilder indiziert man dagegen mit `bild[zeile, spalte]`. Und `warpPerspective` will die Größe als (Breite, Höhe).

```python
import cv2

# ecken_bild: (N, 2) Pixel im ENTZERRTEN Bild, ecken_ziel: (N, 2) zugehörige (Spalte, Zeile) der Draufsicht
H_code, _ = cv2.findHomography(ecken_bild, ecken_ziel)   # = S · H⁻¹

# einen einzelnen Punkt umrechnen …
punkt_ziel = cv2.perspectiveTransform(punkt_bild.reshape(-1, 1, 2), H_code)

# … oder ein ganzes Bild: Größe als (Breite, Höhe) = (280, 200)
draufsicht = cv2.warpPerspective(entzerrt, H_code, (280, 200))
```

### Homographie nachrechnen

    --{{0}}--
Zum Nachrechnen im Selbststudium. Vier Bodenpunkte mit bekannter Lage reichen für die Homographie; hier sind sie vorgegeben, im Praktikum kommen sie vom Schachbrett, wie die nächste Folie zeigt. Der Code rechnet drei Bildpunkte in Meter um und erzeugt die Draufsicht samt Maske.

```python -hilfe.py
import urllib.request
import numpy as np
import cv2

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/06_Kamera/daten/"

def lade(name="fahrbahn_roh.png"):
    """Erzeugtes Kamerabild als Graubild laden: 480 Zeilen x 640 Spalten, uint8."""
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
```python homographie.py
import numpy as np
import cv2
from hilfe import lade, zeige

roh = lade("fahrbahn_roh.png")
K = np.array([[528.87, 0, 317.57], [0, 528.85, 243.49], [0, 0, 1]])   # aus ost.yaml
D = np.array([-0.2787, 0.0867, 0.0007, -0.0003, 0.0])
entzerrt = cv2.undistort(roh, K, D)                     # kurz; im Knoten: Tabellen + remap (vorige Folie)

# vier Bodenpunkte als Beispiel (z. B. Klebemarken; im Praktikum die Brettecken, nächste Folie):
# im ENTZERRTEN Bild (Spalte, Zeile) und auf dem Boden (x, y) in m
ecken_bild = np.array([[71.1, 354.1], [565.0, 354.1], [444.4, 118.6], [191.6, 118.7]], np.float32)
boden = np.array([[0.20, 0.10], [0.20, -0.10], [0.45, -0.10], [0.45, 0.10]])
# ausprobieren: ecken_bild[2, 0] += 3   (eine ferne Ecke um 3 px verschieben)

s, x_max, y_max = 400, 0.62, 0.35                       # gemeinsames Draufsicht-Format
ecken_ziel = np.c_[(y_max - boden[:, 1]) * s, (x_max - boden[:, 0]) * s].astype(np.float32)

H_code, _ = cv2.findHomography(ecken_bild, ecken_ziel)  # Bildpixel -> Draufsicht-Pixel, also S · H⁻¹
print(np.round(H_code / H_code[2, 2], 4))

for name, (u, v) in {"nah": (320, 300), "fern": (320, 60), "außerhalb": (600, 100)}.items():
    spalte, zeile = cv2.perspectiveTransform(np.array([[[u, v]]], np.float32), H_code)[0, 0]
    print(f"{name:10s} Pixel ({u}, {v}) -> Spalte {spalte:6.1f}, Zeile {zeile:6.1f}"
          f" -> x = {(x_max - zeile / s) * 1000:5.0f} mm, y = {(y_max - spalte / s) * 1000:5.0f} mm")

draufsicht = cv2.warpPerspective(entzerrt, H_code, (280, 200))                          # (Breite, Höhe)
gueltig = cv2.warpPerspective(np.full(entzerrt.shape, 255, np.uint8), H_code, (280, 200))  # > 0 = Bilddaten, Rand interpoliert
zeige("draufsicht.png", ("Draufsicht", draufsicht), ("gueltig: hier gibt es Bilddaten", gueltig))
```
@opencv

**Ausprobieren:** Vorhersage: Wirkt ein Fehler von 3 px in einer fernen Ecke nah oder fern stärker? Dann `ecken_bild[2, 0] += 3` einsetzen und die drei Punkte vergleichen.

### Die Ecken des Bretts: Reihenfolge und Bodenlage

    --{{0}}--
Die Punktpaare müssen zusammenpassen: die erste Ecke im Bild zur ersten Ecke auf dem Boden. findChessboardCorners nummeriert aber nicht so, wie wir denken. Links sehen Sie, wo OpenCV hier anfängt: oben links, also fern und links. Gibt man dazu Bodenpunkte in einer anderen Reihenfolge an, ist die Draufsicht gespiegelt oder um hundertachtzig Grad gedreht. Durchgerechnet für das Brett des gemeinsamen Formats: Die Brettmitte liegt auf y gleich null. Die rechte Ecke der ersten Reihe liegt dreieinhalb Feldbreiten rechts davon, also bei minus 0,0875 Metern, denn rechts ist y negativ. Mit der Formel für Spalte und Zeile ergeben sich daraus die Draufsicht-Pixel.

+ `findChessboardCorners` beginnt an **irgendeiner** Außenecke — je nach Lage im Bild
+ Bodenpunkte in **derselben Reihenfolge** wie Bildpunkte, sonst passt Ecke Nr. 0 zu einer anderen Ecke

![Links das Brett auf dem Boden mit der Nummerierung, wie OpenCV sie liefert: Nr. 0 oben links, Nr. 47 unten rechts. Rechts dieselben Ecken umsortiert: i=0, j=0 unten rechts, i=7, j=5 oben links](./images/ecken_reihenfolge.png "Links: So liefert OpenCV die Ecken in diesem Bild. Rechts: umsortiert, Reihe j = 0 am Roboter, darin von rechts nach links.")

+ hier: Reihe $j = 0$ am Roboter (unten im Bild), darin $i$ von rechts nach links ($y$ wächst)
+ jede andere feste Reihenfolge geht auch — gleich für Bild und Boden

**Durchgerechnet:** rechte Ecke der ersten Reihe bei $y = -3{,}5 \cdot 0{,}025 = -0{,}0875$ m

<!-- data-type="none" -->
| Ecke       | Bodenpunkt $(x;\ y)$ in m | Spalte                                | Zeile                                |
| :--------- | :------------------------ | :------------------------------------ | :----------------------------------- |
| $i=0, j=0$ | $(0{,}185;\ -0{,}0875)$   | $(0{,}35 + 0{,}0875) \cdot 400 = 175$ | $(0{,}62 - 0{,}185) \cdot 400 = 174$ |
| $i=1, j=0$ | $(0{,}185;\ -0{,}0625)$   | 165                                   | 174                                  |
| $i=0, j=1$ | $(0{,}210;\ -0{,}0875)$   | 175                                   | 164                                  |

`ecken_ziel` beginnt also mit `[[175, 174], [165, 174], …]` — erst die Spalte, dann die Zeile.

### Grenzen der Draufsicht

    --{{0}}--
Die Draufsicht ist nur so gut wie die Annahme dahinter: Alles liegt auf einer Ebene. Für Fahrbahnlinien stimmt das, für eine Ampel, ein Schild oder einen Fußgänger nicht. Und die Homographie gehört zu genau einer Kamerastellung; wird die Kamera verdreht, stimmt sie nicht mehr. Außerdem sieht die Kamera nur einen Keil des Bodens. Außerhalb davon bleibt die Draufsicht schwarz. Diesen gültigen Bereich sollten Sie als Maske mitführen, sonst findet die Kantensuche Kanten an den Keilrändern, und im Histogramm entsteht ein Gipfel bei null, der eine automatische Schwelle verzieht. Die Maske entsteht, indem man ein weißes Bild mit derselben Matrix umrechnet. Und lassen Sie sich von den zweieinhalb Millimetern pro Pixel nicht täuschen: Weit vorn stammt ein Draufsicht-Pixel aus einem Bruchteil eines Kamerapixels, es ist nur interpoliert. Auflösung ist nicht Genauigkeit, wie in VL 04.

<!-- data-type="none" -->
| Annahme                                        | Was passiert, wenn sie nicht stimmt                                                       |
| :--------------------------------------------- | :---------------------------------------------------------------------------------------- |
| Der Punkt liegt **auf dem Boden**              | Erhabene Objekte (Ampel, Schild, Fußgänger) werden vom Roboter weg gezogen (in der Draufsicht nach oben) |
| Die Kamera sitzt **genau wie bei der Messung** | Nach Stoß oder Verdrehen ist die ganze Draufsicht verschoben → Homographie neu bestimmen   |
| Der Boden ist **eben**                         | Rampen und Wellen verfälschen die Abstände                                                |
| Nur im **gemessenen Bereich** genau            | Weit außerhalb des Bretts wachsen kleine Fehler an (Extrapolation)                        |
| Nur im **Sichtfeld** gibt es Bilddaten         | schwarze Keile → Kanten an den Keilrändern, Histogrammgipfel bei 0 → Maske mitführen      |
| 2,5 mm je Draufsicht-Pixel sind **überall** echt aufgelöst | fern stammt ein Draufsicht-Pixel aus Bruchteilen eines Kamerapixels → Auflösung ist nicht Genauigkeit (VL 04) |

```python
gueltig = cv2.warpPerspective(np.full(entzerrt.shape[:2], 255, np.uint8), H_code, (280, 200))  # > 0 = Bilddaten
```

**Frage an Sie:** Warum erscheint ein Verkehrsschild in der Draufsicht verzerrt, die Fahrbahnlinie daneben aber nicht?

    --{{1}}--
Für jeden Bildpunkt sucht die Homographie den Schnitt seines Sehstrahls mit dem Boden. Für die Fahrbahnlinie ist das richtig. Das Schild ragt aus der Ebene heraus, sein Mast wird deshalb auf eine lange Spur am Boden abgebildet. Hindernisse erkennen Sie deshalb anders: mit dem LiDAR in VL 07, und flache Hindernisse unter seiner Scanebene über die Kamera in VL 08.

{{1}}
****

+ Homographie: Schnitt jedes Sehstrahls mit dem **Boden**
+ Schild ragt aus der Ebene → vom Roboter weg gezogen (nach oben)
+ Hindernisse: LiDAR in VL 07 und VL 09; was ein Objekt ist, sagt die Kamera (VL 08)

****

### Weitere Verfahren für die Ansicht

    --{{0}}--
Auch für die Ansicht gibt es Alternativen. Man kann im Schrägbild segmentieren und nur die Ergebnispunkte auf den Boden umrechnen. Das ist schnell, aber die Linien sind dann unten breit und oben schmal, und die Stufen vier bis sechs müssen damit zurechtkommen. Die Homographie kann man auch aus Höhe und Neigung der Kamera berechnen; schon ein Grad Fehler in der Neigung verschiebt dann ferne Punkte um einige Zentimeter. Und ein Bildausschnitt lohnt fast immer; unsere Draufsicht ist selbst einer.

<!-- data-type="none" -->
| Verfahren | Stärke | Schwäche | wann sinnvoll |
| :-- | :-- | :-- | :-- |
| ganzes Bild in Draufsicht: `warpPerspective` (heute im Detail) | Breiten und Abstände überall gleich, Stufen 4–7 rechnen in Metern | ganzes Bild umrechnen; fern grob aufgelöst; erhabene Objekte verzerrt; Keile maskieren | Standard, gut prüfbar |
| im Schrägbild arbeiten, nur Ergebnispunkte transformieren: `perspectiveTransform` | kaum Rechenzeit, volle Auflösung nah und fern | Linienbreite ändert sich mit der Zeile → Schwellen, Kerne, Formmerkmale anpassen | wenige Ergebnispunkte, robuste Segmentierung |
| $H$ aus $K$ + Montage (Höhe, Neigung) statt aus Punktpaaren | kein Brett nötig, nach Umbau sofort neu berechnet | kleine Fehler in Neigung oder Höhe verschieben ferne Punkte stark | Montage genau bekannt (tf2), Kontrolle einer gemessenen $H$ |
| Bildausschnitt (ROI) | weniger Pixel, Störungen außerhalb fallen weg | Spur kann in Kurven den Ausschnitt verlassen | fast immer, zusätzlich zu einem der anderen |

## Lage in der Spur: Abweichung mit Vorausschau

    --{{0}}--
Springen wir ans Ende der Kette, zu Stufe 8. Im gemeinsamen Format liegt das Linienmodell aus VL 05 in der Draufsicht, dort können wir in Metern messen. Aber wo? An der Radachse sieht die Kamera gar nichts, die Draufsicht beginnt erst zwölf Zentimeter davor. Wir messen deshalb dreißig Zentimeter voraus, in Zeile 128. Das ist kein Nachteil, auch ein Fahrer schaut nach vorn. Auf einer geraden Straße setzt sich die Abweichung dort aus zwei Anteilen zusammen: dem seitlichen Versatz und der Blickrichtung. Exakt gilt die Formel mit Kosinus und Tangens; für kleine Winkel, wie sie beim Spurfolgen vorkommen, sind Sinus, Tangens und der Winkel selbst praktisch gleich. Dazu kommt die Latenz aus VL 04: Das Bild ist bei der Ankunft etwa vier Zehntelsekunden alt. Bei voller Fahrt mit 0,22 Metern pro Sekunde ist der Roboter inzwischen neun Zentimeter weitergefahren. Von dreißig Zentimetern Vorausschau bleiben vor seiner aktuellen Pose nur noch etwa einundzwanzig. Wie ein Regler damit umgeht, sehen Sie in Block 5. In einer Kurve kommt ein dritter Anteil hinzu: Die Spur biegt bis zur Vorausschau schon ab, und der Wert schlägt aus, auch wenn der Roboter gerade richtig steht.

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
  style L fill:#ffa600,stroke:#b37400,color:#000
```

**Heute im Detail:** Abweichung der Spurmitte an **einer** Stelle, der *Vorausschau* $L$ — hier $L = 0{,}30$ m (Zeile 128)

+ Abweichung$(L) := -y_\text{Mitte}(L)$: positiv, wenn die Spurmitte in der Vorausschau **rechts** liegt
+ $\Delta y > 0$: Roboter steht **links** der Spurmitte
+ $\psi > 0$: Roboter ist nach **links** gedreht (mathematisch positiv, VL 03)

$$
\text{Abweichung}(L) = \underbrace{\frac{\Delta y}{\cos\psi}}_{\text{seitlicher Versatz}} + \underbrace{L \tan\psi}_{\text{Blickrichtung}} \;\approx\; \Delta y + L\,\psi \quad (\text{kleine } \psi \text{ im Bogenmaß}:\ \cos\psi \approx 1,\ \tan\psi \approx \psi)
$$

+ **Latenz (VL 04):** Bild bei Ankunft ≈ 0,4 s alt
+ bei 0,22 m/s ≈ 9 cm gefahren → von 0,30 m Vorausschau bleiben ≈ 21 cm vor der aktuellen Pose

**Kurve:** dritter Anteil — der Wert schlägt aus, obwohl der Roboter richtig steht

```mermaid @mermaid
flowchart LR
    V["Roboter steht 3 cm<br/>links der Spurmitte"] --> A["+0,03 m"]
    W["Roboter steht mittig,<br/>schaut 10° nach links"] --> B["0,30 · tan 10° ≈ +0,05 m"]
    A --> S["Abweichung in<br/>der Vorausschau"]
    B --> S
    S --> R["Regler in Block 5:<br/>lenkt gegen"]
```

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Ein Roboter steht genau auf der Spurmitte, ist aber um 10° nach links gedreht. Was meldet die Abweichung bei 0,30 m Vorausschau? Gerundet in ganzen **Zentimetern**:

[[5]]
[[?]] $0{,}30 \cdot \tan 10° = 0{,}30 \cdot 0{,}176$
***
$0{,}30 \cdot 0{,}176 \approx 0{,}05$ m. Genau das will der Regler wissen: Der Roboter wird gleich links von der Spur sein — also früh gegenlenken.
***

</details>

### Von der Linie zur Spurmitte

    --{{0}}--
Stufe 7 liefert eine Linie, gesucht ist aber die Mitte der eigenen Spur. Nehmen wir die Mittellinie aus VL 05: Spalte gleich a mal Zeile plus b, mit a gleich minus 0,105 und b gleich 116,8. Wir werten das Modell in Zeile 128 aus und nicht die Pixel dieser Zeile, denn Zeile 128 kann gerade in einer Lücke der gestrichelten Linie liegen. Das ergibt Spalte 103,4. Bei Rechtsverkehr liegt unsere Spur rechts der Mittellinie, ihre Mitte also eine halbe Spurbreite weiter rechts: elf Zentimeter oder vierundvierzig Pixel. Spalte 147,4 liegt gut sieben Pixel rechts der Robotermitte in Spalte 140, das sind 1,8 Zentimeter. Die Spurmitte liegt also in der Vorausschau 1,8 Zentimeter rechts der Roboterachse; der Vorausschau-Punkt liegt links von ihr. Wo der Roboter selbst steht, sagt diese eine Zahl nicht, das zeigt die nächste Folie. Welche Linien zu Ihrer Spur gehören, ist eine Entwurfsentscheidung Ihres Teams.

Mittellinie aus VL 05: $\text{spalte} = a \cdot \text{zeile} + b$ mit $a = -0{,}105$, $b = 116{,}8$

$$
\begin{aligned}
\text{Mittellinie, Zeile 128:}\quad & 116{,}8 - 0{,}105 \cdot 128 = 103{,}4 \\
\text{Spurmitte (+ halbe Spurbreite } 0{,}11\ \text{m} = 44\ \text{px):}\quad & 103{,}4 + 44 = 147{,}4 \\
\text{seitlich: } y = (140 - 147{,}4) \cdot 2{,}5\ \text{mm} \quad & \approx -1{,}8\ \text{cm}
\end{aligned}
$$

**Ergebnis:** Spurmitte 1,8 cm **rechts** → Abweichung $\approx +1{,}8$ cm (Vorausschau-Punkt links der Spurmitte)

+ Modell auswerten, nicht die Pixel der Zeile (Strichlücke)
+ welche Linien zur eigenen Spur gehören: **Entwurfsentscheidung**

### Weitere Verfahren für die Lage in der Spur

    --{{0}}--
Ein einziger Vorausschau-Wert vermischt Versatz und Blickrichtung. Mit den Zahlen aus VL 05 wird das deutlich. Die Steigung liefert den Winkel: Tangens psi ist minus a, also rund sechs Grad nach links. Der Achsabschnitt der Spurmitte an der Radachse ergibt einen Versatz von 1,3 Zentimetern nach rechts. Der Roboter steht also rechts der Spurmitte und schaut nach links, und die Vorausschau meldet trotzdem eine Abweichung von plus 1,8 Zentimetern. Für die Spurmitte selbst gibt es zwei Wege. Die Mitte zwischen Mittel- und Randlinie braucht beide Linien, hängt aber nicht an der Spurbreite. Eine Linie plus halbe Spurbreite kommt mit einer Linie aus, setzt aber die Breite voraus. Fehlt eine Linie, rechnet man mit der anderen und der halben Breite weiter. Mehrere Vorausschau-Punkte schließlich zeigen eine Kurve früher an, die fernen sind aber ungenauer.

$$
y_\text{Mitte}(x) = -\frac{\Delta y}{\cos\psi} - x \tan\psi, \qquad \text{aus } \text{spalte} = a \cdot \text{zeile} + b:\ \tan\psi = -a
$$

**VL-05-Werte:** $\psi \approx 6°$ nach links, $\Delta y \approx -1{,}3$ cm (rechts) — die Vorausschau meldet trotzdem $+1{,}8$ cm

<!-- data-type="none" -->
| Verfahren | Stärke | Schwäche | wann sinnvoll |
| :-- | :-- | :-- | :-- |
| Abstand an einem Vorausschau-Punkt (heute im Detail) | eine Zahl, einfach zu messen | Versatz und Blickrichtung vermischt; schlägt in Kurven aus | einfacher Regler, gerade oder sanft gekrümmte Spur |
| Winkel zur Spur: $\psi$ aus der Steigung, $\Delta y$ aus dem Achsabschnitt | trennt Versatz und Blickrichtung → getrennt gewichtbar | braucht ein Linienmodell über eine längere Strecke; Achsabschnitt extrapoliert | Regler mit zwei Größen (Block 5) |
| mehrere Vorausschau-Punkte, z. B. 0,20 / 0,30 / 0,45 m | erkennt Kurven früh, Mittelung dämpft Ausreißer | ferne Punkte ungenauer; Gewichtung ist zu wählen | Kurven, höhere Geschwindigkeit |
| Spurmitte = Mitte zwischen Mittel- und Randlinie | robust gegen abweichende Spurbreite | braucht **beide** Linien im Bild | beide Linien zuverlässig sichtbar |
| Spurmitte = eine Linie + halbe Spurbreite (0,11 m) | **eine** Linie genügt | hängt an der bekannten Spurbreite | Rückfall, wenn eine Linie fehlt (Strichlücke, Reflex, Kurve) |

**Entwurfsentscheidung:** welche Randlinie zur eigenen Spur gehört — und was gilt, wenn eine Linie fehlt

### Lage nachrechnen

    --{{0}}--
Zum Nachrechnen im Selbststudium: dieselbe Rechnung wie auf den beiden Folien davor. Die Spurmitte ist hier die Mittellinie plus eine halbe Spurbreite; das ist nur eine der Varianten aus der Tabelle, die Wahl treffen Sie in Ihrem Team.

```python lage.py
import numpy as np

a, b = -0.105, 116.8                  # Mittellinie aus VL 05: spalte = a · zeile + b
s, x_max, y_max = 400, 0.62, 0.35     # Draufsicht-Format
L = 0.30                              # Vorausschau in m; ausprobieren: 0.20, 0.45

zeile = (x_max - L) * s                           # Zeile der Vorausschau (128)
spalte_mitte = a * zeile + b                      # Modell auswerten, nicht die Pixel der Zeile
spalte_spur = spalte_mitte + 0.11 * s             # Spurmitte hier: Mittellinie + halbe Spurbreite (0,11 m)
                                                  # – nur eine Variante, Ihre Entscheidung (Tabelle unten)
abweichung = -(y_max - spalte_spur / s)           # Abweichung(L) = -y_Mitte(L); y links positiv

psi = np.arctan(-a)                               # Winkel zwischen Roboter und Spur
dy = (abweichung - L * np.tan(psi)) * np.cos(psi) # seitlicher Versatz des Roboters selbst

print(f"Zeile {zeile:.0f}: Mittellinie in Spalte {spalte_mitte:.1f}, Spurmitte in Spalte {spalte_spur:.1f}")
print(f"Abweichung({L:.2f} m) = {abweichung * 100:+.1f} cm")
print(f"psi = {np.degrees(psi):.1f}°, Versatz Δy = {dy * 100:+.1f} cm")
```
@python

**Ausprobieren:** Vorausschau $L = 0{,}20$ und $0{,}45$ m – wird die Abweichung größer oder kleiner, und was passiert mit $\Delta y$? Erst vorhersagen, dann prüfen.

## Baukasten: Ihre eigene Kette

    --{{0}}--
Hier liegen alle Bausteine aus VL 05 und VL 06 nebeneinander. Je Stufe steht, was hineingeht und was herauskommt, welches Verfahren wir im Detail behandelt haben und welche nur benannt. Entscheidend für eine eigene Kette ist die letzte Spalte: Manche Verfahren verlangen ein bestimmtes Ergebnis der Stufe davor, andere vertragen sich nicht. Und jede Stufe, die Sie bauen, ist wie ein Treiber: Stellen Sie ihr dieselben fünf Fragen wie in VL 04. Für Stufe 8 heißt das zum Beispiel: Sie liefert Meter in base_footprint, aber eine geschätzte Größe, und ihr Wert ist so alt wie das Bild. Ein Kantenbild aus Canny zum Beispiel besteht aus Konturen statt Flächen und braucht ein Closing; wer im Schrägbild bleibt, muss Schwellen, Kerne und Formmerkmale an die Zeile anpassen.

<!-- data-type="none" -->
| Stufe | Eingang → Ausgang | im Detail · nur benannt | erfordert / verträgt sich nicht mit |
| :-- | :-- | :-- | :-- |
| 1 Aufnahme | `CompressedImage` → Bild | dekodieren, fünf Fragen an den Kameratreiber · Rohbild `Image`, geringere Auflösung/Rate | höhere Auflösung → mehr Rechenzeit in allen Stufen |
| 2 Entzerren | Rohbild → entzerrtes Bild (oder Punkte) | Tabellen + `remap` · `undistortPoints`, Fischauge, gar nicht | braucht $K$, $D$; `undistortPoints` → Stufen 4–7 sehen gekrümmte Linien |
| 3 Ansicht | entzerrtes Bild → Draufsicht 200 × 280 | $H$ aus Punktpaaren, `warpPerspective` · Schrägbild + Punkte transformieren, $H$ aus $K$ + Montage, ROI | Punktpaar-$H$ braucht entzerrtes Bild; Schrägbild → Schwellen, Kerne, Formmerkmale zeilenabhängig; Keile maskieren |
| 4 Segmentieren | Bild → Maske oder Kantenbild | Otsu; Sobel, Canny · fester/adaptiver Schwellwert, HSV, lernbasiert | Canny → Konturen statt Flächen, Closing nötig; schwarze Keile verziehen Otsu |
| 5 Bereinigen | Maske → bereinigte Maske | Opening/Closing · Median/Gauß vorab, Flächenfilter | feste Kerngröße passt nur bei gleicher Linienbreite (Draufsicht) |
| 6 Zerlegen und auswählen | Maske → Komponenten mit Klasse | Komponenten + Formmerkmale · `findContours`, Sliding Window, Hough | Hough braucht ein Kantenbild; Merkmale in Metern nur in der Draufsicht |
| 7 Linienmodell | Pixel einer Linie → $\text{spalte} = a \cdot \text{zeile} + b$ | `polyfit` · RANSAC, Hough-Gerade, Parabel/Spline, Tracking | `polyfit` reagiert auf Ausreißer → Stufe 6 muss sauber trennen |
| 8 Lage in der Spur | Linienmodell → Abweichung in m | Vorausschau · Winkel, mehrere Punkte, Spurmitte aus zwei Linien / einer Linie + halber Breite | Meter nur über Draufsicht oder transformierte Punkte; braucht Spurbreite oder zweite Linie |

**Prüfraster je Stufe** — die fünf Treiberfragen aus VL 04, gestellt an Ihre eigene Stufe, Beispiel Stufe 8:

<!-- data-type="none" -->
| Frage | Stufe 8: Abweichung in der Vorausschau |
| :-- | :-- |
| 1 Rate, Rechenzeit | einmal je Bild, ≈ 20 Hz; ganze Kette ≤ ≈ 49 ms |
| 2 Stempel | Stempel des Bildes übernehmen — Wert ist ≈ 0,4 s alt |
| 3 Einheit, Frame | Meter, `base_footprint` |
| 4 gemessen oder geschätzt | geschätzt: aus Linienmodell und Spurbreite, bei fehlender Linie Rückfall |
| 5 Unsicherheit | ≈ 1 Draufsicht-Pixel (2,5 mm) nur nah; Streuung über mehrere Bilder messen |

### Hörsaalaufgabe: Eigene Kette skizzieren

    --{{0}}--
Jetzt sind Sie dran. Skizzieren Sie zu zweit eine Kette von Stufe eins bis acht. Wählen Sie je Stufe ein Verfahren aus dem Baukasten und nennen Sie einen Grund dafür. Jedes Paar nimmt eine der beiden Randbedingungen; sie verändert, welche Wahl sinnvoll ist. Prüfen Sie Ihre Stufen dabei mit dem Prüfraster: Welche Einheit und welchen Frame liefert sie, ist ihr Ergebnis gemessen oder geschätzt, und passt ihre Rechenzeit zusammen mit den anderen in die knapp fünfzig Millisekunden zwischen zwei Bildern? Danach stellen einige Paare ihre Kette vor, und wir vergleichen, wie verschieden die Lösungen ausfallen.

**Aufgabe (zu zweit):** je Stufe 1–8 **ein** Verfahren und **ein** Grund — unter einer Randbedingung:

<!-- data-type="none" -->
| | Randbedingung |
| :-- | :-- |
| A | Rechenzeit knapp: Roboterrechner schon zu zwei Dritteln ausgelastet |
| B | Kurvenstrecke, Mittellinie mit langen Lücken |

<!-- data-type="none" -->
| Stufe | Ihre Wahl | Grund | Prüfraster: 3 Einheit/Frame · 4 gemessen/geschätzt · 1 Rechenzeit |
| :-- | :-- | :-- | :-- |
| 1 Aufnahme | | | |
| 2 Entzerren | | | |
| 3 Ansicht | | | |
| 4–7 (VL 05) | | | |
| 8 Lage in der Spur | | | |

**Danach:** Kette in zwei Sätzen vorstellen — was hat die Randbedingung verändert, passt die Summe der Rechenzeiten in ≈ 49 ms?

## Zusammenfassung

    --{{0}}--
Fassen wir zusammen. Die Kamera bildet die Welt nach dem Lochkameramodell ab, dabei geht die Tiefe verloren. Die Linse verbiegt das Bild zusätzlich, besonders am Rand. Mit der Kalibrierung messen wir K und D, mit Nachschlagetabellen entzerren wir jedes Bild in gut einer Millisekunde. Weil die Fahrbahn eben ist, holt die Homographie die verlorene Information für alle Punkte auf dem Boden zurück. Aus dem Linienmodell wird mit der Spurbreite die Lage in der Spur. Für jede der drei Stufen kennen Sie ein Verfahren im Detail und weitere mit ihren Stärken und Schwächen. Zurück zur Leitfrage: Im Rohbild war die Spur unten fast sechshundert Pixel breit, oben gut hundertfünfzig. In der Draufsicht ist sie überall achtundachtzig Pixel breit, und die Lage der Spurmitte in Zeile 128 sagt in Zentimetern, wie weit der Roboter dreißig Zentimeter voraus neben ihr steht. Eine solche Zahl liefert Ihre Spurerkennung in P 3; auf welchem Weg, entscheidet Ihr Team.

<!-- data-type="none" -->
| Begriff              | In einem Satz                                                                     | Wieder in      |
| :------------------- | :-------------------------------------------------------------------------------- | :------------- |
| Lochkameramodell     | $u = f_x X/Z + c_x$ — Punkte auf einem Sehstrahl landen auf demselben Pixel        | P 2            |
| Kamera-Matrix $K$    | Brennweite in Pixeln und Hauptpunkt                                                | Ü 4, P 2       |
| Verzeichnung $D$     | Linse verbiegt mit $r^2$, $r^4$, …; $k_1 < 0$ tonnenförmig                         | Ü 4, P 2       |
| Kalibrierung         | $K$ und $D$ aus vielen Schachbrettlagen; Reprojektionsfehler prüfen                | Ü 4, P 2       |
| Entzerren            | Tabellen einmal berechnen (`initUndistortRectifyMap`), dann `remap` (≈ 1,3 ms)     | P 2            |
| Homographie $H$      | $3 \times 3$, bildet eine Ebene ab; 4 Punktpaare, `findHomography`                 | P 2            |
| Draufsicht           | gemeinsames Format 200 × 280, 400 px/m; gilt nur für Bodenpunkte und feste Kamera  | P 2, P 3       |
| Vorausschau          | Abweichung $= \Delta y/\cos\psi + L\tan\psi$ — Versatz + Blickrichtung             | P 3, Block 5   |
| Spurmitte            | zwei Linien mitteln oder eine Linie + halbe Spurbreite                             | P 3            |
| Weitere Verfahren    | je Stufe abwägen: Punkte statt Bild, Schrägbild statt Draufsicht, Winkel statt Abstand | P 2, P 3   |

**Zurück zur Leitfrage:** Spurbreite im Rohbild 600 → 150 px, in der Draufsicht überall $0{,}22 \cdot 400 = 88$ px

+ **Ü 4:** an vorgegebenen Bildern kalibrieren, Bildknoten schreiben, `cameracalibrator` ausprobieren
+ **P 2, P 3:** eigene Kette aus den Bausteinen von VL 05 und VL 06, Wahl begründen

## Aufgabe der Woche

    --{{0}}--
Die Aufgaben dieser Woche sind kurz. Wenn Sie sie lösen, haben Sie drei Grundrechnungen im Kopf: ein Punkt ins Bild, ein Bodenpunkt in die Draufsicht und die Reihenfolge der Brettecken. Die vierte Aufgabe führt Ihre Kettenskizze aus der Hörsaalaufgabe weiter, die Selbstkontrolle prüft, ob Sie Ihre Wahl begründen können.

1. **Von Hand projizieren:** Mit $f_x = f_y = 530$, $c_x = 318$, $c_y = 243$ — wo landet der Punkt $X = -0{,}2$ m, $Y = 0{,}1$ m, $Z = 0{,}8$ m? Ist er im Bild (640 × 480)?
2. **Draufsicht** (gemeinsames Format): Die Mittellinie liegt 0,40 m vor dem Roboter bei $y = +0{,}11$ m. Welche (Spalte, Zeile) hat sie?
3. **Brettecken:** Brett mit $4 \times 3$ inneren Ecken, Feldgröße 3 cm, nächste Reihe bei 0,20 m. Bodenpunkte aller 12 Ecken in der Reihenfolge des durchgerechneten Beispiels (Reihe $j = 0$ zuerst, darin von rechts nach links). Liegt die Brettmitte auf $y = 0$?
4. **Kette begründen:** Spielen Sie Ihre Skizze aus der Hörsaalaufgabe für eine **zweite** Randbedingung durch. Welche Stufen ändern sich?
5. Selbstkontrolle auf der nächsten Folie bearbeiten.

<details>
<summary>Lösungen zu 1–3 anzeigen</summary>

**1.** $u = 530 \cdot (-0{,}25) + 318 = 185{,}5$, $v = 530 \cdot 0{,}125 + 243 = 309{,}25$ — ja, im Bild.

**2.** Spalte $= (0{,}35 - 0{,}11) \cdot 400 = 96$, Zeile $= (0{,}62 - 0{,}40) \cdot 400 = 88$, also $(96, 88)$.

**3.** $y$ läuft über $-0{,}045;\ -0{,}015;\ 0{,}015;\ 0{,}045$, $x$ über $0{,}20;\ 0{,}23;\ 0{,}26$. Erste Ecke $(0{,}20;\ -0{,}045)$, letzte $(0{,}26;\ 0{,}045)$. Mittelwert der $y$-Werte: 0 — ja.

</details>

**Zum Weiterlesen**

+ [OpenCV: Camera Calibration (Python-Tutorial)](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html)
+ [ROS 2 Jazzy: camera_calibration – Monokamera kalibrieren](https://docs.ros.org/en/jazzy/p/camera_calibration/doc/tutorial_mono.html)
+ [OpenCV: Basic concepts of the homography](https://docs.opencv.org/4.x/d9/dab/tutorial_homography.html)
+ R. Szeliski: *Computer Vision: Algorithms and Applications*, 2. Aufl., Kap. 2.1 und 11.1 — [frei als PDF](https://szeliski.org/Book/)

### Selbstkontrolle: Kamera, Draufsicht und eigene Kette

Ordnen Sie zu: Was brauchen Sie für welchen Schritt?

- [[$K$ und $D$] [Homographie $H$] [Format der Draufsicht: $s$, $x_\text{max}$, $y_\text{max}$]]
- [     (X)          ( )                ( )         ]  Rohbild entzerren
- [     ( )          (X)                ( )         ]  entzerrtes Bild in die Draufsicht umrechnen
- [     (X)          ( )                ( )         ]  prüfen, ob die Kalibrierung plausibel ist
- [     ( )          (X)                ( )         ]  einen Bodenpunkt aus einem Pixel des entzerrten Bilds bestimmen
- [     ( )          ( )                (X)         ]  aus Pixeln der Draufsicht Meter auf dem Boden berechnen
***
$K$ und $D$ beschreiben die Kamera selbst, $H$ die Lage der Kamera zum Boden. Innerhalb der Draufsicht genügt ihr Format: der Maßstab $s$ für Abstände, dazu $x_\text{max}$ und $y_\text{max}$ für die Lage des Ursprungs.
***

Ihr Roboter stößt gegen eine Wand, danach sitzt die Kamera etwas schief in ihrer Halterung. Linse und Fokus sind unberührt. Was müssen Sie neu bestimmen?

[( )] nur $K$ und $D$
[(X)] nur die Homographie
[( )] beides
***
$K$ und $D$ beschreiben die Kamera selbst; ein Verdrehen in der Halterung ändert nur ihre Lage zum Boden ($R$, $t$) und damit $H$. Nach Fokusänderung oder Kameratausch wäre auch eine neue Kalibrierung fällig.
***

Ihre Kette ist zu langsam. Die Segmentierung klappt aber auch im Schrägbild zuverlässig. Welche Wahl für die Stufen 2 und 3 spart am meisten?

[( )] `cv2.undistort` statt `remap`
[( )] ganzes Bild entzerren und in die Draufsicht umrechnen, nur mit kleinerem Ausschnitt
[(X)] im Schrägbild segmentieren, nur die Linienpunkte entzerren und auf den Boden umrechnen
***
Punkte statt Bilder spart beide Bildumrechnungen. Der Preis: Stufen 4–6 sehen gekrümmte, nach oben schmaler werdende Linien. `cv2.undistort` wäre sogar langsamer.
***

Die Kamera wurde für eine neue Halterung um einige Grad steiler gestellt. Kein Brett ist zur Hand, Höhe und Neigung sind aber genau vermessen. Was ist sinnvoll?

[(X)] $H$ aus $K$ und Montage berechnen und an einer bekannten Linie prüfen
[( )] neu kalibrieren, um $K$ und $D$ zu erneuern
[( )] alte $H$ behalten — die Draufsicht ist robust gegen kleine Winkel
***
Die Lage zum Boden hat sich geändert, nicht die Linse. Ohne Brett bleibt das Rechnen aus der Montage; weil Neigungsfehler ferne Punkte stark verschieben, gehört eine Kontrolle an einer bekannten Linie dazu.
***

Auf einer Kurvenstrecke fehlt die gestrichelte Mittellinie oft über mehrere Bilder, die Randlinie ist durchgehend sichtbar. Welche Wahl für Stufe 8 trägt am besten?

[( )] nur die Mittellinie verwenden und bei Lücken den letzten Wert halten
[(X)] Mitte zwischen beiden Linien, wenn beide da sind — sonst Randlinie + halbe Spurbreite
[( )] nur einen Vorausschau-Punkt in 0,60 m Entfernung
***
Der Rückfall auf eine Linie plus halbe Spurbreite überbrückt Lücken. Ein alter Wert veraltet in der Kurve schnell, und ein ferner Punkt ist ungenauer und liegt eher in einer Lücke.
***

<!-- kurslandkarte:ausblick-start -->

--------------------------------------------------------------------------------

**🗺️ Nächster Halt:** VL 07 · LiDAR (Mi 16.12. · 11:30–13:00) – Sie werten die Abstandsmessungen des LiDAR aus und erkennen, was vor dem Roboter liegt. [Auf der Kurslandkarte ansehen](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=lid)

<!-- kurslandkarte:ausblick-ende -->
