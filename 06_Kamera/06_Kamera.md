<!--

author:   Sebastian Zug & Claude.ai & Claude Code (Opus 5.5) mit LiaScript Teaching-Agent
email:    sebastian.zug@informatik.tu-freiberg.de & Georg.Jaeger@informatik.tu-freiberg.de
version:  0.4.2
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
Im Praktikum soll Ihr TurtleBot eine einzige Zahl liefern: wie weit er neben der Mitte seiner Fahrspur steht. In VL 05 haben Sie in einer Draufsicht die Mittellinie gefunden. Die Kamera liefert aber keine Draufsicht. Messen Sie in diesem Kamerabild einmal die Spurbreite in Pixeln: Unten im Bild sind es fast sechshundert, oben nur gut hundertzwanzig. Und die rechte Randlinie ist gebogen, obwohl die Straße hier schnurgerade ist.

Kamerabild des TurtleBots, **gerades** Straßenstück:

![Kamerabild einer geraden Fahrbahn mit weißer Randlinie rechts und gestrichelter Mittellinie, perspektivisch verjüngt; die Randlinie ist zum Bildrand hin gekrümmt](./images/fahrbahn_roh.png "Rohbild der Kamera — berechnet mit derselben Kamera wie in den Testdaten des Praktikums. Die Straße ist gerade.")<!-- style="width: 50%;" -->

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

### Die Pipeline: VL 05 und heute

    --{{0}}--
Die Spurerkennung ist eine Kette von Stufen. In VL 05 ging es um die Mitte: Linie und Boden trennen, aufräumen, zerlegen, ein Linienmodell anpassen. Heute folgen die Stufen davor und dahinter: entzerren, in die Draufsicht umrechnen und am Ende die Lage in der Spur bestimmen. Je Stufe leiten wir ein Verfahren im Detail her und ordnen weitere nach Stärken und Schwächen ein. Daraus bauen Sie im Praktikum Ihre eigene Kette und begründen Ihre Wahl. Achten Sie auf die beiden Kästen: In VL 05 haben wir durchgehend in Pixeln gerechnet. Heute klären wir, was man über die Kamera wissen muss, um daraus Meter zu machen: die Verzeichnung, die Homographie und den Maßstab. Erst damit kann Stufe acht eine Lage in Metern ausgeben.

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
+ in VL 05 (blau): 1, 4–7 und Prüfen
+ je Stufe: ein Verfahren im Detail, weitere mit Stärken und Schwächen
+ Praktikum: Bausteine wählen, eigene Kette bauen, Wahl begründen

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
Ein Punkt im Abstand Z vor der Kamera, X nach rechts versetzt. Sein Strahl geht durch das Zentrum und trifft die Bildebene. Die beiden Dreiecke sind ähnlich, also verhält sich x zu f wie X zu Z. Daraus folgt sofort: Je weiter weg, desto näher an der Bildmitte. Die echte Bildebene liegt hinter dem Loch, das Bild steht dort Kopf; wir denken sie uns spiegelbildlich vor das Zentrum, dann entfällt das Minuszeichen. Lässt man f weg, bleiben die normierten Koordinaten, die Lage auf einer gedachten Bildebene im Abstand eins; sie brauchen wir gleich bei der Verzeichnung. Und alle Punkte auf demselben Strahl landen auf demselben Bildpunkt. Ein einzelnes Bild verrät deshalb nicht, ob ein Objekt klein und nah oder groß und fern ist.

![Lochkamera im Schnitt durch die X-Z-Ebene: vom Zentrum läuft die optische Achse Z nach rechts, die Achse X nach oben; im Abstand f vor dem Zentrum steht die Bildebene; ein Strahl vom Zentrum zum Punkt P mit den Koordinaten X und Z schneidet die Bildebene bei x; derselbe Strahl verlängert trifft den Punkt 2P = (2X, 2Z), der auf denselben Bildpunkt fällt; dazu die Beziehung der ähnlichen Dreiecke x durch f gleich X durch Z](images/lochkamera_seite.png "Schnitt in der X-Z-Ebene (X zeigt in der Kamera nach rechts): Bildebene gedacht vor dem Zentrum; für Y und y gilt dasselbe.")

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

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: flex-start;">

<div style="flex: 1; min-width: 300px;">

**Schritt 1 – Lochkamera:** Punkt auf den Sensor, in mm, Ursprung optische Achse

$$
x = f\,\frac{X}{Z}, \qquad y = f\,\frac{Y}{Z}
$$

**Schritt 2 – ins Pixelraster:** durch die Pixelgröße $s$ teilen, Ursprung nach oben links schieben

$$
u = \frac{x}{s} + c_x, \qquad v = \frac{y}{s} + c_y
$$

**Zusammen** mit der Brennweite in Pixeln $f_x = f/s$:

$$
u = f_x\,\frac{X}{Z} + c_x, \qquad v = f_y\,\frac{Y}{Z} + c_y
$$

</div>

<div style="flex: 1; min-width: 300px;">

![Pixelraster 640 mal 480 mit zwei Koordinatensystemen: blau u und v in Pixeln mit Ursprung oben links, orange x und y in Millimetern mit Ursprung im Hauptpunkt bei Spalte 318 und Zeile 243; ein Bildpunkt liegt 0,61 Millimeter rechts des Hauptpunkts, das sind 106 Pixel, also Spalte 424](images/kameramatrix_ursprung.png "Zwei Ursprünge: Sensor in mm am Hauptpunkt, Bild in Pixeln oben links (Testkamera).")

</div>

</section>

<!-- data-type="none" -->
| Parameter  | Bedeutung                                         | Plausibel, wenn …                     |
| ---------- | ------------------------------------------------- | ------------------------------------- |
| $f_x, f_y$ | Brennweite in Pixeln: Optik und Pixelraster in einer Zahl | fast gleich groß (quadratische Pixel) |
| $c_x, c_y$ | Hauptpunkt: wo die optische Achse das Bild trifft | nahe der Bildmitte, selten genau dort |

**Brennweite in Pixeln:** Raspberry-Pi-Kamera v2, $f = 3{,}04$ mm, Pixel bei 640 × 480 ≈ $5{,}7\ \mu\text{m}$ → $f_x \approx 530$ px

    {{1}}
************************************************************

**Als Matrix:** erst linear multiplizieren, dann durch die dritte Komponente teilen (homogen, VL 03)

$$
K \begin{bmatrix} X \\ Y \\ Z \end{bmatrix}
= \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}
\begin{bmatrix} X \\ Y \\ Z \end{bmatrix}
= \begin{bmatrix} f_x X + c_x Z \\ f_y Y + c_y Z \\ Z \end{bmatrix}
\;\xrightarrow{\;:\,Z\;}\;
\begin{bmatrix} u \\ v \\ 1 \end{bmatrix}
$$

+ kurz: $\lambda\,(u, v, 1)^\top = K\,(X, Y, Z)^\top$ mit $\lambda = Z$ – beim Teilen geht die Tiefe verloren
+ lohnt sich, weil sich Matrizen verketten: mit der Pose der Kamera wird daraus die Homographie $H$ (Stufe 3)

************************************************************

    {{2}}
************************************************************

**Testkamera:** $f_x = f_y = 530$, $c_x = 318$, $c_y = 243$. Der Punkt $(0{,}1;\ 0{,}05;\ 0{,}5)$ m landet in Spalte $u = 424$.

**Frage an Sie:** In welcher Spalte landet der Punkt $(0{,}2;\ 0{,}1;\ 1{,}0)$ m?

************************************************************

    --{{0}}--
Die Lochkamera liefert einen Punkt auf dem Sensor, in Millimetern und gemessen ab der optischen Achse. Ein Bild zählt aber in Pixeln, und zwar ab der Ecke oben links. Zwei Schritte machen daraus Pixelkoordinaten. Erstens teilen wir durch die Größe eines Pixels. Zweitens schieben wir den Ursprung: Die optische Achse trifft das Bild im Hauptpunkt c x, c y, also addieren wir ihn. In der Skizze liegt ein Punkt 0,61 Millimeter rechts der Achse. Bei knapp sechs Mikrometern je Pixel sind das 106 Pixel, plus 318 ergibt Spalte 424. Fasst man Brennweite und Pixelgröße zusammen, entsteht die Brennweite in Pixeln, f x. Bei der Raspberry-Pi-Kamera sind das drei Millimeter durch knapp sechs Mikrometer, etwa 530 Pixel. Dass v nach unten wächst, passt übrigens: Im Kamera-System zeigt Y nach unten.

    --{{1}}--
Dieselbe Rechnung lässt sich als Matrix schreiben. Das Teilen durch Z ist nicht linear, deshalb rechnen wir wie in VL 03 homogen: K mal dem Punkt ergibt einen Vektor, dessen dritte Komponente die Tiefe Z ist. Teilen wir durch sie, stehen u, v und eins da. Das Lambda in der kurzen Schreibweise ist also einfach Z. Genau beim Teilen geht die Tiefe verloren. Die Matrixform lohnt sich, weil man sie mit der Drehung und Verschiebung der Kamera verketten kann; daraus wird gleich die Homographie für die Draufsicht.

    --{{2}}--
Jetzt mit Zahlen. Die Testkamera hat 530 Pixel Brennweite und den Hauptpunkt 318, 243. Der Punkt mit X gleich 0,1 und Z gleich 0,5 landet in Spalte 424. Und wo landet der Punkt, der in jeder Richtung doppelt so weit weg ist?

    --{{3}}--
Wieder in Spalte 424. Der Punkt liegt auf demselben Sehstrahl, X durch Z ist unverändert. Genau das meint der Satz: Die Tiefe geht verloren.

{{3}}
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
Damit beginnt Stufe 2, das Entzerren. Echte Kameras haben kein Loch, sondern eine Linse. Sie sammelt mehr Licht, verbiegt dafür aber die Strahlen, besonders weit außen. Links sehen Sie ein Schachbrett, wie es die Kamera aufnimmt: Die Linien sind tonnenförmig gewölbt. Rechts dasselbe Bild nach der Entzerrung. Ein negatives k1 staucht den Rand, das Bild wirkt tonnenförmig, typisch für Weitwinkel. Ein positives k1 dehnt ihn, kissenförmig. Was k1 genau ist und wie das Modell rechnet, zeigt die nächste Folie.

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

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 2:** gerade Kanten bleiben gerade

+ Eingang: Rohbild → Ausgang: entzerrtes Bild, mit $K$ und $D$ aus der Kalibrierung
+ gut, wenn: Reprojektionsfehler einige Zehntel Pixel, Kanten am Bildrand gerade

</div>

![Links ein Schachbrett mit nach außen gewölbten Linien, rechts dasselbe Schachbrett mit geraden Linien](./images/verzeichnung.png "Tonnenförmige Verzeichnung ($k_1 < 0$) und ihre Korrektur")

+ Linse statt Loch: mehr Licht, aber die Strahlen werden verbogen – außen am stärksten
+ gerade Kanten erscheinen gekrümmt; die Kalibrierung misst, wie stark → Parameter $D$

<!-- data-type="none" -->
| Vorzeichen von $k_1$ | Verzeichnung                            | Typisch für                                   |
| :------------------- | :-------------------------------------- | :-------------------------------------------- |
| $k_1 < 0$            | **tonnenförmig** — Rand wird gestaucht  | Weitwinkel, z.B. die Kamera unserer Testdaten |
| $k_1 > 0$            | **kissenförmig** — Rand wird gedehnt    | Teleobjektive                                 |

### Das Verzeichnungsmodell

```mermaid @mermaid
flowchart LR
  P["3D-Punkt<br/>(X, Y, Z)"] -->|": Z"| N["ideal, normiert<br/>(x<sub>n</sub>, y<sub>n</sub>)"]
  N -->|"Verzeichnung D"| V["verzerrt, normiert<br/>(x<sub>v</sub>, y<sub>v</sub>)"]
  V -->|"K"| U["Pixel (u, v)<br/>im Rohbild"]
  style V fill:#ffa600,stroke:#b37400,color:#000
```

+ die Verzeichnung greift **zwischen** „$: Z$“ und $K$ an – auf normierten Koordinaten (ohne Einheit, Hauptpunkt = 0)
+ ohne Linsenfehler: $(x_v, y_v) = (x_n, y_n)$ – die reine Lochkamera
+ das Modell beschreibt, was die Linse tut: **ideal → verzerrt**

    --{{0}}--
Wo genau sitzt die Verzeichnung? Erinnern Sie sich an die Kette der Lochkamera: Den 3D-Punkt teilen wir durch Z und erhalten normierte Koordinaten, ohne Einheit, mit dem Hauptpunkt als Ursprung. Dann macht K daraus Pixel. Die Linse schiebt sich genau dazwischen: Sie nimmt den idealen Punkt x n, y n und verschiebt ihn zu x v, y v, v wie verzerrt. Erst dieser verschobene Punkt landet über K im Rohbild. Weil das auf normierten Koordinaten passiert, hängen die Parameter nicht von der Auflösung ab. Und merken Sie sich die Richtung: Das Modell rechnet von ideal nach verzerrt, so wie das Licht durch die Linse läuft.

{{1}}
****

![Zwei Gitterbilder über dem Pixelraster der Testkamera; grau ein ideales, gerades Gitter, blau dasselbe Gitter nach der Verzeichnung, orange Pfeile von idealen zu verzerrten Punkten, gestrichelt der Rand des Rohbilds 640 mal 480. Links radial: das Gitter wölbt sich tonnenförmig, alle Pfeile zeigen zum Hauptpunkt und werden nach außen länger, Gitterpunkte außerhalb des Rohbildrands werden ins Bild gezogen. Rechts tangential mit nur p1, stark übertrieben: alle Pfeile zeigen nach unten, außen länger; oben wird das Gitter zusammengeschoben, unten auseinandergezogen.](./images/verzeichnung_modell.png "Ein gerades Gitter nach radialer und tangentialer Verzeichnung (erzeugte Darstellung).")

**Das Modell** – radialer Faktor mal $x_n$, plus tangentialer Summand:

$$
\begin{aligned}
x_v &= \underbrace{x_n\,(1 + k_1 r^2 + k_2 r^4 + k_3 r^6)}_{\text{radial}} + \underbrace{2p_1 x_n y_n + p_2\,(r^2 + 2x_n^2)}_{\text{tangential}} \\[4pt]
y_v &= \underbrace{y_n\,(1 + k_1 r^2 + k_2 r^4 + k_3 r^6)}_{\text{radial}} + \underbrace{2p_2 x_n y_n + p_1\,(r^2 + 2y_n^2)}_{\text{tangential}}
\end{aligned}
\qquad r^2 = x_n^2 + y_n^2
$$

+ **radial** ($k_1, k_2, k_3$) – **symmetrisch:** Verschiebung hängt nur von $r$ ab, zur Mitte ($k_1 < 0$, tonnenförmig) oder nach außen
+ **tangential** ($p_1, p_2$, genauer: dezentrierend) – **unsymmetrisch:** Linse verkippt oder versetzt → alles rückt in eine Vorzugsrichtung, außen mehr
+ alle fünf zusammen: $D = (k_1,\ k_2,\ p_1,\ p_2,\ k_3)$, Modell `plumb_bob`

****

    --{{1}}--
Links sehen Sie, was der radiale Teil macht. Grau ist ein gerades Gitter, wie es die ideale Lochkamera zeigen würde, blau dasselbe Gitter im Rohbild. In der Formel ist das der erste Block: x n mal einem Faktor, der nur vom Abstand zum Hauptpunkt abhängt, nicht von der Richtung. Deshalb ist das Bild symmetrisch: Alle Pfeile zeigen zur Mitte, bei unserer Testkamera, weil k1 negativ ist, und das Gitter wölbt sich tonnenförmig. Nur die Linien durch den Hauptpunkt bleiben gerade. Weil der Faktor mit r Quadrat, r hoch vier und r hoch sechs wächst, sind die Pfeile in der Mitte fast null und außen lang. Und achten Sie auf die Ecken: Gitterpunkte, die ideal außerhalb des gestrichelten Rahmens lägen, werden ins Rohbild hineingezogen. Rechts der zweite Block, alles mit p1 und p2, hier stark übertrieben und nur mit p1. Er wird addiert und entsteht, wenn die Linse nicht genau zentriert und parallel vor dem Sensor sitzt. Der Name tangential ist historisch; treffender ist dezentrierend. Vergleichen Sie die Pfeile: Links zeigen alle zur Mitte, symmetrisch. Rechts zeigen alle ungefähr in dieselbe Richtung, nach unten, außen länger. Oben heißt das: nach innen, unten: nach außen. Das Gitter wird also nicht zur Mitte gezogen, es rutscht als Ganzes nach unten, oben zusammengeschoben, unten auseinandergezogen, als läge ein schwaches Prisma vor der Linse. Zusammen sind das die fünf Zahlen in D, in der Reihenfolge k1, k2, p1, p2, k3. OpenCV und ROS nennen dieses Modell plumb bob.

{{2}}
****

**Beispiel Testkamera** ($f_x = 530$, $c_x = 318$, $k_1 = -0{,}28$, $k_2 = 0{,}09$, Rest 0), idealer Punkt $x_n = 0{,}5$, $y_n = 0{,}3$:

<!-- data-type="none" -->
| Schritt          | Rechnung                                              | Ergebnis                      |
| :--------------- | :---------------------------------------------------- | :---------------------------- |
| Radius           | $r^2 = 0{,}5^2 + 0{,}3^2$                             | $0{,}34$                      |
| Faktor           | $1 - 0{,}28 \cdot 0{,}34 + 0{,}09 \cdot 0{,}34^2$     | $0{,}915$                     |
| verzerrt         | $x_v = 0{,}5 \cdot 0{,}915$                           | $0{,}458$                     |
| Pixel ideal      | $u = 530 \cdot 0{,}5 + 318$                           | $583$                         |
| Pixel im Rohbild | $u = 530 \cdot 0{,}458 + 318$                         | $\approx 560$ – 22 px zur Mitte |

****

    --{{2}}--
Ein Zahlenbeispiel in Modellrichtung. Der ideale Punkt hat r Quadrat null Komma drei vier. Eingesetzt gibt das den Faktor null Komma neun eins fünf: Der Punkt rückt um gut acht Prozent zur Mitte. In Pixeln landet er nicht bei fünfhundertdreiundachtzig, wie die Lochkamera sagt, sondern bei etwa fünfhundertsechzig. Diese Richtung ist einfach: einsetzen, ausrechnen, fertig.

{{3}}
****

**Und umgekehrt?** Gegeben ein Pixel im Rohbild, gesucht der ideale Punkt:

+ $x_v = x_n\,(1 + k_1 r^2 + \dots)$ mit $r$ aus dem **gesuchten** $x_n, y_n$ → im Allgemeinen keine geschlossene Lösung
+ nur iterativ: schätzen, vorwärts einsetzen, korrigieren – `cv2.undistortPoints`
+ Ecke des Rohbilds $(0, 0)$ → ideal bei $(-65, -50)$ px, also außerhalb des Bilds; $r^2 \approx 0{,}83$, Faktor $0{,}83$, Versatz ≈ 82 px
+ → ein ganzes Bild entzerrt man deshalb **vom idealen Zielpixel aus** in Modellrichtung („Bilder entzerren“)

****

    --{{3}}--
Jetzt die Frage, die beim Entzerren wirklich ansteht: Ich habe ein Pixel im Rohbild und will wissen, wo es ideal läge. Dafür müsste ich die Formel nach x n auflösen. Das geht nicht, denn r hängt selbst vom Gesuchten ab, und es entsteht ein Polynom siebten Grades. Man kann nur iterativ rechnen: schätzen, einsetzen, korrigieren, bis es passt. Das macht cv2.undistortPoints. Für die Ecke des Rohbilds ergibt sich ein idealer Punkt fünfundsechzig Pixel links und fünfzig Pixel oberhalb des Bildrands, gut achtzig Pixel entfernt. Für ein ganzes Bild mit dreihunderttausend Pixeln wäre diese Iteration teuer. Deshalb dreht man beim Entzerren den Spieß um: Man geht vom idealen Zielpixel aus und rechnet in Modellrichtung, wo es im Rohbild liegt. Das sehen wir gleich bei „Bilder entzerren“.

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
Zum Nachrechnen im Selbststudium. Der Code geht den schweren Weg, die Umkehrung: Er sucht zu einem Pixel des Rohbilds iterativ den idealen Punkt und wertet dort den radialen Faktor aus. Die Zahlen für die Ecke sind dieselben wie auf der Folie davor.

```python verzeichnung.py
import numpy as np
import cv2

K = np.array([[530.0, 0, 318.0], [0, 530.0, 243.0], [0, 0, 1]])   # Testkamera
D = np.array([-0.28, 0.09, 0.0005, -0.0004, 0.0])                # k1, k2, p1, p2, k3; ausprobieren: k2 = 0.0 (rechts mittig)
k1, k2 = D[0], D[1]

for name, (u, v) in {"Ecke oben links": (0, 0), "rechts mittig": (639, 243),
                     "unten mittig": (318, 479), "Bildmitte": (318, 243)}.items():
    # Umkehrung, iterativ: vom Rohbild-Pixel zum idealen (unverzerrten) Punkt, normiert
    x, y = cv2.undistortPoints(np.array([[[u, v]]], np.float64), K, D)[0, 0]
    r2 = x**2 + y**2                                   # r = Radius des idealen Punkts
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
Den Code dazu schreiben Sie in der Übung an vorgegebenen Bildern selbst. Hier zählt das Ergebnis. Mit dreißig Kalibrierbildern der Testkamera liegt der Reprojektionsfehler bei drei Zehnteln eines Pixels, und K trifft die wahren Werte bis auf wenige Promille. Am Roboter nimmt Ihnen das Werkzeug cameracalibrator die Schleife ab: Es zeigt das Kamerabild live, sammelt selbst geeignete Lagen und speichert das Ergebnis.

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
+ Code und Bedienung: in der Übung

****

### Das Ergebnis lesen: ost.yaml

    --{{0}}--
Das Ergebnis landet in einer kleinen Textdatei. Sie stammt hier aus einem eigenen Lauf mit anderen Bildern derselben Testkamera, deshalb weichen die Werte etwas von calibrateCamera ab, beim Hauptpunkt um gut ein halbes Pixel. Zwei Einträge brauchen Sie: die Kamera-Matrix und die Verzerrungskoeffizienten. cameracalibrator schätzt k1, k2, p1 und p2 und hält k3 standardmäßig bei null fest; für normale Objektive genügt das. Daneben steht eine Projektionsmatrix P, die oft verwirrt. Sie gehört zu einem entzerrten Bild, das zusätzlich beschnitten und neu skaliert wurde. Das ROS-Paket image_proc entzerrt mit dieser Matrix. Wer wie heute selbst entzerrt und dabei K als neue Kamera-Matrix angibt, rechnet mit K weiter und lässt P liegen. Und der Dateiname? ost ist ein historischer Name, das Werkzeug schreibt immer diese Datei. Welche Kalibrierung zu welcher Kamera gehört, entscheidet der Treiber: Er hat einen Parameter camera name und sucht standardmäßig im Ordner punkt ros, camera info, nach einer Datei mit genau diesem Namen. Also umbenennen und dorthin kopieren. Bequemer ist der Knopf COMMIT im cameracalibrator, solange der Treiber läuft: Dann schreibt der Treiber die Datei selbst an die richtige Stelle. Und jede Kamera braucht ihren eigenen Namen, sonst lesen baugleiche Roboter dieselbe Kalibrierung.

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
+ Name `ost` ist historisch – das Werkzeug schreibt immer `ost.yaml`; für den Treiber umbenennen
+ Zuordnung: Treiber (`camera_info_manager`) lädt `~/.ros/camera_info/<camera_name>.yaml` oder `camera_info_url`
+ einfacher: im `cameracalibrator` **COMMIT** statt SAVE – der Treiber schreibt die Datei selbst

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

**Vom Zielbild aus denken:** für jedes Pixel des geraden Zielbilds den Grauwert im Rohbild suchen

![Vier Bilder im Uhrzeigersinn. Oben links das leere Zielbild mit einem regelmäßigen Raster blauer Punkte, ein Punkt bei 583, 402 orange markiert, Grauwert gleich Fragezeichen. Oben rechts das verzerrte Rohbild der Fahrbahn mit denselben Rasterpunkten nach der Umrechnung mit K invers, D und K: das Raster ist tonnenförmig zur Mitte gezogen, der orange Punkt liegt bei 560,5 und 388,5. Unten rechts ein vergrößerter Ausschnitt des Rohbilds um diese Stelle: sie liegt zwischen vier Pixeln mit den Grauwerten 13, 15, 12 und 13, gewichtet gemittelt ergibt sich 13. Unten links das entzerrte Bild, die Linien sind gerade, das Zielpixel 583, 402 trägt den Grauwert 13.](./images/entzerren_idee.png "Entzerren vom Zielbild aus: für jedes Zielpixel die Stelle im Rohbild suchen und den Grauwert holen (Testkamera, erzeugte Darstellung).")

    --{{0}}--
Jetzt wollen wir mit K und D ein ganzes Bild gerade rücken. Der Trick ist, vom Zielbild aus zu denken. Oben links das Zielbild, noch leer. Seine Pixel stehen fest, ein ganz normales Raster; gesucht ist nur, welcher Grauwert in jedes Pixel gehört. Nehmen wir das orange Pixel bei fünfhundertdreiundachtzig, vierhundertzwei. Mit K invers wird daraus der Sehstrahl, D knickt ihn so, wie die Linse es tut, und K zeigt, wo er im Rohbild ankommt: bei fünfhundertsechzig Komma fünf, dreihundertachtundachtzig Komma fünf. Oben rechts sehen Sie das für alle Rasterpunkte: Im Rohbild liegen sie tonnenförmig, genau wie die Verzeichnung. Die Stelle fällt fast nie genau auf ein Pixel, sondern zwischen vier. Unten rechts wird deshalb gemittelt, gewichtet nach dem Abstand, hier ergibt das dreizehn. Diesen Wert tragen wir ins Zielpixel ein, unten links. Das Ganze für alle dreihunderttausend Pixel, und die Linien sind gerade. Wir rechnen also nie vom Rohbild ins Zielbild, sondern immer vom Ziel aus zurück, und dafür reicht die Modellrichtung von D.

{{1}}
****

```mermaid @mermaid
flowchart LR
    Z["Pixel (u, v)<br/>im Zielbild"] -->|"K⁻¹"| N["ideal, normiert<br/>(x<sub>n</sub>, y<sub>n</sub>)"]
    N -->|"Verzeichnung D<br/>(Modellrichtung)"| NV["verzerrt, normiert<br/>(x<sub>v</sub>, y<sub>v</sub>)"]
    NV -->|"K"| Q["Stelle (u′, v′)<br/>im Rohbild"]
```

+ je Zielpixel $(u, v)$: Stelle $(u', v')$ im Rohbild bestimmen, Grauwert interpolieren – das ist die **Modellrichtung** von $D$, keine Umkehrung nötig
+ $K^{-1}$ führt zurück zum **Sehstrahl** $(x_n, y_n, 1)$, nicht zum 3D-Punkt – die Tiefe bleibt unbekannt, wird hier aber nicht gebraucht
+ vom Rohbild aus ginge es schlechter: $D$ nur iterativ umkehrbar, und im Zielbild blieben Lücken
+ Zuordnung hängt **nur von $K$ und $D$** ab → einmal als Tabelle berechnen, dann je Bild nur nachschlagen

****

    --{{1}}--
Formal ist das die Kette, die Sie von der Modellfolie kennen. K invers macht aus dem Zielpixel den Sehstrahl. Das ist kein 3D-Punkt, die Tiefe kennen wir nicht, aber für die Verzeichnung brauchen wir sie auch nicht. D knickt den Strahl, in Modellrichtung, also einfach einsetzen. K zeigt, wo er auf dem Rohbild landet. Andersherum, vom Rohbild aus, müssten wir für jedes Pixel die Verzeichnung iterativ umkehren, und im Zielbild blieben Lücken. Und weil diese Zuordnung nur von K und D abhängt, nicht vom Bildinhalt, rechnen wir sie einmal als Tabelle aus und schlagen danach für jedes Bild nur noch nach.

### Entzerren im Code

    --{{0}}--
Im Code sind das zwei Funktionen. initUndistortRectifyMap rechnet die Tabelle einmal beim Start, remap schlägt für jedes Bild nach. Die Tabelle spart Zeit: cv2.undistort rechnet die Zuordnung bei jedem Bild neu und braucht deutlich länger, je nach Rechner zwei- bis sechsmal so lange. Die Laborkamera liefert etwa zwanzig Bilder pro Sekunde, gemessen 20,5; der ganzen Kette bleiben also knapp fünfzig Millisekunden je Bild.

+ `initUndistortRectifyMap`: Tabelle Zielpixel → Rohbild-Stelle, **einmal** beim Start
+ `remap`: für **jedes** Bild nachschlagen und interpolieren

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

ausschnitt = entzerrt[300:360, 40:120]                         # Kante eines Strichs der Mittellinie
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
Das ganze Bild zu entzerren ist der gründlichste Weg, aber nicht der einzige. Entzerrt man nur die wenigen Ergebnispunkte, kostet das fast nichts, aber die Stufen dazwischen sehen gekrümmte Linien. Für sehr weitwinklige Objektive gibt es ein eigenes Fischaugenmodell. Ganz auf das Entzerren zu verzichten spart Rechenzeit, trifft bei uns aber genau den wichtigen Bereich: Der Boden vor dem Roboter liegt unten im Bild. Dort verschiebt die Verzeichnung schon in der Mitte um etwa sechs Prozent, rund vierzehn Pixel, in den Ecken um siebzehn Prozent. Und ohne Kalibrierung lässt sich dieser Fehler nur grob abschätzen.

<!-- data-type="none" -->
| Verfahren | Stärke | Schwäche | wann sinnvoll |
| :-- | :-- | :-- | :-- |
| ganzes Bild: Tabellen + `remap` (heute im Detail) | jedes Pixel korrigiert, gerade Linien bleiben gerade | ≈ 1,3 ms je Bild; am Rand geht Bildinhalt verloren oder bleibt leer | Standard, Kontrollbild |
| nur Punkte entzerren: `cv2.undistortPoints` | nur wenige Punkte → fast keine Rechenzeit | Stufen 4–7 sehen gekrümmte Linien; ohne `P=K` normierte statt Pixel-Koordinaten | Kette liefert wenige Punkte, Rechenzeit knapp |
| Fischaugenmodell: `cv2.fisheye` | passt bei sehr großem Bildwinkel, wo `plumb_bob` am Rand versagt | eigene Funktionen und Koeffizienten, Kalibrierung empfindlicher | Fischaugen- und starke Weitwinkelobjektive |
| gar nicht entzerren | keine Rechenzeit | Boden vor dem Roboter liegt unten im Bild: unten mittig schon ≈ 6 % (≈ 14 px), Ecken ≈ 17 % (≈ 80 px); ohne Kalibrierung Fehler nur grob abschätzbar | nur wenn der ausgewertete Bereich wirklich nahe der Bildmitte liegt |

## Homographie: vom Bild auf den Boden

    --{{0}}--
Stufe 3 ist die Ansicht: Wir rechnen das Bild in eine Draufsicht um, so als schaute die Kamera senkrecht von oben. Ein einzelnes Bild verrät keine Tiefe. Aber die Fahrbahnlinien liegen alle auf dem Boden, und der ist flach. Dann gehört jeder Bildpunkt des Bodens zu genau einem Punkt auf dem Boden. Links sehen Sie vier Punkte, deren Lage auf dem Boden wir kennen, zum Beispiel Klebemarken oder die Ecken eines Schachbretts. Im Bild bilden sie ein Trapez, weil Fernes kleiner erscheint. In der Draufsicht sind es dieselben vier Punkte, jetzt als Rechteck, im richtigen Maßstab. Die Abbildung von der einen Ebene auf die andere ist eine Matrix mit drei mal drei Einträgen, die Homographie H. Wir müssen sie nicht herleiten, wir messen sie: Vier Punktpaare genügen, OpenCV rechnet H aus. Und die Draufsicht entsteht dann genau wie beim Entzerren: Für jedes Pixel der Draufsicht schlagen wir nach, wo es im Bild liegt. Woher H theoretisch kommt, steht zum Nachlesen in der Aufklappbox.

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

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 3:** der Boden von oben, überall im gleichen Maßstab

+ Eingang: entzerrtes Bild → Ausgang: Draufsicht mit festem Maßstab (mm je Pixel)
+ gut, wenn: bekannte Bodenpunkte (Klebemarken, Brettecken) an der richtigen Stelle landen und die Spurbreite (0,22 m) überall ≈ 88 px breit ist

</div>

![Links das entzerrte Fahrbahnbild mit vier orangen Punkten auf dem Boden, beschriftet mit ihrer Lage vor und links vom Roboter in Metern: 0,20 und 0,45 Meter voraus, je 0,10 Meter links und rechts; im Bild bilden sie ein Trapez, oben schmaler. Ein oranger Pfeil mit H führt nach rechts zur Draufsicht mit 10-Zentimeter-Raster: dieselben vier Punkte bilden dort ein Rechteck, die Fahrbahnlinien sind parallel.](./images/homographie_idee.png "Vier Bodenpunkte: im Bild ein Trapez, in der Draufsicht ein Rechteck – die Homographie H bildet das eine auf das andere ab (erzeugte Darstellung).")

+ Boden ist **flach** → jeder Bodenpunkt im Bild gehört zu genau einem Punkt auf dem Boden – keine Tiefe nötig
+ Bild ↔ Boden: Abbildung **Ebene → Ebene**, beschrieben durch eine $3 \times 3$-Matrix $H$, die **Homographie**
+ $H$ wird **gemessen**: Punkte mit bekannter Bodenlage im Bild finden → `findHomography`
+ Draufsicht erzeugen wie beim Entzerren: für jedes Draufsicht-Pixel die Stelle im Bild nachschlagen → `warpPerspective`
+ gilt nur für den **Boden** – alles, was hochsteht, wird verzerrt („Grenzen der Draufsicht“)

<details>
<summary>Zum Nachlesen: woher $H$ kommt – aus $K$ und der Montage der Kamera</summary>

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

</details>

### Ein Punkt durch H

    --{{0}}--
Wie rechnet H einen einzelnen Punkt um? Nehmen wir die Matrix, die OpenCV aus den vier Punktpaaren der Grafik bestimmt hat; sie rechnet direkt vom Bildpixel in Draufsicht-Pixel. Erstens hängen wir an den Pixel eine Eins an. Zweitens multiplizieren wir mit H und bekommen drei Zahlen. Drittens teilen wir die ersten beiden durch die dritte, w. Das Ergebnis sind Spalte und Zeile in der Draufsicht, und über das Format, das wir gleich festlegen, Meter. Vergleichen Sie die beiden Spalten der Tabelle: Für den nahen Punkt ist w gut drei, für den fernen knapp zwei. Je weiter oben im Bild, desto kleiner w und desto stärker wird beim Teilen gestreckt. Genau das zieht das Trapez zum Rechteck auseinander. Der ferne Punkt ist übrigens eine der vier Ecken: Er landet exakt auf der Rechteckecke, 0,45 Meter voraus, zehn Zentimeter rechts. Mehr als diese drei Schritte rechnet H nicht.

$$
\begin{bmatrix} a \\ b \\ w \end{bmatrix} = H \begin{bmatrix} u \\ v \\ 1 \end{bmatrix},
\qquad \text{Spalte} = \frac{a}{w}, \quad \text{Zeile} = \frac{b}{w}
\qquad\text{hier: } H = \begin{bmatrix} 0{,}611 & 1{,}094 & -54{,}1 \\ 0{,}001 & 2{,}132 & -122{,}1 \\ 0 & 0{,}0078 & 1 \end{bmatrix}
$$

<!-- data-type="none" -->
| Schritt                              | Pixel nah, mittig | Pixel fern, Ecke oben rechts |
| :----------------------------------- | :------------------------- | :--------------------------- |
| ① Pixel $(u, v)$, Eins anhängen      | $(320;\ 300;\ 1)$          | $(444{,}4;\ 118{,}6;\ 1)$    |
| ② mit $H$ multiplizieren → $(a, b, w)$ | $(469{,}7;\ 517{,}9;\ 3{,}35)$ | $(347{,}3;\ 131{,}2;\ 1{,}93)$ |
| ③ durch $w$ teilen → Spalte, Zeile   | $(140{,}4;\ 154{,}8)$      | $(180{,}0;\ 68{,}0)$         |
| ④ in Meter (Format, nächste Folie)   | $x = 0{,}23$ m, $y = 0{,}00$ m | $x = 0{,}45$ m, $y = -0{,}10$ m |

+ $w$ hängt von der Bildzeile ab: fern (oben) kleiner → beim Teilen stärker gestreckt – so wird aus dem Trapez ein Rechteck
+ `perspectiveTransform` rechnet ①–③ für einzelne Punkte, `warpPerspective` für jedes Draufsicht-Pixel (vom Ziel aus, wie beim Entzerren)
+ $H$ aus Punktpaaren: 4 reichen (keine drei auf einer Geraden), mehr mitteln Messfehler heraus (Brett: 48 Ecken)

### Die Draufsicht auf die Fahrbahn

    --{{0}}--
Damit wir in der Draufsicht in Metern messen können, legen wir fest, wie Pixel und Boden zusammenhängen. Dieses Format ist im Kurs bewusst gemeinsam: VL 05, die Testdaten und das Praktikum verwenden dasselbe, damit Testdaten und Ketten zusammenpassen und die Kalibrierung einfach funktioniert. Es ist eine Schnittstelle, keine Lösungsvorgabe. Wie Sie entzerren, wie Sie H bestimmen, ob Sie überhaupt ein Draufsichtbild erzeugen und wie Sie die Lage bestimmen, entscheiden Sie selbst. Vierhundert Pixel pro Meter heißt: Ein Pixel sind zweieinhalb Millimeter. Oben im Bild liegt der Boden weit vor dem Roboter, links liegt, was links vom Roboter ist. Das Format beginnt bei zwölf Zentimetern, Boden sieht die Kamera aber erst ab etwa fünfzehn: Sie schaut über die eigene Radachse hinweg, die untersten Zeilen bleiben leer.

**Gemeinsames Format** — Schnittstelle für VL 05, Testdaten und Praktikum, keine Lösungsvorgabe:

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

<details>
<summary>Zum Nachlesen: die Umrechnung Meter → Draufsicht-Pixel als Matrix $S$</summary>

$$
\begin{bmatrix} \text{Spalte} \\ \text{Zeile} \\ 1 \end{bmatrix}
= \underbrace{\begin{bmatrix} 0 & -s & s\,y_\text{max} \\ -s & 0 & s\,x_\text{max} \\ 0 & 0 & 1 \end{bmatrix}}_{S\text{: Achstausch, Spiegelung, Versatz}}
\begin{bmatrix} x \\ y \\ 1 \end{bmatrix}
\qquad \text{Beispiel: } S = \begin{bmatrix} 0 & -400 & 140 \\ -400 & 0 & 248 \\ 0 & 0 & 1 \end{bmatrix}
$$


</details>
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
Zum Nachrechnen im Selbststudium. Vier Bodenpunkte mit bekannter Lage reichen für die Homographie; hier sind sie vorgegeben, im Praktikum kommen sie vom Schachbrett. Der Code rechnet drei Bildpunkte in Meter um und erzeugt die Draufsicht samt Maske.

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
entzerrt = cv2.undistort(roh, K, D)                     # kurz; im Knoten: Tabellen + remap (Folie „Entzerren im Code“)

# vier Bodenpunkte als Beispiel (z. B. Klebemarken; im Praktikum die Brettecken):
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
Für jeden Bildpunkt sucht die Homographie den Schnitt seines Sehstrahls mit dem Boden. Für die Fahrbahnlinie ist das richtig. Das Schild ragt aus der Ebene heraus, sein Mast wird deshalb auf eine lange Spur am Boden abgebildet. Hindernisse erkennen Sie deshalb anders: mit dem LiDAR in VL 07 und VL 09. Was ein Objekt ist, ein Schild oder ein anderer Roboter, sagt die Kamera in VL 08.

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
Springen wir ans Ende der Kette, zu Stufe 8. Aus VL 05 kommt die Mittellinie in Hesse-Form, theta und d, und die Draufsicht hat überall denselben Maßstab. Sind wir damit fertig? Fast. Zwei Dinge sind schnell erledigt: Unsere Spur liegt eine halbe Spurbreite rechts der Mittellinie, das sind 44 Pixel quer zur Linie gemessen, und ein Pixel sind zweieinhalb Millimeter. Das dritte ist das eigentliche Problem: Wo messen wir den Abstand?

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

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 8:** Wo steht der Roboter in der Spur?

+ Eingang: Mittellinie in Hesse-Form, $\theta = 84°$, $d = 43{,}9$ px, Ursprung Bildmitte unten (Stufe 7) → Ausgang: Abweichung der Spurmitte in m, an einem festgelegten Messort
+ gut, wenn: an einer bekannten Pose die erwarteten Werte herauskommen

</div>

**Fertig?** $\theta$ und $d$ beschreiben die Lage schon fast vollständig – es fehlen:

1. Spurmitte statt Mittellinie: halbe Spurbreite $0{,}11\ \text{m} = 44$ px quer zur Linie nach rechts
2. Pixel → Meter: 1 px = 2,5 mm, **überall** – dafür hat $H$ gesorgt
3. der **Messort** – das eigentliche Problem

    {{1}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: flex-start;">

<div style="flex: 1.4; min-width: 320px;">

![Die Draufsicht aus VL 05 mit zwei Randlinien und der gestrichelten Mittellinie, leicht nach rechts geneigt; darunter ein grauer Streifen „nicht in der Draufsicht: die ersten 0,12 m“ und ein rotes Dreieck für den Roboter in Spalte 140, von dem eine rot gestrichelte Roboterachse senkrecht nach oben läuft. Links stehen Zeilennummern, rechts der Abstand vor dem Roboter: Zeile 0 sind 0,62 m, Zeile 199 sind 0,12 m. Eine grüne waagerechte Linie markiert Zeile 128 bei 0,30 m. Auf ihr sitzt ein oranger Punkt auf der orangen Modellgeraden der Mittellinie bei Spalte 103,3, ein blauer Punkt eine halbe Spurbreite weiter rechts bei Spalte 147,5; beschriftet ist der Abstand 7,5 Pixel mal 2,5 Millimeter gleich 1,9 Zentimeter. Ein oranger Pfeil am rechten Rand zeigt von Zeile 199 nach oben bis Zeile 128: Hesse-x gleich 71 Pixel. Am Ursprung in der Bildmitte unten zeigt ein hellblauer Pfeil, die Normale, nach links zur Mittellinie, beschriftet d gleich 43,9 Pixel; ein Bogen zwischen der Fahrtrichtung und der Normalen ist mit theta gleich 84 Grad beschriftet. Oben am Fußpunkt der Mittellinie läuft eine weiße gestrichelte Senkrechte parallel zur Roboterachse; der Bogen zwischen ihr und der Mittellinie ist mit psi gleich 90 Grad minus theta gleich 6 Grad beschriftet. Eine blau gestrichelte Linie, die Spurmitte, läuft parallel zur Mittellinie, 44 Pixel quer zur Linie weiter rechts: in Zeile 199 trifft sie fast genau die Roboterachse, in Zeile 128 liegt sie rechts davon; im grauen Streifen setzt sie sich gepunktet fort und endet am Roboter 1,3 Zentimeter links der Achse, beschriftet „hochgerechnet“.](./images/spurmitte_zeile.png "Jede Zeile der Draufsicht ist eine Querlinie auf dem Boden in festem Abstand vor dem Roboter (erzeugte Darstellung).")

</div>

<div style="flex: 1; min-width: 260px;">

+ Draufsicht beginnt **0,12 m vor** dem Roboter, Bilddaten erst ab ≈ 0,15 m
+ Spur um $\psi = 6°$ gegen den Roboter gedreht → der seitliche Abstand hängt davon ab, **wo** man misst
+ $\psi = 90° - \theta > 0$: Roboter nach **links** gedreht – VL 05 maß die Linie gegen das Bild: $\theta - 90° = -6°$

<!-- data-type="none" -->
| Messort | Spurmitte liegt |
| :-- | :-- |
| am Roboter (0 m) | 1,3 cm links – nur hochgerechnet |
| unterste Bildzeile (≈ 0,15 m) | ≈ 0 cm |
| **Vorausschau** (0,30 m, Zeile 128) | **1,9 cm rechts** |

+ wir wählen die **Vorausschau** $L = 0{,}30$ m: Wo läge der Roboter, wenn er geradeaus weiterfährt?

</div>

</section>

************************************************************

    --{{1}}--
Die Draufsicht beginnt erst zwölf Zentimeter vor dem Roboter, der graue Streifen; echte Bilddaten hat sie sogar erst ab etwa fünfzehn Zentimetern. Und die Spur ist um sechs Grad gegen ihn gedreht: Das ist der Winkel psi zwischen der weißen Senkrechten, parallel zur Roboterachse, und der Mittellinie. Er folgt direkt aus der Hesse-Form, psi gleich neunzig Grad minus theta; theta ist der Winkel der Normalen, der hellblaue Pfeil unten. Positiv heißt: Der Roboter ist gegen die Spur nach links gedreht. In VL 05 haben wir umgekehrt die Linie gegen das Bild gemessen, deshalb stand dort minus sechs Grad. Deshalb liegt die Spurmitte, die blau gestrichelte Linie, je nach Messort woanders: am Roboter selbst 1,3 Zentimeter links, in der untersten Bildzeile fast genau mittig, dreißig Zentimeter voraus 1,9 Zentimeter rechts. Eine Abweichung ohne Messort ist also keine Zahl. Wir messen in der Vorausschau, in Zeile 128, und fragen damit: Wo wäre der Roboter, wenn er geradeaus weiterfährt? So schaut auch ein Fahrer nach vorn. In dieser einen Zahl stecken zwei Dinge: der seitliche Versatz am Roboter und die Blickrichtung. Der Roboter steht etwas rechts, schaut aber nach links. In der untersten Bildzeile heben sich beide fast auf, in der Vorausschau überwiegt die Blickrichtung.

    {{2}}
************************************************************

+ **Latenz (VL 04):** Bild bei Ankunft ≈ 0,4 s alt → bei 0,22 m/s ≈ 9 cm gefahren → von 0,30 m Vorausschau bleiben ≈ 21 cm
+ **Kurve:** die Spur biegt bis zur Vorausschau schon ab – der Wert schlägt aus, obwohl der Roboter richtig steht

************************************************************

    --{{2}}--
Zwei Einschränkungen. Das Bild ist bei der Ankunft etwa vier Zehntelsekunden alt. Bei voller Fahrt ist der Roboter inzwischen neun Zentimeter weitergefahren, von dreißig Zentimetern Vorausschau bleiben etwa einundzwanzig. Und in einer Kurve biegt die Spur bis zur Vorausschau schon ab; der Wert schlägt dann aus, auch wenn der Roboter gerade richtig steht. Wie ein Regler damit umgeht, sehen Sie in Block 5.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Ein Roboter steht genau auf der Spurmitte, ist aber um 10° nach links gedreht. Was meldet die Abweichung bei 0,30 m Vorausschau? Gerundet in ganzen **Zentimetern**:

[[5]]
[[?]] $0{,}30 \cdot \tan 10° = 0{,}30 \cdot 0{,}176$
***
$0{,}30 \cdot 0{,}176 \approx 0{,}05$ m. Genau das will der Regler wissen: Der Roboter wird gleich links von der Spur sein — also früh gegenlenken.
***

</details>

### Weitere Verfahren für die Lage in der Spur

    --{{0}}--
Ein einziger Vorausschau-Wert vermischt Versatz und Blickrichtung. Wer beides getrennt braucht, liest es aus der Hesse-Form der Spurmitte ab: psi ist neunzig Grad minus theta, und aus d mit dem Ursprung im Roboter folgt der Versatz. Der gilt allerdings an einer Stelle, die die Kamera nicht sieht, er ist hochgerechnet. Mehrere Vorausschau-Punkte zeigen eine Kurve früher an, die fernen sind aber ungenauer. Für die Spurmitte gibt es zwei Wege: die Mitte zwischen zwei Linien, oder eine Linie plus halbe Spurbreite, wenn eine Linie fehlt. Und ganz ohne Draufsicht geht es auch: In einer Bildzeile liefert die gemessene Spurbreite den Maßstab.

<!-- data-type="none" -->
| Verfahren | Stärke | Schwäche | wann sinnvoll |
| :-- | :-- | :-- | :-- |
| Abstand an einem Vorausschau-Punkt (heute im Detail) | eine Zahl, einfach zu messen | Versatz und Blickrichtung vermischt; schlägt in Kurven aus | einfacher Regler, gerade oder sanft gekrümmte Spur |
| Winkel $\psi = 90° - \theta$ und Versatz am Roboter getrennt aus der Hesse-Form | trennt Versatz und Blickrichtung → getrennt gewichtbar | Versatz gilt am Roboter, im toten Winkel – hochgerechnet | Regler mit zwei Größen (Block 5) |
| mehrere Vorausschau-Punkte, z. B. 0,20 / 0,30 / 0,45 m | erkennt Kurven früh, Mittelung dämpft Ausreißer | ferne Punkte ungenauer; Gewichtung ist zu wählen | Kurven, höhere Geschwindigkeit |
| Spurmitte = Mitte zwischen Mittel- und Randlinie | robust gegen abweichende Spurbreite | braucht **beide** Linien im Bild | beide Linien zuverlässig sichtbar |
| Spurmitte = eine Linie + halbe Spurbreite (0,11 m) | **eine** Linie genügt | hängt an der bekannten Spurbreite | Rückfall, wenn eine Linie fehlt (Strichlücke, Reflex, Kurve) |
| ohne Draufsicht: Spurbreite als Maßstab in einer Bildzeile (0,22 m / Breite in px) | keine Homographie nötig | beide Ränder müssen sichtbar sein; Entfernung der Zeile nur ungefähr | schneller Einstieg, Plausibilitätsprüfung |

**Entwurfsentscheidung:** welche Randlinie zur eigenen Spur gehört — und was gilt, wenn eine Linie fehlt

### Lage nachrechnen

    --{{0}}--
Zum Nachrechnen im Selbststudium: So entstehen die Zahlen der Messort-Tabelle auf der Folie „Lage in der Spur“. Die Spurmitte ist hier die Mittellinie plus eine halbe Spurbreite; das ist nur eine der Varianten aus der Tabelle, die Wahl treffen Sie in Ihrem Team.

```python lage.py
import numpy as np

theta, d = np.radians(84.0), 43.92    # Mittellinie aus VL 05: x·cos θ + y·sin θ = d (px), Ursprung Bildmitte unten
s = 400                               # Draufsicht: 400 px je Meter, 1 px = 2,5 mm
L = 0.30                              # Vorausschau in m; ausprobieren: 0.20, 0.45

zeile = round((0.62 - L) * s)         # Vorausschau-Zeile (Format: x_max = 0,62 m) -> 128
x = 199 - zeile                       # px vor der Bildmitte unten
y = (d - x * np.cos(theta)) / np.sin(theta)   # ① Mittellinie in dieser Zeile, px links – Modell, nicht Pixel
spalte_mitte = 140 - y
spalte_spur = spalte_mitte + 0.11 * s / np.sin(theta)   # ② Spurmitte: halbe Spurbreite (0,11 m) quer zur Linie,
                                      #    in der Zeile also 44 px / sin θ = 44,2 px weiter rechts
                                      #    – nur eine Variante, Ihre Entscheidung (Tabelle „Weitere Verfahren“)
abweichung = (spalte_spur - 140) / s  # ③ Abstand zur Roboterachse (Spalte 140), in m; > 0: Spurmitte rechts

print(f"Zeile {zeile}: Mittellinie Spalte {spalte_mitte:.1f}, Spurmitte Spalte {spalte_spur:.1f}")
print(f"Abweichung({L:.2f} m) = {abweichung * 100:+.1f} cm")

# Zusatz: Winkel und Versatz am Roboter (Roboter liegt 0,62 m unter der oberen Kante -> "Zeile" 248)
psi = np.pi / 2 - theta               # Winkel zwischen Roboter und Spur
x_r = 199 - 0.62 * s                  # Roboter: 49 px hinter der untersten Zeile
y_spur_r = (d - x_r * np.cos(theta)) / np.sin(theta) - 0.11 * s / np.sin(theta)   # Spurmitte am Roboter, px links
dy = -y_spur_r / s * np.cos(psi)      # Δy > 0: Roboter steht links der Spurmitte; cos ψ: Abstand quer zur Spur statt in der Zeile
print(f"psi = {np.degrees(psi):.1f}°, Versatz Δy = {dy * 100:+.1f} cm")
```
@python

**Ausprobieren:** Vorausschau $L = 0{,}20$ und $0{,}45$ m – wird die Abweichung größer oder kleiner, und was passiert mit dem Versatz $\Delta y$ am Roboter? Erst vorhersagen, dann prüfen.

## Ihre Umsetzung

    --{{0}}--
Im Praktikum bauen Sie diese Kette selbst, und zwar Ihre eigene. Für jede Stufe entscheidet Ihr Team, welches Verfahren es nimmt, und begründet die Wahl. Die Alternativen kennen Sie: für Entzerren, Ansicht und Lage von den Folien heute, für die übrigen Stufen aus der Zusammenfassung von VL 05. Was die Wahl verändert, sind Ihre Randbedingungen: wie viel Rechenzeit bleibt, wie Ihre Strecke aussieht, ob die Mittellinie lange Lücken hat. Prüfen Sie jede Stufe mit dem Prüfraster aus VL 05. Die Tabelle ist eine Vorlage für Ihre Dokumentation. Gut begründet ist eine Kette, wenn sie die vier Punkte unten erfüllt: Meter gibt es erst in Stufe acht, Entzerren und Ansicht passen zusammen, für eine fehlende Linie gibt es einen Rückfall, und jede Wahl ist mit einem Testfall belegt.

**Im Praktikum entscheidet Ihr Team:** je Stufe **ein** Verfahren und **ein** Grund

<!-- data-type="none" -->
| Stufe | Alternativen | Ihre Wahl · Grund |
| :-- | :-- | :-- |
| 1 Aufnahme | Zusammenfassung VL 05 | |
| 2 Entzerren | „Weitere Verfahren zum Entzerren“ | |
| 3 Ansicht | „Weitere Verfahren für die Ansicht“ | |
| 4–7 Segmentieren … Linienmodell | Zusammenfassung VL 05 | |
| 8 Lage in der Spur | „Weitere Verfahren für die Lage in der Spur“ | |

**Was Ihre Wahl verändert**

+ Rechenzeit: ≈ 49 ms je Bild für die **ganze** Kette – teilt sich der Rechner die Arbeit, deutlich weniger
+ Strecke: Kurven, lange Lücken in der Mittellinie, Licht
+ je Stufe das Prüfraster (VL 05): Einheit/Frame · gemessen/geschätzt · Rechenzeit

**Gut begründet, wenn**

+ Meter erst in Stufe 8 – davor Pixel im gemeinsamen Format
+ Stufen 2 und 3 passen zusammen: beide fürs ganze Bild oder beide nur für Punkte
+ für eine fehlende Linie gibt es einen Rückfall
+ jede Wahl ist mit einem Testfall belegt (VL 05: „Die eigene Kette testen“)

## Zusammenfassung

    --{{0}}--
Fassen wir zusammen. Die Kamera bildet die Welt nach dem Lochkameramodell ab, dabei geht die Tiefe verloren. Die Linse verbiegt das Bild zusätzlich, besonders am Rand. Mit der Kalibrierung messen wir K und D, mit Nachschlagetabellen entzerren wir jedes Bild in gut einer Millisekunde. Weil die Fahrbahn eben ist, holt die Homographie die verlorene Information für alle Punkte auf dem Boden zurück. Aus dem Linienmodell wird mit der Spurbreite die Lage in der Spur. Für jede der drei Stufen kennen Sie ein Verfahren im Detail und weitere mit ihren Stärken und Schwächen. Zurück zur Leitfrage: Im Rohbild war die Spur unten fast sechshundert Pixel breit, oben gut hundertzwanzig. In der Draufsicht ist sie überall achtundachtzig Pixel breit, und die Lage der Spurmitte in Zeile 128 sagt in Zentimetern, wie weit der Roboter dreißig Zentimeter voraus neben ihr steht. Eine solche Zahl liefert Ihre Spurerkennung im Praktikum; auf welchem Weg, entscheidet Ihr Team.

<!-- data-type="none" -->
| Begriff              | In einem Satz                                                                     |
| :------------------- | :-------------------------------------------------------------------------------- |
| Lochkameramodell     | $u = f_x X/Z + c_x$ — Punkte auf einem Sehstrahl landen auf demselben Pixel        |
| Kamera-Matrix $K$    | Brennweite in Pixeln und Hauptpunkt                                                |
| Verzeichnung $D$     | Linse verbiegt mit $r^2$, $r^4$, …; $k_1 < 0$ tonnenförmig                         |
| Kalibrierung         | $K$ und $D$ aus vielen Schachbrettlagen; Reprojektionsfehler prüfen                |
| Entzerren            | Tabellen einmal berechnen (`initUndistortRectifyMap`), dann `remap` (≈ 1,3 ms)     |
| Homographie $H$      | $3 \times 3$, bildet eine Ebene ab; 4 Punktpaare, `findHomography`                 |
| Draufsicht           | gemeinsames Format 200 × 280, 400 px/m; gilt nur für Bodenpunkte und feste Kamera  |
| Vorausschau          | Abweichung hängt vom Messort ab: Versatz + Blickrichtung                          |
| Spurmitte            | zwei Linien mitteln oder eine Linie + halbe Spurbreite                             |
| Weitere Verfahren    | je Stufe abwägen: Punkte statt Bild, Schrägbild statt Draufsicht, Winkel statt Abstand |

**Zurück zur Leitfrage:** Spurbreite im Rohbild 600 → 120 px, in der Draufsicht überall $0{,}22 \cdot 400 = 88$ px

+ **Übung und Praktikum:** kalibrieren, Bildknoten schreiben, eigene Kette aus den Bausteinen von VL 05 und VL 06 bauen und begründen

## Aufgabe der Woche

    --{{0}}--
Die Aufgaben dieser Woche sind kurz. Wenn Sie sie lösen, haben Sie drei Grundrechnungen im Kopf: ein Punkt ins Bild, ein Bodenpunkt in die Draufsicht und ein Bildpunkt durch die Homographie. Die vierte zeigt mit dem Skript, warum die Abweichung vom Messort abhängt. Die fünfte bereitet Ihre Umsetzung im Praktikum vor, die Selbstkontrolle prüft, ob Sie Ihre Wahl begründen können.

1. **Von Hand projizieren:** Mit $f_x = f_y = 530$, $c_x = 318$, $c_y = 243$ — wo landet der Punkt $X = -0{,}2$ m, $Y = 0{,}1$ m, $Z = 0{,}8$ m? Ist er im Bild (640 × 480)?
2. **Draufsicht** (gemeinsames Format): Die Mittellinie liegt 0,40 m vor dem Roboter bei $y = +0{,}11$ m. Welche (Spalte, Zeile) hat sie?
3. **Ein Punkt durch $H$:** Rechnen Sie mit $H$ von der Folie „Ein Punkt durch H“ das Pixel $(318, 200)$ des entzerrten Bilds in die Draufsicht und in Meter um. Liegt $w$ zwischen den Werten für „nah“ und „fern“ – und warum?
4. **Messort:** Führen Sie `lage.py` (Folie „Lage nachrechnen“) mit $L = 0{,}20$, $0{,}30$ und $0{,}45$ m aus. Wie ändert sich die Abweichung, wie $\Delta y$ – und warum? Deuten Sie das Ergebnis mit der Messort-Tabelle.
5. **Umsetzung vorbereiten:** Füllen Sie die Tabelle von der Folie „Ihre Umsetzung“ für Ihre Strecke aus – je Stufe eine Wahl und ein Grund. Welche Stufe ist am unsichersten, und mit welchem Testfall prüfen Sie sie?
6. Selbstkontrolle auf der nächsten Folie bearbeiten.

<details>
<summary>Lösungen zu 1–4 anzeigen</summary>

**1.** $u = 530 \cdot (-0{,}25) + 318 = 185{,}5$, $v = 530 \cdot 0{,}125 + 243 = 309{,}25$ — ja, im Bild.

**2.** Spalte $= (0{,}35 - 0{,}11) \cdot 400 = 96$, Zeile $= (0{,}62 - 0{,}40) \cdot 400 = 88$, also $(96, 88)$.

**3.** $H \cdot (318;\ 200;\ 1) \approx (359{,}1;\ 304{,}7;\ 2{,}56)$, durch $w$ geteilt: Spalte $\approx 140{,}3$, Zeile $\approx 119{,}0$. In Meter: $x = 0{,}62 - 119{,}0/400 \approx 0{,}32$ m, $y = 0{,}35 - 140{,}3/400 \approx 0{,}00$ m – mittig vor dem Roboter. $w = 2{,}56$ liegt zwischen 3,35 (nah, Zeile 300) und 1,93 (fern, Zeile 118,6), weil $w \approx 1 + 0{,}0078\,v$ nur von der Bildzeile abhängt.

**4.** Abweichung $+0{,}8$ / $+1{,}9$ / $+3{,}5$ cm, $\Delta y = -1{,}3$ cm bleibt. Der Roboter steht etwas rechts der Spurmitte, schaut aber um $\psi = 6°$ nach links; je weiter voraus man misst, desto stärker zählt die Blickrichtung ($L \tan\psi$). Am Roboter selbst ändert sich nichts – $\Delta y$ hängt nicht von $L$ ab.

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
