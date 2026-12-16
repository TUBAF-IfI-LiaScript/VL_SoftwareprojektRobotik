<!--

author:   Sebastian Zug & Georg Jäger & Claude Code (Opus 5.5) mit LiaScript Teaching-Agent
email:    sebastian.zug@informatik.tu-freiberg.de & Georg.Jaeger@informatik.tu-freiberg.de
version:  0.3.2
language: de
narrator: Deutsch Female

import:  https://github.com/liascript/CodeRunner
         https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/refs/heads/master/config.md
         https://raw.githubusercontent.com/liaTemplates/mermaid_template/master/README.md

@python: @LIA.eval(`["main.py"]`, `none`, `python3 main.py`)
@lidar: @LIA.eval(`["hilfe.py", "main.py"]`, `none`, `python3 main.py`, `*`)

-->

[![LiaScript](https://raw.githubusercontent.com/LiaScript/LiaScript/master/badges/course.svg)](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/refs/heads/master/07_LiDAR/07_LiDAR.md)

# LiDAR

| Parameter            | Kursinformationen                                                                                                     |
| -------------------- | --------------------------------------------------------------------------------------------------------------------- |
| **Veranstaltung:**   | @config.lecture                                                                                                       |
| **Semester**         | @config.semester                                                                                                      |
| **Hochschule:**      | `Technische Universität Freiberg`                                                                                     |
| **Inhalte:**         | `LiDAR-Pipeline, Laufzeitmessung, LaserScan und fünf Fragen an den Treiber, Scan in Roboterkoordinaten, Fehlerbilder, Filtern, Sprungabstand (fest und adaptiv), Split-and-Merge, Konsens, Breite eines Segments, die eigene Kette testen` |
| **Link auf GitHub:** | https://github.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/blob/master/07_LiDAR/07_LiDAR.md |
| **Autoren**          | @author                                                                                                               |

--------------------------------------------------------------------------------

**Zielstellung der heutigen Veranstaltung** — nach dieser Vorlesung können Sie

+ das Messprinzip eines rotierenden Laufzeit-LiDAR erklären ($r = \tfrac12 c\,t$, 2 mm ↔ 13 ps), eine `LaserScan`-Nachricht lesen – Index → Winkel, ungültige Werte, Felder, die nicht zum Datenblatt passen – und dem LiDAR-Treiber die fünf Fragen aus VL 04 stellen,
+ einen Scan in kartesische Punkte umrechnen und in `base_footprint` überführen – von Hand für einen Punkt und mit NumPy für den ganzen Scan – und die Bewegungsverzerrung eines Umlaufs abschätzen,
+ typische Fehlerbilder (Glas, Spiegel, dunkle und schräge Flächen, Kanten-Mischpunkte, Lücken durch den Strahlabstand, Objekte unterhalb der Scanebene) an einem Scan erkennen und ihre Ursache benennen,
+ eine Schwelle für das Zerlegen in Segmente aus Strahlabstand, Einfallswinkel und Rauschen herleiten (fester und adaptiver Sprungabstand) und auf Beispielpunkte anwenden,
+ Linien mit Split-and-Merge aus Scanpunkten gewinnen, die Konsens-Idee von RANSAC und die Formel für seine Iterationszahl $N$ benennen und die Breite eines Segments mit ihrer Unsicherheit angeben,
+ je Stufe der Pipeline Verfahren nach Stärken und Schwächen wählen und Varianten mit Kontrollbild, Testfällen und Kennzahl vergleichen.

<!-- kurslandkarte:knopf-start -->

<a href="https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=lid" style="display: inline-block; padding: 0.5em 1.1em; background-color: #00718A; color: #ffffff; text-decoration: none; font-family: 'IBM Plex Sans', 'Segoe UI', system-ui, sans-serif; font-weight: 600;">🗺️ Diese Vorlesung in der Kurslandkarte →</a>

<!-- kurslandkarte:knopf-ende -->

--------------------------------------------------------------------------------

<!-- kurslandkarte:wo-start -->

## Wo stehen wir?

    --{{0}}--
Kurz zur Orientierung. Wir sind in Block 2, Termin 11 von 32. Sie werten die Abstandsmessungen des LiDAR aus und erkennen, was vor dem Roboter liegt. Neu sind heute: LiDAR (rotierend), sensor_msgs/LaserScan, Scan → Punkte in base_footprint, Fehlerbilder des LiDAR, Zerlegen am Sprungabstand, Split-and-Merge.

**Ziel im Projekt:** Sie werten die Abstandsmessungen des LiDAR aus und erkennen, was vor dem Roboter liegt.

**Block 2 · Sensorgrundlagen** – Termin 11 von 32, heute farbig markiert

<!-- data-type="none" -->
| Woche | Vorlesung | Übung | Praktikum |
| :-- | :-- | :-- | :-- |
| KW 49 · 30.11.–4.12. | [VL 04 Sensorik + Odometrie](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/04_Sensorik/04_Sensorik.md) · Mi 2.12. |  |  |
| **KW 51 · 14.–18.12.**<!-- style="background-color: rgba(255, 166, 0, 0.35); padding: 2px 6px; border-radius: 4px;" --> | [VL 05 Bildverarbeitung](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/05_Bildverarbeitung/05_Bildverarbeitung.md) · Mo 14.12.<br>[VL 06 Kamera + Draufsicht](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/06_Kamera/06_Kamera.md) · Mo 14.12.<br>**[VL 07 LiDAR](https://liascript.github.io/course/?https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/07_LiDAR/07_LiDAR.md)**<!-- style="background-color: rgba(255, 166, 0, 0.35); padding: 2px 6px; border-radius: 4px;" --> · Mi 16.12. |  |  |
| KW 1 · 4.–8.1. |  | Ü 3 Sensordaten prüfen & visualisieren · Mi 6.1.<br>Ü 4 Kameradaten · Do 7.1. |  |
| KW 2 · 11.–15.1. |  |  | P 2 Bildkorrektur · Mi 13.1. |
| KW 3 · 18.–22.1. |  |  | P 3 Spurerkennung · Mi 20.1. |

- **Sie brauchen:** [Header & frame\_id](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=frameid) (VL 03) · [tf2](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=tf2) (VL 03) · [Homogene Koordinaten](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=homtrafo) (VL 03) · [Rauschen und Standardabweichung](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=rauschen) (VL 04) · [Abtastrate und Aliasing](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=abtastung) (VL 04) · [Median-Filter](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=medianfilter) (VL 05) · [Ausgleichsgerade](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=ausgleichsgerade) (VL 05) · [Zusammenhangskomponenten](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=komponenten) (VL 05)
- **Heute neu:** [LiDAR (rotierend)](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=lidar) · [sensor\_msgs/LaserScan](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=laserscan) · [Scan → Punkte in base\_footprint](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=polarkart) · [Fehlerbilder des LiDAR](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=lidarfehler) · [Zerlegen am Sprungabstand](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=sprungabstand) · [Split-and-Merge](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#begriff=splitmerge)

> [!TIP]
> **Tipp – Kurslandkarte:** [Ganze Kurslandkarte öffnen](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=lid) – dort finden Sie jeden Begriff mit Erklärung, typischer Stolperfalle, Link auf die passende Folie und die roten Fäden durch die Veranstaltung.

<!-- kurslandkarte:wo-ende -->

## Leitfrage: Was liegt vor dem Roboter?

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 2; min-width: 280px;">

**Leitfrage:** Was liegt vor dem Roboter, wie weit ist es weg – und wann dürfen Sie dem Messwert nicht trauen?

+ ein Scan des Laborroboters, Roboter steht still
+ 720 Einträge, davon 70 ohne gültigen Wert
+ Lücken, eine schräge Wand mit immer dünneren Punkten, ein Objekt in 0,8 m

**Frage an Sie:** Sieht der LiDAR die weißen Fahrbahnmarkierungen?

</div>

<div style="flex: 3; min-width: 320px;">

![Draufsicht eines echten Laborscans im Frame laser: blaue Punkte zeichnen Wände eines Raums von etwa 6 mal 3,5 Metern nach; vom Sensor gehen graue Strahlen in die Richtungen ohne gültigen Wert; markiert sind eine Lücke direkt vor dem Sensor, eine schräg getroffene Wand links, deren Punkte dünner werden, ein kurzes Objekt in 0,8 Metern und Punkte in 0,2 Metern Abstand](images/leitfrage_scan.png "Laborscan vom 25.9.2026 (Scan 250 von 302) im Frame laser; grau: Richtungen ohne gültigen Wert.")

</div>

</section>

    {{1}}
************************************************************

+ **Nein:** Die Scanebene liegt 0,182 m über dem Boden
+ ebenso unsichtbar: alles, was niedriger ist – die Hindernisse im Projekt ragen in die Scanebene

************************************************************

    --{{0}}--
Das ist ein echter Scan des Laborroboters, aufgenommen im Stillstand. Jeder Punkt ist eine Abstandsmessung. Sie sehen die Wände des Raums, ein Objekt in etwa achtzig Zentimetern, ein paar Punkte ganz dicht am Sensor und graue Richtungen, in denen der LiDAR keinen gültigen Wert geliefert hat, eine davon genau vor dem Sensor. Die linke Wand wird nach oben immer dünner, obwohl sie dort genauso existiert. Die Leitfrage für heute hat drei Teile: Was liegt vor dem Roboter, wie weit ist es weg, und wann dürfen Sie dem Messwert nicht trauen? Zum Einstieg eine Frage für Ihr Projekt: Sieht der LiDAR die weißen Fahrbahnmarkierungen?

    --{{1}}--
Nein. Der LiDAR misst in einer waagerechten Ebene, rund achtzehn Zentimeter über dem Boden. Die Fahrbahn liegt darunter, und alles andere, was niedriger ist als diese Ebene, ebenso; was erst darüber beginnt, etwa eine Tischplatte, fehlt genauso. Für Hindernisse darunter bräuchten Sie einen anderen Sensor, etwa eine Kamera oder einen 3D-LiDAR. Die Hindernisse in unserem Projekt sind so hoch, dass sie in die Scanebene ragen. Heute geht es um alles, was in die Scanebene hineinragt.

## Vorwissen und Pipeline-Karte

**Fragen an Sie** – aus VL 03 und VL 04:

1. Wie weit liegen zwei benachbarte Strahlen in 2 m auseinander?
2. Was sagt `frame_id: laser` im Header von `/scan`?
3. Was liefert `ros2 run tf2_ros tf2_echo base_footprint base_scan`?

    {{1}}
************************************************************

<!-- data-type="none" -->
| Frage | Antwort |
| :---- | :------ |
| 1 Strahlabstand | $b = r\,\Delta\varphi = 2\,\text{m} \cdot 0{,}0126\,\text{rad} \approx 2{,}5$ cm ($\Delta\varphi = 0{,}72°$) |
| 2 Frame | Punkte liegen im Frame des Sensors; `laser` steht nicht im URDF |
| 3 tf2 | Verschiebung $(-0{,}032;\ 0;\ 0{,}182)$, keine Drehung |

+ `base_scan → laser`: statisch, von den Betreuern bereitgestellt (VL 04)
+ Drehung darin prüfen: `ros2 run tf2_ros tf2_echo base_scan laser`

************************************************************

    --{{0}}--
Drei Fragen aus den letzten Wochen, die wir heute brauchen. Wie weit liegen zwei Strahlen in zwei Metern auseinander? Was sagt der Frame laser im Header des Scans? Und was liefert tf2_echo zwischen base_footprint und base_scan?

    --{{1}}--
Der Strahlabstand ist eine Bogenlänge, Abstand mal Winkelschritt im Bogenmaß. Mit dem Winkelschritt aus dem Datenblatt, 0,72 Grad, sind das in zwei Metern rund zweieinhalb Zentimeter. Der Frame laser sagt, dass alle Werte relativ zum Sensor gemessen sind. Er steht nicht im Modell des Roboters; eine statische Transformation, die die Betreuer bereitstellen, hängt ihn an base_scan. Ob sie eine Drehung enthält, zeigt Ihnen tf2_echo zwischen base_scan und laser. Und tf2_echo zeigt, wo der Sensor sitzt: 3,2 Zentimeter hinter der Mitte zwischen den Rädern und 18,2 Zentimeter über dem Boden, ohne Drehung. Genau diese Zahlen setzen wir heute in Stufe 2 ein.

### Die LiDAR-Pipeline

```mermaid @mermaid
flowchart LR
  M["1 Scan lesen"] --> K["2 Koordinaten"]
  K --> F["3 Filtern"]
  F --> S["4 Zerlegen<br/>(Segmente)"]
  S --> G["5 Merkmale<br/>und Modell"]
  G --> O["6 Objekt und<br/>Entscheidung"]
  O -.-> Z["7 über die Zeit"]
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> F
  P -.-> S
  P -.-> G
  P -.-> O
  style M fill:#ffa600,stroke:#b37400,color:#000
  style K fill:#ffa600,stroke:#b37400,color:#000
  style F fill:#ffa600,stroke:#b37400,color:#000
  style S fill:#ffa600,stroke:#b37400,color:#000
  style G fill:#ffa600,stroke:#b37400,color:#000
  style O fill:#ffa600,stroke:#b37400,color:#000
  style P fill:#ffa600,stroke:#b37400,color:#000
  style Z fill:#cde7ee,stroke:#00718A,color:#000
```

+ heute 1–6 und Prüfen (orange), Stufe 7 in VL 09 und Block 4/5 (blau)
+ vierte Spalte des Grundschemas aus VL 05 – nach Encoder, IMU, Kamera
+ Stufen 4 und 5 fassen über den **Raum** zusammen, je Scan – keine Drift

    --{{0}}--
Die Karte für heute kennen Sie im Aufbau von der Kamera. Der LiDAR bekommt seine eigene Pipeline, vom Messen bis zur Entscheidung, und quer dazu das Prüfen. Heute behandeln wir die Stufen eins bis sechs; Stufe sieben, das Verfolgen über die Zeit, kommt in VL 09 und in den Blöcken 4 und 5. In VL 05 haben Sie das Grundschema gesehen, das für jeden Sensor gilt. Der LiDAR ist nach Encoder, IMU und Kamera seine vierte Spalte. Wie bei der Kamera fassen die Stufen vier und fünf die Punkte eines einzigen Scans zusammen, also über den Raum und nicht über die Zeit. Ein Fehler bleibt deshalb in diesem Scan und wächst nicht wie die Drift der Odometrie.

### Zuordnung Kamera ↔ LiDAR

+ Kürzel: G = Grundschema (VL 05), K = Kamera-Stufe (VL 05/06), L = LiDAR-Stufe (heute)

**Frage an Sie:** Welche LiDAR-Stufe beantwortet dieselbe Frage wie die Kamera?

    {{0-1}}
************************************************************

<!-- data-type="none" -->
| Grundschema | gemeinsame Frage | Kamera (VL 05/06) | LiDAR (heute) |
| :---------- | :--------------- | :---------------- | :------------ |
| G1 Messen | Was liefert der Treiber? | K1 Aufnahme | ? |
| G2 + G3 Korrigieren, Frame | Wie komme ich zu Metern im Roboter? | K2 Entzerren + K3 Ansicht | ? |
| G4 Filtern | Welche Werte gelten? | K4 Segmentieren + K5 Bereinigen | ? |
| G5 Modell | Was gehört zusammen? | K6 Zerlegen und auswählen | ? |
| G5 Modell | Welche Form? | K7 Linienmodell | ? |
| G6 Größe für den Roboter | Was folgt für den Roboter? | K8 Lage in der Spur | ? |

************************************************************

    {{1}}
************************************************************

<!-- data-type="none" -->
| Grundschema | gemeinsame Frage | Kamera (VL 05/06) | LiDAR (heute) |
| :---------- | :--------------- | :---------------- | :------------ |
| G1 Messen | Was liefert der Treiber? | K1 Aufnahme | L1 Scan lesen |
| G2 + G3 Korrigieren, Frame | Wie komme ich zu Metern im Roboter? | K2 Entzerren + K3 Ansicht | L2 Koordinaten |
| G4 Filtern | Welche Werte gelten? | K4 Segmentieren + K5 Bereinigen | L3 Filtern |
| G5 Modell | Was gehört zusammen? | K6 Zerlegen und auswählen | L4 Zerlegen (Segmente) |
| G5 Modell | Welche Form? | K7 Linienmodell | L5 Merkmale und Modell |
| G6 Größe für den Roboter | Was folgt für den Roboter? | K8 Lage in der Spur | L6 Objekt und Entscheidung |

+ Parallele: im Schrägbild bleiben (K3) ↔ im Polarraum bleiben (L2)

************************************************************

    --{{0}}--
Zur Orientierung drei Kürzel: G steht für eine Stufe des Grundschemas aus VL 05, K für eine Stufe der Kamera-Pipeline, L für eine Stufe der LiDAR-Pipeline von heute. Ordnen Sie zu: Welche LiDAR-Stufe beantwortet dieselbe Frage wie die Kamerastufe daneben?

    --{{1}}--
Die Fragen sind dieselben, die Antworten verschieden. Der Treiber liefert bei der Kamera ein Bild, hier eine Liste von Abständen. Zu Metern im Roboter kommen wir hier ohne Kalibrierung der Optik, nur mit Trigonometrie und der Lage des Sensors. Filtern heißt hier, ungültige und unpassende Werte zu entfernen. Zerlegen heißt, Punkte zu Segmenten zusammenzufassen, wie die Zusammenhangskomponenten im Bild. Danach folgen Form und Entscheidung. Eine Parallele lohnt sich: So wie man im schrägen Kamerabild arbeiten und nur die Ergebnispunkte umrechnen kann, kann man beim LiDAR im Polarraum bleiben und nur Ergebnisse in den Roboter transformieren.

## Der Laserscanner: wie er den Abstand misst

<!-- data-type="none" -->
| Verfahren – so funktioniert’s | Stärke | Schwäche | Beispiel |
| :---------------------------- | :----- | :------- | :------- |
| **Laufzeit (DTOF)** – Puls aussenden, Zeit bis zum Echo stoppen: $r = \tfrac12\,c\,t$ | Fehler kaum abhängig von $r$, große Reichweite | Zeit im Pikosekundenbereich messen | RPLIDAR C1, Fahrzeug-LiDAR |
| **Triangulation** – Lichtfleck auf dem Empfänger, Basislinie zum Sender | billig, nah genau | Fehler wächst mit $r^2$ | LDS-02, RPLIDAR A1 |
| **Phasenmessung** – Licht moduliert, Phasenversatz statt Laufzeit | sehr fein, viele Messungen/s | eindeutig nur bis $c/(2 f_\text{mod})$ | ToF-Kameras, Laserentfernungsmesser |
| **3D-LiDAR, Mehrfachecho** – mehrere Ebenen; mehrere Echos je Puls | sieht über und unter der Ebene, Glas teils erkennbar | teuer, viele Daten | Fahrzeuge |
| **Stereo** – zwei Kameras: $Z = f\,B/\delta$ (Basis $B$, Disparität $\delta$) | dichte Tiefe, passiv | $\sigma_Z \propto Z^2$: 1 m → 1,6 cm, 4 m → 25 cm; braucht Textur | Tiefenkameras |

**Frage an Sie:** Welches Verfahren steckt in Ihrem TurtleBot – und woran würden Sie es im Scan merken?

    --{{0}}--
Wie misst ein Laserscanner den Abstand? Dafür gibt es drei Grundverfahren. Die Laufzeitmessung schickt einen Lichtpuls los und stoppt die Zeit bis zum Echo; der halbe Weg ist der Abstand. Triangulierende Scanner wie das LDS-02 oder der RPLIDAR A1 messen, wo der Lichtfleck auf dem Empfänger landet. Das ist nah sehr genau, aber der Fehler wächst mit dem Quadrat des Abstands. Phasenmessende Sensoren modulieren das Licht und messen den Versatz der Welle; sie sind fein, aber nur bis zur halben Wellenlänge der Modulation eindeutig, also bis c durch zwei f mod. 3D-LiDAR tasten mehrere Ebenen ab und sehen damit auch, was unter oder über einer Ebene liegt. Und Stereo misst Tiefe mit zwei Kameras. Auch dort wächst der Fehler mit dem Quadrat der Entfernung. Eine kleine Stereokamera mit sechs Zentimetern Basis und einem halben Pixel Unsicherheit in der Disparität hätte in einem Meter etwa 1,6 Zentimeter Streuung, in vier Metern schon fünfundzwanzig. Ein Laufzeit-LiDAR streut dagegen über die ganze Reichweite ähnlich wenig. Welches Verfahren steckt in Ihrem TurtleBot? Und woran würden Sie es im Scan merken? Ein Hinweis: am Fehler über dem Abstand.

### Unser Scanner: der RPLIDAR C1 misst die Laufzeit

$$
r = \tfrac12\,c\,t \qquad c \approx 3 \cdot 10^8\ \text{m/s}
$$

+ **DTOF** (direct time of flight): Puls aussenden, Zeit bis zum Echo stoppen
+ rotierender Messkopf: 10 Umläufe/s, ≈ 500 Messungen je Umlauf
+ jede Messung: Laufzeit → Abstand, dazu der Winkel des Kopfes

**Frage an Sie:** Ihr Laborscan streut um ≈ 2 mm. Welche Zeit muss der C1 dafür unterscheiden?

    {{1}}
************************************************************

<!-- data-type="none" -->
| Abstand | Laufzeit Licht | Laufzeit Schall (343 m/s) |
| :------ | -------------: | ------------------------: |
| 2 mm (Streuung, gemessen) | 13 ps | 12 µs |
| 12 m (Reichweite C1, weiß) | 80 ns | 70 ms |

+ Laufzeit messen ist beim Laufzeit-LiDAR das eigentliche Kunststück
+ Datenblatt: „Auflösung 15 mm“ – unsere Werte kommen in 0,25-mm-Schritten und streuen um 2 mm: prüfen statt glauben

************************************************************

    --{{0}}--
Unser Scanner, der RPLIDAR C1, misst eine Laufzeit. Das kennen Sie vom Ultraschallsensor aus VL 04, nur geht es hier um Licht. Ein Laserpuls läuft zum Ziel und zurück; der halbe Weg ist der Abstand. Der C1 misst diese Zeit direkt, deshalb heißt das Verfahren direkte Laufzeitmessung, kurz DTOF. Ein Motor dreht den Messkopf zehnmal pro Sekunde, und bei jeder Umdrehung entstehen etwa fünfhundert Messungen. Jede liefert einen Abstand und den Winkel, unter dem der Kopf gerade stand. Ihr Laborscan aus VL 04 streut um etwa zwei Millimeter. Welche Zeit muss der Sensor dafür unterscheiden?

    --{{1}}--
Hin und zurück sind vier Millimeter, geteilt durch die Lichtgeschwindigkeit ergibt das etwa dreizehn Pikosekunden. Die ganze Reichweite von zwölf Metern dauert achtzig Nanosekunden. Schall bräuchte für dieselben zwei Millimeter zwölf Mikrosekunden, fast eine Million Mal länger. Deshalb ist die Zeitmessung das eigentliche Kunststück eines Laufzeit-LiDAR. Das Datenblatt nennt übrigens fünfzehn Millimeter Auflösung. Das passt nicht zu unseren Daten: Die Werte kommen in Viertelmillimetern und unterscheiden sich oft um weniger als einen Millimeter. Ein Datenblattwert ohne Bedingung ist eine Behauptung, die Sie prüfen. Die Genauigkeit ist wieder etwas anderes; das Datenblatt erlaubt plus minus dreißig Millimeter, das kennen Sie aus VL 04.

### Wann trauen Sie dem Wert nicht? Fehlerbilder

**Frage an Sie:** Vor dem Roboter steht eine Glasscheibe, dahinter eine Wand. Was steht im Scan?

    {{1}}
************************************************************

![Acht schematische Szenen in Draufsicht bzw. Seitenansicht: Glas – Punkte auf der Wand dahinter, nur der Rahmen der Scheibe erscheint; Spiegel – Punkte hinter der Raumwand; schwarz und weiß – die schwarze Box hat viele Lücken; schräge Fläche – die Punkte werden dünner und brechen ab; Kanten-Mischpunkte – einzelne Punkte zwischen Box und Wand; Lücke durch Strahlabstand – zwei dünne Stäbe zwischen den Strahlen; Hindernis unter der Scanebene – Seitenansicht, die Scanebene läuft über ein 10 cm hohes Hindernis; Drehen während des Umlaufs – ein quadratischer Raum erscheint verdreht und offen](images/fehlerbilder.png "Fehlerbilder des LiDAR (schematische Darstellung).")

+ meist die Wand oder `inf` – die Scheibe selbst fehlt

************************************************************

    --{{0}}--
Bevor wir die Pipeline bauen, müssen wir wissen, welchen Messwerten wir nicht trauen dürfen. Eine Frage dazu: Vor dem Roboter steht eine Glasscheibe, dahinter eine Wand. Was steht im Scan?

    --{{1}}--
Meist die Wand oder gar kein gültiger Wert. Der Strahl geht durch das Glas, die Scheibe selbst fehlt, nur ihr Rahmen erscheint. Daneben sehen Sie weitere Fehlerbilder als Schema. Ein Spiegel oder blankes Metall lenkt den Strahl um; der Sensor kennt den Umweg nicht und trägt den Punkt in Strahlrichtung ein, oft hinter einer Wand. Schwarze Flächen werfen wenig Licht zurück; aus VL 04 wissen Sie, dass sich die Reichweite dort halbiert. Sehr schräg getroffene Flächen liefern ein schwaches Echo, die Punkte werden dünn und brechen ab. An Kanten trifft der Lichtfleck Vorder- und Hintergrund zugleich, und es entstehen Punkte dazwischen. Schmale Objekte können zwischen zwei Strahlen fallen. Alles unter der Scanebene fehlt ganz. Und beim Drehen verbiegt sich der ganze Scan.

### Fehlerbilder erkennen

<!-- data-type="none" -->
| Fehlerbild | Scanbild | Ursache | woran erkennbar? | hilft später ein Filter (Stufe 3)? |
| :--------- | :------- | :------ | :--------------- | :---------------- |
| Glas | Wand dahinter oder `inf` | Strahl geht durch | Rahmen ohne Fläche dazwischen | nein |
| Spiegel, Metall | Punkte hinter einer Wand (Phantom) | Strahl umgelenkt | Punkte jenseits bekannter Begrenzung | kaum |
| schwarz | Lücken, kürzere Reichweite | wenig Licht zurück | Lücken mitten auf einer Fläche | nein |
| schräge Fläche | Punkte dünn, dann `inf` | Echo zu schwach | Punktabstand wächst entlang der Fläche | nein |
| Kanten-Mischpunkte | Punkte zwischen Vorder- und Hintergrund | Lichtfleck trifft beide | Einzelpunkte entlang eines Strahls | ja: Schattenfilter |
| Lücke durch Strahlabstand | schmales Objekt fehlt | Objekt schmaler als $r\,\Delta\varphi$: teilweise oder gar nicht getroffen | – | nein, Median verschärft |
| unter der Scanebene | nichts | Scanebene 0,182 m | – | nein → anderer Sensor (Kamera, 3D-LiDAR) |
| Bewegung | Wände verbogen, Anfang ≠ Ende | Roboter bewegt sich im Umlauf | beim Drehen, Naht bei ±180° | nein → Stufe 2 |

> [!IMPORTANT]
> **Merke:** Ein fehlender Wert heißt nicht „frei“, ein vorhandener Punkt nicht „da“. Was unter der Scanebene liegt, fehlt im Scan ganz.

    --{{0}}--
Die Tabelle ordnet die Fehlerbilder nach dem, was Sie im Scan sehen, ihrer Ursache und einem Merkmal, an dem Sie sie erkennen können. Die letzte Spalte schaut voraus auf Stufe drei: Was davon kann ein Filter später abfangen? Erstaunlich wenig. Ein Filter kann Mischpunkte an Kanten entfernen, weil sie ein typisches Muster haben. Er kann aber keine Glasscheibe erfinden, die nie gemessen wurde, und kein Hindernis unter der Scanebene. Ein Filter, der über mehrere Fächer glättet, macht das Problem schmaler Objekte sogar schlimmer. Einige dieser Grenzen löst nur ein anderer Sensor; für flache Hindernisse ist das die Kamera in VL 08.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

![Vier schematische Scanausschnitte A bis D ohne Beschriftung: A – eine Box vorn, eine Wand dahinter und drei Einzelpunkte auf einem Strahl zwischen Boxkante und Wand; B – eine durchgehende Wand, davor nur zwei kurze Punktgruppen im Abstand von etwa einem Meter; C – ein quadratischer Raum, dessen Wände verdreht sind und dessen Umriss an einer Ecke nicht schließt; D – eine Wand mit einer Unterbrechung, in deren Mitte Punkte schräg hinter die Wand hinausragen](images/fehlerbilder_quiz.png "Vier Scanausschnitte (schematische Darstellung).")

Ordnen Sie jedem Ausschnitt die wahrscheinlichste Ursache zu.

- [[Kanten-Mischpunkte] [Glas] [Drehen im Umlauf] [Spiegel]]
- [        (X)             ( )         ( )             ( )   ]  A
- [        ( )             (X)         ( )             ( )   ]  B
- [        ( )             ( )         (X)             ( )   ]  C
- [        ( )             ( )         ( )             (X)   ]  D
***
A: Punkte entlang eines Strahls zwischen Kante und Wand. B: nur der Rahmen erscheint, die Fläche dazwischen fehlt. C: der Umriss schließt nicht. D: Punkte jenseits der Wand.
***

</details>

## Stufe 1: Scan lesen

```mermaid @mermaid
flowchart LR
  M["1 Scan lesen"] --> K["2 Koordinaten"]
  K --> F["3 Filtern"]
  F --> S["4 Zerlegen<br/>(Segmente)"]
  S --> G["5 Merkmale<br/>und Modell"]
  G --> O["6 Objekt und<br/>Entscheidung"]
  O -.-> Z["7 über die Zeit"]
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> F
  P -.-> S
  P -.-> G
  P -.-> O
  style M fill:#ffa600,stroke:#b37400,color:#000
```

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 1:** Abstände, deren Winkel, Takt und Gültigkeit wir kennen

+ Eingang: `/scan` vom Treiber → Ausgang: $r_i$ je Index, Winkel aus `angle_min` + $i$ · `angle_increment`
+ gut, wenn: die fünf Fragen beantwortet sind und ungültige Werte (`inf`, `NaN`) erkannt werden

</div>


<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: flex-start;">

<div style="flex: 1; min-width: 300px;">

```yaml
# sensor_msgs/msg/LaserScan, Laboraufnahme 25.9. (gekürzt)
header.frame_id: laser
angle_min:       -3.1241   # rad
angle_max:        3.1416   # rad
angle_increment:  0.0087145  # rad ≈ 0,4993°
time_increment:   0.0023   # s
scan_time:        1.654    # s
range_min:        0.15     # m
range_max:       16.0      # m
ranges:          [720 Werte in m]
intensities:     [720 Werte]
```

</div>

<div style="flex: 1; min-width: 280px;">

$$
\varphi_i = \texttt{angle\_min} + i \cdot \texttt{angle\_increment}
$$

+ $i = 430$: $-3{,}1241 + 430 \cdot 0{,}0087145 = 0{,}6231$ rad $= 35{,}7°$
+ „vorn“ ($\varphi = 0$) bei $i \approx 358{,}5$ – kein Strahl genau bei 0°
+ `inf`: kein gültiges Echo
+ ebenfalls verwerfen: `NaN`, Werte außerhalb `range_min` … `range_max`

```bash
ros2 bag play rosbag2_2026_09_25-10_31_11               # Terminal 1
ros2 topic echo --once /scan --field angle_increment    # Terminal 2
# 0.008714509196579456
```

</div>

</section>

> [!WARNING]
> **Stolperfalle – `inf` ist nicht „frei“:** `inf` heißt nur „kein gültiges Echo“. Wer `inf` mitrechnet, bekommt `inf` oder `nan` in jedem Mittelwert.

    --{{0}}--
Was der Treiber aus diesen Messungen macht, steht in einer LaserScan-Nachricht. Sie enthält keine Punkte, sondern eine Liste von Abständen und die Angaben, um daraus Winkel zu berechnen: den Winkel des ersten Eintrags und den Schritt von Eintrag zu Eintrag. Der Winkel des Eintrags i ist angle_min plus i mal angle_increment. Für den Eintrag 430 ergibt das 35,7 Grad. Ein Strahl genau nach vorn existiert nicht; null Grad läge zwischen den Einträgen 358 und 359. Ohne gültiges Echo steht inf in der Liste. Werte unter range_min oder über range_max sind ebenfalls ungültig, ebenso NaN. Zum Nachprüfen wird die Laboraufnahme in einem Terminal abgespielt, und im zweiten fragt ros2 topic echo nur das Feld angle_increment ab; die Option field spart das Durchblättern von 720 Abständen.

### Fünf Fragen an den LiDAR-Treiber

+ Nachricht: `scan_time` 1,654 s · `time_increment` 2,3 ms · `angle_increment` 0,4993°
+ gemessen: 10 Hz, ≈ 500 Messungen je Umlauf

**Frage an Sie:** Dieselben fünf Fragen wie in VL 04 an IMU und Encoder – welcher Wert der Nachricht kann nicht stimmen?

    {{1}}
************************************************************

<!-- data-type="none" -->
| Frage (VL 04) | Antwort des LiDAR-Treibers (Laboraufnahme 25.9.) |
| :------------ | :----------------------------------------------- |
| 1 Rate | 10 Hz (`ros2 topic hz /scan`), ein Umlauf 0,1 s; `scan_time` sagt 1,654 s – **falsch** |
| 2 Wann gestempelt? | ein Stempel je Umlauf; Empfang − Stempel ≈ 140 ms (nur bei abgeglichenen Uhren); `time_increment` 2,3 ms – **falsch**, kein Zeitpunkt je Strahl |
| 3 Einheit, Frame | m, rad; `frame_id: laser` – nicht im URDF, statische Transformation nach `base_scan` |
| 4 gemessen oder geschätzt? | 720 Einträge aus ≈ 500 Messungen: 214 von 719 Nachbarpaaren exakt gleich (Median über 302 Scans) |
| 5 Unsicherheit | kein Kovarianzfeld in `LaserScan`; Rauschen σ ≈ 2 mm robust (VL 04); Datenblatt: Grenze ± 30 mm, kein σ |

************************************************************

    --{{0}}--
In VL 04 haben wir IMU und Encoder fünf Fragen gestellt. Dieselben Fragen gehen jetzt an den LiDAR-Treiber, und die Antworten stammen aus der Laboraufnahme vom 25. September. Bevor ich sie zeige: Welcher Wert in der Nachricht kann nicht stimmen?

    --{{1}}--
Die Rate ist zehn Hertz, ein Umlauf dauert also eine Zehntelsekunde. Das Feld scan_time behauptet 1,654 Sekunden, und time_increment behauptet rund 2,3 Millisekunden je Eintrag; mal die 719 Schritte zwischen den 720 Einträgen ergibt das wieder die 1,654 Sekunden. Beide Felder sind falsch, und damit fehlt ein brauchbarer Zeitpunkt für jeden einzelnen Strahl. Gestempelt wird einmal je Umlauf. Beim Empfang ist ein Scan etwa 140 Millisekunden alt, sofern die Uhren von Roboter und Rechner abgeglichen sind; in der Aufnahme lag die Roboteruhr anfangs über eine Minute daneben. Einheit und Frame sind Meter, Radiant und laser. Dann die vierte Frage: Gemessen oder geschätzt? Der folgende Abschnitt zeigt, dass ein Teil der 720 Einträge gar keine eigene Messung ist. Eine Unsicherheit steht nirgends in der Nachricht. Aus VL 04 kennen Sie das robuste Rauschen von knapp zwei Millimetern, gemessen an einem Strahl auf eine helle Wand in 2,8 Metern; auf dunklen, schrägen oder fernen Flächen ist es größer. Die plus minus dreißig Millimeter des Datenblatts sind dagegen eine Grenze für den Fehler, keine Standardabweichung.

### Gemessen oder geschätzt: 720 Fächer aus ≈ 500 Messungen

![Abstand über dem Index für die Einträge 496 bis 529 eines echten Laborscans: eine fallende Treppe, in der immer wieder zwei benachbarte Einträge exakt denselben Wert haben; diese Paare sind orange verbunden](images/doppelt_gefuellt.png "Laborscan vom 25.9.2026, Einträge 496–529: exakt gleiche Nachbarn sind doppelt gefüllte Fächer.")

+ Datenblatt: 5000 Messungen/s bei 10 Hz → ≈ 500 je Umlauf, 0,72°
+ Messpositionen schwanken von Umlauf zu Umlauf – `LaserScan` kennt nur Startwinkel + Schrittweite
+ Treiber sortiert in ein festes Raster: 720 Fächer à 0,5°, jede Messung in ihr Fach **und** das nächste
+ nicht interpoliert, sondern kopiert: ≈ 220 Kopien je Umlauf, gezählt 214 von 719 Nachbarpaaren (Median über 302 Scans)
+ für Strahlabstände gilt $\Delta\varphi \approx 0{,}72°$, nicht 0,5°

```cpp
// sllidar_ros2, Parameter angle_compensate (im C1-Launch voreingestellt)
for (j = 0; j < angle_compensate_multiple; j++)       // multiple = 2
    angle_compensate_nodes[angle_value - offset + j] = nodes[i];
```

Quellen: [Datenblatt RPLIDAR C1](https://www.slamtec.com/en/C1/Spec) (Abtastrate, Winkelauflösung) · [Treiber `sllidar_node.cpp`](https://github.com/Slamtec/sllidar_ros2/blob/main/src/sllidar_node.cpp) (Raster und Kopien) · [C1-Launch](https://github.com/Slamtec/sllidar_ros2/blob/main/launch/sllidar_c1_launch.py) (`angle_compensate` voreingestellt)

    --{{0}}--
Hier sehen Sie einen Ausschnitt aus einem echten Scan, Eintrag für Eintrag. Immer wieder haben zwei Nachbarn exakt denselben Wert, auf den Viertelmillimeter gleich. Woher kommt das? Laut Datenblatt misst der C1 fünftausendmal pro Sekunde, bei zehn Umläufen sind das rund fünfhundert Messungen im Abstand von 0,72 Grad. Diese Messpositionen sind aber nicht fest: Die Drehzahl schwankt etwas, und jeder Umlauf trifft etwas andere Winkel. Die Nachricht LaserScan kennt nur einen Startwinkel und eine Schrittweite. Der Treiber sortiert deshalb jede Messung in ein festes Raster aus 720 Fächern zu einem halben Grad, und zwar in ihr Fach und zusätzlich in das nächste, damit keine Lücke bleibt. Landet die nächste Messung ein Fach weiter, überschreibt sie die Kopie; landet sie zwei Fächer weiter, bleibt die Kopie stehen. Nichts wird erfunden oder interpoliert, aber ein Teil der Einträge ist dieselbe Messung zweimal. Bei 0,72 Grad passiert das etwa 220-mal je Umlauf; in unserer Aufnahme sind 214 von 719 Nachbarpaaren exakt gleich. Das Datenblatt sagt dazu nichts, die Erklärung steht nur im Quelltext des Treibers. Der Vorteil: Eintrag i zeigt in jedem Scan in dieselbe Richtung. Der Preis: Für alles, was vom Strahlabstand abhängt, gilt 0,72 Grad, nicht der halbe Grad der Nachricht. Wie bei der Orientierung der IMU in VL 04 enthält die Nachricht eine Entscheidung des Treibers, die wie eine Messung aussieht.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Welcher Winkel gehört zum Eintrag $i = 600$ des Laborscans (`angle_min` = −3,1241 rad, `angle_increment` = 0,0087145 rad)?

[( )] $600 \cdot 0{,}5° = 300°$
[(X)] $-3{,}1241 + 600 \cdot 0{,}0087145 = 2{,}105$ rad $\approx 120{,}6°$
[( )] $600 \cdot 0{,}72° - 180° = 252°$
***
Der Winkel beginnt bei `angle_min`, nicht bei null, und der Schritt kommt aus der Nachricht. Mit 0,72° rechnen Sie nur Strahlabstände, keine Indizes.
***

Ein Programm mittelt alle Einträge eines Sektors und bekommt `inf`. Was ist die wahrscheinlichste Ursache?

[( )] Im Sektor ist nichts, der Mittelwert ist korrekt unendlich.
[(X)] Ein Eintrag ohne gültiges Echo steht als `inf` in der Liste und geht in den Mittelwert ein.
[( )] Der LiDAR misst weiter als `range_max`.
***
`inf` ist eine Markierung, kein Abstand. Ungültige Werte zuerst mit `np.isfinite` ausblenden – das ist die erste Aufgabe von Stufe 3.
***

Welche Antwort des LiDAR-Treibers auf Frage 4 der fünf Treiberfragen überrascht?

[( )] Die Abstände sind gerundete Werte des Datenblatts.
[(X)] Ein Teil der 720 Einträge ist doppelt gefüllt; es gibt nur ≈ 500 Messungen je Umlauf.
[( )] Der Treiber schätzt die Abstände aus dem letzten Scan.
***
Exakt gleiche Nachbarn sind keine zweite Messung. Für Strahlabstand und Objektgröße gilt deshalb $\Delta\varphi \approx 0{,}72°$.
***

</details>

## Stufe 2: Koordinaten

```mermaid @mermaid
flowchart LR
  M["1 Scan lesen"] --> K["2 Koordinaten"]
  K --> F["3 Filtern"]
  F --> S["4 Zerlegen<br/>(Segmente)"]
  S --> G["5 Merkmale<br/>und Modell"]
  G --> O["6 Objekt und<br/>Entscheidung"]
  O -.-> Z["7 über die Zeit"]
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> F
  P -.-> S
  P -.-> G
  P -.-> O
  style K fill:#ffa600,stroke:#b37400,color:#000
```

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 2:** Wo liegt jeder Punkt relativ zum Roboter?

+ Eingang: $r$, $\varphi$ im Frame `laser` → Ausgang: Punkte $(x, y)$ in `base_footprint`, in m
+ gut, wenn: ein nachgemessener Punkt an der richtigen Stelle landet – Drehung `base_scan → laser` geprüft

</div>

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 3; min-width: 320px;">

![Draufsicht auf den Roboter: Rechteck des Burgers, Ursprung von base_footprint mit roter x- und grüner y-Achse, der Sensor laser 3,2 cm dahinter; ein blauer Strahl der Länge 0,80 m unter 35,7 Grad zu einem orangen Punkt, beschriftet mit den Koordinaten in laser und in base_footprint](images/polar_kartesisch.png "Eintrag i = 430 mit angenommenem r = 0,80 m: vom Messwert zum Punkt im Roboter (erzeugte Darstellung).")

</div>

<div style="flex: 2; min-width: 260px;">

$$
\begin{pmatrix} x \\ y \end{pmatrix}_\text{laser} = r \begin{pmatrix} \cos\varphi \\ \sin\varphi \end{pmatrix}
$$

+ $i = 430$, angenommen $r = 0{,}80$ m, $\varphi = 35{,}7°$ → $(0{,}650;\ 0{,}467)$ in `laser`
+ `base_footprint → base_scan` = $(-0{,}032;\ 0;\ 0{,}182)$
+ `base_scan → laser`: statisch (Betreuer), hier Identität
+ → $(0{,}618;\ 0{,}467;\ 0{,}182)$ in `base_footprint`
+ prüfen: `tf2_echo base_scan laser`
+ falls um π um die $z$-Achse gedreht → $(-0{,}682;\ -0{,}467;\ 0{,}182)$

</div>

</section>

    --{{0}}--
Stufe zwei macht aus einem Abstand und einem Winkel einen Punkt im Roboter. Zuerst im Frame des Sensors: x ist r mal Kosinus, y ist r mal Sinus. Für den Eintrag 430 nehmen wir achtzig Zentimeter an; das ist ein ausgedachter Wert, nicht der Laborscan. Er ergibt 0,650 und 0,467 Meter. Dann kommt tf2 aus VL 03: Der Sensor sitzt 3,2 Zentimeter hinter base_footprint und 18,2 Zentimeter hoch. Die Transformation von base_scan nach laser ist statisch und wird von den Betreuern bereitgestellt. Wir rechnen hier mit der Identität, also ohne Drehung. Dann liegt der Punkt bei 0,618 und 0,467 Metern und in der Höhe der Scanebene. Ob die Transformation am Laborroboter eine Drehung enthält, prüfen Sie selbst mit tf2_echo zwischen base_scan und laser. Wäre laser um hundertachtzig Grad um die z-Achse gedreht, läge derselbe Messwert hinten rechts statt vorn links. Ein zweiter Test ist ein Blick in RViz: Stellen Sie sich vor den Roboter und schauen Sie, auf welcher Seite Ihre Beine erscheinen.

### Ein Punkt in Python

```python  main.py
import numpy as np

def T(phi_deg, v):                        # aus VL 03: homogene 2D-Transformation, v = Verschiebung
    phi = np.radians(phi_deg)
    c, s = np.cos(phi), np.sin(phi)
    return np.array([[c, -s, v[0]], [s, c, v[1]], [0, 0, 1]])

angle_min, angle_inc = -3.1241, 0.0087145   # aus der Nachricht
i, r = 430, 0.80                            # r angenommen
phi = angle_min + i * angle_inc
p_laser = np.array([r * np.cos(phi), r * np.sin(phi), 1])
T_bf_laser = T(0, [-0.032, 0])            # laser in base_footprint, Identität base_scan → laser; z = 0,182 m
p_bf = T_bf_laser @ p_laser
print(f"phi = {np.degrees(phi):.1f} Grad")
print("laser:         ", np.round(p_laser[:2], 3))
print("base_footprint:", np.round(p_bf[:2], 3), "z = 0.182")
```
@python

    --{{0}}--
Dieselbe Rechnung in Python. Die Funktion T kennen Sie aus VL 03. Für einen einzelnen Punkt rechnen wir den Winkel aus, bilden den Punkt in homogenen Koordinaten und multiplizieren mit der Transformation. Der Abstand ist hier noch angenommen.

### Der ganze Laborscan

+ jetzt mit echtem $r$: Scan 250 der Laboraufnahme
+ eingeklappter Hilfsblock: `lade_scan()` holt den Scan, `zeige()` zeichnet Punkte in `base_footprint`

```python -hilfe.py
import urllib.request
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/07_LiDAR/daten/"

def lade_scan(name="scan_labor.csv"):
    """Laborscan /scan: r (720 Abstände in m, inf = ungültig), angle_min, angle_increment in rad."""
    zeilen = urllib.request.urlopen(QUELLE + name).read().decode().splitlines()
    kopf = zeilen[0].replace(",", " ").split()
    angle_min = float(kopf[kopf.index("angle_min") + 1])
    angle_inc = float(kopf[kopf.index("angle_increment") + 1])
    r = np.array([float(z) for z in zeilen[1:] if z.strip()])
    return r, angle_min, angle_inc

def drehe(punkte, grad):
    """(N, 2)-Punkte um ihren Schwerpunkt drehen, mathematisch positiv."""
    c, s = np.cos(np.radians(grad)), np.sin(np.radians(grad))
    m = punkte.mean(axis=0)
    return (punkte - m) @ np.array([[c, -s], [s, c]]).T + m

def zeige(name, *serien, titel=""):
    """Punkte in base_footprint zeichnen: zeige("x.png", ("Text", x, y), ("Text", x, y, "-"), ...)"""
    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    for s in serien:
        text, x, y = s[:3]
        ax.plot(x, y, s[3] if len(s) > 3 else ".", ms=3, label=text)
    ax.plot(0, 0, "k>", ms=9, label="Roboter (base_footprint)")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x in m (vorn)")
    ax.set_ylabel("y in m (links)")
    ax.legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=2)
    ax.set_title(titel)
    fig.tight_layout()
    fig.savefig(name, dpi=80)
    plt.close(fig)
```
```python scan.py
import numpy as np
from hilfe import lade_scan, zeige

def T(phi_deg, v):                        # aus VL 03: homogene 2D-Transformation, v = Verschiebung
    phi = np.radians(phi_deg)
    c, s = np.cos(phi), np.sin(phi)
    return np.array([[c, -s, v[0]], [s, c, v[1]], [0, 0, 1]])

r, angle_min, angle_inc = lade_scan()     # Laborscan: 720 Abstände, inf = kein Echo
# im Knoten: r = np.array(msg.ranges), angle_min = msg.angle_min, angle_inc = msg.angle_increment
phi = angle_min + np.arange(len(r)) * angle_inc
punkte_laser = np.vstack([r * np.cos(phi), r * np.sin(phi), np.ones_like(r)])   # 3 × 720
with np.errstate(invalid="ignore"):         # 0 · inf ergibt nan – das zeigen wir unten
    punkte_bf = T(0, [-0.032, 0]) @ punkte_laser   # Zeile 0 = x, Zeile 1 = y in base_footprint

print("Form:", punkte_bf.shape, "| r = inf:", np.isinf(r).sum(), "| danach nan in x:", np.isnan(punkte_bf[0]).sum())
i = 430                                   # ausprobieren: 358
print(f"Eintrag {i}: phi = {np.degrees(phi[i]):.1f}°, r = {r[i]:.3f} m"
      f" -> x = {punkte_bf[0, i]:.3f} m, y = {punkte_bf[1, i]:.3f} m")

kein_echo = np.isinf(r)                   # Richtungen ohne Echo als rote Strahlen ab dem Sensor
L = 1.0                                   # Länge nur zum Zeichnen: inf heißt „kein Echo“, nicht „1 m frei“
n = kein_echo.sum()
sx = np.column_stack([np.full(n, -0.032), -0.032 + L * np.cos(phi[kein_echo]), np.full(n, np.nan)]).ravel()
sy = np.column_stack([np.zeros(n), L * np.sin(phi[kein_echo]), np.full(n, np.nan)]).ravel()

zeige("scan.png", (f"kein Echo: {n} Einträge inf", sx, sy, "r-"),
      ("Laborscan", punkte_bf[0], punkte_bf[1]),
      (f"Eintrag {i}", punkte_bf[0, i:i + 1], punkte_bf[1, i:i + 1], "o"))
```
@lidar

**Ausprobieren:** Eintrag 358 statt 430 – wo liegt der Punkt? Erst vorhersagen, dann prüfen: Warum steht da `nan`?

+ rot: Richtungen ohne Echo (`inf`) – Länge willkürlich, „kein Echo“ heißt nicht „frei“
+ `inf` wird hier zu `nan` ($0 \cdot \infty$), bei gedrehtem Sensor bleibt teils $\pm\infty$ – deshalb Maske auf $r$, nicht auf $x$ (Stufe 3)
+ im eigenen Knoten liefert tf2 dieselbe Transformation (`lookup_transform`)

    --{{0}}--
Jetzt der echte Scan aus dem Labor. Für den ganzen Scan braucht es keine Schleife: NumPy rechnet Winkel, Kosinus und Sinus für alle 720 Einträge auf einmal, und eine einzige Matrixmultiplikation bringt alle Punkte in den Roboter. Einträge mit inf werden dabei zu nan, denn null mal unendlich ist nicht definiert; bei gedrehtem Sensor kann auch unendlich übrig bleiben. Aussortiert wird deshalb im nächsten Schritt über eine Maske auf r. Damit diese Einträge nicht einfach verschwinden, zeichnen wir sie als rote Strahlen ein: In diese Richtungen kam kein Echo zurück. Die Länge ist willkürlich gewählt. Ob dort nichts ist, ob das Ziel zu dunkel war oder Glas den Strahl durchließ, verrät der Scan nicht. In einem eigenen Knoten würden Sie die Zahlen nicht abschreiben, sondern die Transformation bei tf2 erfragen.

### Bewegung und Latenz

<!-- data-type="none" -->
| Situation (Burger, Höchstwerte) | Rechnung | Fehler |
| :------------------------------ | :------- | -----: |
| Geradeausfahrt 0,22 m/s, ein Umlauf 0,1 s | $0{,}22 \cdot 0{,}1$ | 2,2 cm |
| Drehen auf der Stelle 2,84 rad/s | $2{,}84 \cdot 0{,}1$ rad | 16°, in 2 m ≈ 57 cm |
| Latenz 140 ms bei 0,22 m/s | $0{,}22 \cdot 0{,}14$ | 3 cm |

+ Geradeausfahrt: Fehler in der Größe der Genauigkeit
+ Drehen: Wände verbogen, Anfang und Ende des Umlaufs passen nicht
+ Kompensation je Strahl braucht einen Zeitpunkt je Strahl – `time_increment` ist falsch
+ mit dem Stempel rechnen, nicht mit der Empfangszeit

    --{{0}}--
Ein Scan ist keine Momentaufnahme. Während eines Umlaufs fährt der Roboter mit Höchstgeschwindigkeit 2,2 Zentimeter, das liegt in der Größe der Genauigkeit des Sensors und ist meist harmlos. Dreht er sich auf der Stelle, sind es sechzehn Grad je Umlauf, in zwei Metern über fünfzig Zentimeter zwischen Anfang und Ende; Wände erscheinen dann verbogen, und Anfang und Ende des Umlaufs passen nicht zusammen. Korrigieren könnte man das nur mit einem Zeitpunkt für jeden Strahl, und genau den liefert der Treiber nicht richtig. Dazu kommt die Latenz: Bis der Scan auf Ihrem Rechner ankommt, ist der Roboter bei voller Fahrt weitere drei Zentimeter gefahren. Wer mit der Empfangszeit statt mit dem Stempel rechnet, macht diesen Fehler zusätzlich.

### Weitere Verfahren: Koordinaten

<!-- data-type="none" -->
| Verfahren – so funktioniert’s | Stärke | Schwäche | wann sinnvoll |
| :---------------------------- | :----- | :------- | :------------ |
| **Bewegungskompensation je Strahl** – jeden Strahl mit der Pose zu seinem Zeitpunkt transformieren | korrekt auch beim Drehen | braucht Zeitpunkt je Strahl und Odometrie; Treiberwert hier falsch | schnelle Drehungen, Karten (Block 5) |
| **im Polarraum bleiben** – Stufen 3–5 auf Index und $r$, nur Ergebnisse transformieren | Nachbarschaft = Index, schnell | Ausschnitt und Abstand zum Roboter erst nach der Transformation | Zerlegen am Sprungabstand |

    --{{0}}--
Zwei Alternativen zur einfachen Umrechnung. Wer schnell dreht oder Karten baut, kompensiert die Bewegung Strahl für Strahl; dafür braucht man Zeitpunkt und Pose je Strahl. Und man muss gar nicht sofort umrechnen: Im Polarraum ist der Nachbar eines Punkts einfach der nächste Index. Wie bei der Kamera, wo man im Schrägbild arbeiten und nur Ergebnispunkte transformieren kann, rechnet man dann nur die Ergebnisse in den Roboter um.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Ein Punkt liegt im Frame `laser` bei $(1{,}000;\ 0{,}000)$. Wo liegt er in `base_footprint`, wenn `laser` gegenüber `base_scan` um π um die $z$-Achse gedreht ist?

[( )] $(0{,}968;\ 0;\ 0{,}182)$
[(X)] $(-1{,}032;\ 0;\ 0{,}182)$
[( )] $(1{,}032;\ 0;\ 0{,}182)$
***
Die Drehung um π macht aus $(1;\ 0)$ den Punkt $(-1;\ 0)$, dann kommt die Verschiebung $-0{,}032$ m dazu. Der Punkt liegt hinter dem Roboter.
***

Ihr Roboter dreht sich mit 2,84 rad/s auf der Stelle. Welche Aussage über einen Scan stimmt?

[( )] Der Scan ist exakt, weil der Roboter seinen Ort nicht ändert.
[(X)] Zwischen erstem und letztem Strahl hat sich der Roboter um etwa 16° gedreht; die Wände erscheinen verbogen.
[( )] Der Fehler ist mit 2,2 cm so klein wie bei Geradeausfahrt.
***
In 0,1 s dreht er sich um 0,284 rad ≈ 16°. Ohne Zeitpunkt je Strahl lässt sich das nicht korrigieren.
***

</details>

## Stufe 3: Filtern

```mermaid @mermaid
flowchart LR
  M["1 Scan lesen"] --> K["2 Koordinaten"]
  K --> F["3 Filtern"]
  F --> S["4 Zerlegen<br/>(Segmente)"]
  S --> G["5 Merkmale<br/>und Modell"]
  G --> O["6 Objekt und<br/>Entscheidung"]
  O -.-> Z["7 über die Zeit"]
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> F
  P -.-> S
  P -.-> G
  P -.-> O
  style F fill:#ffa600,stroke:#b37400,color:#000
```

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 3:** Welche Werte gelten, und welche brauchen wir?

+ Eingang: alle Punkte des Umlaufs → Ausgang: Maske gültig und im Ausschnitt, jeder Index bleibt
+ gut, wenn: kein ungültiger Wert durchrutscht und nichts Wichtiges vor dem Roboter wegfällt

</div>

```python -hilfe.py
import urllib.request
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/07_LiDAR/daten/"

def lade_scan(name="scan_labor.csv"):
    """Laborscan /scan: r (720 Abstände in m, inf = ungültig), angle_min, angle_increment in rad."""
    zeilen = urllib.request.urlopen(QUELLE + name).read().decode().splitlines()
    kopf = zeilen[0].replace(",", " ").split()
    angle_min = float(kopf[kopf.index("angle_min") + 1])
    angle_inc = float(kopf[kopf.index("angle_increment") + 1])
    r = np.array([float(z) for z in zeilen[1:] if z.strip()])
    return r, angle_min, angle_inc

def drehe(punkte, grad):
    """(N, 2)-Punkte um ihren Schwerpunkt drehen, mathematisch positiv."""
    c, s = np.cos(np.radians(grad)), np.sin(np.radians(grad))
    m = punkte.mean(axis=0)
    return (punkte - m) @ np.array([[c, -s], [s, c]]).T + m

def zeige(name, *serien, titel=""):
    """Punkte in base_footprint zeichnen: zeige("x.png", ("Text", x, y), ("Text", x, y, "-"), ...)"""
    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    for s in serien:
        text, x, y = s[:3]
        ax.plot(x, y, s[3] if len(s) > 3 else ".", ms=3, label=text)
    ax.plot(0, 0, "k>", ms=9, label="Roboter (base_footprint)")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x in m (vorn)")
    ax.set_ylabel("y in m (links)")
    ax.legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=2)
    ax.set_title(titel)
    fig.tight_layout()
    fig.savefig(name, dpi=80)
    plt.close(fig)
```
```python filter.py
import numpy as np
from hilfe import lade_scan, zeige

r, angle_min, angle_inc = lade_scan()
phi = angle_min + np.arange(len(r)) * angle_inc
x, y = r * np.cos(phi) - 0.032, r * np.sin(phi)      # Stufe 2 kurz: laser -> base_footprint

range_min, range_max = 0.15, 16.0                    # aus der Nachricht (msg.range_min, msg.range_max)
ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)   # gültiger Bereich
x_max, y_halb = 1.0, 0.5                             # Ausschnitt 1,0 × 1,0 m; ausprobieren: 3.0 und 1.0 (3 × 2 m)
roi = ok & (x > 0) & (x < x_max) & (np.abs(y) < y_halb)

print("Einträge:", len(r), "| gültig:", ok.sum(), "| im Ausschnitt:", roi.sum())
print("Index bleibt erhalten, z. B. die ersten Treffer im Ausschnitt:", np.nonzero(roi)[0][:5])

zeige("filter.png", ("gültig", x[ok], y[ok]), (f"Ausschnitt x < {x_max} m, |y| < {y_halb} m", x[roi], y[roi], "o"))
```
@lidar

**Ausprobieren:** `x_max = 3.0`, `y_halb = 1.0` (Ausschnitt 3 × 2 m) – was kommt hinzu, und warum nicht die Wand rechts? Erst schätzen, dann prüfen.

+ Maske statt Löschen: Index und Nachbarschaft bleiben erhalten
+ gültiger Bereich: auf $r$, geht schon vor Stufe 2
+ Ausschnitt (ROI): braucht Meter in `base_footprint`, also nach Stufe 2
+ beides Punktoperationen wie in VL 05: jeder Wert für sich

    --{{0}}--
Stufe drei entscheidet, welche Werte gelten. Das erste Verfahren ist der gültige Bereich: Nur endliche Werte zwischen range_min und range_max bleiben. Das zweite ist ein Ausschnitt vor dem Roboter. Für ihn brauchen wir Meter im Roboter, er kommt also erst nach Stufe zwei; wie groß er ist, hängt von Ihrer Aufgabe und der Geschwindigkeit ab. Beide sind Punktoperationen wie in VL 05: Jeder Wert wird für sich geprüft. Beide liefern eine Maske, statt Werte zu löschen. So behält jeder Eintrag seinen Index, und Nachbarn bleiben Nachbarn. Das brauchen die nächsten beiden Verfahren: einen Median und später den Sprungabstand. Die Reihenfolge der Karte ist übrigens logisch gemeint, nicht zwingend; den gültigen Bereich kann man schon vor Stufe zwei prüfen.

### Median über den Winkel

+ Nachbarschaftsoperation wie in VL 05 – hier in **einer** Dimension

**Frage an Sie:** Median über 5 Fächer – was passiert mit einer 5 cm breiten Figur in 2 m Entfernung?

    {{1}}
************************************************************

<!-- data-type="none" -->
| Abstand $r$ | 1 m | 2 m | 4 m |
| :---------- | --: | --: | --: |
| Strahlabstand $r\,\Delta\varphi$ (0,72°) | 1,3 cm | 2,5 cm | 5,0 cm |
| echte Messungen auf 5 cm | ≈ 4 | ≈ 2 | ≈ 1 |
| Fächer der Nachricht (mit Kopien) | 5–6 | 2–3 | 1–2 |
| nach Median über 5 Fächer | bleibt | bleibt oder verschwindet | verschwindet |

![Vier Diagramme Abstand über Winkel für eine 5 cm breite Figur vor einer Wand, jedes Fach als Punkt, gefüllt für eine Messung, hohl für eine Kopie des Treibers: in 1 m 4 Messungen in 6 Fächern, der Median erhält sie; in 2 m in günstiger Lage 2 Messungen und eine Kopie in 3 Fächern, erhalten; in 2 m in ungünstiger Lage 2 Messungen in 2 Fächern, der Median löscht sie; in 4 m eine Messung, gelöscht](images/median_figur.png "5-cm-Figur, 1 m vor einer Wand; Abstand zum Sensor 1 / 2 / 4 m: gefüllt = Messung, hohl = Kopie des Treibers, orange = Median über 5 Fächer (erzeugte Darstellung, Fächer wie am Laborroboter).")

> [!IMPORTANT]
> **Merke:** Jeder Filter hat eine Fensterbreite. Ein Median über $k$ Fächer löscht alles, was weniger als $(k+1)/2$ Fächer belegt – das Fenster muss zur kleinsten Objektgröße passen.

************************************************************

    --{{0}}--
Ein Median über den Winkel entfernt einzelne Ausreißer: Jeder Wert wird durch den Wert ersetzt, der in seiner sortierten Nachbarschaft in der Mitte steht. Das ist eine Nachbarschaftsoperation wie in VL 05 beim Bild, nur in einer Dimension statt in einem Pixelfenster. Jetzt eine Figur aus der Verkehrswelt, fünf Zentimeter breit, zwei Meter vor dem Roboter. Was macht ein Median über fünf Fächer mit ihr?

    --{{1}}--
In zwei Metern liegen zwei Strahlen zweieinhalb Zentimeter auseinander, die Figur trifft also etwa zwei Messungen. Durch die doppelt gefüllten Fächer belegt sie in der Nachricht zwei oder drei Fächer. Ein Median über fünf Fächer braucht aber drei Werte der Figur, sonst gewinnt die Wand dahinter. Liegt die Figur ungünstig zwischen den Strahlen, verschwindet sie. Schauen Sie genau auf die günstige Lage: Auch dort treffen nur zwei echte Messungen die Figur. Den dritten Wert liefert eine Kopie des Treibers, und nur sie rettet die Figur. Ob sie den Filter übersteht, hängt also vom Treiber ab, nicht von der Messung. Ein Grund mehr, das Fenster in echten Messungen zu denken. In einem Meter überlebt sie, in vier Metern nie. Die Regel auf dem Merke-Kasten gilt für eine ungerade Fensterbreite und ein Objekt vor einem gleichmäßigen Hintergrund. Allgemein gilt für jeden Filter: Er hat eine Fensterbreite, und die muss zur kleinsten Objektgröße passen, die Sie noch sehen wollen.

### Gleichmäßige Dichte: ausdünnen

<!-- data-type="none" -->
| Abstand $r$ | 0,3 m | 1 m | 3 m |
| :---------- | ----: | --: | --: |
| Strahlabstand $r\,\Delta\varphi$ (0,72°) | 0,4 cm | 1,3 cm | 3,8 cm |
| Messungen je Meter Wand (senkrecht) | ≈ 260 | ≈ 80 | ≈ 26 |

**Frage an Sie:** Zwei gleich lange Wände, eine in 0,5 m, eine in 3 m. Welche gewinnt bei Ausgleichsgerade und Konsens?

    {{1}}
************************************************************

+ die nahe – sie hat sechsmal so viele Punkte
+ **Mindestabstand entlang des Scans:** Punkt behalten, wenn ≥ $d_\text{min}$ vom zuletzt behaltenen – Reihenfolge bleibt
+ **Gitter:** je Zelle ein Punkt oder der Mittelwert – mittelt Rauschen, Reihenfolge geht verloren
+ Preis: nahe Details gehen verloren, Index ≠ Winkelschritt, keine Maske mehr – also nach Stufe 2, vor Stufe 5

************************************************************

```python -hilfe.py
import urllib.request
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/07_LiDAR/daten/"

def lade_scan(name="scan_labor.csv"):
    """Laborscan /scan: r (720 Abstände in m, inf = ungültig), angle_min, angle_increment in rad."""
    zeilen = urllib.request.urlopen(QUELLE + name).read().decode().splitlines()
    kopf = zeilen[0].replace(",", " ").split()
    angle_min = float(kopf[kopf.index("angle_min") + 1])
    angle_inc = float(kopf[kopf.index("angle_increment") + 1])
    r = np.array([float(z) for z in zeilen[1:] if z.strip()])
    return r, angle_min, angle_inc

def drehe(punkte, grad):
    """(N, 2)-Punkte um ihren Schwerpunkt drehen, mathematisch positiv."""
    c, s = np.cos(np.radians(grad)), np.sin(np.radians(grad))
    m = punkte.mean(axis=0)
    return (punkte - m) @ np.array([[c, -s], [s, c]]).T + m

def zeige(name, *serien, titel=""):
    """Punkte in base_footprint zeichnen: zeige("x.png", ("Text", x, y), ("Text", x, y, "-"), ...)"""
    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    for s in serien:
        text, x, y = s[:3]
        ax.plot(x, y, s[3] if len(s) > 3 else ".", ms=3, label=text)
    ax.plot(0, 0, "k>", ms=9, label="Roboter (base_footprint)")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x in m (vorn)")
    ax.set_ylabel("y in m (links)")
    ax.legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=2)
    ax.set_title(titel)
    fig.tight_layout()
    fig.savefig(name, dpi=80)
    plt.close(fig)
```
```python ausduennen.py
import numpy as np
from hilfe import lade_scan, zeige

r, angle_min, angle_inc = lade_scan()
phi = angle_min + np.arange(len(r)) * angle_inc
ok = np.isfinite(r)                                  # Stufe 3: nur gültige Werte
x, y = r[ok] * np.cos(phi[ok]) - 0.032, r[ok] * np.sin(phi[ok])   # Stufe 2 kurz: laser -> base_footprint

d_min = 0.03                                         # ausprobieren: 0.01 und 0.10
behalten = [0]
for i in range(1, len(x)):                           # entlang des Scans: Reihenfolge bleibt
    if np.hypot(x[i] - x[behalten[-1]], y[i] - y[behalten[-1]]) >= d_min:
        behalten.append(i)
behalten = np.array(behalten)

bleibt = np.zeros(len(x), bool)
bleibt[behalten] = True
abstand = np.hypot(x, y)
print(f"Punkte: {len(x)} -> ausgedünnt: {bleibt.sum()}")
for von, bis in [(0, 0.3), (0.3, 1), (1, 3), (3, 10)]:
    im = (abstand >= von) & (abstand < bis)
    print(f"  {von:>3} bis {bis:>2} m: vorher {im.sum():3d} | nachher {(im & bleibt).sum():3d}")
zeige("duenn.png", (f"verworfen: {(~bleibt).sum()}", x[~bleibt], y[~bleibt], "x"),
      (f"behalten: {bleibt.sum()} (d_min = {d_min} m)", x[bleibt], y[bleibt], "o"))
```
@lidar

**Ausprobieren:** `d_min = 0.10` – welche Abstandsbereiche verlieren die meisten Punkte, welche fast keine? Erst schätzen, dann prüfen.

    --{{0}}--
Der Strahlabstand wächst mit dem Abstand: In dreißig Zentimetern liegen zwei Strahlen vier Millimeter auseinander, in drei Metern fast vier Zentimeter. Eine Wand nah am Roboter liefert deshalb viel mehr Punkte als dieselbe Wand weit weg. Eine Frage dazu: Zwei gleich lange Wände, eine in einem halben Meter, eine in drei Metern. Welche gewinnt, wenn Sie eine Ausgleichsgerade legen oder Konsens zählen?

    --{{1}}--
Die nahe, denn sie hat sechsmal so viele Punkte. Eine Ausgleichsgerade über beide folgt fast nur ihr, und beim Konsens gewinnt sie fast immer. Ausdünnen gleicht die Dichte an. Die einfachste Variante läuft den Scan entlang und behält einen Punkt nur, wenn er mindestens d min vom zuletzt behaltenen entfernt ist. Die Reihenfolge bleibt dabei erhalten, sodass der Sprungabstand in Stufe vier weiter funktioniert. Die zweite Variante legt ein Gitter über die Punkte und behält je Zelle einen Punkt oder den Mittelwert; das mittelt zusätzlich das Rauschen, aber die Reihenfolge nach dem Winkel geht verloren. Beides hat einen Preis: Nahe Details gehen verloren, der Index ist kein Winkelschritt mehr, und anders als die übrigen Verfahren dieser Stufe liefert Ausdünnen keine Maske, sondern wirft Punkte weg. Es braucht Meter, kommt also nach Stufe zwei, und es lohnt sich vor Stufe fünf. Am Laborscan sehen Sie, wie stark das wirkt: Fast ein Drittel aller gültigen Punkte liegt näher als dreißig Zentimeter am Sensor. Mit drei Zentimetern Mindestabstand bleiben davon fünfzehn übrig, jenseits von drei Metern dagegen drei Viertel der Punkte. Nebenbei verschwinden auch die Kopien des Treibers, denn sie liegen null Zentimeter vom Vorgänger entfernt.

### Weitere Verfahren: Filtern

<!-- data-type="none" -->
| Verfahren – so funktioniert’s | Stärke | Schwäche | wann sinnvoll |
| :---------------------------- | :----- | :------- | :------------ |
| **Median über die Zeit** – je Fach Median über 3 Scans | glättet, ohne Objekte zu verschmälern | Verzögerung 0,1–0,2 s ≈ 2–4,5 cm bei 0,22 m/s | Stand, langsame Fahrt |
| **Einzelpunkt-Ausreißer** – Punkt weit weg von beiden Nachbarn verwerfen | entfernt Spikes | löscht auch echte Ein-Strahl-Objekte in der Ferne | verrauschte Einzelwerte |
| **Schattenfilter** – Verbindung zum Nachbarn fast parallel zum Strahl → verwerfen | entfernt Kanten-Mischpunkte | löscht auch Punkte sehr schräger Flächen | vor dem Zerlegen |
| **Intensität** – Echos mit kleiner Intensität verwerfen | erkennt schwache Echos | beim C1: 0 bis ≈ 50, Bedeutung ungeklärt | erst nach eigener Messung |
| **Duplikate entfernen** – exakt gleiche Nachbarn zusammenfassen | echte Messungen, richtiger Strahlabstand | Index ≠ Winkelschritt | vor Sprungabstand und Median |
| **`laser_filters`** – fertige Filterkette (Bereich, Box, Schatten …) per YAML, nächste Folie | fertig, einstellbar | Blackbox; auf den Laborrechnern prüfen | schneller Einstieg |

    --{{0}}--
Weitere Filter, die Sie kennen sollten. Ein Median über die Zeit glättet, ohne Objekte schmaler zu machen, kostet aber Verzögerung, bei voller Fahrt einige Zentimeter. Ein Ausreißertest auf einzelne Punkte entfernt Spikes und leider auch ferne, schmale Objekte. Der Schattenfilter erkennt Mischpunkte daran, dass ihre Verbindung zum Nachbarn fast entlang des Strahls verläuft. Die Intensität könnte schwache Echos markieren; ob sie beim C1 dafür taugt, müssen Sie erst messen. Duplikate zu entfernen bringt Sie zurück zu den echten Messungen. Und das Paket laser_filters bietet viele dieser Filter fertig an, als Kette, die Sie per Parameterdatei einstellen.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Ein Stab mit 3 cm Durchmesser steht 3 m vor dem Roboter. Wie viele echte Messungen treffen ihn etwa ($\Delta\varphi = 0{,}72°$)?

[( )] etwa 6
[( )] etwa 3
[(X)] höchstens 1
***
$r\,\Delta\varphi = 3\,\text{m} \cdot 0{,}0126 = 3{,}8$ cm > 3 cm: ein Strahl oder keiner. Ein Median über 5 Fächer löscht ihn sicher; einer über 3 nur, wenn der Treffer in einem einzigen Fach steht – doppelt eingetragen bleibt er stehen.
***

Warum filtern Sie den Ausschnitt vor dem Roboter erst nach Stufe 2, den gültigen Bereich aber schon davor?

[(X)] Der Ausschnitt ist in Metern im Roboter definiert, der gültige Bereich nur über $r$.
[( )] Der gültige Bereich ist rechenaufwendiger.
[( )] tf2 entfernt ungültige Werte automatisch.
***
`range_min`, `range_max` und `inf` beziehen sich auf den Messwert selbst. „0,5 m vor dem Roboter“ braucht $x$ und $y$ in `base_footprint`.
***

</details>

### `laser_filters`: die Filterkette aus der Parameterdatei

```mermaid @mermaid
flowchart LR
  S["/scan<br/>LaserScan"] --> C
  subgraph C["Filterkette"]
    direction LR
    F1["filter1<br/>Bereich"] --> F2["filter2<br/>Schatten"] --> F3["filter3<br/>…"]
  end
  C --> O["/scan_filtered<br/>LaserScan"]
  Y["filter.yaml"] -.-> C
  style C fill:#ffa600,stroke:#b37400,color:#000
```

<section style="display:flex; gap:2em; flex-wrap:wrap;">
<div style="flex:1; min-width:300px;">

```yaml filter.yaml
scan_to_scan_filter_chain:
  ros__parameters:
    filter1:
      name: bereich
      type: laser_filters/LaserScanRangeFilter
      params:
        use_message_range_limits: true   # range_min/range_max der Nachricht
    filter2:
      name: schatten
      type: laser_filters/ScanShadowsFilter
      params:                            # Werte aus dem Beispiel des Pakets
        min_angle: 10.0
        max_angle: 170.0
        neighbors: 20
        window: 0
```

```bash
ros2 run laser_filters scan_to_scan_filter_chain \
  --ros-args --params-file filter.yaml
```

</div>
<div style="flex:1; min-width:300px;">

<!-- data-type="none" -->
| heute in der Vorlesung | Typ in `laser_filters/…` |
| :--------------------- | :----------------------- |
| gültiger Bereich | `LaserScanRangeFilter` |
| Ausschnitt (ROI) | `LaserScanBoxFilter` (Kasten in einem tf-Frame) |
| Median über den Winkel | `LaserScanMedianSpatialFilter` |
| Median über die Zeit | `LaserArrayFilter` |
| Schattenfilter | `ScanShadowsFilter` |
| Einzelpunkt-Ausreißer | `LaserScanSpeckleFilter` |
| Intensität | `LaserScanIntensityFilter` |

</div>
</section>

    {{1}}
************************************************************

**Worauf achten?**

+ Ausgang wieder `LaserScan`: verworfene Werte werden `NaN`, jeder Index bleibt – wie unsere Maske
+ jeder Filter hat eine Fensterbreite – der Merke-Kasten gilt auch hier
+ Parameter je Filter in der Paketquelle nachlesen und am eigenen Scan prüfen
+ eigener Knoten: ein Topic mehr, ein Umweg mehr – Zeitstempel bleibt der des Scans
+ installiert? `ros2 pkg prefix laser_filters`, sonst `sudo apt install ros-jazzy-laser-filters`

************************************************************

    --{{0}}--
Statt jeden Filter selbst zu schreiben, können Sie das Paket laser_filters verwenden. Ein eigener Knoten namens scan_to_scan_filter_chain liest den Scan, schickt ihn durch eine Kette von Filtern und veröffentlicht das Ergebnis als scan_filtered, wieder als LaserScan. Welche Filter in welcher Reihenfolge laufen, steht in einer Parameterdatei: filter1, filter2 und so weiter, jeder mit einem Namen, einem Typ und seinen Parametern. Im Beispiel prüft der erste Filter den gültigen Bereich mit den Grenzen aus der Nachricht, der zweite ist der Schattenfilter für Mischpunkte an Kanten; seine Werte stammen aus dem Beispiel des Pakets, nicht aus einer Messung an unserem Roboter. Die Tabelle rechts ordnet die Filter des Pakets den Verfahren von heute zu. Sie finden fast alles wieder: Bereich, Ausschnitt, beide Mediane, Schatten, Ausreißer und Intensität.

    --{{1}}--
Worauf sollten Sie achten? Der Ausgang ist wieder ein LaserScan. Verworfene Werte setzt das Paket auf NaN, statt sie zu löschen. Das ist dieselbe Idee wie unsere Maske: Jeder Index bleibt, Nachbarn bleiben Nachbarn, und Ihr Sprungabstand in Stufe vier funktioniert weiter. Zweitens: Ein fertiger Filter hat dieselbe Fensterbreite wie ein selbst geschriebener. Ein Median über fünf Fächer löscht die schmale Figur auch hier. Drittens ist die Dokumentation knapp; die Parameter stehen verlässlich nur im Quelltext des Pakets, und ob ein Wert zu Ihrem Scanner passt, sehen Sie erst am eigenen Scan. Viertens läuft die Kette als eigener Knoten. Das ist ein Topic mehr in Ihrer Pipeline; der Zeitstempel des Scans bleibt erhalten, die Rechenzeit kommt hinzu. Und schließlich: Prüfen Sie, ob das Paket auf Ihrem Rechner installiert ist. Ob Sie selbst filtern oder laser_filters einsetzen, ist eine Wahl, die Sie im Praktikum begründen.


## Stufe 4: Zerlegen (Segmente)

```mermaid @mermaid
flowchart LR
  M["1 Scan lesen"] --> K["2 Koordinaten"]
  K --> F["3 Filtern"]
  F --> S["4 Zerlegen<br/>(Segmente)"]
  S --> G["5 Merkmale<br/>und Modell"]
  G --> O["6 Objekt und<br/>Entscheidung"]
  O -.-> Z["7 über die Zeit"]
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> F
  P -.-> S
  P -.-> G
  P -.-> O
  style S fill:#ffa600,stroke:#b37400,color:#000
```

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 4:** Welche Punkte gehören zu einem Gegenstand?

+ Eingang: gefilterte Punkte in Scanreihenfolge → Ausgang: Segmente
+ gut, wenn: ein Gegenstand ein Segment ergibt – nah nicht zerrissen, fern nicht verschmolzen

</div>

**Fester Sprungabstand**

$$
\lVert p_n - p_{n-1} \rVert > D \ \Rightarrow\ \text{neues Segment}
$$

+ vergleicht nur Nachbarn in Scanreihenfolge – Nachbarschaft in einer Dimension
+ dieselbe Frage wie K6: Zusammenhangskomponenten (VL 05, global)
+ $\lambda$: Winkel zwischen Fläche und Strahl
+ Nachbarabstand: $r\,\Delta\varphi$ bei $\lambda = 90°$, schräg ≈ $r\,\Delta\varphi/\sin\lambda$
+ festes $D$: nah zu groß, fern zu klein

    --{{0}}--
Stufe vier beantwortet die Frage, welche Punkte zusammengehören. Das einfachste Verfahren läuft den Scan in Reihenfolge ab: Liegt ein Punkt weiter als D von seinem Vorgänger entfernt, beginnt ein neues Segment. Das ist wieder eine Nachbarschaftsoperation in einer Dimension. Sie beantwortet dieselbe Frage wie die Zusammenhangskomponenten aus VL 05. Die waren eine globale Operation, weil eine Kette quer durchs Bild laufen kann. Im Scan gibt es nur eine Reihenfolge; deshalb genügt der Vergleich mit dem Vorgänger, und ein Segment kann trotzdem über viele Punkte reichen. Wie groß soll D sein? Den Winkel zwischen Fläche und Strahl nennen wir lambda. Lambda ist hier ein Winkel, nicht der Eigenwert aus VL 05. Steht die Fläche senkrecht zum Strahl, also unter neunzig Grad, liegen Nachbarn einen Strahlabstand auseinander. Auf einer schrägen Fläche sind es ungefähr r Delta phi geteilt durch Sinus lambda, bei fünfzehn Grad fast das Vierfache. Beides wächst mit dem Abstand. Ein fester Wert ist deshalb nah zu groß und verschmilzt dicht stehende Objekte, und fern zu klein und zerhackt schräge Wände.

### Adaptiver Sprungabstand (ABD)

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 3; min-width: 320px;">

![Dreieck aus Sensor, Punkt p n minus 1 auf dem einen Strahl und Punkt p n auf dem Nachbarstrahl; am Sensor der Winkel delta phi, an p n minus 1 schließt eine orange Fläche mit dem Strahl den Winkel lambda ein; eingetragen sind die drei Innenwinkel: delta phi am Sensor, 180 Grad minus lambda an p n minus 1 und lambda minus delta phi an p n; die orange Strecke zwischen beiden Punkten ist D max](images/abd_dreieck.png "Ungünstigster Fall, der noch als dieselbe Fläche gilt: Fläche unter dem Winkel λ zum Strahl (Winkel übertrieben gezeichnet).")

</div>

<div style="flex: 2; min-width: 260px;">

Sinussatz im Dreieck Sensor – $p_{n-1}$ – $p_n$:

$$
\frac{D_\text{max}}{\sin\Delta\varphi} = \frac{r_{n-1}}{\sin(\lambda - \Delta\varphi)}
$$

$$
D_\text{max} = r_{n-1}\,\frac{\sin\Delta\varphi}{\sin(\lambda - \Delta\varphi)} + 3\,\sigma_r
$$

+ $\lambda$ **wählen Sie**: flachster Winkel zwischen Fläche und Strahl, der noch zusammenhängen soll – ein Winkel für den ganzen Scan, üblich 10–15°; flacher liefert der Scanner ohnehin kaum Echos
+ daraus je Punktpaar eine Schwelle in Metern: trennen, wenn $\lVert p_n - p_{n-1}\rVert > D_\text{max}(r)$
+ fester Parameter, mitwachsende Schwelle – deshalb *adaptiv*
+ $\Delta\varphi = 0{,}72°$, $\sigma_r = 2$ mm
+ ABD: *adaptive breakpoint detector* (Borges, Aldon)

</div>

</section>

<!-- data-type="none" -->
| $r$ | 1 m | 2 m | 3 m | 5 m |
| :-- | --: | --: | --: | --: |
| $D_\text{max}$, $\lambda = 10°$ | 84 mm | 162 mm | 240 mm | 396 mm |
| $D_\text{max}$, $\lambda = 15°$ | 57 mm | 108 mm | 159 mm | 261 mm |

> [!WARNING]
> **Stolperfalle – doppelt gefüllte Fächer:** Am Laborroboter haben 214 von 719 Nachbarpaaren den Abstand 0. Wer in der Formel mit 0,5° rechnet, macht $D_\text{max}$ um ein Drittel zu klein – mit 0,72° rechnen oder Duplikate entfernen.

<details>
<summary>📖 <b>Zum Nachlesen:</b> exakte Form, Näherung, Rauschterm</summary>

+ Geometrischer Teil, Fläche läuft vom Sensor **weg**: $r_{n-1}\sin\Delta\varphi/\sin(\lambda - \Delta\varphi)$ – so steht er in der Formel oben
+ Fläche läuft auf den Sensor **zu**: $r_{n-1}\sin\Delta\varphi/\sin(\lambda + \Delta\varphi)$
+ $+3\sigma_r$ kommt in beiden Fällen gleich dazu
+ für $\Delta\varphi \ll \lambda$ beide ≈ $r\,\Delta\varphi/\sin\lambda$
+ Beispiel 3 m, $\lambda = 12°$, ohne $3\sigma_r$: 193 mm (weg), 171 mm (zu), Näherung 181 mm
+ Literatur oft mit Einfallswinkel $\beta$ zur Normalen: $\beta = 90° - \lambda$, also $r\,\Delta\varphi/\cos\beta$
+ $+3\sigma_r$ verschiebt die wirksame Grenze: $\lambda = 15°$ verbindet in 1 m bis ≈ 13,5°, in 3 m bis ≈ 14,5°
+ ± 30 mm im Datenblatt sind eine Fehlergrenze, kein $\sigma_r$

</details>

    --{{0}}--
Der adaptive Sprungabstand nach Borges und Aldon, kurz ABD für adaptive breakpoint detector, dreht die Frage um. Statt einer Schwelle in Metern legen wir einen Winkel fest: Wie flach darf eine Fläche zum Strahl stehen, damit wir sie noch als zusammenhängend akzeptieren? Diesen Grenzwinkel nennen wir wieder lambda, gemessen zwischen Fläche und Strahl. Lambda ist Ihr Parameter, ein Winkel für den ganzen Scan: Kleiner verbindet mehr, größer trennt mehr. Üblich sind zehn bis fünfzehn Grad; flacher getroffene Flächen liefern ohnehin kaum noch Echos. Verglichen wird am Ende trotzdem eine Strecke: Aus lambda entsteht für jedes Punktpaar eine eigene Schwelle in Metern, die mit dem Abstand wächst. Deshalb heißt das Verfahren adaptiv. Im Dreieck aus Sensor, dem Punkt p n minus eins und dem nächsten Punkt liegt am Sensor der Winkelschritt, an p n minus eins der Winkel hundertachtzig Grad minus lambda und am neuen Punkt der Rest, lambda minus Delta phi. Der Sinussatz verknüpft jede Seite mit dem Sinus des gegenüberliegenden Winkels und liefert daraus den größten Abstand, den eine solche Fläche noch erzeugen kann. Für kleine Winkelschritte ist das fast genau r Delta phi durch Sinus lambda, die Näherung von eben. Dazu kommen drei Sigma für das Rauschen. Die Schwelle wächst damit gleichmäßig mit dem Abstand: bei zehn Grad um 78 Millimeter je Meter, dazu fest sechs Millimeter für das Rauschen. In einem Meter sind das 84 Millimeter, in drei Metern 240. Mit fünfzehn Grad sind es 57 und 159. Wer die plus minus dreißig Millimeter des Datenblatts wie ein Sigma behandelt, bekommt überall 84 Millimeter mehr, drei mal dreißig statt drei mal zwei. Das ist sehr vorsichtig, denn die dreißig Millimeter sind eine Grenze, kein Sigma.

### Fest oder adaptiv?

![Diagramm Schwelle über Abstand von 0 bis 5 m: Der Nachbarabstand einer Fläche senkrecht zum Strahl steigt flach auf etwa 63 mm, der einer Fläche unter 15 Grad zum Strahl steiler auf etwa 240 mm; zwei waagerechte gestrichelte Linien für die festen Schwellen 0,10 m und 0,25 m; zwei steigende Geraden für ABD mit lambda 10 Grad bis etwa 400 mm und mit 15 Grad bis etwa 260 mm](images/sprungabstand.png "Fester gegen adaptiven Sprungabstand über dem Abstand r ($\Delta\varphi = 0{,}72°$, $\sigma_r = 2$ mm).")

+ fest: eine Zahl für alle Entfernungen
+ ABD: Schwelle wächst mit $r$ – begründet über einen Winkel
+ $\lambda = 10°$: 78 mm je Meter + 6 mm
+ die Wahl von $\lambda$ bleibt bei Ihrem Team

    --{{0}}--
Im Diagramm sehen Sie beide Ansätze über dem Abstand. Die festen Schwellen sind waagerechte Linien, der Nachbarabstand auf einer Fläche steigt dagegen mit der Entfernung, auf einer schrägen Fläche steiler. Jede feste Linie wird irgendwann von diesen Kurven geschnitten. Der adaptive Sprungabstand steigt mit, wie steil, bestimmt lambda. Welchen Winkel Sie wählen, ist keine Rechenfrage, sondern eine Begründung: Wie schräge Flächen sollen bei Ihnen noch zusammenhängen? Probieren wir es aus.

### Hörsaalaufgabe: trennen oder verbinden?

**Aufgabe:** Trennt das Verfahren das Nachbarpaar in zwei Segmente – und ist das richtig?

+ $D_\text{max}$: 1 m → 84 mm (10°) / 57 mm (15°) · 3 m → 240 mm / 159 mm
+ Spalten „fest“: gemeinsam
+ dann zu zweit: linke Saalhälfte $\lambda = 10°$, rechte $\lambda = 15°$

<!-- data-type="none" -->
| Fall | $r$ | Nachbarabstand | Szene | fest 0,10 m | fest 0,25 m | ABD $\lambda = 10°$ | ABD $\lambda = 15°$ |
| :--- | --: | -------------: | :---- | :---------: | :---------: | :-----------------: | :-----------------: |
| A | 1,0 m | 0,12 m | Lücke zwischen zwei Boxen | | | | |
| B | 3,0 m | 0,19 m | schräge Wand, 12° zum Strahl | | | | |
| C | 3,0 m | 0,30 m | Box vor der Wand | | | | |
| D | 1,0 m | 0,06 m | schräge Platte, ≈ 13° zum Strahl | | | | |

    {{1}}
************************************************************

<!-- data-type="none" -->
| Fall | fest 0,10 m | fest 0,25 m | ABD $\lambda = 10°$ | ABD $\lambda = 15°$ |
| :--- | :---------: | :---------: | :-----------------: | :-----------------: |
| A Lücke | trennt ✔ | verbindet ✘ | trennt ✔ (84 mm) | trennt ✔ (57 mm) |
| B schräge Wand | trennt ✘ | verbindet ✔ | verbindet ✔ (240 mm) | trennt ✘ (159 mm) |
| C Box vor Wand | trennt ✔ | trennt ✔ | trennt ✔ (240 mm) | trennt ✔ (159 mm) |
| D schräge Platte | verbindet ✔ | verbindet ✔ | verbindet ✔ (84 mm) | trennt ✘ (57 mm) |

> [!IMPORTANT]
> **Merke:** Der adaptive Sprungabstand ersetzt eine Schwelle in Metern durch einen Winkel $\lambda$. Die Wahl von $\lambda$ ist eine Begründung – „Wie schräge Flächen sollen noch zusammenhängen?“ – keine Rechnung.

************************************************************

    --{{0}}--
Vier Nachbarpaare, vier Verfahren. Für jedes Paar und jedes Verfahren ist zu entscheiden: Trennt es, oder verbindet es? Und ist das richtig? Die beiden festen Spalten lösen wir gemeinsam. Danach zu zweit: Die linke Hälfte des Saals nimmt lambda zehn Grad, die rechte lambda fünfzehn Grad. Die Schwellen für einen und drei Meter stehen direkt bei der Aufgabe.

    --{{1}}--
Fall A, die Lücke zwischen zwei Boxen in einem Meter, zwölf Zentimeter: 0,10 trennt richtig, 0,25 verbindet falsch. Beide Winkel trennen richtig, denn 84 und 57 Millimeter sind kleiner als 120. Fall B, die schräge Wand in drei Metern mit neunzehn Zentimetern Nachbarabstand: 0,10 zerhackt sie, 0,25 verbindet richtig. Lambda zehn Grad erlaubt 240 Millimeter und verbindet richtig. Lambda fünfzehn Grad erlaubt nur 159 und trennt, denn die Wand steht nur zwölf Grad zum Strahl, flacher als die fünfzehn Grad, die wir noch akzeptieren. Fall C, Box vor der Wand, dreißig Zentimeter: Alle trennen richtig. Fall D, die schräge Platte in einem Meter mit sechs Zentimetern: Die festen Werte und lambda zehn Grad verbinden. Lambda fünfzehn Grad erlaubt 57 Millimeter und trennt knapp. Der Unterschied ist nur so groß wie das Rauschen; im Versuch entscheidet hier der Zufall, und läuft dieselbe Platte auf den Sensor zu, verbindet lambda fünfzehn Grad sogar. Kein fester Wert trifft A und B zugleich. Lambda zehn Grad trifft an diesen vier konstruierten Fällen alle, lambda fünfzehn Grad zerlegt die beiden schrägen Flächen. Das ist kein Rechenfehler, sondern die Folge Ihrer Wahl.

### Weitere Verfahren: Zerlegen

<!-- data-type="none" -->
| Verfahren – so funktioniert’s | Stärke | Schwäche | wann sinnvoll |
| :---------------------------- | :----- | :------- | :------------ |
| **Schwelle $C_0 + C_1 r$** – Schwelle wächst gleichmäßig mit dem Abstand | einfach, wächst mit $r$ | zwei Konstanten ohne Winkelbedeutung | wenn ABD zu streng |
| **euklidisches Clustering** – alle Punkte näher als ein Radius $R$ verbinden, auch über Lücken im Index | ohne Reihenfolge, auch 3D | ein $R$ für alle Entfernungen; globale Operation, langsamer | verdeckte Objekte, mehrere Scans |
| **DBSCAN** (*density-based spatial clustering of applications with noise*) – Kernpunkte: ≥ minPts Nachbarn im Radius eps | markiert Rauschpunkte, beliebige Form | zwei Parameter, Punktdichte fällt mit $r$ | Rauschen zwischen Objekten |
| **Belegungsgitter + Zusammenhangskomponenten** – Punkte in ein Raster, dann VL 05 | Werkzeuge aus VL 05 | Rasterung kostet Auflösung | mehrere Scans sammeln |

+ Reihenfolge ist kein Gesetz: Sprungabstand braucht nur Index und $r$ – auch vor Stufe 2
+ Clustering im Detail: VL 09

    --{{0}}--
Der Sprungabstand vergleicht nur Nachbarn im Index. Clustering-Verfahren schauen dagegen auf alle Punkte: Das euklidische Clustering verbindet alles, was näher als ein Radius R liegt, auch wenn dazwischen etwas anderes gemessen wurde; DBSCAN, ein dichtebasiertes Clustering, verlangt zusätzlich eine Mindestdichte: Ein Kernpunkt braucht mindestens minPts Nachbarn im Radius eps, einzelne Punkte gelten als Rauschen. Das sind globale Operationen, wie die Zerlegung in Komponenten in VL 05. Im Detail kommen sie in VL 09. Und noch ein Hinweis zur Reihenfolge: Der Sprungabstand braucht nur Index und Abstand. Er kann deshalb schon vor der Umrechnung laufen, im Polarraum; solche Umstellungen sind Teil Ihrer Variantenwahl.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Wie groß ist $D_\text{max}$ in 2 m bei $\lambda = 10°$, $\Delta\varphi = 0{,}72°$, $\sigma_r = 2$ mm?

[( )] etwa 25 mm
[(X)] etwa 162 mm
[( )] etwa 250 mm
***
$2\,\text{m} \cdot \sin 0{,}72° / \sin 9{,}28° = 0{,}156$ m, plus $3 \cdot 2$ mm = 162 mm. 25 mm wäre nur der Strahlabstand.
***

Ihr Team rechnet ABD mit $\Delta\varphi = 0{,}4993°$ aus `angle_increment`. Was passiert an einer schrägen Wand?

[( )] nichts, der Unterschied ist vernachlässigbar
[(X)] $D_\text{max}$ ist etwa ein Drittel zu klein, die Wand zerfällt eher in Stücke
[( )] $D_\text{max}$ wird größer, Objekte verschmelzen
***
Der physikalische Winkelschritt ist 0,72°. Mit 0,5° schrumpft $\sin\Delta\varphi / \sin(\lambda - \Delta\varphi)$ um rund 32 %.
***

</details>

## Stufe 5: Merkmale und Modell

```mermaid @mermaid
flowchart LR
  M["1 Scan lesen"] --> K["2 Koordinaten"]
  K --> F["3 Filtern"]
  F --> S["4 Zerlegen<br/>(Segmente)"]
  S --> G["5 Merkmale<br/>und Modell"]
  G --> O["6 Objekt und<br/>Entscheidung"]
  O -.-> Z["7 über die Zeit"]
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> F
  P -.-> S
  P -.-> G
  P -.-> O
  style G fill:#ffa600,stroke:#b37400,color:#000
```

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 5:** Welche Form hat ein Segment?

+ Eingang: Punkte eines Segments → Ausgang: Linienstücke mit Lage, Richtung und Länge
+ gut, wenn: die Gerade auf der Wand liegt und die Länge stimmt

</div>

+ aus Segmenten werden Formen: Linien, Ecken, Kreise
+ Wände und Kisten bestehen aus Linien
+ heute im Detail: Split-and-Merge und die Gerade durch ein Teilstück

    --{{0}}--
Stufe fünf macht aus Segmenten Formen. Wände und Kisten bestehen aus Linien, deshalb suchen wir Linien. Im Detail sehen wir uns Split-and-Merge an und danach die Frage, wie man eine Gerade durch die Punkte eines Teilstücks legt.

### Split-and-Merge: Ablauf

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: flex-start;">

<div style="flex: 1; min-width: 260px;">

```mermaid @mermaid
flowchart TD
  A["Punkte eines Segments<br/>in Scanreihenfolge"] --> B["Gerade durch ersten<br/>und letzten Punkt"]
  B --> C{"größter Abstand<br/>eines Punkts > ε?"}
  C -->|ja| D["dort teilen, beide<br/>Hälften erneut prüfen"]
  D --> B
  C -->|nein| E["Teilstück = Linie"]
  E --> F["Merge: Nachbarlinien mit<br/>ähnlicher Richtung verbinden"]
  F --> G["je Linie Ausgleichsgerade<br/>über alle ihre Punkte"]
```

</div>

<div style="flex: 1; min-width: 260px;">

+ Eingang: geordnete Punkte eines Segments (Stufe 4)
+ Ausgang: Linien, Ecken als Teilungspunkte
+ Schwelle $\varepsilon$: mindestens 4–5 σ plus erlaubte Krümmung
+ verglichen wird das **Maximum** vieler Abstände
+ schnell, genau (Nguyen et al. 2005)
+ ein Ausreißer erzwingt eine Teilung → nach Stufe 3

</div>

</section>

    --{{0}}--
Split-and-Merge arbeitet auf den Punkten eines Segments in Scanreihenfolge. Es legt eine Gerade durch den ersten und den letzten Punkt und sucht den Punkt mit dem größten Abstand. Ist dieser Abstand größer als eine Schwelle epsilon, wird dort geteilt, und beide Hälften werden erneut geprüft. Am Ende verbindet der Merge-Schritt benachbarte Stücke mit ähnlicher Richtung, und durch jedes Stück wird eine Ausgleichsgerade gelegt. Die Schwelle folgt aus dem Rauschen, aber nicht mit drei Sigma: Verglichen wird der größte von vielen Abständen. Bei sechzig Punkten liegt mit normalverteiltem Rauschen schon in jedem siebten Fall einer über drei Sigma, bei dreihundert Punkten in mehr als der Hälfte der Fälle. Mit vier Sigma sind es weniger als zwei Prozent. Nehmen Sie deshalb mindestens vier bis fünf Sigma, dazu die Krümmung, die Sie noch als gerade gelten lassen. Das Verfahren ist schnell und schneidet in Vergleichen gut ab. Seine Schwäche: Ein einzelner Ausreißer liegt weit von jeder Geraden und erzwingt eine Teilung. Deshalb gehört es hinter die Filterstufe.

### Split-and-Merge an einer Ecke

    {{0-1}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 1; min-width: 300px;">

![Punkte einer Raumecke: eine waagerechte und eine senkrechte Wand, die sich rechts oben treffen; gestrichelt die Sehne vom ersten zum letzten Punkt; der Eckpunkt ist rot umkreist, ein roter Doppelpfeil zeigt seinen Abstand zur Sehne](images/splitmerge_1.png "Schritt 1: Sehne durch ersten und letzten Punkt (erzeugte Szene, σ = 2 mm).")

</div>

<div style="flex: 1; min-width: 260px;">

**1 · Split**

+ Sehne: erster und letzter Punkt
+ größter Abstand: 66 cm, am Eckpunkt
+ 66 cm > $\varepsilon$ = 2 cm → hier teilen

</div>

</section>

************************************************************

    {{1-2}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 1; min-width: 300px;">

![Dieselben Punkte mit zwei gestrichelten Sehnen: vom ersten Punkt zum Eckpunkt und vom Eckpunkt zum letzten Punkt; beide liegen auf den Wänden](images/splitmerge_2.png "Schritt 2: beide Hälften erneut prüfen (erzeugte Szene).")

</div>

<div style="flex: 1; min-width: 260px;">

**2 · beide Hälften prüfen**

+ größter Abstand: 6 mm und 3 mm
+ beide < $\varepsilon$ → zwei Linien
+ Merge: Richtungen um 90° verschieden → nicht verbinden

</div>

</section>

************************************************************

    {{2}}
************************************************************

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 1; min-width: 300px;">

![Dieselben Punkte mit zwei durchgezogenen Ausgleichsgeraden, orange senkrecht und violett waagerecht; ihr Schnittpunkt ist als rotes Quadrat markiert und mit den Koordinaten 1,499 und 0,901 beschriftet](images/splitmerge_3.png "Schritt 3: Ausgleichsgeraden und Ecke als Schnittpunkt (erzeugte Szene; wahre Ecke bei 1,5 und 0,9 m).")

</div>

<div style="flex: 1; min-width: 260px;">

**3 · Ausgleichsgeraden**

+ je Teilstück eine Gerade über **alle** Punkte, nicht nur die Enden
+ Ecke = Schnittpunkt: $(1{,}499;\ 0{,}901)$, wahr $(1{,}5;\ 0{,}9)$
+ Kistenecken, Raumecken – Merkmale für Stufe 6

</div>

</section>

************************************************************

    --{{0}}--
Eine Raumecke als Beispiel, erzeugt mit dem Rauschen des Laborroboters. Die Sehne vom ersten zum letzten Punkt schneidet die Ecke ab. Der größte Abstand liegt am Eckpunkt und beträgt sechsundsechzig Zentimeter, weit mehr als die Schwelle von zwei Zentimetern in diesem Beispiel, also zehn Sigma. Also wird dort geteilt.

    --{{1}}--
Jetzt prüft das Verfahren beide Hälften. Die größten Abstände sind sechs und drei Millimeter, beide unter der Schwelle. Sechs Millimeter sind schon drei Sigma; eine Schwelle von drei Sigma hätte hier erneut geteilt. Es bleiben zwei Linien. Der Merge-Schritt würde sie nur verbinden, wenn ihre Richtungen fast gleich wären; hier stehen sie senkrecht aufeinander.

    --{{2}}--
Zum Schluss bekommt jedes Teilstück eine Ausgleichsgerade über alle seine Punkte. Die Endpunkte allein wären verrauscht, die Gerade über viele Punkte mittelt das Rauschen weg. Der Schnittpunkt der beiden Geraden liefert die Ecke, hier auf einen Millimeter genau. Solche Ecken und Linien sind die Merkmale, aus denen Stufe sechs Objekte macht.

### Die Gerade durch ein Teilstück

+ `np.polyfit(x, y, 1)` misst Fehler nur in $y$
+ Wand direkt vor dem Roboter: $x$ = konst. → scheitert
+ VL 05 wählte `spalte = f(zeile)` – im Scan gibt es keine feste Richtung
+ **orthogonal:** Abstand senkrecht zur Geraden minimieren
+ Lösung: Hauptachse der Punktwolke, wie „Orientierung einer Komponente“ in VL 05 – als Gerade in Hesse-Form wie in Stufe 7 (VL 05)
+ Konvention im Scan: $d \ge 0$, Normale vom Roboter weg – „nach links“ aus VL 05 versagt bei einer Wand quer vor dem Roboter
+ Achtung Punktdichte: nahe Punkte liegen dichter und zählen mehr – vorher ausdünnen (Stufe 3) oder gewichten

```python -hilfe.py
import urllib.request
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

QUELLE = "https://raw.githubusercontent.com/TUBAF-IfI-LiaScript/VL_SoftwareprojektRobotik/master/07_LiDAR/daten/"

def lade_scan(name="scan_labor.csv"):
    """Laborscan /scan: r (720 Abstände in m, inf = ungültig), angle_min, angle_increment in rad."""
    zeilen = urllib.request.urlopen(QUELLE + name).read().decode().splitlines()
    kopf = zeilen[0].replace(",", " ").split()
    angle_min = float(kopf[kopf.index("angle_min") + 1])
    angle_inc = float(kopf[kopf.index("angle_increment") + 1])
    r = np.array([float(z) for z in zeilen[1:] if z.strip()])
    return r, angle_min, angle_inc

def drehe(punkte, grad):
    """(N, 2)-Punkte um ihren Schwerpunkt drehen, mathematisch positiv."""
    c, s = np.cos(np.radians(grad)), np.sin(np.radians(grad))
    m = punkte.mean(axis=0)
    return (punkte - m) @ np.array([[c, -s], [s, c]]).T + m

def zeige(name, *serien, titel=""):
    """Punkte in base_footprint zeichnen: zeige("x.png", ("Text", x, y), ("Text", x, y, "-"), ...)"""
    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    for s in serien:
        text, x, y = s[:3]
        ax.plot(x, y, s[3] if len(s) > 3 else ".", ms=3, label=text)
    ax.plot(0, 0, "k>", ms=9, label="Roboter (base_footprint)")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x in m (vorn)")
    ax.set_ylabel("y in m (links)")
    ax.legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=2)
    ax.set_title(titel)
    fig.tight_layout()
    fig.savefig(name, dpi=80)
    plt.close(fig)
```
```python gerade.py
import numpy as np
from hilfe import lade_scan, zeige, drehe

r, angle_min, angle_inc = lade_scan()
phi = angle_min + np.arange(len(r)) * angle_inc
x, y = r * np.cos(phi) - 0.032, r * np.sin(phi)

idx = np.arange(408, 435)                    # von Hand gewählt: Wand quer vor dem Roboter
seg = np.c_[x[idx], y[idx]]                  # (N, 2) Punkte eines Teilstücks

drehung = 0.0                                # Grad; ausprobieren: 4 (Wand genau quer zur Fahrtrichtung), 30
seg = drehe(seg, drehung)                    # Teilstück um seine Mitte drehen (Hilfsfunktion)

a, b = np.polyfit(seg[:, 0], seg[:, 1], 1)   # y = a · x + b: Fehler nur in y

m = seg.mean(axis=0)                         # orthogonal: Hauptachse der Punktwolke
ew, ev = np.linalg.eigh(np.cov((seg - m).T)) # Eigenwerte aufsteigend
richtung = ev[:, 1]                          # Hauptachse = Richtung der Geraden
normale = ev[:, 0]                           # Abstand eines Punkts: (p - m) @ normale

d_poly = np.abs(seg[:, 1] - (a * seg[:, 0] + b)) / np.hypot(a, 1)   # senkrechter Abstand zur polyfit-Geraden
d_orth = np.abs((seg - m) @ normale)
print(f"polyfit:    y = {a:.2f} · x {b:+.2f}, Richtung (mod 180°) {np.degrees(np.arctan(a)) % 180:.0f}°, mittlerer Abstand {d_poly.mean() * 100:.1f} cm")
print(f"Hauptachse: Richtung (mod 180°) {np.degrees(np.arctan2(richtung[1], richtung[0])) % 180:.0f}°, mittlerer Abstand {d_orth.mean() * 100:.1f} cm")
t = (seg - m) @ richtung                     # Lage jedes Punkts längs der Geraden
print(f"Länge des Teilstücks: {t.max() - t.min():.2f} m")

xs = np.linspace(seg[:, 0].min() - 0.1, seg[:, 0].max() + 0.1, 2)
zeige("gerade.png", ("Wandstück 408–434", seg[:, 0], seg[:, 1]),
      ("polyfit", xs, a * xs + b, "-"), ("Hauptachse", m[0] + np.array([-0.6, 0.6]) * richtung[0], m[1] + np.array([-0.6, 0.6]) * richtung[1], "-"),
      titel="Wand quer zur Fahrtrichtung, links vorn")
```
@lidar

**Ausprobieren:** Vorhersage: `drehung = 4` stellt die Wand genau quer zur Fahrtrichtung. Was liefert dann `polyfit`, was die Hauptachse? Erst schätzen, dann prüfen.

    --{{0}}--
Welche Ausgleichsgerade? In VL 05 haben Sie gesehen, dass np.polyfit nur mit einer festen Richtung funktioniert, und deshalb die Hauptachse in Hesse-Form genommen. Im Scan gibt es nicht einmal eine Vorzugsrichtung. Steht eine Wand genau vor dem Roboter, ist x für alle Punkte fast gleich, und eine Funktion y von x existiert nicht. Wir messen den Abstand deshalb senkrecht zur Geraden. Die Lösung kennen Sie schon: Es ist die Hauptachse der Punktwolke, der Eigenvektor zum größten Eigenwert der Kovarianzmatrix, genau wie bei der Orientierung einer Komponente in VL 05. Der andere Eigenvektor ist die Normale; mit ihr messen Sie den Abstand jedes Punkts zur Geraden. Eine Konvention ändert sich: In VL 05 zeigte die Normale nach links. Bei einer Wand quer vor dem Roboter springt diese Wahl von Scan zu Scan zwischen null und hundertachtzig Grad. Im Scan lässt man die Normale deshalb vom Roboter weg zeigen, dann ist d immer positiv, der Abstand der Wand. Streng optimal ist diese Gerade nur bei gleichem Rauschen in allen Richtungen; beim LiDAR liegt das Rauschen längs des Strahls, für unsere Zwecke reicht sie trotzdem.

### Konsens: Ausblick auf RANSAC

![Drei Ausschnitte desselben Segments aus 50 Punkten: 30 auf einer Wand bei x = 2 m, 10 auf einer Box 30 cm davor, 10 verstreute Ausreißer. Ziehung 1 legt eine Gerade durch einen Box- und einen Wandpunkt, nur 3 Punkte liegen nahe genug; Ziehung 2 durch zwei Boxpunkte, 10 Inlier; Ziehung 3 durch zwei Wandpunkte, 30 Inlier, größter Konsens](images/konsens_idee.png "Ein Segment, drei Ziehungen: Gerade durch 2 zufällige Punkte, Inlier im Abstand ≤ t = 3σ = 6 mm zählen (erzeugte Darstellung, dasselbe Segment wie in VL 09).")

**Grundidee – zählen statt mitteln:**

1. 2 Punkte zufällig ziehen, Gerade hindurch
2. Punkte im Korridor ±$t$ zählen (Inlier; hier $t = 3\sigma$ = 6 mm)
3. oft wiederholen – die Gerade mit dem **größten Konsens** gewinnt
4. Ausgleichsgerade nur über ihre Inlier
5. Inlier entfernen, mit dem Rest weitersuchen, bis kein großer Konsens mehr übrig ist

> [!IMPORTANT]
> **Merke:** Zufällige Kandidaten, Punkte im Korridor abstimmen lassen, größte passende Gruppe gewinnt. Das klappt für jedes Primitiv, das sich aus wenigen Punkten bestimmen lässt: Gerade (2), Kreis (3), Ebene (3).

+ Ausreißer stimmen nie geschlossen ab – sie stören nicht, sie fehlen nur im Ergebnis
+ die Box bildet auch Konsens, nur kleineren: nicht gelöscht, sondern im nächsten Durchgang gefunden

> **Im Detail in VL 09:** RANSAC als Algorithmus – Schwelle $t$ wählen, $N$ unterwegs anpassen, mehrere Linien nacheinander, wann es versagt, Code am Laborscan.

**Frage an Sie:** 30 % der Punkte liegen auf der Wand. Wie viele Zweierzüge für 99 % Erfolg – 5, 50 oder 500?

    {{1}}
************************************************************

+ Konsens: zwei Punkte ziehen → Gerade → nahe Punkte zählen → größter Konsens gewinnt
+ Inlier: Punkte nahe genug an der Kandidatengeraden; Anteil $w$
+ ein Paar ist gut mit $w^2$, alle $N$ Paare schlecht mit $(1 - w^2)^N$

$$
(1 - w^2)^N \le 1 - p \quad \Rightarrow \quad N = \left\lceil \frac{\ln(1-p)}{\ln(1-w^2)} \right\rceil
$$

<!-- data-type="none" -->
| Inlieranteil $w$ | 0,7 | 0,5 | 0,3 | 0,2 |
| :--------------- | --: | --: | --: | --: |
| $N$ für $p = 0{,}99$ | 7 | 17 | 49 | 113 |

<details>
<summary>🧮 <b>Selbst nachrechnen</b> (zum Aufklappen)</summary>

```python  main.py
import numpy as np

p = 0.99                                   # gewünschte Erfolgswahrscheinlichkeit
for w in (0.7, 0.5, 0.3, 0.2):             # Anteil der Punkte auf der Wand
    N = np.log(1 - p) / np.log(1 - w**2)
    print(f"w = {w}: N = {N:.2f} -> aufgerundet {np.ceil(N):.0f}")
```
@python

</details>

+ Achtung Punktdichte: die nahe Wand hat die meisten Punkte und gewinnt – auch das $w$ in $N$ hängt davon ab; ausdünnen hilft (Stufe 3)
+ roter Faden: Mittelwert (VL 04) → Median (VL 05) → Konsens; Details: VL 09

************************************************************

    --{{0}}--
In VL 05 haben Sie gesehen, wie ein einziger Ausreißer eine Ausgleichsgerade kippt, und wie Zählen statt Mitteln hilft. Daraus wird ein Verfahren, und das Bild zeigt es an einem Segment aus Stufe vier: dreißig Punkte auf einer Wand, zehn auf einer Box davor, zehn Ausreißer dazwischen. Eine Ausgleichsgerade über alle fünfzig würde irgendwo dazwischen liegen und keine der beiden Flächen treffen. Stattdessen ziehen wir zufällig zwei Punkte und legen eine Gerade hindurch. Dann zählen wir, wie viele Punkte nahe genug an ihr liegen, hier höchstens sechs Millimeter, also drei Sigma. Diese Punkte heißen Inlier, sie stimmen für die Gerade. In der ersten Ziehung trifft es einen Boxpunkt und einen Wandpunkt: Die Gerade läuft schräg durch das Segment, und nur drei Punkte stimmen zu. In der zweiten Ziehung liegen beide Punkte auf der Box: Zehn Inlier, eine echte Fläche, aber eine kleine. In der dritten liegen beide auf der Wand: Dreißig Punkte stimmen zu, das ist der größte Konsens, und diese Gerade gewinnt. Erst danach legen wir eine Ausgleichsgerade, aber nur über die Inlier. Die Ausreißer stören dabei nicht, denn sie stimmen nie geschlossen für eine Gerade. Und die Box geht nicht verloren: Man entfernt die Wandpunkte und sucht im Rest erneut, so lange, bis kein großer Konsens mehr übrig ist; die verstreuten Ausreißer bleiben dann einfach liegen. Letztlich ist das eine zufällige Suche nach Punkten, die zu einem Modell passen. Deshalb funktioniert sie nicht nur für Geraden, sondern für jedes Primitiv, das sich aus wenigen Punkten bestimmen lässt: einen Kreis aus drei Punkten, eine Ebene in einer 3D-Punktwolke ebenfalls aus drei. Die Einzelheiten kommen in VL 09. Wie oft muss man ziehen? Nur dreißig Prozent der Punkte liegen auf der Wand. Wie oft müssen Sie ziehen, um mit neunundneunzig Prozent wenigstens einmal zwei Wandpunkte zu erwischen: fünf, fünfzig oder fünfhundert Mal?

    --{{1}}--
Die Punkte, die nahe genug an einer Kandidatengeraden liegen, heißen Inlier; ihr Anteil ist w. Ein Paar besteht mit der Wahrscheinlichkeit w Quadrat nur aus Inliern, bei dreißig Prozent also mit neun Prozent. Alle N Ziehungen gehen mit eins minus w Quadrat hoch N schief. Das soll höchstens eins minus p sein; nach N aufgelöst und aufgerundet kommen neunundvierzig Ziehungen heraus. Bei der Hälfte Wandpunkte genügen siebzehn, bei zwanzig Prozent braucht man hundertdreizehn. Die Formel nimmt an, dass die Ziehungen unabhängig sind und mit Zurücklegen erfolgen, dass w bekannt ist und dass zwei Punkte als Stichprobe reichen. In der Praxis schätzt man w unterwegs und passt N an; das kommt in VL 09. Wer erst zerlegt und dann innerhalb eines Segments zieht, hat einen viel größeren Anteil und braucht weniger Versuche; die Stufen hängen also zusammen. Damit haben Sie den roten Faden der Operationen: der Mittelwert aus VL 04, der Median aus VL 05 und jetzt der Konsens. Den Algorithmus mit Schwelle, mehreren Linien und Code behandeln wir in VL 09.

### Weitere Verfahren: Merkmale und Modell

<!-- data-type="none" -->
| Verfahren – so funktioniert’s | Stärke | Schwäche | wann sinnvoll |
| :---------------------------- | :----- | :------- | :------------ |
| **RANSAC** (*random sample consensus*) – zufällig ziehen, Inlier zählen, größter Konsens gewinnt (VL 09) | robust gegen Ausreißer und Fremdpunkte, keine Reihenfolge nötig | zufällig; Schwelle und $N$ wählen | Linien in gestörten Segmenten |
| **Hough-Transformation** – jeder Punkt stimmt im $(\rho, \theta)$-Raum ab | mehrere Linien, robust gegen Lücken | Rasterauflösung, keine Endpunkte | viele Wände zugleich |
| **Kreis, Ecke** – Kreis anpassen; Schnitt zweier Linien | Säulen, Beine, Kistenecken | braucht genug Punkte | runde Hindernisse, Kisten |
| **Bounding Box** – achsparallel oder gedreht (Hauptachse wie VL 05) | einfache Größe | wenige Punkte: unsicher; sieht nur die Vorderseite | Größe grob abschätzen |
| **Schwerpunkt + Ausdehnung** | trivial, stabil | verschiebt sich mit der Blickrichtung | kleine Objekte, Figuren |

    --{{0}}--
Neben Split-and-Merge und Ausgleichsgerade gibt es weitere Modelle; diese Tabelle ist vor allem zum Selbststudium gedacht. RANSAC haben wir eben angerissen. Die Hough-Transformation haben Sie in VL 05 als Alternative gesehen; sie findet mehrere Linien zugleich, liefert aber keine Endpunkte. Für Säulen oder Stuhlbeine passt ein Kreis besser als eine Linie, für Kisten eine Ecke. Und manchmal reicht eine Box oder der Schwerpunkt mit seiner Ausdehnung. Bedenken Sie dabei: Der LiDAR sieht nur die Vorderseite eines Objekts, die Tiefe einer Kiste kennt er nicht.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Split-and-Merge zerlegt eine gerade Wand in drei Linien. Was ist die wahrscheinlichste Ursache?

[( )] Die Wand ist zu lang.
[(X)] Ein Ausreißer oder Mischpunkt liegt weiter als $\varepsilon$ von der Sehne entfernt und erzwingt Teilungen.
[( )] Die Schwelle $\varepsilon$ ist zu groß.
***
Split teilt am Punkt mit dem größten Abstand. Ein einzelner Ausreißer reicht – deshalb Split-and-Merge nach dem Filtern; ein zu kleines $\varepsilon$ wirkt ähnlich.
***

Wie viele Ziehungen braucht der Konsens bei $w = 0{,}5$ und $p = 0{,}99$?

[( )] 7
[(X)] 17
[( )] 49
***
$N = \ln 0{,}01 / \ln 0{,}75 = 16{,}01$, aufgerundet 17.
***

</details>

## Stufe 6: Objekt und Entscheidung

```mermaid @mermaid
flowchart LR
  M["1 Scan lesen"] --> K["2 Koordinaten"]
  K --> F["3 Filtern"]
  F --> S["4 Zerlegen<br/>(Segmente)"]
  S --> G["5 Merkmale<br/>und Modell"]
  G --> O["6 Objekt und<br/>Entscheidung"]
  O -.-> Z["7 über die Zeit"]
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> F
  P -.-> S
  P -.-> G
  P -.-> O
  style O fill:#ffa600,stroke:#b37400,color:#000
```

<div style="border-left: 5px solid #ffa600; background: rgba(255, 166, 0, 0.12); padding: 4px 16px; border-radius: 4px; margin: 8px 0;">

**Ziel Stufe 6:** Was folgt für den Roboter?

+ Eingang: Segmente und ihre Modelle → Ausgang: Objekt mit Abstand, Breite, Klasse – etwa ein Hindernis im Fahrschlauch
+ gut, wenn: der Abstand innerhalb der Fehlergrenze liegt und ein Ausreißer keinen Alarm auslöst

</div>

![Ausschnitt um eine 20 cm breite Box in 2 m Entfernung: Strahlen im Abstand von 2,5 cm treffen ihre Vorderseite in orangen Punkten; die äußersten Treffer liegen 17,6 cm auseinander, die wahre Breite ist 20 cm; Strahlen links und rechts verfehlen die Box](images/segment_breite.png "Breite aus den Randpunkten: 20-cm-Box in 2 m (erzeugte Darstellung).")

+ Abstand: nächster Punkt des Segments in `base_footprint`
+ Rauschen σ ≈ 2 mm, Fehlergrenze ± 30 mm (Datenblatt)
+ wahre Kante bis zu einen Strahlabstand $r\,\Delta\varphi$ außerhalb des Randpunkts
+ Breite aus Randpunkten: zu klein um bis zu $2\,r\,\Delta\varphi$ – in 2 m bis 5 cm
+ 5-cm-Figur in 2 m: „2,5 cm breit“ oder ein Einzelpunkt
+ unter der Scanebene: kein Verfahren hilft – im Projekt ragen Hindernisse in die Scanebene

    --{{0}}--
Stufe sechs macht aus einem Segment eine Größe für den Roboter. Der Abstand ist der nächste Punkt des Segments im Roboter; seine Unsicherheit ist die des Sensors. Das Rauschen ist klein, etwa zwei Millimeter. Wie weit der Wert systematisch daneben liegen kann, sagt das Datenblatt: bis zu drei Zentimeter. Die Breite ist schwieriger. Die äußersten Punkte liegen auf der Box, aber die wahre Kante kann bis zu einen Strahlabstand weiter außen liegen, auf jeder Seite, nie weiter innen. Eine Breite aus den Randpunkten ist deshalb um bis zu zwei Strahlabstände zu klein, in zwei Metern um bis zu fünf Zentimeter. Hier erscheint die zwanzig Zentimeter breite Box mit 17,6 Zentimetern. Eine fünf Zentimeter breite Figur in zwei Metern ist entweder zweieinhalb Zentimeter breit oder ein einzelner Punkt. Und was unter der Scanebene liegt, kann keine Stufe zurückholen.

### Weitere Verfahren: Objekt und über die Zeit

<!-- data-type="none" -->
| Stufe | Verfahren – so funktioniert’s | Stärke | Schwäche |
| :---- | :---------------------------- | :----- | :------- |
| 6 | **nächster Punkt im Sektor** – kleinster Abstand in einem Winkelbereich | einfach, schnell | ein Ausreißer löst Fehlalarm aus |
| 6 | **Fahrschlauch** – Punkte im Streifen der Roboterbreite vor dem Roboter | passt zur Fahraufgabe | Breite und Länge begründen |
| 6 | **Klasse nach Größe und Form** – Wand, Box, Figur | trennt Objektarten | Schwellen aus Testfällen ableiten |
| 7 | **Tracking** (Verfolgen) – Zuordnung über Scans + Kalman-Filter (Block 4) | glättet, schätzt Geschwindigkeit | Zuordnung bei dicht stehenden Objekten |
| 7 | **Belegungsgitter, Scan-Matching** – zwei Scans aufeinanderlegen, z. B. ICP (*iterative closest point*) (VL 09, Block 5) | Karte, Eigenbewegung | Startlage, Rechenzeit |

    --{{0}}--
Für die Entscheidung gibt es einfachere und genauere Wege. Der nächste Punkt in einem Winkelbereich ist schnell, aber ein einzelner Ausreißer löst einen Fehlalarm aus. Ein Fahrschlauch prüft nur den Streifen, durch den der Roboter wirklich fahren wird. Eine Einteilung nach Größe und Form trennt Wände, Kisten und Figuren, wie die Einteilung der Komponenten in VL 05. Stufe sieben verbindet mehrere Scans: Tracking folgt einem Objekt über die Zeit. Scan-Matching legt zwei Scans so aufeinander, dass sie passen; das bekannteste Verfahren heißt ICP, iterative closest point. Zusammen mit Belegungsgittern führt das zu Karten. Das kommt in VL 09 und in den Blöcken vier und fünf.

<details>
<summary>🧩 <b>Zwischenfrage</b> zum Selbststudium (zum Aufklappen)</summary>

Ein Segment in 3 m hat Randpunkte, die 30 cm auseinanderliegen. Welche wahre Breite ist möglich ($\Delta\varphi = 0{,}72°$)?

[( )] genau 30 cm
[(X)] zwischen 30 und etwa 37,5 cm
[( )] zwischen 22,5 und 30 cm
***
$r\,\Delta\varphi = 3{,}8$ cm. Die wahren Kanten liegen bis zu einen Strahlabstand außerhalb der Randpunkte, also bis $30 + 2 \cdot 3{,}8 \approx 37{,}5$ cm.
***

</details>

## Die eigene Kette testen

```mermaid @mermaid
flowchart LR
  M["1 Scan lesen"] --> K["2 Koordinaten"]
  K --> F["3 Filtern"]
  F --> S["4 Zerlegen<br/>(Segmente)"]
  S --> G["5 Merkmale<br/>und Modell"]
  G --> O["6 Objekt und<br/>Entscheidung"]
  O -.-> Z["7 über die Zeit"]
  P["Prüfen:<br/>Kontrollbild, Testfälle"] -.-> F
  P -.-> S
  P -.-> G
  P -.-> O
  style P fill:#ffa600,stroke:#b37400,color:#000
```

**Fünf Schritte wie in VL 05 – was beim LiDAR anders ist**

<!-- data-type="none" -->
| Schritt | beim LiDAR |
| :------ | :--------- |
| 1 Testdaten | Testscans aus der Aufnahme (`scan.npz`), mehrere je Fall; dazu ein leerer Gang – sonst keine Fehlalarme |
| 2 Referenz | Zollstock statt Klickpunkte: Hindernis ja/nein, Abstand, Breite |
| 3 Stufe für Stufe | Segmente farbig im Plot in `base_footprint`; oft genügt ein Knoten von `/scan` bis zum Hindernis |
| 4 Parameter | `fenster`, `x_max_m`, `lam_grad`, `eps_m` – Einheit im Namen |
| 5 Bewerten | vier Ausgänge statt $\Delta\theta$, $\Delta d$: erkannt, übersehen, Fehlalarm, frei |

+ Fälle: die Fehlerbilder (Glas, Spiegel, schwarz, schräg, unter der Scanebene), zwei Boxen dicht, Box vor Wand, Figur in 1/2/4 m, Drehen
+ Bezugspunkt: Der Scanner sitzt 3,2 cm hinter der Robotermitte → vom Zollstockmaß abziehen (`tf2_echo base_footprint laser`)

    {{1}}
************************************************************

**Prüfraster je Stufe: die fünf Treiberfragen aus VL 04**

1. Rechenzeit: ganze Kette < 100 ms je Scan (10 Hz)
2. Stempel: Segmente und Objekte tragen `msg.header.stamp`
3. Einheit, Frame: Index, `laser` oder `base_footprint`?
4. gemessen oder geschätzt – Segmente geschätzt, aufgefüllte Fächer zählen nicht
5. Unsicherheit – z. B. liegt die wahre Segmentgrenze bis zu $r\,\Delta\varphi$ weiter außen

************************************************************

    --{{0}}--
Wie Sie Ihre Kette testen, kennen Sie aus VL 05: Testdaten nach Fällen, eine Referenz, Stufe für Stufe, Parameter statt Konstanten und ein Skript, das alles bewertet. Beim LiDAR ändert sich wenig, aber an den entscheidenden Stellen. Nehmen Sie je Fall mehrere Scans, denn jeder Umlauf rauscht anders, und nehmen Sie einen leeren Gang auf, sonst sehen Sie nie einen Fehlalarm. Die Referenz ist einfacher als bei der Kamera: Sie messen mit dem Zollstock nach, ob und wo das Hindernis steht und wie breit es ist. Achten Sie auf den Bezugspunkt: Der Scanner sitzt 3,2 Zentimeter hinter der Mitte, ein Hindernis ist von der Mitte aus also 3,2 Zentimeter näher. Das Kontrollbild ist ein Plot der farbigen Segmente im Roboter. Ein Scan ist klein und die Kette schnell, oft genügt deshalb ein einziger Knoten. Schreiben Sie bei den Parametern die Einheit in den Namen; Lambda in Grad und Epsilon in Metern sind schnell verwechselt. Und bewertet wird nicht ein Winkel und ein Abstand, sondern einer von vier Ausgängen.

    --{{1}}--
Die fünf Fragen aus VL 04 sind auch hier Ihr Prüfraster, gestellt an jede Stufe, die Sie selbst schreiben. Rechnet sie schnell genug? Bei zehn Scans pro Sekunde hat die ganze Kette hundert Millisekunden. Reicht sie den Zeitstempel des Scans weiter? Liefert sie Indizes, Punkte im Sensor oder Punkte im Roboter? Ist ihr Ergebnis gemessen oder geschätzt? Ein Segment ist immer eine Schätzung, und aufgefüllte Fächer sind keine Messung. Und wie unsicher ist es? Eine Segmentgrenze kennen Sie nur auf einen Strahlabstand genau, und zwar einseitig: Die wahre Kante liegt bis zu einen Strahlabstand weiter außen.

### Beispiel: nur Stufe 4 tauschen

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: flex-start;">

<div style="flex: 1; min-width: 280px;">

![Kontrollbild einer erzeugten Szene mit festem Sprungabstand 0,10 m: die zwei nahen Boxen sind getrennt, die schräge Wand zerfällt in graue Einzelpunkte, die beiden fernen Boxen sind getrennt, Box und Wand dahinter getrennt](images/kontrolle_fest.png "Fester Sprungabstand 0,10 m (erzeugte Szene).")

</div>

<div style="flex: 1; min-width: 280px;">

![Kontrollbild derselben Szene mit ABD und lambda 10 Grad: die zwei nahen Boxen sind getrennt, die schräge Wand ist bis auf ihren letzten Punkt ein Segment, die beiden fernen Boxen sind zu einem Segment verschmolzen, Box und Wand dahinter getrennt](images/kontrolle_abd.png "ABD mit λ = 10° (erzeugte Szene).")

</div>

</section>

+ Stufen 1–3 gleich, nur Stufe 4 verschieden
+ gezählt wird, was Stufe 4 entscheidet: Paare richtig getrennt oder verbunden
+ fest 0,10 m: zerhackt die schräge Wand
+ ABD: verschmilzt die fernen Boxen
+ ferne Boxen in ≈ 4,5 m: größter Nachbarabstand 26 cm < $D_\text{max}$ ≈ 36 cm → verbunden (Lücke selbst nur 15 cm)

**Frage an Sie:** Sie haben zwei Varianten. Welcher Testfall könnte Ihre Lieblingsvariante widerlegen?

    --{{0}}--
Ein Beispiel für einen stufenweisen Vergleich, an einer erzeugten Szene: dieselben Punkte, dieselben Stufen eins bis drei, nur Stufe vier verschieden. Gezählt wird nur, was diese Stufe entscheidet: Sind die Paare richtig getrennt oder verbunden? Der feste Sprungabstand trennt die nahen Boxen, zerhackt aber die schräge Wand in Einzelpunkte. Der adaptive Sprungabstand hält die Wand zusammen, verschmilzt dafür die beiden fernen Boxen. Der größte Sprung zwischen ihnen ist mit etwa 26 Zentimetern kleiner als die Schwelle von 36 Zentimetern in viereinhalb Metern. Achtung: Verglichen wird der Abstand benachbarter Punkte, nicht die Breite der Lücke. Hier ist der Sprung sogar größer als die Lücke von fünfzehn Zentimetern, weil ein Strahl die Seitenwand der zweiten Box trifft. Keine Variante gewinnt überall, und genau das machen die Testfälle sichtbar. Diese Szene ist erzeugt; an echten Daten wiederholen Sie den Vergleich mit der Aufnahme lidar_fehlerbilder. Und jetzt eine Frage an Sie: Sie haben eine Lieblingsvariante. Welcher Testfall könnte sie widerlegen? Suchen Sie genau diesen Fall, bevor Sie sich entscheiden.

### Automatisch bewerten

```python
import csv, time
import numpy as np
from hindernis import kette           # Ihre Stufen 2–6 als eine Funktion: (r, phi) → (Abstand, Breite) oder None

with open("testscans/referenz.csv") as f:              # z. B. box_1m_01.npz,ja,1.02,0.30 (m, ab Robotermitte)
    referenz = list(csv.DictReader(f))

for z in referenz:
    daten = np.load("testscans/" + z["scan"])
    t0 = time.perf_counter()
    ergebnis = kette(daten["r"], daten["phi"])
    ms = (time.perf_counter() - t0) * 1000
    soll = z["hindernis"] == "ja"
    if ergebnis is None:
        print(f"{z['scan']:16s} {'übersehen' if soll else 'frei, richtig'}  {ms:5.1f} ms")
    elif not soll:
        print(f"{z['scan']:16s} Fehlalarm  {ms:5.1f} ms")
    else:
        da = (ergebnis[0] - float(z["abstand"])) * 100
        db = (ergebnis[1] - float(z["breite"])) * 100
        print(f"{z['scan']:16s} Δa = {da:+5.1f} cm  Δb = {db:+5.1f} cm  {ms:5.1f} ms")
```

+ Kennzahl: erkannt in $n$ von $N$, Fehlalarme in leeren Scans, Abstandsfehler $\Delta a$, Rechenzeit < 100 ms
+ Breite meist zu klein, bis zu $2\,r\,\Delta\varphi$: je Seite liegt die wahre Grenze bis zu einem Strahlabstand weiter außen
+ Glas, Spiegel, unter der Scanebene: „übersehen“ ist hier das erwartete Versagen des Sensors – notieren, nicht wegparametrieren
+ nach jeder Änderung alle Scans – so fällt auf, wenn eine Verbesserung einen anderen Fall verschlechtert

    --{{0}}--
Der letzte Schritt macht den Vergleich ehrlich. Ein Skript lädt jeden Testscan, ruft Ihre Kette auf und vergleicht mit dem Zollstock; die Referenz steht je Scan in einer Zeile einer CSV-Datei. Vier Ausgänge sind möglich: richtig erkannt mit einem Abstandsfehler, übersehen, Fehlalarm oder richtig frei. Dazu kommt die Rechenzeit. Rechnen Sie bei der Breite mit einem zu kleinen Wert, denn die äußersten Strahlen treffen das Objekt meist nicht genau an seiner Kante, und das auf beiden Seiten: bis zu zwei Strahlabstände fehlen. Und bei Glas, Spiegel und Hindernissen unter der Scanebene ist „übersehen“ das erwartete Ergebnis. Der Sensor sieht sie nicht, und keine Schwelle der Welt ändert das. Notieren Sie diese Fälle als Grenze Ihres Systems, statt Parameter so lange zu drehen, bis ein einzelner Testscan zufällig passt. Lassen Sie das Skript nach jeder Änderung laufen.

## Zusammenfassung und Ausblick

**Zurück zur Leitfrage:** Was liegt vor dem Roboter, wie weit – und wann trauen Sie dem Wert nicht?

<section style="display: flex; flex-wrap: wrap; gap: 20px; align-items: center;">

<div style="flex: 3; min-width: 300px;">

![Derselbe Laborscan wie zu Beginn im Frame laser: Wände des Raums, graue Richtungen ohne gültigen Wert, markiert sind die Lücke direkt vor dem Sensor, die schräg getroffene Wand, das Objekt in 0,8 Metern und die Punkte in 0,2 Metern](images/leitfrage_scan.png "Das Einstiegsbild: Laborscan vom 25.9.2026 (Scan 250 von 302) im Frame laser.")

</div>

<div style="flex: 2; min-width: 280px;">

<!-- data-type="none" -->
| Markierung | was wir jetzt wissen |
| :--------- | :------------------- |
| Lücke vorn | `inf`: kein gültiges Echo – nicht „frei“ |
| Punkte in ≈ 0,2 m | gültig, über `range_min` = 0,15 m; Ursache: mit den Betreuern klären |
| schräge Wand | Fehlerbild „schräge Fläche“: Abstand ≈ $r\,\Delta\varphi/\sin\lambda$, Echo schwach |
| Objekt in ≈ 0,8 m | ein Segment, Randpunkte ≈ 30 cm auseinander |
| seine Breite | zur Wand hin ≤ 1 cm mehr; an der `inf`-Seite offen |

</div>

</section>

    --{{0}}--
Zurück zum Bild vom Anfang. Die Lücke direkt vor dem Sensor besteht aus Einträgen mit inf, also ohne gültiges Echo. Das heißt nicht frei; warum dort kein Echo kam, verrät dieser eine Scan nicht. Daneben liegen Punkte in rund zwanzig Zentimetern. Das sind gültige Werte, denn range_min liegt bei fünfzehn Zentimetern. Was dort so nah am Sensor steht, ist noch offen; das klären wir mit den Betreuern, bevor Sie diese Punkte als Hindernis werten oder verwerfen. Die schräge Wand wird dünner, weil sie immer flacher zum Strahl steht: Der Nachbarabstand wächst mit eins durch Sinus lambda, und das Echo wird schwächer. Und das Objekt in etwa achtzig Zentimetern ist ein Segment, dessen Randpunkte rund dreißig Zentimeter auseinanderliegen. Zur Wand hin kann die wahre Kante höchstens einen Strahlabstand weiter außen liegen, hier einen Zentimeter. Auf der anderen Seite grenzen ungültige Werte an; dort ist die Breite nach oben offen.

### Pipeline auf einen Blick

<!-- data-type="none" -->
| Stufe | heute im Detail | Alternativen |
| :---- | :-------------- | :----------- |
| Sensor (vor Stufe 1) | Laufzeit, Fehlerbilder | Triangulation, Phase, 3D-LiDAR, Stereo |
| 1 Scan lesen | `LaserScan`, fünf Fragen an den Treiber | – |
| 2 Koordinaten | polar → kartesisch, tf2 nach `base_footprint`, Verzerrung und Latenz | Kompensation je Strahl, Polarraum |
| 3 Filtern | gültiger Bereich, Ausschnitt, Median über den Winkel, Ausdünnen | Median über die Zeit, Schatten-, Ausreißerfilter, `laser_filters` |
| 4 Zerlegen | fester und adaptiver Sprungabstand | $C_0 + C_1 r$, Clustering, DBSCAN, Gitter |
| 5 Merkmale und Modell | Split-and-Merge, orthogonale Ausgleichsgerade, Konsens-$N$ | RANSAC, Hough, Kreis, Box |
| 6 Objekt | Abstand und Breite mit Unsicherheit | Sektor, Fahrschlauch, Klasse |
| Prüfen | Fehlerbilder, Kontrollbild, Testfälle, Kennzahl, fünf Fragen | – |

    --{{0}}--
Was vor dem Roboter liegt und wie weit, beantwortet eine Kette. Für jede Stufe kennen Sie jetzt ein Verfahren im Detail und weitere mit ihren Stärken und Schwächen. Die Tabelle fasst das zusammen; sie ist zugleich Ihr Katalog, wenn Sie in der Aufgabe der Woche eine Variante wählen.

### Das Wichtigste und Ausblick

```mermaid @mermaid
flowchart LR
  A["Messwert r_i<br/>Index → Winkel"] --> B["Punkt in<br/>base_footprint"]
  B --> C["Segment<br/>Sprungabstand"]
  C --> D["Linie, Abstand, Breite<br/>Kante bis r Δφ außen, ± 30 mm"]
  D --> E["Grenzen: Fehlerbilder,<br/>Scanebene 0,182 m"]
  style E fill:#ffa600,stroke:#b37400,color:#000
```

+ eine mögliche Kette – Verfahren je Stufe wählen Sie
+ Winkel aus `angle_min` + $i \cdot$ `angle_increment`; Strahlabstand mit 0,72°
+ ein fehlender Wert heißt nicht „frei“, ein vorhandener Punkt nicht „da“; unter der Scanebene fehlt alles
+ jeder Filter hat eine Fensterbreite – sie muss zur kleinsten Objektgröße passen
+ ABD ersetzt eine Schwelle in Metern durch einen begründeten Winkel $\lambda$
+ Breite aus Randpunkten ist um bis zu $2\,r\,\Delta\varphi$ zu klein
+ die eigene Kette testen wie in VL 05 – Referenz mit dem Zollstock, vier Ausgänge, erwartetes Versagen notieren

    --{{0}}--
Aus dem Messwert und seinem Index wird ein Winkel, daraus ein Punkt im Roboter, aus Nachbarpunkten ein Segment, aus dem Segment eine Linie mit Abstand und Breite. Jede dieser Zahlen hat eine Unsicherheit: bis zu drei Zentimeter im Abstand und an jeder Kante bis zu einen Strahlabstand nach außen. Und wann trauen Sie dem Wert nicht? Bei Glas, Spiegeln, dunklen und schrägen Flächen, an Kanten, bei schmalen Objekten in der Ferne, beim Drehen und bei allem, was unter der Scanebene liegt. Welche Kette Sie bauen, entscheidet Ihr Team, und welche besser ist, entscheiden Testfälle.

    {{1}}
************************************************************

**Ausblick**

+ **Übung:** Sensordaten prüfen – Ihre Ergebnisse der Aufgabe der Woche
+ **VL 08:** Objekte im Kamerabild – was ist es, und wo steht es?
+ **VL 09:** Objekte im LiDAR-Scan – RANSAC und Clustering im Detail, Tracking, ICP
+ **Übung und Praktikum:** Objekte im LiDAR, Hinderniserkennung – mit Ihrer eigenen Pipeline

************************************************************

    --{{1}}--
Wie geht es weiter? In der Übung nach Weihnachten prüfen Sie Sensordaten; bringen Sie Ihre Ergebnisse der Aufgabe der Woche mit. VL 08 behandelt Objekte im Kamerabild: Was ist es, und wo steht es? VL 09 vertieft RANSAC und Clustering und führt über mehrere Scans zu Tracking und Scan-Matching. In Übung und Praktikum bauen Sie daraus Ihre eigene Hinderniserkennung.

## Aufgabe der Woche

**Brücke über Weihnachten bis zur nächsten Übung – eine Stufe in zwei Varianten:**

1. Holen Sie einige Scans aus Ihrer eigenen Aufnahme aus dem Praktikum, rechnen Sie sie in `base_footprint` um und zeichnen Sie ein Kontrollbild.
   - Aufnahme ohne `/scan`: nehmen Sie `lidar_fehlerbilder`
   - mit `tf2_echo base_scan laser` prüfen, ob `laser` gedreht ist
2. Wählen Sie eine der Stufen 3 bis 5 und entwerfen Sie zwei Varianten; die übrigen Stufen bleiben gleich.
   - mindestens eine Variante mit einem Verfahren aus „Weitere Verfahren“
3. Wählen Sie alle Parameter selbst (Fensterbreite, Sprungabstand bzw. $\lambda$, Schwelle $\varepsilon$) und begründen Sie sie aus Strahlabstand, Rauschen und Ihren Daten.
4. Legen Sie mindestens einen eigenen Testfall fest, den die Vorlesung nicht zeigt, und eine Kennzahl; tragen Sie die Ergebnisse in eine Tabelle ein.
5. Notieren Sie, welche Felder der Nachricht nicht zum Datenblatt passen, und beantworten Sie die fünf Fragen aus VL 04 für jede Ihrer Stufen.
6. Bearbeiten Sie die drei Selbstkontrollen im Anschluss an diese Aufgabe.

<details>
<summary>Hilfe: einen Scan aus der Aufnahme holen</summary>

```python
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

ordner, nummer = sys.argv[1], int(sys.argv[2])          # Bag-Ordner, der wievielte Scan
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=ordner), rosbag2_py.ConverterOptions('', ''))
reader.set_filter(rosbag2_py.StorageFilter(topics=['/scan']))
n = 0
while reader.has_next():
    topic, daten, zeit = reader.read_next()
    n += 1
    if n == nummer:
        msg = deserialize_message(daten, LaserScan)
        r = np.array(msg.ranges)
        phi = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        np.savez('scan.npz', r=r, phi=phi, stamp=msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec)
        break
```

Aufruf nach `source /opt/ros/jazzy/setup.bash`: `python3 scan_aus_bag.py <bag-ordner> 100`

Unter WSL2 öffnet `plt.show()` oft kein Fenster: Kontrollbild mit `plt.savefig('kontrolle.png')` speichern.

</details>

    --{{0}}--
Zwischen heute und der nächsten Übung liegen drei Wochen und Weihnachten. Holen Sie einige Scans aus Ihrer eigenen Aufnahme, rechnen Sie sie in den Roboter um und zeichnen Sie ein Kontrollbild. Dann wählen Sie eine Stufe und bauen zwei Varianten, mindestens eine mit einem Verfahren, das wir nur benannt haben. Alle Parameter wählen und begründen Sie selbst. Denken Sie sich einen Testfall aus, den die Vorlesung nicht gezeigt hat, und bringen Sie Ihre Tabelle zur nächsten Übung mit. Zum Schluss prüfen Sie sich mit der Selbstkontrolle. Zum Laden eines Scans gibt es eine kleine Hilfe zum Aufklappen; sie lädt nur die Daten und nimmt Ihnen keine Stufe ab.

**Zum Weiterlesen**

+ [SLAMTEC: RPLIDAR C1, Kennwerte](https://www.slamtec.com/en/C1/Spec)
+ [Slamtec: `sllidar_ros2`](https://github.com/Slamtec/sllidar_ros2) – Treiber des C1, `angle_compensate` in `src/sllidar_node.cpp`
+ [ROS 2: `sensor_msgs/msg/LaserScan`](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/LaserScan.msg)
+ [ros-perception: `laser_filters`](https://github.com/ros-perception/laser_filters)
+ [REP 105: Coordinate Frames for Mobile Platforms](https://www.ros.org/reps/rep-0105.html)
+ G. A. Borges, M.-J. Aldon: Line Extraction in 2D Range Images for Mobile Robotics. *J. Intelligent and Robotic Systems* 40 (2004), 267–297
+ V. Nguyen, A. Martinelli, N. Tomatis, R. Siegwart: A Comparison of Line Extraction Algorithms using 2D Laser Rangefinder for Indoor Mobile Robotics. IROS 2005
+ M. A. Fischler, R. C. Bolles: Random Sample Consensus. *Communications of the ACM* 24 (1981), 381–395
+ R. Siegwart, I. R. Nourbakhsh, D. Scaramuzza: *Introduction to Autonomous Mobile Robots*, 2. Aufl., MIT Press 2011, Kap. 4

### Selbstkontrolle: Vom Messwert zum Punkt

Ein Echo kommt 20 ns nach dem Aussenden des Pulses zurück. Wie weit ist das Ziel entfernt?

[( )] etwa 6 m
[(X)] etwa 3 m
[( )] etwa 0,3 m
***
$r = \tfrac12\,c\,t = \tfrac12 \cdot 3 \cdot 10^8\,\text{m/s} \cdot 20 \cdot 10^{-9}\,\text{s} = 3$ m. 6 m wäre der ganze Hin- und Rückweg.
***

Eintrag $i = 200$ eines Scans hat $r = 1{,}50$ m (`angle_min` = −3,1241 rad, `angle_increment` = 0,0087145 rad, `laser` ungedreht). Wo liegt der Punkt etwa in `base_footprint`?

[( )] $(0{,}25;\ 1{,}47;\ 0{,}182)$ – links
[(X)] $(0{,}25;\ -1{,}47;\ 0{,}182)$ – rechts, leicht vorn
[( )] $(1{,}47;\ -0{,}28;\ 0{,}182)$ – vorn, leicht rechts
***
$\varphi = -3{,}1241 + 200 \cdot 0{,}0087145 = -1{,}381$ rad $= -79{,}1°$; $x = 1{,}5\cos\varphi - 0{,}032 = 0{,}25$ m, $y = 1{,}5\sin\varphi = -1{,}47$ m.
***

Ihre Hinderniserkennung meldet vor einer Glastür „frei bis 4 m“. Was ist die beste Erklärung?

[( )] Der Sensor ist defekt.
[(X)] Der Strahl geht durch das Glas; der Scan zeigt die Wand dahinter oder `inf`.
[( )] Der Median hat die Tür gelöscht.
***
Glas ist für den LiDAR meist unsichtbar. Ein fehlender oder ferner Wert heißt nicht „frei“ – Testfall Glas gehört in jede Variante.
***

Der Roboter dreht sich auf der Stelle; im Kontrollbild schließt der Umriss des Raums nicht. Was stimmt?

[( )] Die Transformation nach `base_footprint` ist falsch.
[(X)] Während eines Umlaufs dreht sich der Roboter um bis zu 16°; ohne Zeitpunkt je Strahl lässt sich das nicht korrigieren.
[( )] Der Treiber hat Fächer doppelt gefüllt.
***
$2{,}84\,\text{rad/s} \cdot 0{,}1\,\text{s} = 0{,}284$ rad ≈ 16°. Die Naht liegt dort, wo der Umlauf beginnt und endet.
***

Welche Antwort auf Frage 4 der fünf Treiberfragen – gemessen oder geschätzt? – gilt für den Laborscan?

[( )] Alle 720 Einträge sind eigene Messungen.
[(X)] Rund 500 Messungen sind auf 720 Fächer verteilt; 214 von 719 Nachbarpaaren sind exakt gleich.
[( )] Die Einträge sind aus dem letzten Scan interpoliert.
***
Doppelt gefüllte Fächer sehen wie Messungen aus, sind aber Kopien. Physikalisch gilt $\Delta\varphi \approx 0{,}72°$.
***

    --{{0}}--
Fünf Fragen zur Selbstkontrolle der ersten Hälfte: eine Laufzeit, ein Punkt vom Index bis in den Roboter, ein Fehlerbild an einer Glastür, ein Scan beim Drehen und die überraschende Antwort des Treibers auf die Frage, was gemessen und was geschätzt ist.

### Selbstkontrolle: Segmente und Linien

Wie groß ist der adaptive Sprungabstand in 4 m bei $\lambda = 10°$ ($\Delta\varphi = 0{,}72°$, $\sigma_r = 2$ mm)?

[( )] etwa 50 mm
[( )] etwa 250 mm
[(X)] etwa 318 mm
***
$4 \cdot \sin 0{,}72° / \sin 9{,}28° = 0{,}312$ m, plus 6 mm. Die Schwelle wächst um 78 mm je Meter, dazu fest 6 mm für das Rauschen (in 1 m also 84 mm).
***

Zwei Boxen in 2 m, dicht nebeneinander: Das Nachbarpaar über die Lücke liegt 0,14 m auseinander. Was macht ABD mit $\lambda = 10°$ ($D_\text{max}$ = 162 mm)?

[( )] trennt – richtig
[(X)] verbindet – falsch, die Boxen verschmelzen
[( )] verbindet – richtig, weil ABD sich dem Abstand anpasst
***
140 mm < 162 mm, also ein Segment. Für zwei Boxen ist das falsch. Mit $\lambda = 15°$ (108 mm) würde getrennt – dafür zerfallen schräge Wände eher.
***

Eine Wand steht genau vor dem Roboter. `np.polyfit(x, y, 1)` liefert eine steile, unsinnige Gerade. Warum?

[( )] Das Rauschen von 2 mm ist für `polyfit` zu groß.
[(X)] $x$ ist für alle Punkte fast gleich; eine Funktion $y = f(x)$ gibt es nicht. Die orthogonale Ausgleichsgerade (Hauptachse) hilft.
[( )] Die Wand hat zu wenige Punkte.
***
`polyfit` misst Fehler nur in $y$. Die orthogonale Ausgleichsgerade misst senkrecht zur Geraden und hat keine Vorzugsrichtung.
***

Nur 20 % der Punkte eines Segments liegen auf der gesuchten Linie. Wie viele Ziehungen braucht der Konsens für $p = 0{,}99$?

[( )] 17
[( )] 49
[(X)] 113
***
$N = \ln 0{,}01 / \ln(1 - 0{,}04) = 112{,}8$, aufgerundet 113. Wer vorher zerlegt, erhöht $w$ und spart Ziehungen.
***

Ein Segment in 2 m hat Randpunkte im Abstand 10 cm. Welche Angabe der Breite ist ehrlich ($\Delta\varphi = 0{,}72°$)?

[( )] 10 cm ± 3 mm
[(X)] 10 bis 15 cm
[( )] 7,5 bis 10 cm
***
Jede wahre Kante liegt bis zu $r\,\Delta\varphi = 2{,}5$ cm außerhalb ihres Randpunkts – die Breite ist also mindestens 10, höchstens etwa 15 cm.
***

    --{{0}}--
Fünf Fragen zu Zerlegen und Linien: eine Schwelle des adaptiven Sprungabstands, eine Entscheidung an einem Nachbarpaar, die Gerade vor einer Wand, die Zahl der Ziehungen für den Konsens und eine ehrliche Breitenangabe.

### Selbstkontrolle: Verfahren wählen und vergleichen

Im Kontrollbild stehen zwischen einer Boxkante und der Wand dahinter Einzelpunkte entlang eines Strahls; Stufe 4 macht daraus Splitter. Was hilft?

[( )] ein Median über die Zeit in Stufe 3
[(X)] ein Schattenfilter in Stufe 3, vor dem Zerlegen
[( )] ein größerer fester Sprungabstand in Stufe 4
***
Das sind Kanten-Mischpunkte. Der Schattenfilter verwirft Punkte, deren Verbindung zum Nachbarn fast entlang des Strahls läuft. Schwäche: Er löscht auch Punkte sehr schräger Flächen.
***

Welche Stufe der Kamera-Pipeline entspricht dem Zerlegen am Sprungabstand?

[( )] K4 Segmentieren
[(X)] K6 Zerlegen und auswählen (Zusammenhangskomponenten)
[( )] K7 Linienmodell
***
Beide beantworten „Was gehört zusammen?“. Der Sprungabstand vergleicht Nachbarn im Index, die Komponenten Nachbarn im Bild.
***

Sie vergleichen zwei Varianten für Stufe 4 und ändern dabei auch den Filter in Stufe 3. Was ist das Problem?

[(X)] Sie wissen nicht mehr, welche Änderung das Ergebnis verursacht hat.
[( )] Stufe 3 darf grundsätzlich nicht verändert werden.
[( )] Die Rechenzeit lässt sich nicht mehr messen.
***
Stufenweise vergleichen heißt: nur eine Stufe variieren, die übrigen gleich lassen. Sonst vermischen sich die Wirkungen.
***

    --{{0}}--
Drei Fragen zur Wahl und zum Vergleich von Verfahren: ein Fehlerbild und das passende Verfahren aus einer Tabelle „Weitere Verfahren“, die Parallele zur Kamera-Pipeline und die Regel für einen fairen Vergleich.

<!-- kurslandkarte:ausblick-start -->

--------------------------------------------------------------------------------

**🗺️ Nächster Halt:** VL 08 · Objekte im Kamerabild (Do 21.1. · 16:15–17:45) – Sie erkennen Schilder, Ampeln und Fußgängerfiguren im Kamerabild. [Auf der Kurslandkarte ansehen](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=07)

**Außerdem bis dahin:** [Ü 3 · Sensordaten prüfen & visualisieren](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=ue3) (Mi 6.1. · 11:30–13:00) · [Ü 4 · Kameradaten](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=ue4) (Do 7.1. · 16:15–17:45) · [P 2 · Bildkorrektur](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=p2) (Mi 13.1. · 11:30–13:00) · [P 3 · Spurerkennung](https://tubaf-ifi-liascript.github.io/VL_SoftwareprojektRobotik/kurslandkarte/#termin=p3) (Mi 20.1. · 11:30–13:00)

<!-- kurslandkarte:ausblick-ende -->
