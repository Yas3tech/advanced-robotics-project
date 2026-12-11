# Advanced Robotics Project — Unitree G1

Projectwerk Advanced Robotics (Erasmushogeschool Brussel, 2026), door **Yassine Eddouks** en **Bilal Bouchta**.

Python-scripts voor de humanoïde robot **Unitree G1** (basisversie, besturing via WebRTC). Elk script draait op twee plaatsen:

- in de **Terminal van de simulator** op <https://robotics.dinno.be/indexG1.php> (Python in de browser, module `robot`);
- op een **laptop** die rechtstreeks met de echte G1 praat, zonder simulator.

Het project bevat drie delen:

1. **Tekens herkennen** (`g1_tekens.py`): de G1 ziet een handteken via een camera en antwoordt met een gebaar.
2. **Choreografie "De vier bakens"** (`technopolis_show.py`): een solovoorstelling van ongeveer 2 min 20 voor Technopolis.
3. **Navigatie met ArUco-markers** (`aruco_return.py` en co.): de robot vindt met zijn hoofdcamera de marker achter zijn stoel terug en gaat weer zitten.

---

## Inhoud

```
.
├── g1_tekens.py                     handtekens herkennen (MediaPipe) -> gebaar
└── g1_choregraphie/
    ├── technopolis_show.py          choreografie "De vier bakens"
    ├── new_gestures.py              zes zelfgemaakte gebaren (teach actions)
    ├── aruco_return.py              uitlopen, terug naar de stoel via de ArUco-marker, gaan zitten
    ├── measure_chair_spot.py        meet de stoelplek t.o.v. de marker -> chair_spot.json
    ├── test_walk_turn.py            eerste test: rechtdoor, 180° draaien, marker zoeken
    ├── turn_walk_emote.py           naar een marker lopen, ervoor stoppen, gebaar spelen
    ├── pc_robot.py                  vervangt de module `robot` op een pc (echte G1, zonder simulator)
    ├── go2_relay.py                 lokale relay: simulatorpagina <-> echte robot (WebRTC)
    └── testplan_G1.md               volledig testplan (simulator en echte robot)
```

---

## Vereisten

| Waar | Wat je nodig hebt |
|------|-------------------|
| Simulator | Een browser op <https://robotics.dinno.be/indexG1.php>. Niets te installeren. **Houd het tabblad zichtbaar**: een verborgen tabblad pauzeert de simulator. |
| Echte G1 via de simulatorpagina | Python 3.8+ voor `go2_relay.py` (geen extra pakketten) en de kaart **Real G1** op de pagina. |
| Echte G1 rechtstreeks vanaf de pc | Python 3.9 – 3.12 en `pip install unitree_webrtc_connect mediapipe opencv-python` |

Algemene regels voor de echte robot:

- Sluit de **Unitree Explore-app**: er kan maar één WebRTC-client tegelijk verbonden zijn.
- Zet de robot eerst **recht** (lock stand 4 of loopmodus 200), tenzij het script hem zelf van de stoel laat opstaan.
- Firmware **1.5.1 of nieuwer** vraagt ook de AES-sleutel van de robot (32 hexadecimale tekens), zie `fetch_aes_key.py` in de README van `unitree_webrtc_connect`.
- Eén persoon houdt altijd de **afstandsbediening** vast (noodstop). Vrije zone: ongeveer 2 m vooraan en 1 m aan elke kant.

---

## 1. Tekens herkennen — `g1_tekens.py`

De G1 herkent handtekens met **MediaPipe** (handen en lichaamshouding) en doet een gebaar terug:

| Teken | Gebaar van de G1 |
|-------|------------------|
| Hand omhoog | Hallo zwaaien (High wave, 26) |
| Beide handen omhoog | Hands up (15) |
| Duim omhoog | Klappen (Clap, 17) |
| Peace / V-teken | Handshake (27) |
| Duim omlaag | Nee (Reject, 22) |
| "I love you"-hand | High five (18) |

Een teken telt pas als het in minstens 5 van de laatste 8 beelden gezien wordt; zo reageert de robot niet op een toevallige beweging.

**In de simulator**

```
python3 g1_tekens.py
```

- `REAL_ROBOT = False`: de gesimuleerde G1 reageert op tekens voor je **laptopcamera**.
- `REAL_ROBOT = True`: de echte G1 via de kaart **Real G1** (vink *Show the robot's camera* aan); de tekens komen dan uit de camera van de robot.
- Stoppen: de knop **Stop** in het cameravenster, of Stop / Esc op de pagina.

**Op de laptop, rechtstreeks met de echte G1**

```
python g1_tekens.py --webcam                          eerst testen met de laptopcamera, zonder robot
python g1_tekens.py --ip 192.168.123.161              echte G1 op hetzelfde netwerk
python g1_tekens.py --ip <IP> --key <AES-sleutel>     firmware 1.5.1 of nieuwer
python g1_tekens.py --ap                              via de eigen wifi-hotspot van de robot
```

Druk op `q` in het videovenster om te stoppen. Het script stuurt alleen armgebaren, nooit een andere modus.

**Op de laptop, via de website-API** (<https://robotics.dinno.be/api.html>)

Open de G1-simulator vanaf de API-pagina (*Open simulator*), noteer de sessiecode en houd het simulatorvenster zichtbaar. Dan:

```
python -m venv .venv
.venv\Scripts\python -m pip install mediapipe opencv-python numpy
.venv\Scripts\python g1_tekens.py --session <SESSIECODE>
```

De tekens komen uit de laptopcamera (`--cam 1` voor een andere camera, `--robot-camera` voor het camerabeeld van de sessie). De gebaren gaan via de API naar de simulator, en ook naar de echte G1 als de simulatorpagina met hem verbonden is (kaart *Real G1*). Een eigen `.venv` vermijdt conflicten met andere pakketten (bv. TensorFlow en protobuf).

---

## 2. Choreografie "De vier bakens" — `technopolis_show.py`

Podium van 4 × 4 m met een ArUco-baken op elke hoek. De G1 staat op van zijn stoel, loopt het podium op, groet elk baken, danst en gaat weer zitten. Elke beweging heeft haar weg terug, zodat de robot zonder sensoren dicht bij zijn startpunt eindigt.

| # | Scène | Wat de robot doet |
|---|-------|-------------------|
| 1 | Wake up | Staat op van de stoel (FSM 4), loopmodus (FSM 200) |
| 2 | Entrance | 1 m naar het midden, grote zwaai (26), dan **welcome** |
| 3 | Left beacons | 45° → face wave (25), 151° → kusje (12), terug naar het publiek |
| 4 | Twist | 4 snelle draaien links-rechts met de **robot**-dans |
| 5 | Right beacons | −60° → hand omhoog (23), −142° → x-ray (24), terug naar het publiek |
| 6 | Side steps | 0,6 m links, 1,2 m rechts, terug naar het midden met de **wave**, dan armen omhoog (15) |
| 7 | Pirouette | 180° heen, 180° terug, dan **muscles** |
| 8 | Disco | **disco**, dan **conductor** |
| 9 | Heart | 0,5 m dichter, hartje (20), hartje rechterhand (21), stapt terug |
| 10 | Finale | Handdruk (27), 1 m achteruit, terug voor de stoel, afscheid (26), gaat zitten |

De **vetgedrukte** gebaren zijn zelfgemaakt (zie hieronder). Bestaat een aangeleerd gebaar niet op de robot, dan slaat het script het over.

**Starten in de simulator**

```
python3 new_gestures.py          eenmalig per browser, daarna de pagina herladen (F5)
python3 technopolis_show.py
```

Elke regel in de Terminal toont `(x, y, heading)`; een geweigerd gebaar toont `!`.

**Instellingen** (bovenaan het script)

| Instelling | Betekenis |
|------------|-----------|
| `REAL_ROBOT` | `True`: echte robot, zonder stoel (al recht gezet met de afstandsbediening) |
| `SPEED` | Schaalt de snelheden, niet de afstanden of hoeken. `0.6` voor de eerste echte test |
| `TURN_GAIN` | Correctie voor de ~7 % die de robot bij elke draai verliest (gemeten in de simulator) |
| `USE_TEACH` | Ook de zelfgemaakte gebaren spelen |
| `LOOP` / `PAUSE_LOOP` | De show herbegint vanzelf na `PAUSE_LOOP` seconden (Technopolis-modus) |

**Op de echte G1**: start `go2_relay.py` op de pc, verbind in de kaart **Real G1**, kies *Messages go to: the simulator and the real robot*, zet `REAL_ROBOT = True` en `SPEED = 0.6`. Esc / Stop op de pagina stuurt StopMove naar de robot. Op de echte robot corrigeert niets de afwijking: meet na één ronde hoeveel hij verschoven is voor je `LOOP = True` zet.

### Zelfgemaakte gebaren — `new_gestures.py`

Zes gebaren als reeksen sleutelposes (per arm 5 hoeken in graden: schouder vooruit, schouder opzij, schouder gedraaid, elleboog, pols): `robot`, `wave`, `muscles`, `disco`, `welcome`, `conductor`. Het script installeert ze in de simulator; een programma speelt ze met

```python
robot.webrtc("rt/api/arm/request", 7108, {"action_name": "robot"})
```

Een basis-G1 krijgt geen aangeleerd gebaar via WebRTC: we leren ze met de hand aan in **Teaching-modus van de Unitree Explore-app**, onder **dezelfde naam**. De beschrijving van elke beweging staat in [`testplan_G1.md`](g1_choregraphie/testplan_G1.md).

---

## 3. Navigatie met ArUco-markers

De robot gebruikt zijn hoofdcamera en OpenCV (`DICT_4X4_50`, `solvePnP`) om de 3D-positie van een marker te berekenen. Marker **ID 0** in de simulator, **ID 20** achter de stoel in het lab.

### `aruco_return.py` — terug naar de stoel

1. Staat op van de stoel (4) en gaat in loopmodus (200).
2. Loopt 1,5 m rechtdoor en draait zich om.
3. Zoekt de marker achter de stoel en stuurt bij elk beeld bij tot hij 0,40 m (`CLEARANCE`) voor de stoelplek staat.
4. Draait zich daar om (nooit tegen de stoel aan), stapt 0,40 m achteruit op de stoelplek en gaat zitten.

Resultaat in de simulator: bekken op 0,00 – 0,02 m van de stoelplek.

| Instelling | Betekenis |
|------------|-----------|
| `REAL_ROBOT` | Echte G1 via de kaart Real G1 (op een pc altijd `True`) |
| `CALIBRATE` | `True`: toont alleen waar de marker is, de robot beweegt niet |
| `START_SEATED` | De robot start op de stoel |
| `MARKER_SIZE` | Zijde van het zwarte vierkant van de marker, in meter (meten op de echte marker) |
| `CAM_HFOV`, `CAM_TILT` | Camera-instellingen: aanpassen tot de gemeten afstand en hoogte kloppen |

### `measure_chair_spot.py` — de stoelplek meten

Elke stoel staat anders. Dit script meet waar de robot moet staan om te gaan zitten (afstand tot de muur, zijdelingse afwijking en hoek, mediaan van 15 metingen) en bewaart dat in `chair_spot.json`, met aparte waarden voor `sim` en `real`. `aruco_return.py` leest dat bestand.

- `START = "chair"`: de robot zit op de stoel, staat op, meet en gaat weer zitten.
- `START = "standing"`: je zet de robot zelf op de plek, met zijn gezicht naar de muur.

Ziet hij de marker niet (te hoog van dichtbij), dan stapt hij per 0,25 m achteruit (max. 1 m) en rekent dat eraf.

### `test_walk_turn.py` — eerste test op de echte robot

Loopt 1,5 m rechtdoor, draait 180° en toont 15 s lang twee keer per seconde of de marker gezien wordt, op welke afstand, en welke andere markers in beeld zijn. Met `ROBOT_READY = True` verandert het script geen enkele modus: je zet de robot zelf recht.

### `turn_walk_emote.py` — naar een marker lopen en een gebaar spelen

Loopt traag vooruit tot de marker in 2 beelden na elkaar gezien wordt (nooit meer dan `MAX_WALK` = 2 m), positioneert zich dan in stappen "bewegen – stoppen – kijken" tot hij 0,5 m (`STANDOFF`) recht voor de marker staat met de marker in het midden van het beeld, en speelt dan een gebaar (`EMOTE`, standaard klappen 17). Op de echte robot: marker `REAL_TARGET_ID = 2`.

Deze drie scripts gebruiken de camera- en markerinstellingen van `aruco_return.py`.

---

## 4. Verbinden met de echte G1

### Via de simulatorpagina — `go2_relay.py`

Een https-pagina mag geen verzoeken sturen naar een robot op je lokale netwerk. Alleen de eerste stap van WebRTC (de *signalling*) heeft daarom deze relay nodig; daarna praten browser en robot rechtstreeks.

```
python go2_relay.py              luistert op http://127.0.0.1:8091
python go2_relay.py --port 8091
```

Laat hem draaien tijdens het verbinden, en vul in de kaart **Real G1** het IP-adres van de robot in → Connect. De relay stuurt alleen door naar lokale adressen en alleen de signalling-poorten van de robot.

### Rechtstreeks vanaf de pc — `pc_robot.py`

Op de pc bestaat de module `robot` niet: `pc_robot.py` neemt zijn plaats in (WebRTC met `unitree_webrtc_connect`, camerabeeld rechtstreeks in OpenCV). Zet `aruco_return.py`, `measure_chair_spot.py`, `test_walk_turn.py`, `turn_walk_emote.py` en `pc_robot.py` in dezelfde map.

| Verbinding | Instellen (Windows-cmd) |
|------------|-------------------------|
| Wifi-hotspot van de robot (robot = 192.168.12.1) | niets |
| Zelfde wifi als de robot | `set G1_METHOD=STA` en `set G1_IP=<IP van de robot>` |
| Firmware 1.5.1 of nieuwer | ook `set G1_AES_KEY=<sleutel>` |

Daarna:

```
python aruco_return.py           met CALIBRATE = True: eerst kalibreren met een meetlint
python measure_chair_spot.py     stoelplek meten
python aruco_return.py           met CALIBRATE = False: de echte run
```

Ctrl+C stopt het script; het stuurt dan snelheid 0.

---

## Gebruikte robotcommando's

| Topic | Code | Parameters | Doel |
|-------|------|------------|------|
| `rt/api/sport/request` | 7101 | `{"data": N}` | Toestand: 3 zitten, 4 rechtstaan, 200 lopen |
| `rt/api/sport/request` | 7105 | `{"velocity": [vx, vy, w], "duration": s}` | Bewegen |
| `rt/api/sport/request` | 7001 | — | Huidige modus lezen |
| `rt/api/arm/request` | 7106 | `{"data": id}` | Ingebouwd armgebaar (99 = armen omlaag) |
| `rt/api/arm/request` | 7108 | `{"action_name": naam}` | Aangeleerd gebaar |

Ingebouwde gebaren die in de scripts gebruikt worden: 12 kusje, 15 hands up, 17 klappen, 18 high five, 19 knuffel, 20 hartje, 21 hartje rechterhand, 22 nee, 23 hand omhoog, 24 x-ray, 25 face wave, 26 grote zwaai, 27 handdruk. Vastgehouden gebaren (15, 19, 20, 21…) laat je los met 99.

---

## Status

| Onderdeel | Simulator | Echte G1 |
|-----------|-----------|----------|
| Tekens herkennen | Werkt | Nog te testen |
| Choreografie "De vier bakens" | Werkt (~2 min 20) | Nog te testen (eerst `SPEED = 0.6`) |
| Zelfgemaakte gebaren | Werkt | Nog met de hand aan te leren in de Explore-app |
| Terug naar de stoel (ArUco) | Werkt (0,00 – 0,02 m) | Verbinding getest met een nagebootste robot; nog niet op de echte G1 |

**Volgend idee:** tellen hoeveel kinderen voor een baken staan (persoonsdetectie met YOLO op de pc) en volgens dat aantal een ander gebaar spelen.

## Veiligheid

- Altijd iemand aan de afstandsbediening (noodstop).
- Eerste tests met `SPEED = 0.6`, in een vrije zone.
- Gaan zitten: eerst testen met iemand naast de robot of met de robot in het hijsframe, en controleren dat de stoel 35 kg houdt.

Het volledige testplan staat in [`g1_choregraphie/testplan_G1.md`](g1_choregraphie/testplan_G1.md).
