# "De vier bakens": solochoreografie voor de Unitree G1

Duur: ongeveer 2 min 20 in de simulator (met de terugkeer naar de stoel), ongeveer 2 min 10 op de echte robot.

| # | Scène | Wat de robot doet |
|---|-------|-------------------|
| 1 | Wake up | Staat op van de stoel (FSM 4) en gaat in loopmodus (FSM 200) |
| 2 | Entrance | Loopt 1 m naar het midden van het podium, grote zwaai (26), dan **welcome** |
| 3 | Left beacons | 45° → face wave (25), 151° → kusje (12), terug naar het publiek |
| 4 | Twist | 4 snelle draaien links-rechts met de **robot**-dans |
| 5 | Right beacons | −60° → hand omhoog (23), −142° → x-ray (24), terug naar het publiek |
| 6 | Side steps | 0,6 m links, 1,2 m rechts, terug naar het midden, met de **wave**, dan armen omhoog (15) |
| 7 | Pirouette | 180° heen, 180° terug, dan **muscles** |
| 8 | Disco | **disco**, dan **conductor** |
| 9 | Heart | Komt 0,5 m dichter, hartje (20), hartje rechterhand (21), stapt terug |
| 10 | Finale | Handdruk (27), 1 m achteruit, terug voor de stoel, afscheid (26), gaat zitten |

De **vetgedrukte** gebaren zijn nieuw: we hebben ze zelf gemaakt (`new_gestures.py`).
Zolang een aangeleerd gebaar niet op de robot bestaat, slaat het script het over en gaat het verder.

## 1. In de simulator

Beide scripts staan in `~/EHB2026/2` (klasmap).

1. **Houd het tabblad van de simulator zichtbaar.** Is het verborgen, dan raakt de robot niet recht.
2. `python3 ~/EHB2026/2/new_gestures.py`, daarna de pagina herladen (F5). Eén keer per browser.
3. `python3 ~/EHB2026/2/technopolis_show.py`
4. Elke regel toont `(x, y, heading)`. Een geweigerd gebaar toont `!`.

## 2. De nieuwe gebaren aanleren aan de echte G1

Een basis-G1 krijgt geen aangeleerd gebaar via WebRTC. We doen ze dus met de hand opnieuw in **Teaching-modus in de Unitree Explore-app**, **onder dezelfde naam** (kleine letters):
`robot`, `wave`, `muscles`, `disco`, `welcome`, `conductor`.

Hoeken per arm: [schouder vooruit, schouder opzij, schouder gedraaid, elleboog, pols], in graden.
Het zijn de hoeken van de simulator: op de robot telt de vorm van de beweging.

| Naam | Beweging die je met de hand maakt |
|------|-----------------------------------|
| robot | Armen horizontaal opzij, ellebogen op 90°. Eén onderarm omhoog, de andere omlaag; 8 keer wisselen (0,45 s per tel) |
| wave | Armen gestrekt horizontaal opzij; de ellebogen buigen na elkaar (links, dan rechts), 3 golven |
| muscles | "Biceps"-pose met beide armen (onderarmen omhoog); de ellebogen 6 keer buigen en strekken |
| disco | Linkerarm langs het lichaam; de rechterarm wijst schuin omhoog, dan schuin omlaag naar links, 6 keer |
| welcome | Handen samen voor de borst, dan beide armen wijd openen, 1,5 s vasthouden |
| conductor | Rechterarm slaat een maat in 4 tellen (omlaag, naar binnen, naar buiten, omhoog), 2 keer; linkerhand omhoog voor het lichaam |

Na het opnemen in de app: app sluiten, verbinden met de kaart "Real G1", dan de knop **Copy** in de kaart Teaching.
De simulator krijgt dan de echte versie van het gebaar, onder dezelfde naam.

## 3. Op de echte G1

1. Zet de robot recht met de **afstandsbediening** (geen stoel).
2. Sluit de Unitree Explore-app (één WebRTC-client tegelijk).
3. Op de pc: `python go2_relay.py`, dan in de kaart **Real G1**: IP van de robot → Connect.
4. "Messages go to": **the simulator and the real robot**.
5. In het script: `REAL_ROBOT = True` en `SPEED = 0.6` voor de eerste test.
6. Vrije zone: ongeveer 2 m vooraan, 1 m aan elke kant. Eén persoon aan de afstandsbediening (noodstop).
7. Start het script. **Esc / Stop** op de pagina stuurt StopMove naar de robot.

Als alles goed gaat: `SPEED = 1.0`, dan `LOOP = True` voor de Technopolis-modus.
Op de echte robot corrigeert niets de afwijking: meet na één ronde hoeveel hij verschoven is voor je de lus laat draaien.

## 4. Terug naar de stoel met de ArUco-marker (`aruco_return.py`)

De robot staat op van de stoel, loopt 1,5 m rechtdoor en draait zich om.
Daarna zoekt hij met de hoofdcamera de marker achter de stoel: **ID 0** in de simulator, **ID 20** in het lab (`DICT_4X4_50`).
Hij stuurt bij elk beeld op de 3D-positie van de marker (OpenCV `solvePnP`) tot hij 0,40 m (`CLEARANCE`) voor de stoelplek staat.
Daar draait hij zich om: nooit tegen de stoel aan. Dan stapt hij 0,40 m achteruit op de stoelplek en gaat zitten.

In de simulator: de laatste runs zijn goed (bekken op 0,00–0,02 m van de stoelplek, zit op de stoel).
Een mislukte run kwam doordat het tabblad verborgen was. Het script wacht nu tot het tabblad zichtbaar is en stopt als de robot niet in modus 200 komt.

`python3 ~/EHB2026/2/aruco_return.py`

### De stoelplek meten (`measure_chair_spot.py`)

Elke stoel staat anders. Dit script meet waar de robot moet staan om te gaan zitten, ten opzichte van de marker, en bewaart dat in `~/EHB2026/2/chair_spot.json`.
`aruco_return.py` leest dat bestand (aparte waarden voor `sim` en `real`).

1. Zet de robot op de stoel (zoals bij de start).
2. `python3 ~/EHB2026/2/measure_chair_spot.py`
3. De robot staat op (dat is precies de stoelplek), stapt 0,40 m vooruit, draait zich om naar de muur en meet de afstand tot de muur en de zijdelingse afwijking (mediaan van 15 metingen).
   Ziet hij de marker niet, dan stapt hij per 0,25 m achteruit (max. 1 m) en rekent dat eraf.
4. Daarna draait hij terug, stapt achteruit op de plek en gaat weer zitten.

Simulator: gemeten `stop_dist` 0,787 m, `side_offset` −0,05 m. Daarna zat `aruco_return.py` op 0,02 m juist.
Staat de robot niet op de stoel? Zet hem dan zelf op de plek, recht voor de stoel en met zijn gezicht naar de muur, en zet `START = "standing"`.

### Op de echte G1

1. Vink in de kaart "Real G1" **Show the robot's camera** aan: het script leest het beeld uit die video.
2. In het script: `REAL_ROBOT = True` en `SPEED = 0.6`.
3. Meet `MARKER_SIZE` (zijde van het zwarte vierkant van marker 20, in meter) en vul het in, bovenaan in `aruco_return.py`, blok `if REAL_ROBOT`.
   De stoelplek zelf hoef je niet te meten: daarvoor dient `measure_chair_spot.py` (zie hierboven), na het kalibreren.
4. **Kalibreren** met `CALIBRATE = True` (de robot beweegt niet). Zet de robot op een gemeten afstand van de marker; het script toont dan "x m ahead, y m left, z m up".
   - Klopt de afstand niet? Pas `CAM_HFOV` aan.
   - Klopt de hoogte niet? Pas `CAM_TILT` aan (hoeveel graden de camera naar beneden kijkt).
5. Marker 20 hangt hoog op de muur. Van dichtbij kan hij uit beeld verdwijnen. Dan legt de robot het laatste stuk blind af, met de laatst berekende positie.
6. **Veiligheid bij het zitten:** test eerst met iemand naast de robot, of met de robot in het hijsframe. Controleer dat de kinderstoel 35 kg houdt. Houd de noodstop bij de hand.

### Zonder simulator: rechtstreeks vanaf de pc

Dezelfde scripts draaien ook op een laptop die rechtstreeks met de G1 praat, zonder browser en zonder `go2_relay.py`.
Op de pc bestaat de module `robot` niet. Dan neemt `pc_robot.py` zijn plaats in: WebRTC met de bibliotheek `unitree_webrtc_connect` (dezelfde als de simulatorpagina), en het camerabeeld rechtstreeks in OpenCV.
`REAL_ROBOT` staat dan automatisch op `True`.

1. Eén keer installeren (Python 3.8 of nieuwer): `pip install unitree_webrtc_connect`
2. Kopieer `aruco_return.py`, `measure_chair_spot.py` en `pc_robot.py` in dezelfde map op de pc.
3. Verbinding:
   - Wifi-hotspot van de robot: de pc op die wifi, niets in te stellen (robot = 192.168.12.1).
   - Zelfde wifi als de robot: `set G1_METHOD=STA` en `set G1_IP=<IP van de robot>` (Windows-cmd).
   - Firmware 1.5.1 of nieuwer: ook `set G1_AES_KEY=<sleutel>` (zie de README van `unitree_webrtc_connect`, `fetch_aes_key.py`).
4. Sluit de Unitree Explore-app.
5. Kalibreren: `CALIBRATE = True` in `aruco_return.py`, dan `python aruco_return.py`.
   Er opent een venster met het camerabeeld en de gevonden markers. In de console staan de afstanden.
6. Stoelplek meten: `python measure_chair_spot.py`
7. Starten: `CALIBRATE = False`, dan `python aruco_return.py`. Ctrl+C stopt (het script stuurt dan snelheid 0).

Getest met een nagebootste robot: verbinding en antwoordcode 0 werken.
Een marker 20 op 1,50 m werd op 1,63 m gemeten (verwacht 1,60 m: 1,50 m + `CAM_X` 0,10 m).
Nog niet getest op de echte G1: de antwoordcodes en de video van de echte robot.

## Volgend idee: reageren op het publiek

Tellen hoeveel kinderen voor een ArUco-baken staan, en volgens dat aantal een ander gebaar spelen.
Daarvoor zijn de camera en een persoonsdetectie (YOLO) op de pc nodig, die het gebaar naar de robot stuurt.
