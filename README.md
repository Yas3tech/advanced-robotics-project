# Advanced Robotics Project

Projectwerk Advanced Robotics (EhB) — Yassine Eddouks & Bilal Bouchta.

Python-scripts voor de Unitree G1, voor de simulator op <https://robotics.dinno.be/indexG1.php> en voor de echte robot.

## Inhoud

| Bestand | Wat het doet |
|---------|--------------|
| `g1_tekens.py` | De G1 herkent handtekens via een camera (MediaPipe) en doet een gebaar terug |
| `g1_choregraphie/technopolis_show.py` | "De vier bakens": solochoreografie voor de G1 (Technopolis) |
| `g1_choregraphie/testplan_G1.md` | Testplan en scèneoverzicht van de show |
| `g1_choregraphie/new_gestures.py` | Nieuwe aangeleerde gebaren (teach actions) |
| `g1_choregraphie/aruco_return.py` | Uitlopen, terugkeren naar de ArUco-marker achter de stoel en gaan zitten |
| `g1_choregraphie/measure_chair_spot.py` | Meet de plek voor de stoel t.o.v. de marker (voor `aruco_return.py`) |
| `g1_choregraphie/test_walk_turn.py` | Eerste test: rechtdoor lopen, 180° draaien, marker zoeken |
| `g1_choregraphie/turn_walk_emote.py` | Naar de marker lopen, ervoor stoppen, dan een emote |
| `g1_choregraphie/pc_robot.py` | De `robot`-module van de simulator, voor een echte G1 vanaf een pc (WebRTC) |
| `g1_choregraphie/go2_relay.py` | Lokale relay zodat de simulatorpagina via WebRTC met de echte robot kan verbinden |

## Gebruik

In de Terminal van de simulatorpagina:

```
python3 technopolis_show.py
python3 g1_tekens.py
```

Op een laptop met de echte G1 (Python 3.9 – 3.12):

```
pip install unitree_webrtc_connect mediapipe opencv-python
python g1_tekens.py --ip 192.168.123.161
```

Zie de commentaar bovenaan elk script voor de details.
