# ============================================================
#  New taught gestures for the G1 (teach actions)
#  Terminal of the G1 simulator:
#      python3 new_gestures.py      then reload the page (F5)
#
#  Each gesture = key poses in time. One arm = 5 angles in degrees,
#  like the sliders of the Teaching card:
#      [shoulder pitch (raise forward), shoulder roll (spread out),
#       shoulder yaw (rotate inward), elbow, wrist roll]
#  Rest: [0, 8, 0, 20, 0]
#
#  The script installs them in the simulator (browser storage, like
#  Teaching mode). A program plays them with:
#      robot.webrtc("rt/api/arm/request", 7108, {"action_name": "robot"})
#
#  On the REAL (basic) G1 a taught gesture cannot be sent over WebRTC:
#  teach it by hand in Teaching mode of the Unitree app, under THE SAME
#  NAME, following the poses in the test plan.
# ============================================================
import json, math

REST = [0, 8, 0, 20, 0]
OLD_NAMES = ["vague", "bienvenue", "chef"]   # earlier names, removed on install


def A(sp, sr, sy, el, wr=0):
    return [sp, sr, sy, el, wr]


def k(t, L=None, R=None):
    return {"t": round(t, 3), "L": L or REST, "R": R or REST}


def robot_dance():
    """Robot dance: arms spread, elbows at 90 deg, one forearm up and the
    other down, swapping on every beat."""
    up, down = A(20, 80, -90, 90), A(20, 80, 90, 90)
    keys = [k(0.0, A(20, 80, 0, 10), A(20, 80, 0, 10))]
    for i in range(8):
        keys.append(k(0.6 + i * 0.45, up if i % 2 == 0 else down, down if i % 2 == 0 else up))
    keys.append(k(4.3, A(20, 80, 0, 10), A(20, 80, 0, 10)))
    keys.append(k(5.0))
    return keys


def wave():
    """Arms horizontal to the sides, a wave runs from the left hand to the right."""
    keys = [k(0.0, A(0, 85, 0, 10), A(0, 85, 0, 10))]
    t = 0.6
    while t <= 4.2:
        ph = 2 * math.pi * (t - 0.6) / 1.2
        L = A(0 + 12 * math.sin(ph), 85, 0, 30 + 25 * math.sin(ph), 20 * math.sin(ph))
        R = A(0 + 12 * math.sin(ph - 1.6), 85, 0, 30 + 25 * math.sin(ph - 1.6), 20 * math.sin(ph - 1.6))
        keys.append(k(t, [round(v, 1) for v in L], [round(v, 1) for v in R]))
        t += 0.15
    keys.append(k(4.9))
    return keys


def muscles():
    """Show the muscles: upper arms out, forearms up, the biceps pump."""
    base = A(20, 80, -90, 85)
    keys = [k(0.0, base, base)]
    for i in range(6):
        el = 125 if i % 2 == 0 else 80
        keys.append(k(0.6 + i * 0.35, A(20, 80, -90, el), A(20, 80, -90, el)))
    keys.append(k(2.9, base, base))
    keys.append(k(3.6))
    return keys


def disco():
    """Disco: left arm along the body, the right arm points up, then down."""
    low = A(0, 15, 0, 30)
    up, down = A(160, 45, 0, 5), A(30, -8, 35, 5)
    keys = [k(0.0, low, down)]
    for i in range(6):
        keys.append(k(0.6 + i * 0.6, low, up if i % 2 == 0 else down))
    keys.append(k(4.2, low, down))
    keys.append(k(4.9))
    return keys


def welcome():
    """Welcome: hands together in front, then both arms open wide."""
    closed, open_ = A(60, 0, 25, 40), A(40, 85, 0, 5)
    return [
        k(0.0, closed, closed),
        k(0.8, closed, closed),
        k(1.8, open_, open_),
        k(3.2, open_, open_),
        k(4.0),
    ]


def conductor():
    """Conductor: the right arm beats a 4-beat bar, twice."""
    left = A(50, 10, 20, 90)
    beat = [A(40, 20, 0, 70), A(60, 5, 30, 60), A(60, 45, -20, 60), A(85, 25, 0, 50)]
    keys = [k(0.0, left, A(70, 25, 0, 55))]
    for i in range(8):
        keys.append(k(0.5 + i * 0.45, left, beat[i % 4]))
    keys.append(k(4.4))
    return keys


GESTURES = {
    "robot": robot_dance(),
    "wave": wave(),
    "muscles": muscles(),
    "disco": disco(),
    "welcome": welcome(),
    "conductor": conductor(),
}


def install():
    from js import localStorage          # Python in the browser (Pyodide)
    key = "botopia.g1.teach"
    teach = json.loads(localStorage.getItem(key) or "{}")
    for name in OLD_NAMES:
        teach.pop(name, None)
    for name, keys in GESTURES.items():
        teach[name] = {"keys": keys, "duration": keys[-1]["t"]}
        print(f"  {name:10s} {keys[-1]['t']:.1f} s, {len(keys)} poses")
    localStorage.setItem(key, json.dumps(teach))
    print("Installed. Reload the page (F5) so the simulator loads them.")


if __name__ == "__main__":
    try:
        install()
    except ImportError:                   # on a PC: write the JSON instead
        with open("new_gestures.json", "w") as f:
            json.dump({n: {"keys": ks, "duration": ks[-1]["t"]} for n, ks in GESTURES.items()}, f, indent=1)
        print("new_gestures.json written")
