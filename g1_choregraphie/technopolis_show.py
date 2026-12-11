# ============================================================
#  "The four beacons" - solo choreography for the Unitree G1
#  Terminal of https://robotics.dinno.be/indexG1.php :
#      python3 technopolis_show.py
#
#  Scene (simulator): 4 x 4 m truss square with an ArUco beacon on
#  a post in each corner. The G1 starts on its chair at (0, 0),
#  facing the audience (+x). Seen from the stage centre (x = 1 m)
#  the beacons are at +45 deg (front left), -60 deg (front right),
#  +151 deg (back left) and -142 deg (back right).
#
#  The G1 stands up, walks on stage, greets every beacon, dances
#  (twist, side steps, pirouette), makes a heart for the audience
#  and sits down again. Every move has its way back, so without
#  sensors the robot ends close to where it started.
#
#  Commands (basic G1, WebRTC only):
#    rt/api/sport/request 7101 {"data": N}   state (3 sit, 4 stand, 200 walk)
#    rt/api/sport/request 7105 {"velocity": [vx, vy, w], "duration": s}
#    rt/api/arm/request   7106 {"data": id}  built-in gesture (99 = arms down)
#    rt/api/arm/request   7108 {"action_name": name}  taught gesture
# ============================================================
import robot, time, math

# ---------------- SETTINGS ----------------
REAL_ROBOT = False  # True: no chair (robot already standing, via the remote)
SPEED      = 1.0    # scales speeds, keeps distances and angles (0.6 = first real test)
TURN_GAIN  = 1.07   # the robot loses ~7 % of each turn while accelerating (measured in the simulator)
USE_TEACH  = True   # also play the taught gestures (new_gestures.py / Teaching mode)
LOOP       = False  # True = the show starts again by itself (Technopolis mode)
PAUSE_LOOP = 20     # seconds between two shows

SPORT = "rt/api/sport/request"
ARM   = "rt/api/arm/request"

# Built-in arm gestures (ARM ACTIONS buttons of the simulator)
LEFT_KISS, HANDS_UP, CLAP, HIGH_FIVE = 12, 15, 17, 18
HUG, HEART, RIGHT_HEART, REJECT      = 19, 20, 21, 22
RIGHT_HAND_UP, X_RAY, FACE_WAVE      = 23, 24, 25
HIGH_WAVE, HANDSHAKE, RELEASE        = 26, 27, 99
HELD = {HANDS_UP, HUG, HEART, RIGHT_HEART}   # held gestures: release with 99
# Taught gestures (name -> duration in s), installed by new_gestures.py
TEACH = {"robot": 5.0, "wave": 4.9, "muscles": 3.6, "disco": 4.9, "welcome": 4.0, "conductor": 4.4}

T0 = time.time()


# ---------------- HELPERS ----------------
def pose():
    try:
        x, y = robot.position()
        return x, y, robot.heading()
    except Exception:
        return None


def log(msg):
    p = pose() if not REAL_ROBOT else None
    where = f"  (x {p[0]:+.2f}  y {p[1]:+.2f}  heading {p[2]:+4.0f})" if p else ""
    print(f"[{time.time() - T0:6.1f}s] {msg}{where}")


def code_of(answer):
    return answer.get("code") if isinstance(answer, dict) else None


def fsm(state, wait):
    r = robot.webrtc(SPORT, 7101, {"data": state})
    log(f"FSM {state} -> code {code_of(r)}")
    robot.wait(wait)


def stop(settle=0.6):
    robot.webrtc(SPORT, 7105, {"velocity": [0.0, 0.0, 0.0], "duration": 0.3})
    robot.wait(settle)


def move(vx, vy, w, seconds, settle=0.6):
    """vx forward (m/s), vy left (m/s), w turn left (rad/s), for `seconds`."""
    vx, vy, w, seconds = vx * SPEED, vy * SPEED, w * SPEED, seconds / SPEED
    robot.webrtc(SPORT, 7105, {"velocity": [vx, vy, w], "duration": seconds})
    robot.wait(seconds)
    stop(settle)


def walk(meters, v=0.4):
    move(v if meters > 0 else -v, 0, 0, abs(meters) / v)


def side(meters, v=0.3):
    move(0, v if meters > 0 else -v, 0, abs(meters) / v)


def turn(degrees, w=0.6, settle=0.6):
    """Turn on the spot (positive = left)."""
    rad = math.radians(abs(degrees)) * TURN_GAIN
    move(0, 0, w if degrees > 0 else -w, rad / w, settle)


def gesture(gid, wait=4.5, hold=1.5):
    """Play a built-in gesture. If a held gesture blocks it (7401), release and retry."""
    r = robot.webrtc(ARM, 7106, {"data": gid})
    if code_of(r) == 7401:
        robot.webrtc(ARM, 7106, {"data": RELEASE})
        robot.wait(1.5)
        r = robot.webrtc(ARM, 7106, {"data": gid})
    if code_of(r) != 0:
        log(f"  ! gesture {gid} refused, code {code_of(r)}")
    robot.wait(wait)
    if gid in HELD:
        robot.wait(hold)
        robot.webrtc(ARM, 7106, {"data": RELEASE})
        robot.wait(1.5)


def teach(name, wait=None, blocking=True):
    """Play a taught gesture (7108). If it does not exist (not taught to the
    real robot yet), skip it and carry on with the show."""
    if not USE_TEACH:
        return False
    r = robot.webrtc(ARM, 7108, {"action_name": name})
    if code_of(r) != 0:
        log(f"  ! taught gesture '{name}' missing or refused (code {code_of(r)})")
        return False
    if blocking:
        robot.wait(TEACH[name] + 1.0 if wait is None else wait)
    return True


def go_home(timeout=25, gx=0.05, gy=0.0):
    """Simulator only: back to the spot in front of the chair, heading 0, using the measured pose."""
    end = time.time() + timeout
    while time.time() < end:
        x, y, h = pose()
        hr = math.radians(h)
        dx, dy = gx - x, gy - y
        ex = math.cos(hr) * dx + math.sin(hr) * dy     # error in the robot frame
        ey = -math.sin(hr) * dx + math.cos(hr) * dy
        if math.hypot(ex, ey) < 0.05 and abs(h) < 3:
            break
        clamp = lambda v, m: max(-m, min(m, v))
        vx = clamp(1.2 * ex, 0.3)
        vy = clamp(1.2 * ey, 0.25)
        w = clamp(-1.5 * hr, 0.6)
        robot.webrtc(SPORT, 7105, {"velocity": [vx, vy, w], "duration": 0.4})
        robot.wait(0.25)
    stop(1.0)


# ---------------- THE SCENES ----------------
def wake_up():
    log("1. Wake up")
    if not REAL_ROBOT:
        fsm(4, 5.0)          # stand up from the chair
    for _ in range(15):      # balance mode: retry while it finishes standing up
        r = robot.webrtc(SPORT, 7101, {"data": 200})
        if code_of(r) == 0:
            break
        robot.wait(1.0)
    log(f"FSM 200 -> code {code_of(r)}")
    robot.wait(2.0)


def entrance():
    log("2. Entrance")
    walk(1.0)                # to the stage centre
    gesture(HIGH_WAVE)       # hello!
    teach("welcome")         # new gesture: arms wide open


def left_beacons():
    log("3. Left beacons")
    turn(+45)
    gesture(FACE_WAVE)       # front left beacon
    turn(+106)
    gesture(LEFT_KISS, 4.0)  # back left beacon
    turn(-151)               # facing the audience again


def twist():
    log("4. Twist + robot dance")
    if not teach("robot", blocking=False):
        robot.webrtc(ARM, 7106, {"data": CLAP})
    for _ in range(4):
        turn(+20, w=0.9, settle=0.1)
        turn(-20, w=0.9, settle=0.1)
    robot.wait(1.0)


def right_beacons():
    log("5. Right beacons")
    turn(-60)
    gesture(RIGHT_HAND_UP)   # front right beacon
    turn(-82)
    gesture(X_RAY, 4.0)      # back right beacon
    turn(+142)               # facing the audience again


def side_steps():
    log("6. Side steps + wave")
    teach("wave", blocking=False)
    side(+0.6)
    side(-1.2)
    side(+0.6)
    gesture(HANDS_UP, 3.0)   # arms up


def pirouette():
    log("7. Pirouette there and back")
    turn(+180, w=0.8)
    turn(-180, w=0.8)
    if not teach("muscles"):
        gesture(HIGH_FIVE, 4.0)


def disco_conductor():
    log("8. Disco and conductor")
    teach("disco")
    teach("conductor")


def heart():
    log("9. Heart for the audience")
    walk(0.5, v=0.3)         # closer to the audience
    gesture(HEART, 4.0, hold=2.5)
    gesture(RIGHT_HEART, 3.5, hold=1.5)
    walk(-0.5, v=0.3)


def finale():
    log("10. Bow and back to the chair")
    gesture(HANDSHAKE, 4.0)
    walk(-1.0, v=0.3)
    if not REAL_ROBOT:
        go_home()            # corrects the drift (simulator)
    gesture(HIGH_WAVE, 4.0)  # goodbye
    if not REAL_ROBOT:
        fsm(3, 4.0)          # sit down


def show():
    wake_up()
    entrance()
    left_beacons()
    twist()
    right_beacons()
    side_steps()
    pirouette()
    disco_conductor()
    heart()
    finale()


# ---------------- RUN ----------------
try:
    while True:
        T0 = time.time()
        show()
        log("End of the show")
        if not LOOP:
            break
        robot.wait(PAUSE_LOOP)
finally:
    # whatever happens: stop and lower the arms
    robot.webrtc(SPORT, 7105, {"velocity": [0.0, 0.0, 0.0], "duration": 0.3})
    robot.webrtc(ARM, 7106, {"data": RELEASE})
