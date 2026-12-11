# ============================================================
#  Walk out, come back to the ArUco marker behind the chair, sit down
#  Terminal of https://robotics.dinno.be/indexG1.php :
#      python3 aruco_return.py
#
#  1. stand up from the chair (4) and start balance mode (200)
#  2. walk straight ahead, turn around
#  3. find the marker behind the chair with the head camera
#     (simulator: ID 0, real lab: ID 20, dictionary DICT_4X4_50)
#  4. walk to a point CLEARANCE in front of the chair spot, steering on
#     the marker's 3D pose (OpenCV solvePnP) at every frame
#  5. turn around there (never right against the chair), walk back
#     CLEARANCE onto the spot and sit down (3)
#
#  Runs in two places:
#   - simulator page Terminal (python3 aruco_return.py). Camera: simulator
#     -> robot.camera(640); real G1 through the "Real G1" card -> its video
#     (tick "Show the robot's camera").
#   - a PC talking straight to the real G1, no simulator (python aruco_return.py):
#     the module `robot` does not exist there, so pc_robot.py stands in for it
#     (pip install unitree_webrtc_connect). REAL_ROBOT is then always True.
#  CALIBRATE = True only prints where the marker is (to check the
#  real camera settings with a tape measure), the robot does not move.
#
#  The spot in front of the chair comes from chair_spot.json, written
#  by measure_chair_spot.py (distance to the wall, sideways offset and
#  angle, measured with the robot standing on the right spot). Without
#  that file the defaults below are used.
# ============================================================
import math, time, os, json
import numpy as np, cv2
try:
    import robot                      # simulator page Terminal
    ON_PC = False
except ImportError:
    import pc_robot as robot          # PC connected straight to the real G1
    ON_PC = True

# ---------------- SETTINGS ----------------
REAL_ROBOT  = False   # True: real G1 connected in the "Real G1" card
CALIBRATE   = False   # True: only print the marker pose, no motion
START_SEATED = True   # robot starts on the chair (stand up with FSM 4)
if ON_PC:
    REAL_ROBOT = True                 # on a PC there is only the real robot

if REAL_ROBOT:
    TARGET_ID   = 20      # marker on the wall behind the chair
    MARKER_SIZE = 0.10    # m, side of the black square: MEASURE IT
    CAM_HFOV    = 69.0    # deg, horizontal field of view (RealSense D435 colour)
    CAM_TILT    = 0.0     # deg the head camera looks down: check with CALIBRATE
    CAM_X       = 0.10    # m, camera in front of the pelvis
    STOP_DIST   = 0.80    # m, marker (wall) to the pelvis when standing in front of the chair
    SIDE_OFFSET = 0.0     # m, spot to the left of the marker (seen from the robot facing the wall)
    YAW_OFFSET  = 0.0     # deg, robot heading on the spot relative to facing the wall
else:
    TARGET_ID   = 0
    MARKER_SIZE = 0.16
    CAM_HFOV    = 69.4    # vertical 55 deg at 4:3
    CAM_TILT    = 25.0
    CAM_X       = 0.10
    STOP_DIST   = 0.80
    SIDE_OFFSET = 0.0
    YAW_OFFSET  = 0.0

# Measured spot (measure_chair_spot.py) overrides the defaults above
SPOT_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "chair_spot.json")
SPOT_KEY = "real" if REAL_ROBOT else "sim"
try:
    _spot = json.load(open(SPOT_FILE)).get(SPOT_KEY)
    if _spot:
        STOP_DIST, SIDE_OFFSET, YAW_OFFSET = _spot["stop_dist"], _spot["side_offset"], _spot["yaw_offset"]
except (OSError, ValueError, KeyError):
    pass

WALK_OUT  = 1.5     # m straight ahead before turning around
CLEARANCE = 0.40    # m from the chair spot where the robot turns around (not against the chair)
SPEED     = 1.0     # 0.6 for a first real test
TURN_GAIN = 1.07    # open-loop turns lose ~7 % (measured in the simulator)

SPORT = "rt/api/sport/request"
ARUCO = cv2.aruco
DETECTOR = ARUCO.ArucoDetector(ARUCO.getPredefinedDictionary(ARUCO.DICT_4X4_50),
                               ARUCO.DetectorParameters())
T0 = time.time()


# ---------------- HELPERS ----------------
def log(msg):
    print(f"[{time.time() - T0:6.1f}s] {msg}")


def code_of(r):
    return r.get("code") if isinstance(r, dict) else None


def wait_visible():
    """The simulator pauses while its browser tab is hidden: wait until it is shown."""
    try:
        from js import document
    except ImportError:
        return
    if document.visibilityState != "visible":
        log("! the simulator tab is hidden (simulator paused): show it to go on")
        while document.visibilityState != "visible":
            robot.wait(0.5)               # yields to the browser (time.sleep would block it)
        log("  tab visible again")


def clamp(v, m):
    return max(-m, min(m, v))


def send_velocity(vx, vy, w, duration):
    robot.webrtc(SPORT, 7105, {"velocity": [vx * SPEED, vy * SPEED, w * SPEED], "duration": duration})


def stop(settle=0.6):
    robot.webrtc(SPORT, 7105, {"velocity": [0.0, 0.0, 0.0], "duration": 0.3})
    robot.wait(settle)


def move(vx, vy, w, seconds):
    seconds = seconds / SPEED
    send_velocity(vx, vy, w, seconds)
    robot.wait(seconds)
    stop()


def turn(degrees, w=0.6):
    rad = math.radians(abs(degrees)) * TURN_GAIN
    move(0, 0, w if degrees > 0 else -w, rad / w)


# ---------------- CAMERA ----------------
_canvas = None


def grab():
    """Grey image as a numpy array."""
    global _canvas
    if ON_PC:
        return robot.frame()              # latest frame of the WebRTC video
    if not REAL_ROBOT:
        return np.array(robot.camera(640), dtype=np.uint8)
    from js import document               # the real robot's video in the Real G1 card
    video = document.querySelector("video")
    if video is None or video.videoWidth == 0:
        return None
    w = 640
    h = int(video.videoHeight * w / video.videoWidth)
    if _canvas is None:
        _canvas = document.createElement("canvas")
    _canvas.width, _canvas.height = w, h
    ctx = _canvas.getContext("2d")
    ctx.drawImage(video, 0, 0, w, h)
    rgba = np.frombuffer(ctx.getImageData(0, 0, w, h).data.to_py(), dtype=np.uint8).reshape(h, w, 4)
    return cv2.cvtColor(rgba, cv2.COLOR_RGBA2GRAY)


def find_marker():
    """Pose of the target marker in the robot frame, or None.
    Returns (forward, left, up) of the marker centre in m, and its
    normal (towards the robot) as a horizontal unit vector (nf, nl)."""
    img = grab()
    if img is None:
        return None
    corners, ids, _ = DETECTOR.detectMarkers(img)
    if ids is None or TARGET_ID not in ids.flatten():
        return None
    c = corners[list(ids.flatten()).index(TARGET_ID)][0]
    h, w = img.shape
    f = (w / 2) / math.tan(math.radians(CAM_HFOV / 2))
    K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], dtype=np.float64)
    s = MARKER_SIZE / 2
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, c.astype(np.float64), K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    x, y, z = tvec.flatten()                      # camera: x right, y down, z forward
    t = math.radians(CAM_TILT)
    fwd = z * math.cos(t) - y * math.sin(t) + CAM_X
    up = -z * math.sin(t) - y * math.cos(t)
    left = -x
    R, _ = cv2.Rodrigues(rvec)
    nx, ny, nz = R[:, 2]                          # marker normal, out of its face
    nf = nz * math.cos(t) - ny * math.sin(t)
    nl = -nx
    n = math.hypot(nf, nl)
    if n < 1e-6:
        return None
    nf, nl = nf / n, nl / n
    if nf > 0:                                    # must point back to the robot
        nf, nl = -nf, -nl
    return fwd, left, up, nf, nl


def wall_angle(nf, nl):
    """How far the robot is turned away from facing the wall (rad, + = wall to the left)."""
    return math.atan2(-nl, -nf)


def goal_from(m):
    """Where the pelvis must go (robot frame) and the turn still needed."""
    fwd, left, up, nf, nl = m
    tf, tl = nl, -nf                              # along the wall, to the left when facing it
    d = STOP_DIST + CLEARANCE                     # turn around away from the chair
    gf = fwd + d * nf + SIDE_OFFSET * tf
    gl = left + d * nl + SIDE_OFFSET * tl
    heading_err = wall_angle(nf, nl) - math.radians(YAW_OFFSET)
    return gf, gl, heading_err


# ---------------- STEPS ----------------
def stand_up():
    """Stand up and start balance mode. False if the robot refuses."""
    log("Stand up")
    wait_visible()
    if START_SEATED:
        robot.webrtc(SPORT, 7101, {"data": 4})
        robot.wait(5.0)
    r = None
    for _ in range(15):                           # retry while it finishes standing up
        r = robot.webrtc(SPORT, 7101, {"data": 200})
        if code_of(r) == 0:
            break
        robot.wait(1.0)
    log(f"FSM 200 -> code {code_of(r)}")
    if code_of(r) != 0:
        log("! the robot is not in balance mode (200): stopping")
        return False
    robot.wait(2.0)
    return True


def search(step=30):
    """Turn left in steps (one full turn at most) until the marker is seen."""
    if find_marker():
        return True
    for k in range(1, 360 // step + 1):
        turn(step, w=0.5)
        robot.wait(0.3)
        if find_marker():
            log(f"  marker found after turning {k * step} deg")
            return True
    return False


def approach(timeout=60):
    """Steer on the marker until the pelvis is on the spot, facing the wall."""
    end = time.time() + timeout
    lost = 0
    last = None
    good = 0
    while time.time() < end:
        m = find_marker()
        if m is None:
            lost += 1
            if lost >= 4 and last is not None:
                gf, gl, he = last                     # too close to see it: finish blind
                log(f"  marker lost, finishing blind: {gf:+.2f} m fwd, {gl:+.2f} m left")
                if abs(he) > math.radians(3):
                    turn(math.degrees(he), w=0.4)
                if math.hypot(gf, gl) > 0.03:
                    v = 0.15
                    tt = math.hypot(gf, gl) / v
                    move(v * gf / math.hypot(gf, gl), v * gl / math.hypot(gf, gl), 0, tt)
                return True
            if lost >= 4:
                return False
            robot.wait(0.2)
            continue
        lost = 0
        gf, gl, he = goal_from(m)
        last = (gf, gl, he)
        dist = math.hypot(gf, gl)
        if dist < 0.05 and abs(he) < math.radians(4):
            good += 1
            if good >= 2:
                stop()
                log(f"  on the spot (marker {m[0]:.2f} m ahead)")
                return True
        else:
            good = 0
        vx = clamp(0.8 * gf, 0.3)
        vy = clamp(0.8 * gl, 0.2)
        w = clamp(1.2 * he, 0.5)
        send_velocity(vx, vy, w, 0.5)
        robot.wait(0.25)
    stop()
    return False


def calibrate():
    log(f"CALIBRATE: looking for marker {TARGET_ID} (Ctrl+C / Stop to end)")
    for _ in range(200):
        if ON_PC:                         # camera window with the detected markers
            img = grab()
            if img is not None:
                corners, ids, _ = DETECTOR.detectMarkers(img)
                view = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
                if ids is not None:
                    ARUCO.drawDetectedMarkers(view, corners, ids)
                robot.show(view)
        m = find_marker()
        if m:
            fwd, left, up, nf, nl = m
            log(f"  marker: {fwd:.2f} m ahead, {left:+.2f} m left, {up:+.2f} m up, "
                f"wall turned {math.degrees(wall_angle(nf, nl)):+.0f} deg")
        else:
            log("  marker not seen")
        robot.wait(0.5)


def main():
    if CALIBRATE:
        calibrate()
        return
    if not stand_up():
        return
    log(f"Walk out {WALK_OUT} m")
    move(0.4, 0, 0, WALK_OUT / 0.4)
    log("Turn around")
    turn(180)
    log(f"Look for marker {TARGET_ID} (spot: {STOP_DIST:.2f} m from the wall, "
        f"{SIDE_OFFSET:+.2f} m sideways, {YAW_OFFSET:+.0f} deg)")
    if not search():
        log("! marker not found: stopping here")
        return
    log("Walk to the chair on the marker")
    if not approach():
        log("! could not reach the spot: stopping here")
        return
    log(f"Turn around {CLEARANCE:.2f} m in front of the chair spot")
    turn(180)
    log(f"Walk back {CLEARANCE:.2f} m onto the spot")
    move(-0.2, 0, 0, CLEARANCE / 0.2)
    if not REAL_ROBOT:
        x, y = robot.position()
        log(f"  simulator: pelvis at ({x:+.2f}, {y:+.2f}), heading {robot.heading():+.0f}")
    r = robot.webrtc(SPORT, 7101, {"data": 3})
    log(f"Sit (3) -> code {code_of(r)}")
    robot.wait(4.0)
    log("Done")


if __name__ == "__main__":
    try:
        main()
    finally:
        robot.webrtc(SPORT, 7105, {"velocity": [0.0, 0.0, 0.0], "duration": 0.3})
