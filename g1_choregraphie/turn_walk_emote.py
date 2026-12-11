# ============================================================
#  Walk to the ArUco marker, stand STANDOFF m
#  straight in front of it with the marker in the middle of the image,
#  stop, then do an emote
#  Simulator page Terminal:  python3 ~/EHB2026/2/turn_walk_emote.py
#  PC straight to the G1:    python turn_walk_emote.py
#
#  Start: you put the robot facing the marker (TURN_AROUND = False).
#  With TURN_AROUND = True it first walks WALK_OUT m away and turns 180 deg.
#
#  1. (TURN_AROUND only) walk WALK_OUT m straight ahead, turn 180 deg
#  2. search: walk slowly ahead until the target marker (sim 0 / real REAL_TARGET_ID)
#     is seen in 2 images in a row (never more than MAX_WALK m: not into
#     the chair or the wall)
#  3. position, in "move - stop - look" steps: stop, wait LOOK_WAIT s for a
#     steady camera image, measure on SAMPLES images (median), then correct
#     one thing at a time:
#       - (SQUARE only) turned more than ANGLE_TOL deg from facing the wall: turn
#       - step SIDEWAYS to bring the marker to the middle of the
#         image, and walk forward / back only if the distance is off by more
#         than DIST_TOL (no backing up just to centre it)
#     Done when the robot is STANDOFF m (+- DIST_TOL) from the marker with the
#     marker between -CENTER_TOL and +CENTER_TOL of the image width from the
#     middle. Marker no longer seen: stop there.
#  4. stop completely, wait, then play the emote (built-in arm gesture)
#
#  Uses the settings of aruco_return.py (REAL_ROBOT, MARKER_SIZE, camera,
#  SPEED). In the browser the real robot's video is read at its full size.
# ============================================================
import os, sys, time, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import aruco_return as ar
robot = ar.robot

REAL_TARGET_ID = 2    # marker the real robot walks to (overrides TARGET_ID of aruco_return.py)
REAL_MARKER_SIZE = None   # m, black square of that marker; None = MARKER_SIZE of aruco_return.py
ROBOT_READY = None    # None: real robot -> you stand it up and put it in walk mode
                      #       yourselves; simulator -> the script stands it up.
                      # True / False to force one or the other.
TURN_AROUND = False   # False: the robot is put facing the marker and walks straight to it
                      # True: first walk WALK_OUT m away and turn 180 deg
WALK_OUT = 1.5        # m straight ahead before turning around (TURN_AROUND only)
WALK_SPEED = 0.25     # m/s while searching (times SPEED)
MAX_WALK = 2.0        # m at most while searching: put the robot at most this far
                      # from where it sees the marker (not into the chair / wall)
STANDOFF = 0.5        # m between the marker and the robot at the end
DIST_TOL = 0.10       # m: closer or further than this from STANDOFF -> walk forward / back
CENTER_TOL = 0.02     # marker centre between -2 % and +2 % of the image width from the middle
SQUARE = False        # True: also turn to face the wall squarely. Off by default: the
                      # marker's angle is too unsteady on a small marker (the robot
                      # swings left and right); put the robot roughly facing it instead.
ANGLE_TOL = 8.0       # deg turned away from facing the wall before it turns (SQUARE only)
POSITION_STEPS = 12   # correction steps at most
LOOK_WAIT = 2.0       # s standing still before each measurement (steady camera)
SAMPLES = 5           # images per measurement (median)
MAX_STEP = 0.5        # m per correction step at most
EMOTE = 17            # built-in arm gesture of the G1 (as in the Unitree app):
                      # 17 clap, 26 high wave, 25 face wave, 18 high five, 27 handshake,
                      # 12 left kiss, 22 reject, 20 heart (held), 15 hands up (held)
HELD = {15, 18, 19, 20, 21, 23, 24, 27}   # held gestures: lowered again with 99
EMOTE_TIME = 5.0      # s to let the gesture play
SETTLE = 1.5          # s standing still before the emote

ARM = "rt/api/arm/request"
_canvas = None

if ar.REAL_ROBOT:
    ar.TARGET_ID = REAL_TARGET_ID
    if REAL_MARKER_SIZE:
        ar.MARKER_SIZE = REAL_MARKER_SIZE


def grab_full():
    """Browser + real robot: the robot's video at its full size, in grey."""
    global _canvas
    from js import document
    video = document.querySelector("video")
    if video is None or video.videoWidth == 0:
        return None
    w, h = video.videoWidth, video.videoHeight
    if _canvas is None:
        _canvas = document.createElement("canvas")
    _canvas.width, _canvas.height = w, h
    ctx = _canvas.getContext("2d")
    ctx.drawImage(video, 0, 0, w, h)
    rgba = ar.np.frombuffer(ctx.getImageData(0, 0, w, h).data.to_py(), dtype=ar.np.uint8).reshape(h, w, 4)
    return ar.cv2.cvtColor(rgba, ar.cv2.COLOR_RGBA2GRAY)


if ar.REAL_ROBOT and not ar.ON_PC:
    ar.grab = grab_full

# More sensitive detection for a small marker far away: accept smaller
# markers in the image (default 3 % of the image size) and refine the corners.
_params = ar.ARUCO.DetectorParameters()
_params.minMarkerPerimeterRate = 0.01
_params.cornerRefinementMethod = ar.ARUCO.CORNER_REFINE_SUBPIX
ar.DETECTOR = ar.ARUCO.ArucoDetector(ar.ARUCO.getPredefinedDictionary(ar.ARUCO.DICT_4X4_50), _params)


def detect():
    """Target marker in one camera image: (x offset from the image middle in
    image widths, -0.5..0.5, pose from aruco_return.find_marker), or None."""
    img = ar.grab()
    if img is None:
        return None
    corners, ids, _ = ar.DETECTOR.detectMarkers(img)
    if ids is None or ar.TARGET_ID not in ids.flatten():
        return None
    c = corners[list(ids.flatten()).index(ar.TARGET_ID)][0]
    dx = float(c[:, 0].mean()) / img.shape[1] - 0.5
    grab = ar.grab
    ar.grab = lambda: img                 # same image for the pose
    try:
        m = ar.find_marker()
    finally:
        ar.grab = grab
    return (dx, m) if m else None


def turn_to_center(dx):
    """Turn speed (rad/s) that brings the marker to the middle of the image."""
    return ar.clamp(-2.0 * dx * math.radians(ar.CAM_HFOV), 0.3)   # marker right -> turn right


def search():
    """Walk ahead, turning towards the marker, until it is seen twice in a row."""
    v = WALK_SPEED * ar.SPEED
    walked, hits, t_last = 0.0, 0, time.time()
    while walked < MAX_WALK:
        d = detect()
        w = 0.0
        if d:
            hits += 1
            if hits >= 2:
                ar.stop()
                ar.log(f"  marker {ar.TARGET_ID} seen, {d[1][0]:.2f} m ahead (after {walked:.2f} m)")
                return True
            w = turn_to_center(d[0])
        else:
            hits = 0
        robot.webrtc(ar.SPORT, 7105, {"velocity": [v, 0.0, w * ar.SPEED], "duration": 0.6})
        robot.wait(0.25)
        now = time.time()
        walked += v * (now - t_last)
        t_last = now
    ar.stop()
    ar.log(f"  ! marker {ar.TARGET_ID} not seen in {MAX_WALK} m: stopping")
    return False


def measure():
    """Stand still LOOK_WAIT s, then measure on SAMPLES images (median).
    Returns (dx, fwd, left, nf, nl) or None if the marker is not seen."""
    ar.stop(LOOK_WAIT)
    rows = []
    for _ in range(SAMPLES * 3):
        d = detect()
        if d:
            dx, (fwd, left, up, nf, nl) = d
            rows.append((dx, fwd, left, nf, nl))
            if len(rows) >= SAMPLES:
                break
        robot.wait(0.1)
    if len(rows) < max(2, SAMPLES // 2):
        return None
    med = lambda i: sorted(r[i] for r in rows)[len(rows) // 2]
    return med(0), med(1), med(2), med(3), med(4)


def side_step(meters, v=0.12):
    """Step sideways (positive = left) without turning."""
    ar.move(0, v if meters > 0 else -v, 0, abs(meters) / v)


def straight(meters, v=0.15):
    """Walk straight forward (positive) or back (negative)."""
    ar.move(v if meters > 0 else -v, 0, 0, abs(meters) / v)


def position():
    """Get to STANDOFF m in front of the marker with the marker in the middle,
    in move - stop - look steps: centre with side steps, not by backing up."""
    for step in range(1, POSITION_STEPS + 1):
        m = measure()
        if m is None:
            ar.log("  ! marker not seen after stopping: staying here")
            return step > 1
        dx, fwd, left, nf, nl = m
        angle = math.degrees(ar.wall_angle(nf, nl))  # + = wall turned to the left
        dist_err = fwd - STANDOFF
        ar.log(f"  step {step}: {fwd:.2f} m from the marker, marker {dx * 100:+.1f} % "
               f"from the middle, turned {angle:+.0f} deg")
        if abs(dist_err) < DIST_TOL and abs(dx) < CENTER_TOL:
            ar.log("  in place")
            return True
        if SQUARE and abs(angle) > ANGLE_TOL:        # clearly not facing the wall: turn first
            ar.turn(angle, w=0.3)
            continue
        # side step that brings the marker to the middle of the image
        bearing = math.atan2(left, fwd - ar.CAM_X)   # marker direction from the camera
        sy = (fwd - ar.CAM_X) * math.tan(bearing) if abs(dx) >= CENTER_TOL else 0.0
        sx = dist_err if abs(dist_err) >= DIST_TOL else 0.0
        sy = ar.clamp(sy, MAX_STEP)
        sx = ar.clamp(sx, MAX_STEP)
        if abs(sy) > 0.01:
            side_step(sy)
        if abs(sx) > 0.01:
            straight(sx)
    ar.log(f"  ! not in place after {POSITION_STEPS} steps")
    return False


def main():
    ready = ar.REAL_ROBOT if ROBOT_READY is None else ROBOT_READY
    ar.log(f"{'Walk, turn, find' if TURN_AROUND else 'Walk to'} marker {ar.TARGET_ID}, "
           f"stand {STANDOFF} m in front of it, emote "
           f"({'real robot' if ar.REAL_ROBOT else 'simulator'})")
    ar.wait_visible()
    if ready:
        ar.log("Robot already standing in walk mode: no mode change")
    elif not ar.stand_up():
        return
    if TURN_AROUND:
        ar.log(f"Walk {WALK_OUT} m straight ahead")
        ar.move(0.3, 0, 0, WALK_OUT / 0.3)
        ar.log("Turn 180 deg")
        ar.turn(180)
        robot.wait(1.0)
    ar.log(f"Search marker {ar.TARGET_ID} (max {MAX_WALK} m)")
    if not search():
        return
    ar.log(f"Get into place: {STANDOFF} m straight in front of the marker")
    if not position():
        return
    ar.stop(SETTLE)                                  # completely still before the gesture
    r = robot.webrtc(ARM, 7106, {"data": EMOTE})
    ar.log(f"Emote {EMOTE} -> code {ar.code_of(r)}"
           + ("  (browser: the real robot's answer is in the Real G1 card log)" if ar.REAL_ROBOT and not ar.ON_PC else ""))
    robot.wait(EMOTE_TIME)
    if EMOTE in HELD:
        robot.webrtc(ARM, 7106, {"data": 99})        # arms down again
        robot.wait(2.0)
    ar.log("Done. The robot stays standing.")


try:
    main()
finally:
    robot.webrtc(ar.SPORT, 7105, {"velocity": [0.0, 0.0, 0.0], "duration": 0.3})
