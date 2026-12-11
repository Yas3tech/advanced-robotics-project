# ============================================================
#  First real test: walk straight, turn 180 deg, look for the marker
#  Simulator page Terminal:  python3 ~/EHB2026/2/test_walk_turn.py
#  PC straight to the G1:    python test_walk_turn.py
#
#  1. ROBOT_READY = True: you stand the robot up and put it in its walking
#     mode yourselves (remote / app) before starting; the script only reads
#     and prints the mode (7001), it never changes it.
#     ROBOT_READY = False: the script stands it up itself (4, then 200).
#  2. walk WALK_OUT m straight ahead
#  3. turn 180 deg
#  4. stand still for LOOK_TIME s and print, twice a second, whether the
#     target marker (sim 0 / real 20) is seen, how far, and which other
#     markers the camera sees. The robot then stays standing.
#
#  Uses the settings of aruco_return.py (REAL_ROBOT, MARKER_SIZE, camera).
# ============================================================
import os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import aruco_return as ar
robot = ar.robot

ROBOT_READY  = True   # True: already standing and in walking mode, the script changes no mode
START_SEATED = True   # only when ROBOT_READY = False: robot starts on the chair
WALK_OUT = 1.5        # m straight ahead
LOOK_TIME = 15        # s looking for the marker after the turn


def look():
    seen_target = 0
    for i in range(int(LOOK_TIME * 2)):
        img = ar.grab()
        if img is None:
            ar.log("  no camera image (real robot: tick 'Show the robot's camera')")
            robot.wait(0.5)
            continue
        corners, ids, _ = ar.DETECTOR.detectMarkers(img)
        all_ids = [] if ids is None else sorted(int(x) for x in ids.flatten())
        if ar.ON_PC:
            view = ar.cv2.cvtColor(img, ar.cv2.COLOR_GRAY2BGR)
            if ids is not None:
                ar.ARUCO.drawDetectedMarkers(view, corners, ids)
            robot.show(view)
        m = ar.find_marker()
        if m:
            seen_target += 1
            fwd, left, up, nf, nl = m
            ar.log(f"  marker {ar.TARGET_ID} SEEN: {fwd:.2f} m ahead, {left:+.2f} m left, "
                   f"{up:+.2f} m up (image {img.shape[1]}x{img.shape[0]}, all ids {all_ids})")
        else:
            ar.log(f"  marker {ar.TARGET_ID} not seen (ids in view: {all_ids or 'none'})")
        robot.wait(0.5)
    return seen_target


WALKING = {200: "walk", 500: "walk", 501: "walk + waist", 801: "run"}


def check_mode():
    """Read the current FSM state (7001) and say whether it can walk."""
    r = robot.webrtc(ar.SPORT, 7001)
    fsm = None
    try:
        d = r.get("data")
        fsm = d.get("data") if isinstance(d, dict) else d
    except Exception:
        pass
    if fsm in WALKING:
        ar.log(f"  mode {fsm} ({WALKING[fsm]}): ok")
        if fsm == 801:
            ar.log("  ! run mode (801): moves can be faster and rougher than in walk mode (200)")
    else:
        ar.log(f"  ! mode {fsm if fsm is not None else 'unknown'} (answer {r}): "
               "not sure the robot can walk, going on anyway")


def main():
    ar.START_SEATED = START_SEATED
    ar.log(f"Test walk + turn ({'real robot' if ar.REAL_ROBOT else 'simulator'}, "
           f"marker {ar.TARGET_ID}, speed x{ar.SPEED})")
    ar.wait_visible()
    if ROBOT_READY:
        ar.log("Robot already standing in walking mode: no mode change")
        if ar.REAL_ROBOT and not ar.ON_PC:
            ar.log("  (mode check skipped: in the browser the answers come from the simulator)")
        else:
            check_mode()
    elif not ar.stand_up():
        return
    ar.log(f"Walk {WALK_OUT} m straight ahead")
    ar.move(0.4, 0, 0, WALK_OUT / 0.4)
    ar.log("Turn 180 deg")
    ar.turn(180)
    robot.wait(1.0)
    ar.log(f"Look for marker {ar.TARGET_ID} for {LOOK_TIME} s")
    n = look()
    ar.log(f"Done: marker {ar.TARGET_ID} seen in {n} of {LOOK_TIME * 2} images. The robot stays standing.")


try:
    main()
finally:
    robot.webrtc(ar.SPORT, 7105, {"velocity": [0.0, 0.0, 0.0], "duration": 0.3})
