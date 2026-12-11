# ============================================================
#  Measure the spot in front of the chair, for aruco_return.py
#  Terminal of https://robotics.dinno.be/indexG1.php :
#      python3 measure_chair_spot.py
#
#  Every chair is placed differently: this script measures where the
#  robot must stand (facing the wall) to sit down on the chair, relative
#  to the ArUco marker behind it, and saves it in chair_spot.json next to
#  this script. aruco_return.py reads that file.
#
#  START = "chair":    the robot sits on the chair. It stands up (that is
#                      exactly the spot), walks CLEARANCE forward so it does
#                      not turn against the chair, turns around to face the
#                      wall, measures, turns back, walks back onto the spot
#                      and sits down again.
#  START = "standing": you placed the robot yourself on the spot, standing,
#                      facing the chair and the wall. It only measures.
#
#  Close to the wall the marker can be too high to see: the robot then
#  steps back (0.25 m at a time, 1 m at most), measures there, subtracts
#  the steps and walks back.
#
#  Set REAL_ROBOT and the camera / marker values in aruco_return.py:
#  this script uses the same settings. On a PC connected straight to the
#  real G1 (python measure_chair_spot.py), pc_robot.py is used.
# ============================================================
import os, sys, json, math, statistics
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import aruco_return as ar
robot = ar.robot          # simulator module, or pc_robot.py on a PC

START = "chair"      # "chair" or "standing"
SAMPLES = 15         # detections averaged (median)
STEP_BACK = 0.25     # m per step back when the marker is not seen
MAX_BACK = 1.0       # m


def measure_here(tries=40):
    """Median distance / sideways offset / wall angle from SAMPLES detections."""
    dists, offs, yaws = [], [], []
    for _ in range(tries):
        m = ar.find_marker()
        if m:
            fwd, left, up, nf, nl = m
            dists.append(-(fwd * nf + left * nl))          # robot to wall, along the normal
            offs.append(-(fwd * nl - left * nf))           # robot left of the marker, along the wall
            yaws.append(math.degrees(ar.wall_angle(nf, nl)))
            if len(dists) >= SAMPLES:
                break
        robot.wait(0.15)
    if len(dists) < 5:
        return None
    return statistics.median(dists), statistics.median(offs), statistics.median(yaws), len(dists)


def main():
    ar.log(f"Measure the chair spot ({'real robot' if ar.REAL_ROBOT else 'simulator'}, "
           f"marker {ar.TARGET_ID}, start = {START})")
    ar.wait_visible()
    if START == "chair":
        if not ar.stand_up():
            return
        ar.log(f"Walk {ar.CLEARANCE:.2f} m away from the chair")
        ar.move(0.2, 0, 0, ar.CLEARANCE / 0.2)
        ar.log("Turn around to face the wall")
        ar.turn(180)
        robot.wait(1.0)

    backed = ar.CLEARANCE if START == "chair" else 0.0
    walked_away = backed
    result = measure_here()
    while result is None and backed - walked_away < MAX_BACK - 1e-6:
        ar.log(f"  marker not seen: one step back ({backed - walked_away + STEP_BACK:.2f} m)")
        ar.move(-0.2, 0, 0, STEP_BACK / 0.2)
        backed += STEP_BACK
        result = measure_here()
    if result is None:
        ar.log("! marker not seen, nothing saved. Check the camera and the marker ID.")
        return

    dist, off, yaw, n = result
    stop_dist = dist - backed
    ar.log(f"  {n} detections: wall {dist:.3f} m, sideways {off:+.3f} m, angle {yaw:+.1f} deg"
           + (f" ({backed:.2f} m away from the spot)" if backed else ""))
    extra = backed - walked_away
    if extra > 1e-6:
        ar.log(f"  walk forward {extra:.2f} m again")
        ar.move(0.2, 0, 0, extra / 0.2)

    data = {}
    try:
        data = json.load(open(ar.SPOT_FILE))
    except (OSError, ValueError):
        pass
    # The angle is not saved: after the turn it only shows the turn's error.
    # The robot must face the wall straight on the spot (yaw_offset 0).
    data[ar.SPOT_KEY] = {"stop_dist": round(stop_dist, 3), "side_offset": round(off, 3),
                         "yaw_offset": 0.0, "marker": ar.TARGET_ID}
    json.dump(data, open(ar.SPOT_FILE, "w"), indent=1)
    ar.log(f"Saved in {ar.SPOT_FILE}: stop_dist {stop_dist:.3f} m, side_offset {off:+.3f} m")

    if START == "chair":
        ar.log("Turn back, walk back onto the spot and sit down")
        ar.turn(180)
        ar.move(-0.2, 0, 0, ar.CLEARANCE / 0.2)
        r = robot.webrtc(ar.SPORT, 7101, {"data": 3})
        ar.log(f"Sit (3) -> code {ar.code_of(r)}")
        robot.wait(4.0)
    ar.log("Done")


try:
    main()
finally:
    robot.webrtc(ar.SPORT, 7105, {"velocity": [0.0, 0.0, 0.0], "duration": 0.3})
