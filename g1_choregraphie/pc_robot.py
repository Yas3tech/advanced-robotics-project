# ============================================================
#  pc_robot.py - the simulator's `robot` module, for a real G1 from a PC
#
#  Lets aruco_return.py and measure_chair_spot.py run on a laptop,
#  without the simulator page: it talks WebRTC to the robot with the
#  library unitree_webrtc_connect (the one the simulator page uses) and
#  keeps the latest head-camera frame for OpenCV.
#
#  Install once:   pip install unitree_webrtc_connect
#  Then:           python aruco_return.py   (in this folder)
#
#  Connection (settings below, or environment variables G1_METHOD, G1_IP,
#  G1_AES_KEY):
#    "AP"  : the PC joins the robot's own Wi-Fi hotspot (robot = 192.168.12.1)
#    "STA" : robot and PC on the same Wi-Fi; G1_IP = the robot's IP (Unitree app)
#  G1 firmware 1.5.1 or newer also needs the robot's AES key (32 hex chars),
#  see the unitree_webrtc_connect README (examples/fetch_aes_key.py).
#  Close the Unitree Explore app first: one WebRTC client at a time.
# ============================================================
import asyncio, json, os, threading, time

import cv2

METHOD  = os.environ.get("G1_METHOD", "AP")
IP      = os.environ.get("G1_IP", "192.168.12.1")
AES_KEY = os.environ.get("G1_AES_KEY") or None

_loop = asyncio.new_event_loop()
_conn = None
_frame = None          # latest grey camera image (numpy array)
_frame_t = 0.0


def _run_loop():
    asyncio.set_event_loop(_loop)
    _loop.run_forever()


async def _on_video(track):
    global _frame, _frame_t
    while True:
        f = await track.recv()
        img = f.to_ndarray(format="bgr24")
        _frame = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        _frame_t = time.time()


async def _connect():
    global _conn
    from unitree_webrtc_connect.webrtc_driver import UnitreeWebRTCConnection, WebRTCConnectionMethod
    method = WebRTCConnectionMethod.LocalAP if METHOD.upper() == "AP" else WebRTCConnectionMethod.LocalSTA
    kwargs = {"device_type": "G1"}
    if method == WebRTCConnectionMethod.LocalSTA:
        kwargs["ip"] = IP
    if AES_KEY:
        kwargs["aes_128_key"] = AES_KEY
    _conn = UnitreeWebRTCConnection(method, **kwargs)
    await _conn.connect()
    _conn.video.switchVideoChannel(True)
    _conn.video.add_track_callback(_on_video)


def _call(coro, timeout=10):
    return asyncio.run_coroutine_threadsafe(coro, _loop).result(timeout)


threading.Thread(target=_run_loop, daemon=True).start()
print(f"pc_robot: connecting to the G1 ({METHOD}, {IP if METHOD.upper() != 'AP' else '192.168.12.1'}) ...")
_call(_connect(), timeout=30)
print("pc_robot: connected")


def _payload(answer):
    """The 'data' part of the robot's answer (e.g. {"data": 200} for 7001), or None."""
    try:
        data = answer.get("data", answer)
        if isinstance(data, str):
            data = json.loads(data)
        inner = data.get("data")
        if isinstance(inner, str) and inner:
            inner = json.loads(inner)
        return inner or None
    except Exception:
        return None


def _code(answer):
    """Status code from the robot's answer (0 = done)."""
    try:
        data = answer.get("data", answer)
        if isinstance(data, str):
            data = json.loads(data)
        return data["header"]["status"]["code"]
    except Exception:
        return None


def webrtc(topic, api_id=None, parameter=None, data=None):
    """Same as robot.webrtc in the simulator: a request (api_id) returns
    {"topic", "api_id", "code"}; a plain message (data) returns None."""
    if api_id is None:
        _loop.call_soon_threadsafe(_conn.datachannel.pub_sub.publish_without_callback, topic, data)
        return None
    options = {"api_id": api_id}
    if parameter is not None:
        options["parameter"] = parameter
    try:
        answer = _call(_conn.datachannel.pub_sub.publish_request_new(topic, options))
    except Exception as e:
        print(f"pc_robot: no answer to {api_id} ({e})")
        return {"topic": topic, "api_id": api_id, "code": None}
    out = {"topic": topic, "api_id": api_id, "code": _code(answer)}
    payload = _payload(answer)
    if payload is not None:
        out["data"] = payload
    return out


def wait(seconds):
    time.sleep(seconds)


def frame(max_age=1.0):
    """Latest grey camera image, or None if there is no recent one."""
    if _frame is None or time.time() - _frame_t > max_age:
        return None
    return _frame


def show(img):
    """Show an image in a window (calibration)."""
    cv2.imshow("G1 camera", img)
    cv2.waitKey(1)
