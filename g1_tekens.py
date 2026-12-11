# G1 herkent tekens via een camera (MediaPipe) en doet dan een beweging.
#
#   hand omhoog        -> hallo zwaaien (High wave 26)
#   beide handen omhoog -> Hands up (15)
#   duim omhoog        -> klappen (Clap 17)
#   peace / V-teken    -> Handshake (27), of het eerste gebaar uit de lijst dat de G1 heeft
#   duim omlaag        -> nee (Reject 22)
#   "I love you"-hand  -> High five (18)
#
# Dit script draait op twee plaatsen:
#
# 1. In de Terminal van de simulator (https://robotics.dinno.be/indexG1.php):
#        python3 g1_tekens.py
#    Niets te installeren: de browserversie van MediaPipe wordt vanzelf geladen.
#    - REAL_ROBOT = False: de gesimuleerde G1 reageert op tekens die je voor je
#      LAPTOPCAMERA toont (de browser vraagt de eerste keer toestemming).
#    - REAL_ROBOT = True: de echte G1 via de kaart "Real G1" (vink "Show the robot's
#      camera" aan); de tekens komen dan uit de camera van de robot zelf.
#    Rechtsboven verschijnt een venster met het camerabeeld. Stoppen: de knop Stop
#    in dat venster, of Stop / Esc van de pagina. De armen zakken dan ook nog.
#    Laat het tabblad van de simulator zichtbaar: verborgen = simulator gepauzeerd.
#
# 2. Op je laptop, rechtstreeks met de echte G1 (zonder simulator):
#        pip install unitree_webrtc_connect mediapipe opencv-python   (Python 3.9 - 3.12)
#        python g1_tekens.py --ip 192.168.123.161                 echte G1 (zelfde netwerk)
#        python g1_tekens.py --ip ... --key <32 hex-tekens>       G1-firmware 1.5.1 of nieuwer
#        python g1_tekens.py --webcam                             eerst testen met je laptopcamera
#    Druk op q in het videovenster om te stoppen.
#
# 3. Op je laptop, via de website-API (https://robotics.dinno.be/api.html):
#        pip install mediapipe opencv-python numpy
#        python g1_tekens.py --session JS754D
#    Open eerst de G1-simulator met die sessiecode en houd zijn venster zichtbaar.
#    De tekens komen uit je laptopcamera (--cam 1 voor een andere camera, --robot-camera
#    voor het camerabeeld van de sessie); de gebaren gaan naar de simulator, en naar de
#    echte G1 als de simulatorpagina met hem verbonden is (kaart "Real G1").
#
# De robot moet al STAAN (lock stand 4 of walk 200) voor je start: gebaren werken niet
# als hij zit. Het script stuurt alleen armgebaren, nooit een andere modus.
import json
import re
import time

try:
    import robot                  # Terminal van de simulatorpagina (Python in de browser)
    IN_SIM = True
except ImportError:
    IN_SIM = False                # laptop: MediaPipe en OpenCV in Python

# ---------- instellingen voor de simulator ----------
REAL_ROBOT   = True    # True: echte G1 verbonden in de kaart "Real G1"
CAMERA       = "robot"  # "robot" = camera van de echte G1 (vink "Show the robot's camera" aan), "webcam" = laptopcamera

# ---------- welk teken doet wat ----------
# naam van het teken -> (tekst op het scherm, [nummers van armgebaren], api_id 7106)
# Antwoordt de robot 7402 (dat gebaar bestaat niet op deze G1), dan neemt het script
# meteen het volgende nummer uit de lijst en onthoudt dat het eerste niet bestaat.
# Op onze G1 getest (2026-12-10): 15, 17, 18, 22, 26 werken; 20 (Arm heart) en 21 (Right heart) geven 7402.
SIGNS = {
    "hand_omhoog":  ("Hallo!", [26]),                      # High wave
    "beide_handen": ("Handen omhoog", [15]),               # Hands up
    "Thumb_Up":     ("Klappen", [17]),                     # Clap
    "Victory":      ("Handshake", [27, 25, 23, 24, 12]),   # Handshake, Face wave, Right hand up, X-ray, Left kiss
    "Thumb_Down":   ("Nee", [22]),                         # Reject
    "ILoveYou":     ("High five", [18]),                   # High five
}
NAMES = {12: "Left kiss", 15: "Hands up", 17: "Clap", 18: "High five", 19: "Hug", 20: "Arm heart",
         21: "Right heart", 22: "Reject", 23: "Right hand up", 24: "X-ray", 25: "Face wave",
         26: "High wave", 27: "Handshake", 99: "Release"}
RELEASE = 99            # armen terug naar beneden
HELD = {15, 19, 20, 21} # gebaren die de robot vasthoudt tot Release; de andere stoppen vanzelf
WINDOW = 8              # de laatste 8 beelden bekijken ...
VOTES = 5               # ... en minstens 5 keer hetzelfde teken = echt bedoeld (een beeld missen mag)
HOLD_TIME = 3.0         # s: vastgehouden gebaar (HELD), dan Release
RELEASE_TIME = 2.0      # s: zo lang zakken de armen na Release
GESTURE_TIME = 3.0      # s: dan mag het volgende teken; is de robot nog bezig (7400), dan probeert
                        #    het script opnieuw tot hij klaar is
MIN_SCORE = 0.6         # zekerheid van de handgebaar-herkenning
BUSY_RETRIES = 8        # robot nog bezig (7400 ARMSDK_OCCUPIED, 7401): zo vaak opnieuw, 1 s ertussen

ARM_TOPIC = "rt/api/arm/request"
POSE_MODEL = "pose_landmarker_full.task"   # "full" is nauwkeuriger dan "lite" (iets trager)
MODELS = {
    "pose_landmarker_full.task":
        "https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_full/float16/latest/pose_landmarker_full.task",
    "gesture_recognizer.task":
        "https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/latest/gesture_recognizer.task",
}


# ---------- teken herkennen (zelfde op laptop en in de simulator) ----------
# Pose-landmarks van MediaPipe (33 punten): 0 neus, 11/12 schouders, 13/14 ellebogen,
# 15/16 polsen, 19/20 wijsvingers, 23/24 heupen (links/rechts van de persoon).
NOSE, L_SHOULDER, R_SHOULDER, L_ELBOW, R_ELBOW, L_WRIST, R_WRIST = 0, 11, 12, 13, 14, 15, 16
L_INDEX, R_INDEX, L_HIP, R_HIP = 19, 20, 23, 24


def read_sign(points, hands):
    """points: 33 x (x, y, zichtbaarheid) van het lichaam, of None (niemand in beeld).
    hands: per hand (naam van het handgebaar, zekerheid, x, y van de pols).
    Geeft de naam van het teken in beeld, of None.
    Alles in beeldcoördinaten 0..1, y loopt naar beneden."""
    if not points:
        return None                                          # geen persoon: geen teken (ook geen handgebaar)
    seen = lambda i, v=0.5: points[i][2] > v
    if not (seen(L_SHOULDER) and seen(R_SHOULDER) and seen(NOSE)):
        return None                                          # bovenlichaam niet goed in beeld
    nose = points[NOSE]
    ls, rs = points[L_SHOULDER], points[R_SHOULDER]
    unit = max(((ls[0] - rs[0]) ** 2 + (ls[1] - rs[1]) ** 2) ** 0.5, 0.03)   # schouderbreedte
    mid_x = (ls[0] + rs[0]) / 2
    shoulder_y = (ls[1] + rs[1]) / 2

    def up(shoulder, elbow, wrist, index):
        """Arm echt omhoog: pols en vingers boven de neus, pols boven de elleboog,
        en de elleboog hangt niet (een hand voor je gezicht telt dus niet)."""
        if not seen(wrist):
            return False
        s, e, w, f = points[shoulder], points[elbow], points[wrist], points[index]
        top = min(w[1], f[1]) if f[2] > 0.3 else w[1]
        return (w[1] < nose[1] - 0.1 * unit and top < nose[1] - 0.2 * unit
                and w[1] < e[1] and e[1] < s[1] + 0.6 * unit)

    left = up(L_SHOULDER, L_ELBOW, L_WRIST, L_INDEX)
    right = up(R_SHOULDER, R_ELBOW, R_WRIST, R_INDEX)
    if left and right:
        return "beide_handen"
    if left or right:
        return "hand_omhoog"

    # Handgebaar: alleen een hand voor het lichaam, tussen de schouders en de heupen
    hips = [points[i][1] for i in (L_HIP, R_HIP) if seen(i, 0.3)]
    bottom = max(hips) if hips else shoulder_y + 3 * unit
    best = None
    for name, score, x, y in hands or []:
        if name not in SIGNS or score < MIN_SCORE:
            continue
        if not (nose[1] < y < bottom + 0.5 * unit and abs(x - mid_x) < 1.5 * unit):
            continue                                         # hand niet voor het lichaam (iemand anders?)
        if best is None or score > best[1]:
            best = (name, score)
    return best[0] if best else None


class Reaction:
    """Beslist wanneer de robot een gebaar doet. Een teken telt als het minstens VOTES
    keer in de laatste WINDOW beelden staat (een beeld zonder herkenning breekt het niet).
    send(data) stuurt een armgebaar en geeft de antwoordcode van de robot (0 = goed).
    wait(s) wacht zonder de browser te blokkeren."""

    def __init__(self, send, wait):
        self.send, self.wait = send, wait
        self.recent = []                                     # laatste WINDOW tekens (of None)
        self.release_at, self.free_at = None, 0.0
        self.status = "klaar: toon een teken"

    def vote(self):
        """(teken, aantal) dat het vaakst in de laatste beelden staat."""
        best, n = None, 0
        for s in set(self.recent) - {None}:
            c = self.recent.count(s)
            if c > n:
                best, n = s, c
        return best, n

    def play(self, data):
        """Stuur het gebaar. Weigert de robot (nog bezig met het vorige gebaar), dan opnieuw."""
        code = self.send(data)
        for _ in range(BUSY_RETRIES):
            if code not in (7400, 7401):                     # alleen "nog bezig" opnieuw proberen
                break
            print(f"  robot nog bezig (code {code}): gebaar {data} opnieuw")
            if code == 7401:                                 # een vastgehouden gebaar blokkeert het
                self.send(RELEASE)
                self.wait(1.5)
            else:
                self.wait(1.0)
            code = self.send(data)
        return code

    def step(self, sign, now):
        self.recent = (self.recent + [sign])[-WINDOW:]
        if self.release_at and now >= self.release_at:      # vastgehouden gebaar klaar: armen terug
            self.send(RELEASE)
            self.release_at = None
            self.status = "armen terug ..."
        if self.release_at or now < self.free_at:
            return
        self.status = "klaar: toon een teken"
        best, n = self.vote()
        if best and n >= VOTES:
            text, ids = SIGNS[best]
            print(f"teken herkend: {best} -> {text}")
            for data in list(ids):
                print(f"  gebaar {data} ({NAMES.get(data, '?')})")
                code = self.play(data)
                if code == 7402 and len(ids) > 1:           # bestaat niet: volgende uit de lijst, en onthouden
                    ids.remove(data)
                    print(f"  ! {NAMES.get(data, data)} bestaat niet op deze G1 (7402): volgende uit de lijst")
                    continue
                break
            now = time.monotonic()                           # play() kan even geduurd hebben
            self.recent = []
            if code in (7402, 7404):                         # niets gebeurd: meteen klaar voor een volgend teken
                print(f"  ! gebaar {data}: " + (
                    "bestaat niet op deze G1 (7402): kies een ander nummer in SIGNS" if code == 7402 else
                    "robot niet in de juiste modus (7404): staat hij rechtop (4 of 200)?"))
                self.free_at = now + 0.5
                return
            if code == -1:                                   # te laat antwoord: hij doet het meestal wel
                print("  (geen antwoord binnen 5 s: de robot doet het gebaar waarschijnlijk nog)")
            elif code not in (0, None):
                print(f"  ! gebaar {data} geweigerd, code {code}")
            if data in HELD:
                self.release_at = now + HOLD_TIME
                self.free_at = self.release_at + RELEASE_TIME
            else:                                            # stopt vanzelf: geen Release sturen
                self.free_at = now + GESTURE_TIME
            self.status = f"robot doet: {text}"

    def label(self):
        best, n = self.vote()
        text = SIGNS[best][0] if best else "-"
        return f"teken: {text}  ({n}/{VOTES})"


# =====================================================================
#  SIMULATOR: camera en MediaPipe in de browser (JavaScript), de beslissing
#  en de commando's in Python (robot.webrtc)
# =====================================================================
MP_JS = "https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.14"

BROWSER_CODE = r"""
(() => {
  if (window.g1Tekens) { try { window.g1Tekens.stop(); } catch (e) {} }
  const S = { status: "laden", quit: false, text: ["", ""], pose: null, gest: null,
              video: null, stream: null, camera: "webcam", lastTime: -1, lastTs: 0,
              box: null, canvas: null, answers: [], observer: null };

  // robot.webrtc geeft bij de echte G1 meteen "code 0" (alleen: verstuurd). Het echte antwoord
  // van de robot verschijnt later in het logboek van de kaart Real G1: "real G1 ← 7106: code 7400".
  function watchRealLog() {
    const log = document.querySelector(".rtc-log");
    if (!log || S.observer) return;
    S.observer = new MutationObserver(list => {
      for (const m of list) for (const n of m.addedNodes) {
        const t = (n.textContent || "").trim();
        if (/^real G1 ← /.test(t)) S.answers.push(t);
      }
    });
    S.observer.observe(log, { childList: true });
  }

  // Bestand uit de cache van de browser; de eerste keer van internet (3 pogingen) en dan bewaard.
  // Zo werkt het ook als de laptop op de wifi van de robot zit, zonder internet.
  async function cached(url, type) {
    const cache = await caches.open("g1-tekens");
    let r = await cache.match(url);
    if (!r) {
      let err;
      for (let i = 0; i < 3 && !r; i++) {
        try {
          const f = await fetch(url);
          if (!f.ok) throw new Error(f.status + " " + url);
          await cache.put(url, f.clone());
          r = f;
        } catch (e) {
          err = e;
          S.status = "MediaPipe laden: internet? opnieuw proberen (" + (i + 1) + "/3)";
          await new Promise(res => setTimeout(res, 2000));
        }
      }
      if (!r) throw new Error((err && err.message) + " bij " + url.split("/").pop());
    }
    return URL.createObjectURL(new Blob([await r.blob()], { type }));
  }

  async function make(cls, fileset, opts, url) {
    const buffer = new Uint8Array(await (await fetch(await cached(url, "application/octet-stream"))).arrayBuffer());
    try {
      return await cls.createFromOptions(fileset, { ...opts, baseOptions: { modelAssetBuffer: buffer, delegate: "GPU" } });
    } catch (e) {
      return await cls.createFromOptions(fileset, { ...opts, baseOptions: { modelAssetBuffer: buffer, delegate: "CPU" } });
    }
  }

  function overlay() {
    const box = document.createElement("div");
    box.style.cssText = "position:fixed;top:12px;right:12px;z-index:99999;background:#000;" +
      "border-radius:8px;overflow:hidden;box-shadow:0 2px 12px rgba(0,0,0,.5)";
    const cv = document.createElement("canvas");
    cv.width = 400; cv.height = 300; cv.style.display = "block";
    const btn = document.createElement("button");
    btn.textContent = "Stop";
    btn.style.cssText = "position:absolute;bottom:8px;right:8px;padding:4px 12px;font:bold 14px sans-serif;" +
      "border:0;border-radius:6px;background:#cc3434;color:#fff;cursor:pointer";
    btn.onclick = () => { S.quit = true; };
    box.append(cv, btn);
    document.body.append(box);
    S.box = box; S.canvas = cv;
  }

  function sourceVideo() {
    if (S.camera === "webcam") return S.video;
    return [...document.querySelectorAll("video")].find(v => v !== S.video && v.videoWidth > 0) || null;
  }

  const ANALYSE_WIDTH = 640;
  // lijnen van het skelet (bovenlichaam) en van de hand
  const BODY = [[11, 12], [11, 13], [13, 15], [12, 14], [14, 16], [15, 19], [16, 20], [11, 23], [12, 24], [23, 24]];
  const HAND = [[0, 1], [1, 2], [2, 3], [3, 4], [0, 5], [5, 6], [6, 7], [7, 8], [5, 9], [9, 10], [10, 11], [11, 12],
                [9, 13], [13, 14], [14, 15], [15, 16], [13, 17], [0, 17], [17, 18], [18, 19], [19, 20]];

  function lines(ctx, pts, pairs, w, h, color, minVis) {
    ctx.strokeStyle = color; ctx.lineWidth = 2;
    for (const [a, b] of pairs) {
      const p = pts[a], q = pts[b];
      if ((p.visibility ?? 1) < minVis || (q.visibility ?? 1) < minVis) continue;
      ctx.beginPath(); ctx.moveTo(p.x * w, p.y * h); ctx.lineTo(q.x * w, q.y * h); ctx.stroke();
    }
  }

  function draw(v, body, hands) {
    const c = S.canvas, ctx = c.getContext("2d");
    c.height = Math.round(c.width * v.videoHeight / v.videoWidth);
    const w = c.width, h = c.height;
    ctx.save();
    if (S.camera === "webcam") { ctx.translate(w, 0); ctx.scale(-1, 1); }   // spiegelbeeld
    ctx.drawImage(v, 0, 0, w, h);
    if (body) {
      lines(ctx, body, BODY, w, h, "#0f0", 0.5);
      ctx.fillStyle = "#0f0";
      for (const p of body) {
        if ((p.visibility ?? 1) < 0.5) continue;
        ctx.beginPath(); ctx.arc(p.x * w, p.y * h, 3, 0, 7); ctx.fill();
      }
    }
    for (const hand of hands || []) {
      lines(ctx, hand, HAND, w, h, "#0ff", 0);
      ctx.fillStyle = "#0ff";
      for (const p of hand) { ctx.beginPath(); ctx.arc(p.x * w, p.y * h, 2, 0, 7); ctx.fill(); }
    }
    ctx.restore();
    ctx.font = "bold 16px sans-serif";
    ctx.fillStyle = "#000"; ctx.fillRect(0, 0, c.width, 52);
    ctx.fillStyle = "#ff0"; ctx.fillText(S.text[0], 8, 21);
    ctx.fillStyle = "#fff"; ctx.fillText(S.text[1], 8, 44);
  }

  window.g1Tekens = {
    async start(camera, base, poseModel, gestureModel) {
      try {
        S.camera = camera;
        overlay();
        if (camera === "webcam") {
          S.status = "webcam openen (geef toestemming)";
          S.stream = await navigator.mediaDevices.getUserMedia({ video: { width: 640, height: 480 }, audio: false });
          const v = document.createElement("video");
          v.muted = true; v.playsInline = true; v.srcObject = S.stream;
          await v.play();
          S.video = v;
        }
        S.status = "MediaPipe laden";
        const mp = await import(await cached(base + "/vision_bundle.mjs", "text/javascript"));
        const fileset = {
          wasmLoaderPath: await cached(base + "/wasm/vision_wasm_internal.js", "text/javascript"),
          wasmBinaryPath: await cached(base + "/wasm/vision_wasm_internal.wasm", "application/wasm"),
        };
        S.pose = await make(mp.PoseLandmarker, fileset, { runningMode: "VIDEO", numPoses: 1 }, poseModel);
        S.gest = await make(mp.GestureRecognizer, fileset, { runningMode: "VIDEO", numHands: 2 }, gestureModel);
        S.status = "ready";
      } catch (e) {
        S.status = "error: " + ((e && e.message) || e);
      }
    },
    realConnected() {
      return [...document.querySelectorAll("p")].some(p => /^Connected to the G1/.test(p.textContent.trim()));
    },
    realClear() { watchRealLog(); S.answers = []; },
    realAnswer() { return S.answers.length ? S.answers.shift() : ""; },
    status() { return S.status; },
    quit() { return S.quit; },
    text(a, b) { S.text = [a, b]; },
    detect() {
      const v = sourceVideo();
      if (!v || v.readyState < 2 || !v.videoWidth) return JSON.stringify({ fresh: false, video: false });
      if (v.currentTime === S.lastTime) return JSON.stringify({ fresh: false, video: true });
      S.lastTime = v.currentTime;
      let ts = performance.now();
      if (ts <= S.lastTs) ts = S.lastTs + 1;                 // MediaPipe wil een stijgende tijd
      S.lastTs = ts;
      // verkleind beeld (640 breed): even nauwkeurig voor een persoon op 1-3 m, en veel sneller
      const k = Math.min(1, ANALYSE_WIDTH / v.videoWidth);
      if (!S.small) S.small = document.createElement("canvas");
      S.small.width = Math.round(v.videoWidth * k); S.small.height = Math.round(v.videoHeight * k);
      S.small.getContext("2d").drawImage(v, 0, 0, S.small.width, S.small.height);
      const p = S.pose.detectForVideo(S.small, ts);
      const g = S.gest.recognizeForVideo(S.small, ts);
      const lm = p.landmarks && p.landmarks[0];
      const pts = lm ? lm.map(q => [q.x, q.y, q.visibility ?? 1]) : null;      // alle 33 punten
      const hands = (g.gestures || []).map((cats, i) => {                     // per hand: gebaar + pols
        const wrist = g.landmarks[i][0];
        return [cats[0].categoryName, cats[0].score, wrist.x, wrist.y];
      });
      draw(v, lm, g.landmarks);
      return JSON.stringify({ fresh: true, video: true, pose: pts, hands });
    },
    stop() {
      if (S.stream) S.stream.getTracks().forEach(t => t.stop());
      if (S.box) S.box.remove();
      try { if (S.pose) S.pose.close(); if (S.gest) S.gest.close(); } catch (e) {}
      if (S.observer) S.observer.disconnect();
      S.stream = S.box = S.pose = S.gest = S.observer = null;
    },
  };
})();
"""


def code_of(answer):
    return answer.get("code") if isinstance(answer, dict) else None


PAGE = None             # window.g1Tekens, gezet door main_sim
ANSWER_WAIT = 6.0       # s wachten op het antwoord van de echte G1 (de kaart geeft na 5 s code -1)


def sim_gesture(data):
    """Armgebaar via robot.webrtc; geeft de antwoordcode van de robot (0 = goed).
    Bij de echte G1 het echte antwoord uit het logboek van de kaart Real G1."""
    real = PAGE is not None and PAGE.realConnected()
    if real:
        PAGE.realClear()
    code = code_of(robot.webrtc(ARM_TOPIC, 7106, {"data": data}))
    if not real:
        print(f"  -> gebaar {data}, antwoord van de simulator: code {code}")
        return code
    end = time.monotonic() + ANSWER_WAIT
    while time.monotonic() < end:
        line = PAGE.realAnswer()
        if "← 7106:" in line:
            m = re.search(r"code (-?\d+)", line)
            code = int(m.group(1)) if m else None
            print(f"  -> gebaar {data}, echte G1: {line.split(': ', 1)[-1]}")
            return code
        robot.wait(0.05)
    print(f"  -> gebaar {data}, echte G1: geen antwoord in {ANSWER_WAIT:.0f} s")
    return -1


def sim_load_browser_code():
    import js
    try:
        js.eval(BROWSER_CODE)
    except Exception:                                        # eval niet toegelaten: via een <script>
        tag = js.document.createElement("script")
        tag.textContent = BROWSER_CODE
        js.document.head.appendChild(tag)
    return js.window.g1Tekens


def main_sim():
    camera = CAMERA or ("robot" if REAL_ROBOT else "webcam")
    if camera == "robot" and not REAL_ROBOT:
        print("! de camera van de gesimuleerde robot ziet jou niet: CAMERA = 'webcam' gebruikt")
        camera = "webcam"

    global PAGE
    page = PAGE = sim_load_browser_code()
    page.start(camera, MP_JS, MODELS[POSE_MODEL], MODELS["gesture_recognizer.task"])
    shown, end = None, time.monotonic() + 60
    while page.status() != "ready":                          # webcam en modellen laden in de browser
        status = page.status()
        if status.startswith("error"):
            print("! " + status)
            print("  webcam: toestemming gegeven? 'Failed to fetch': geen internet. Start het script een keer"
                  " met internet (bv. voor je naar de wifi van de robot gaat): daarna bewaart de browser MediaPipe.")
            page.stop()
            return
        if status != shown:
            print(status + " ...")
            shown = status
        if time.monotonic() > end:
            print("! na 60 s nog niet klaar: " + status)
            page.stop()
            return
        robot.wait(0.2)                                      # geeft de browser tijd (time.sleep blokkeert hem)

    print(f"klaar: toon een teken voor de {'laptopcamera' if camera == 'webcam' else 'camera van de robot'}")
    react = Reaction(sim_gesture, robot.wait)
    no_video_since = time.monotonic()
    try:
        while not page.quit():
            r = json.loads(page.detect())
            if not r["fresh"]:
                if not r["video"] and time.monotonic() - no_video_since > 20:
                    print("! na 20 s nog geen camerabeeld"
                          + (": vink 'Show the robot's camera' aan in de kaart Real G1" if camera == "robot" else ""))
                    no_video_since = time.monotonic()
                robot.wait(0.03)
                continue
            no_video_since = time.monotonic()
            sign = read_sign(r["pose"], r["hands"])
            react.step(sign, time.monotonic())
            page.text(react.label(), react.status)
            robot.wait(0.01)
    finally:
        sim_gesture(RELEASE)                                 # nooit met de armen in de lucht stoppen
        page.stop()
        print("gestopt")


# =====================================================================
#  LAPTOP: rechtstreeks met de echte G1 (unitree_webrtc_connect) of de webcam
# =====================================================================
if not IN_SIM:
    import argparse
    import asyncio
    import os
    import threading
    import urllib.request

    import cv2
    import mediapipe as mp
    import numpy as np
    from mediapipe.tasks import python as mp_tasks
    from mediapipe.tasks.python import vision

    def model(name):
        """Download het MediaPipe-model de eerste keer en geef het pad terug."""
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), name)
        if not os.path.exists(path):
            print(f"model {name} downloaden ...")
            urllib.request.urlretrieve(MODELS[name], path)
        return path

    class Robot:
        """Eén WebRTC-verbinding met de G1: camerabeeld binnen, commando's buiten."""

        def __init__(self, ip, key, ap):
            from unitree_webrtc_connect.webrtc_driver import UnitreeWebRTCConnection, WebRTCConnectionMethod
            if ap:
                self.conn = UnitreeWebRTCConnection(WebRTCConnectionMethod.LocalAP, aes_128_key=key)
            else:
                self.conn = UnitreeWebRTCConnection(WebRTCConnectionMethod.LocalSTA, ip=ip, aes_128_key=key)
            self.frame = None
            self.error = None
            self.loop = asyncio.new_event_loop()
            threading.Thread(target=self._run, daemon=True).start()

        def _run(self):
            asyncio.set_event_loop(self.loop)

            async def on_video(track):
                while True:
                    f = await track.recv()
                    self.frame = f.to_ndarray(format="bgr24")      # alleen het nieuwste beeld bijhouden

            async def setup():
                try:
                    await self.conn.connect()
                    self.conn.video.switchVideoChannel(True)
                    self.conn.video.add_track_callback(on_video)
                    print("verbonden met de G1")
                except Exception as e:                              # verkeerd IP, sleutel, app nog open ...
                    self.error = e

            self.loop.run_until_complete(setup())
            self.loop.run_forever()

        def read(self):
            return self.frame

        def gesture(self, data):
            """Stuur het armgebaar en wacht op het antwoord; geeft de code (0 = goed) of None."""
            try:
                req = self.conn.datachannel.pub_sub.publish_request_new(
                    ARM_TOPIC, {"api_id": 7106, "parameter": {"data": data}})
                answer = asyncio.run_coroutine_threadsafe(req, self.loop).result(5)
            except Exception as e:                                  # niet verbonden of geen antwoord
                print(f"  -> gebaar {data}: geen antwoord ({e})")
                return None
            code = None
            try:                                                    # zoals pc_robot.py
                d = answer.get("data", answer)
                if isinstance(d, str):
                    d = json.loads(d)
                code = d["header"]["status"]["code"]
            except Exception:
                pass
            print(f"  -> gebaar {data}, antwoord van de robot: code {code}")
            return code

        def close(self):
            self.loop.call_soon_threadsafe(self.loop.stop)

    class Webcam:
        """Zelfde interface als Robot, maar met je laptopcamera en zonder robot: om te testen."""

        def __init__(self, index):
            self.cap = cv2.VideoCapture(index)
            self.error = None if self.cap.isOpened() else RuntimeError("geen webcam gevonden")

        def read(self):
            ok, img = self.cap.read()
            return cv2.flip(img, 1) if ok else None               # spiegelbeeld, zoals een spiegel

        def gesture(self, data):
            print(f"(test) robot zou nu gebaar {data} doen")
            return 0

        def close(self):
            self.cap.release()

    class Session:
        """Via de website-API van de simulator (https://robotics.dinno.be/api.html): het
        camerabeeld komt van de laptopcamera (of van de sessie, met --robot-camera), de
        gebaren gaan naar de open simulatorpagina met die sessiecode. Is die pagina verbonden
        met de echte G1 (kaart "Real G1"), dan doet de echte robot het gebaar ook."""

        API = "https://robotics.dinno.be/api/index.php"

        def __init__(self, code, cam_index, robot_camera):
            self.code = code.strip().upper()
            self.robot_camera = robot_camera
            self.error = None
            self.next = 0
            self.cap = None
            try:
                state = self._get("state", since=0)
            except Exception as e:
                self.error = RuntimeError(f"website-API niet bereikbaar ({e})")
                return
            if not state.get("active"):
                self.error = RuntimeError(f"sessie {self.code} niet actief: open de simulator met die code"
                                          " en houd het venster zichtbaar")
                return
            self.next = state.get("next", 0)
            robot_id = (state.get("info") or {}).get("robot")
            if robot_id != "g1":
                self.error = RuntimeError(f"sessie {self.code} is geen G1 maar '{robot_id}'")
                return
            real = self._real(state)
            print(f"verbonden met sessie {self.code} (G1-simulator)"
                  + (f", ook met de echte G1 ({real.get('ip')}, doel: {real.get('target')})" if self._real_on(real) else ""))
            if not robot_camera:
                self.cap = cv2.VideoCapture(cam_index)
                if not self.cap.isOpened():
                    self.error = RuntimeError("geen webcam gevonden")

        def _get(self, r, **query):
            q = "&".join(f"{k}={v}" for k, v in query.items())
            url = f"{self.API}?r={r}&session={self.code}" + (f"&{q}" if q else "")
            with urllib.request.urlopen(url, timeout=5) as resp:
                return json.loads(resp.read()) if r != "frame" else resp.read()

        def _post(self, body):
            req = urllib.request.Request(f"{self.API}?r=command&session={self.code}",
                                         data=json.dumps(body).encode(), method="POST",
                                         headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=5) as resp:
                return json.loads(resp.read())

        @staticmethod
        def _real(state):
            return ((state.get("obs") or {}).get("extra") or {}).get("real") or {}

        @staticmethod
        def _real_on(real):
            return real.get("connected") and real.get("target") in ("both", "real")

        def read(self):
            if self.cap is not None:
                ok, img = self.cap.read()
                return cv2.flip(img, 1) if ok else None           # spiegelbeeld, zoals een spiegel
            try:
                jpeg = self._get("frame", fps=10, width=640)
            except Exception:                                     # 404: nog geen beeld
                return None
            return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)

        def gesture(self, data):
            """Stuur het armgebaar via de API; geeft de antwoordcode (0 = goed). Is de echte G1
            verbonden, dan telt zijn antwoord (uit obs.extra.real.last), anders dat van de simulator."""
            try:
                before = self._real(self._get("state", since=self.next)).get("last")
                self._post({"action": {"webrtc": {"topic": ARM_TOPIC, "api_id": 7106,
                                                  "parameter": {"data": data}}}})
            except Exception as e:
                print(f"  -> gebaar {data}: niet verstuurd ({e})")
                return None
            sim_code, end = None, time.monotonic() + ANSWER_WAIT
            while time.monotonic() < end:
                try:
                    state = self._get("state", since=self.next)
                except Exception:
                    time.sleep(0.2)
                    continue
                self.next = state.get("next", self.next)
                for ev in state.get("events") or []:
                    if ev.get("type") == "webrtc" and ev.get("api_id") == 7106:
                        sim_code = ev.get("code")
                real = self._real(state)
                if not self._real_on(real):
                    if sim_code is not None:
                        print(f"  -> gebaar {data}, antwoord van de simulator: code {sim_code}")
                        return sim_code
                else:
                    last = real.get("last") or []
                    if last != before and last and last[0].get("api_id") == 7106:
                        code = last[0].get("code")
                        extra = f" ({last[0]['data']})" if last[0].get("data") else ""
                        print(f"  -> gebaar {data}, echte G1: code {code}{extra}"
                              + (f" | simulator: code {sim_code}" if sim_code is not None else ""))
                        return code
                time.sleep(0.15)
            if sim_code is not None:
                print(f"  -> gebaar {data}, simulator: code {sim_code}; echte G1: geen antwoord in {ANSWER_WAIT:.0f} s")
                return -1
            print(f"  -> gebaar {data}: geen antwoord in {ANSWER_WAIT:.0f} s (simulatorvenster zichtbaar?)")
            return -1

        def close(self):
            if self.cap is not None:
                self.cap.release()

    def draw(img, points, react):
        h, w = img.shape[:2]
        for x, y, vis in points or []:
            if vis > 0.5:
                cv2.circle(img, (int(x * w), int(y * h)), 4, (0, 255, 0), -1)
        cv2.putText(img, react.label(), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        cv2.putText(img, react.status, (10, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)

    def main_pc():
        ap = argparse.ArgumentParser(description="G1 reageert op tekens voor zijn camera")
        ap.add_argument("--ip", default=os.environ.get("UNITREE_ROBOT_IP", "192.168.123.161"))
        ap.add_argument("--key", default=os.environ.get("UNITREE_AES_128_KEY"),
                        help="AES-128-sleutel, nodig vanaf G1-firmware 1.5.1")
        ap.add_argument("--ap", action="store_true", help="verbinden via de eigen wifi (hotspot) van de robot")
        ap.add_argument("--webcam", nargs="?", const=0, type=int, help="testen met de laptopcamera, zonder robot")
        ap.add_argument("--session", help="sessiecode van de simulator (website-API, robotics.dinno.be/api.html)")
        ap.add_argument("--cam", type=int, default=0, help="met --session: nummer van de laptopcamera (standaard 0)")
        ap.add_argument("--robot-camera", action="store_true",
                        help="met --session: het camerabeeld van de sessie gebruiken in plaats van de laptopcamera")
        args = ap.parse_args()

        pose = vision.PoseLandmarker.create_from_options(vision.PoseLandmarkerOptions(
            base_options=mp_tasks.BaseOptions(model_asset_path=model(POSE_MODEL)),
            running_mode=vision.RunningMode.VIDEO, num_poses=1))
        hands = vision.GestureRecognizer.create_from_options(vision.GestureRecognizerOptions(
            base_options=mp_tasks.BaseOptions(model_asset_path=model("gesture_recognizer.task")),
            running_mode=vision.RunningMode.VIDEO, num_hands=2))

        if args.session:
            source = Session(args.session, args.cam, args.robot_camera)
        elif args.webcam is not None:
            source = Webcam(args.webcam)
        else:
            source = Robot(args.ip, args.key, args.ap)
        react = Reaction(source.gesture, time.sleep)

        t0 = time.monotonic()
        last_ts = -1
        try:
            while True:
                if source.error:
                    print("verbinding mislukt:", source.error)
                    break
                img = source.read()
                if img is None:
                    if time.monotonic() - t0 > 20:
                        print("na 20 s nog geen camerabeeld: zie de tips in de uitleg")
                        break
                    time.sleep(0.05)
                    continue

                ts = int((time.monotonic() - t0) * 1000)          # MediaPipe wil een stijgende tijd in ms
                if ts <= last_ts:
                    ts = last_ts + 1
                last_ts = ts
                rgb = mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
                pose_result = pose.detect_for_video(rgb, ts)
                gesture_result = hands.recognize_for_video(rgb, ts)

                points = None
                if pose_result.pose_landmarks:
                    lm = pose_result.pose_landmarks[0]
                    points = [(q.x, q.y, q.visibility) for q in lm]            # alle 33 punten
                hand_signs = [(cats[0].category_name, cats[0].score,             # per hand: gebaar + pols
                               gesture_result.hand_landmarks[i][0].x, gesture_result.hand_landmarks[i][0].y)
                              for i, cats in enumerate(gesture_result.gestures)]

                react.step(read_sign(points, hand_signs), time.monotonic())
                draw(img, points, react)
                cv2.imshow("G1 tekens (q = stoppen)", img)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
        finally:
            source.gesture(RELEASE)                               # nooit met de armen in de lucht stoppen
            time.sleep(0.5)
            source.close()
            cv2.destroyAllWindows()


if __name__ == "__main__":
    if IN_SIM:
        main_sim()
    else:
        main_pc()
