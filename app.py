#!/usr/bin/env python3
"""
ARM VISION - live camera app for the robotic arm (Raspberry Pi 5)

Open in a browser on the laptop:   http://<address of the Pi>:8000

  * Live video from the arm's camera with real-time object detection
    (YOLO: cup, bottle, phone, apple, scissors, ... 80 everyday objects)
  * Optional "any object" detection: snapshot the empty table once, then
    anything new on it is found too, even things YOLO doesn't know
  * Click an object (or its button, or type its name) -> the arm picks it up,
    lifts it, shows it, puts it back
  * Joint sliders + gesture buttons to drive the arm by hand
  * TEACH mode: show the arm how to grab at a few spots, all in the browser

Run:   source ~/armenv/bin/activate && python3 app.py
Stop:  Ctrl+C  (the arm is told to stop)
"""

import json
import math
import os
import threading
import time
from collections import deque

import cv2
import numpy as np
import serial
from flask import Flask, Response, jsonify, request

# ============================== settings ==============================
SERIAL_PORT = "/dev/ttyUSB0"
BAUD = 115200
WEB_PORT = 8000

FRAME_W, FRAME_H = 1280, 720      # camera picture size
STREAM_W = 960                    # width of the video sent to the browser
JPEG_QUALITY = 70

MODEL_CANDIDATES = ["yolo11n_ncnn_model", "yolo11n.pt"]   # first one found is used
YOLO_IMGSZ = 320                  # smaller = faster, bigger = sees small things better
YOLO_CONF = 0.40
NOT_PICKABLE = {"person", "dining table", "bed", "couch", "chair", "tv", "laptop",
                "refrigerator", "oven", "sink", "toilet", "car", "bus", "truck"}

DIFF_THRESHOLD = 40               # "any object" detector sensitivity
MIN_AREA = 900                    # ignore blobs smaller than this (pixels)

GRIP_OPEN = 10
SHOW_HOLD_S = 2.0
FAR_WARNING_PX = 180              # refuse picks far outside the taught area

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_FILE = os.path.join(HERE, "pick_calib.json")
BG_FILE = os.path.join(HERE, "background.png")

JOINTS = ["base", "shoulder", "upper", "elbow", "wrist", "grip"]
SHORT = {"base": "b", "shoulder": "s", "upper": "u", "elbow": "e", "wrist": "w", "grip": "g"}
LIMITS = {"base": (0, 180), "shoulder": (40, 160), "upper": (15, 150),
          "elbow": (0, 180), "wrist": (0, 180), "grip": (10, 70)}


# ============================== calibration ==============================
calib_lock = threading.Lock()


def load_calib():
    if os.path.exists(CALIB_FILE):
        with open(CALIB_FILE) as f:
            c = json.load(f)
    else:
        c = {}
    c.setdefault("camera", None)
    c.setdefault("carry", None)
    c.setdefault("show", None)
    c.setdefault("points", [])
    c.setdefault("frame", [FRAME_W, FRAME_H])
    return c


def save_calib(c):
    with open(CALIB_FILE, "w") as f:
        json.dump(c, f, indent=2)


CALIB = load_calib()


def calib_points_scaled():
    """Taught points in the current frame size (in case an older file used another size)."""
    fw, fh = CALIB.get("frame", [FRAME_W, FRAME_H])
    sx, sy = FRAME_W / fw, FRAME_H / fh
    return [{"px": [p["px"][0] * sx, p["px"][1] * sy], "pose": p["pose"]} for p in CALIB["points"]]


def interpolate(points, x, y):
    dists = [math.hypot(p["px"][0] - x, p["px"][1] - y) for p in points]
    nearest = min(dists)
    if nearest < 1:
        return dict(points[dists.index(nearest)]["pose"]), nearest
    w = [1.0 / (d * d) for d in dists]
    tot = sum(w)
    return {j: sum(wi * p["pose"][j] for wi, p in zip(w, points)) / tot for j in JOINTS}, nearest


def calib_ready():
    return bool(CALIB["carry"] and CALIB["show"] and len(CALIB["points"]) >= 3)


# ============================== camera ==============================
class CameraThread(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        from picamera2 import Picamera2
        self.cam = Picamera2()
        cfg = self.cam.create_video_configuration(
            main={"size": (FRAME_W, FRAME_H), "format": "RGB888"}, buffer_count=4)
        self.cam.configure(cfg)
        self.cam.start()
        time.sleep(1.0)
        if CALIB.get("camera"):
            self.apply(CALIB["camera"])
        else:
            self.continuous_focus()
        self.lock = threading.Lock()
        self.frame = None
        self.fps = 0.0
        self.running = True

    def continuous_focus(self):
        try:
            from libcamera import controls
            self.cam.set_controls({"AfMode": controls.AfModeEnum.Continuous})
        except Exception:
            pass

    def apply(self, s):
        ctrl = {"AeEnable": False, "AwbEnable": False,
                "ExposureTime": int(s["ExposureTime"]),
                "AnalogueGain": float(s["AnalogueGain"]),
                "ColourGains": tuple(s["ColourGains"])}
        if "LensPosition" in s:
            try:
                from libcamera import controls
                ctrl["AfMode"] = controls.AfModeEnum.Manual
                ctrl["LensPosition"] = float(s["LensPosition"])
            except Exception:
                pass
        self.cam.set_controls(ctrl)

    def unlock(self):
        self.cam.set_controls({"AeEnable": True, "AwbEnable": True})
        self.continuous_focus()

    def lock_settings(self):
        """Freeze exposure/colour/focus (needed for the 'any object' detector)."""
        self.unlock()
        time.sleep(1.5)
        try:
            self.cam.autofocus_cycle()
        except Exception:
            pass
        md = self.cam.capture_metadata()
        s = {"ExposureTime": int(md.get("ExposureTime", 20000)),
             "AnalogueGain": float(md.get("AnalogueGain", 1.0)),
             "ColourGains": list(md.get("ColourGains", (1.5, 1.5)))}
        if "LensPosition" in md:
            s["LensPosition"] = float(md["LensPosition"])
        self.apply(s)
        time.sleep(1.0)
        return s

    def run(self):
        n, t0 = 0, time.time()
        while self.running:
            f = self.cam.capture_array()
            with self.lock:
                self.frame = f
            n += 1
            if time.time() - t0 >= 1.0:
                self.fps, n, t0 = n / (time.time() - t0), 0, time.time()

    def latest(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()

    def stop(self):
        self.running = False
        time.sleep(0.2)
        self.cam.stop()
        self.cam.close()


# ============================== detection ==============================
def find_blobs(frame, bg):
    diff = cv2.absdiff(frame, bg).max(axis=2)
    diff = cv2.GaussianBlur(diff, (7, 7), 0)
    _, mask = cv2.threshold(diff, DIFF_THRESHOLD, 255, cv2.THRESH_BINARY)
    k = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k, iterations=1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=2)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        if cv2.contourArea(c) < MIN_AREA:
            continue
        x, y, w, h = cv2.boundingRect(c)
        m = cv2.moments(c)
        out.append({"box": [x, y, x + w, y + h],
                    "cx": m["m10"] / m["m00"], "cy": m["m01"] / m["m00"]})
    return out


def overlap(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    area = min((a[2] - a[0]) * (a[3] - a[1]), (b[2] - b[0]) * (b[3] - b[1]))
    return inter / area if area else 0


class Detector(threading.Thread):
    def __init__(self, cam):
        super().__init__(daemon=True)
        self.cam = cam
        self.model = None
        self.model_name = None
        self.error = None
        self.bg = cv2.imread(BG_FILE) if os.path.exists(BG_FILE) else None
        if self.bg is not None and self.bg.shape[:2] != (FRAME_H, FRAME_W):
            self.bg = cv2.resize(self.bg, (FRAME_W, FRAME_H))
        self.lock = threading.Lock()
        self.dets = []
        self.fps = 0.0
        self.running = True
        self.enabled = True
        self._load_model()

    def _load_model(self):
        try:
            from ultralytics import YOLO
        except Exception as e:
            self.error = f"YOLO not installed ({e.__class__.__name__}) - only 'any object' mode"
            return
        for name in MODEL_CANDIDATES:
            path = os.path.join(HERE, name)
            if os.path.exists(path) or name.endswith(".pt"):
                try:
                    self.model = YOLO(path if os.path.exists(path) else name, task="detect")
                    self.model_name = name
                    return
                except Exception as e:
                    self.error = f"could not load {name}: {e}"
        if self.model is None and not self.error:
            self.error = "no YOLO model found"

    def set_background(self, img):
        with self.lock:
            self.bg = img

    def run(self):
        n, t0 = 0, time.time()
        while self.running:
            if not self.enabled:
                time.sleep(0.1)
                continue
            f = self.cam.latest()
            if f is None:
                time.sleep(0.05)
                continue
            with self.lock:
                have_bg = self.bg is not None
            if self.model is None and not have_bg:
                with self.lock:
                    self.dets = []
                self.fps = 0.0
                time.sleep(0.2)
                continue
            t_start = time.time()
            dets = []
            if self.model is not None:
                try:
                    r = self.model.predict(f, imgsz=YOLO_IMGSZ, conf=YOLO_CONF, verbose=False)[0]
                    for b in r.boxes:
                        x1, y1, x2, y2 = [float(v) for v in b.xyxy[0].tolist()]
                        name = r.names[int(b.cls)]
                        dets.append({"label": name, "conf": float(b.conf),
                                     "box": [x1, y1, x2, y2],
                                     "cx": (x1 + x2) / 2, "cy": (y1 + y2) / 2,
                                     "pickable": name not in NOT_PICKABLE})
                except Exception as e:
                    self.error = f"detection error: {e}"
            with self.lock:
                bg = self.bg
            if bg is not None:
                for blob in find_blobs(f, bg):
                    if any(overlap(blob["box"], d["box"]) > 0.5 for d in dets):
                        continue
                    blob.update({"label": "object", "conf": 1.0, "pickable": True})
                    dets.append(blob)
            dets.sort(key=lambda d: d["cx"])
            for i, d in enumerate(dets, 1):
                d["id"] = i
            with self.lock:
                self.dets = dets
            spare = 1 / 15 - (time.time() - t_start)     # no need for more than ~15 per second
            if spare > 0:
                time.sleep(spare)
            n += 1
            if time.time() - t0 >= 1.0:
                self.fps, n, t0 = n / (time.time() - t0), 0, time.time()

    def latest(self):
        with self.lock:
            return [dict(d) for d in self.dets]


# ============================== arm ==============================
class Aborted(Exception):
    pass


class ArmWorker(threading.Thread):
    """Owns the serial port. Jobs run one at a time; 'stop' works instantly.
    If the Arduino is unplugged or drops off USB, the app keeps running and
    reconnects by itself as soon as the Arduino is back."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.port_pref = port
        self.port = None
        self.ser = None
        self.connected = False
        self.wlock = threading.Lock()
        self.jobs = deque()
        self.jobs_lock = threading.Lock()
        self.pos = {}
        self.busy = False
        self.action = "connecting"
        self.abort = False
        self.log = deque(maxlen=60)
        self.target = None          # pixel the arm is going for (drawn on video)
        self.running = True
        self._warned = False

    # ---- low level ----
    def _say(self, text):
        self.log.append(time.strftime("%H:%M:%S ") + text)

    def _find_port(self):
        import glob
        ports = [self.port_pref] + sorted(glob.glob("/dev/ttyUSB*")) + sorted(glob.glob("/dev/ttyACM*"))
        for p in ports:
            if p and os.path.exists(p):
                return p
        return None

    def _connect(self):
        port = self._find_port()
        if port is None:
            if not self._warned:
                self._say("Arduino not found - check its USB cable (retrying...)")
                self._warned = True
            return False
        try:
            self.ser = serial.Serial(port, BAUD, timeout=0.2)
        except (serial.SerialException, OSError) as e:
            if not self._warned:
                self._say(f"can't open {port}: {e}")
                self._warned = True
            self.ser = None
            return False
        self.port = port
        self.pos = {}
        try:
            if self._wait("READY", 8):
                self._wait("POS", 2)
            self.status()
        except (serial.SerialException, OSError) as e:
            # the Arduino dropped off USB while starting up - close and retry
            self._say(f"arm dropped out while connecting on {port} ({e.__class__.__name__}) - retrying")
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            return False
        if not all(j in self.pos for j in JOINTS):
            self._say(f"no answer from the arm on {port} - retrying")
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            return False
        self.connected, self.action, self._warned = True, "idle", False
        self._say(f"arm connected on {port}")
        return True

    def _lost(self, err):
        self.connected = False
        self.action = "disconnected"
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser = None
        self._say(f"ARM DISCONNECTED ({err.__class__.__name__}) - check USB cable / servo power")

    def _line(self):
        raw = self.ser.readline()
        if not raw:
            return None
        line = raw.decode(errors="replace").strip()
        if line.startswith("POS"):
            words = line.replace("|", " ").split()
            for i in range(1, len(words) - 1):
                if words[i + 1].lstrip("-").isdigit():
                    self.pos[words[i]] = int(words[i + 1])
        elif line and not line.startswith(("OK", "DONE")):
            self._say("arduino: " + line)
        return line

    def _write(self, cmd):
        with self.wlock:
            if self.ser is None:
                raise serial.SerialException("arm not connected")
            self.ser.write((cmd + "\n").encode())

    def _wait(self, word, timeout):
        end = time.time() + timeout
        while time.time() < end:
            line = self._line()
            if line and line.startswith(word):
                return line
        return None

    def run_cmd(self, cmd, timeout=60):
        """Send one move and block until DONE (inside a job)."""
        if self.abort:
            raise Aborted()
        self.ser.reset_input_buffer()
        self._write(cmd)
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.abort:
                raise Aborted()
            line = self._line()
            if line is None:
                continue
            if line.startswith("ERR"):
                return False
            if line.startswith("DONE"):
                self._wait("POS", 2)
                return True
        self._say(f"timeout on '{cmd}'")
        return False

    def status(self):
        self.ser.reset_input_buffer()
        self._write("status")
        self._wait("POS", 3)
        return dict(self.pos)

    # ---- public ----
    def submit(self, name, fn):
        if not self.connected:
            return False
        with self.jobs_lock:
            if self.busy or self.jobs:
                return False
            self.jobs.append((name, fn))
        return True

    def stop_now(self):
        with self.jobs_lock:
            self.jobs.clear()
        self.abort = True
        try:
            self._write("stop")
        except Exception:
            pass
        self._say("STOP")

    def run(self):
        while self.running:
            if not self.connected:
                try:
                    ok = self._connect()
                except Exception as e:          # never let the arm thread die
                    self._say(f"connect error: {e}")
                    self.ser, ok = None, False
                if not ok:
                    time.sleep(2)
                continue
            with self.jobs_lock:
                job = self.jobs.popleft() if self.jobs else None
            if job is None:
                try:
                    self._line()            # keep reading so POS stays fresh
                except (serial.SerialException, OSError) as e:
                    self._lost(e)
                continue
            name, fn = job
            self.busy, self.action, self.abort = True, name, False
            self._say(f"start: {name}")
            try:
                fn(self)
                self._say(f"done: {name}")
            except Aborted:
                self._say(f"stopped: {name}")
            except (serial.SerialException, OSError) as e:
                self._lost(e)
            except Exception as e:
                self._say(f"error in {name}: {e}")
            finally:
                self.busy, self.target, self.abort = False, None, False
                if self.connected:
                    self.action = "idle"

    def close(self):
        self.running = False
        try:
            self._write("stop")
            time.sleep(0.1)
            self.ser.close()
        except Exception:
            pass


def pose_cmd(pose, joints):
    return " ".join(f"{SHORT[j]} {int(round(pose[j]))}" for j in joints)


def pick_job(x, y, label):
    """Returns a job that picks the object at pixel (x, y)."""
    def job(arm):
        pts = calib_points_scaled()
        grab, nearest = interpolate(pts, x, y)
        if nearest > FAR_WARNING_PX:
            arm._say(f"'{label}' is outside the taught area ({nearest:.0f}px) - teach a point near it")
            arm.run_cmd("no")
            return
        arm.target = (x, y)
        carry, show = CALIB["carry"], CALIB["show"]
        aj = ["shoulder", "upper", "elbow", "wrist"]
        b = round(grab["base"])
        arm._say(f"picking {label}: " + pose_cmd(grab, JOINTS))
        arm.run_cmd(f"g {GRIP_OPEN}")
        arm.run_cmd(f"b {b} " + pose_cmd(carry, aj))
        arm.run_cmd(pose_cmd(grab, ["upper", "elbow", "wrist"]))
        arm.run_cmd(pose_cmd(grab, ["shoulder"]))
        arm.run_cmd(f"g {round(grab['grip'])}")
        time.sleep(0.4)
        arm.run_cmd(pose_cmd(carry, ["shoulder"]))
        arm.run_cmd(pose_cmd(show, ["base"] + aj))
        t_end = time.time() + SHOW_HOLD_S
        while time.time() < t_end:
            if arm.abort:
                raise Aborted()
            time.sleep(0.05)
        arm.run_cmd(f"b {b} " + pose_cmd(carry, aj))
        arm.run_cmd(pose_cmd(grab, ["upper", "elbow", "wrist"]))
        arm.run_cmd(pose_cmd(grab, ["shoulder"]))
        arm.run_cmd(f"g {GRIP_OPEN}")
        arm.run_cmd(pose_cmd(carry, ["shoulder"]))
        arm.run_cmd("home")
    return job


# ============================== drawing / stream ==============================
COLORS = [(0, 255, 140), (255, 190, 0), (0, 170, 255), (255, 80, 200), (120, 255, 255)]


def draw_overlay(frame, dets, arm, teach_mode, teach_marker):
    img = frame
    for d in dets:
        x1, y1, x2, y2 = map(int, d["box"])
        col = COLORS[d["id"] % len(COLORS)] if d["pickable"] else (130, 130, 130)
        cv2.rectangle(img, (x1, y1), (x2, y2), col, 2)
        L = 18
        for (px, py, dx, dy) in [(x1, y1, 1, 1), (x2, y1, -1, 1), (x1, y2, 1, -1), (x2, y2, -1, -1)]:
            cv2.line(img, (px, py), (px + dx * L, py), col, 4)
            cv2.line(img, (px, py), (px, py + dy * L), col, 4)
        tag = f"#{d['id']} {d['label']} {int(d['conf'] * 100)}%"
        (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
        cv2.rectangle(img, (x1, max(0, y1 - th - 10)), (x1 + tw + 10, y1), col, -1)
        cv2.putText(img, tag, (x1 + 5, y1 - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (10, 10, 10), 2)
        cv2.circle(img, (int(d["cx"]), int(d["cy"])), 4, col, -1)
    if teach_mode:
        for i, p in enumerate(calib_points_scaled(), 1):
            x, y = map(int, p["px"])
            cv2.circle(img, (x, y), 10, (255, 160, 0), 2)
            cv2.putText(img, str(i), (x + 12, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 160, 0), 2)
        if teach_marker:
            x, y = map(int, teach_marker)
            cv2.drawMarker(img, (x, y), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 34, 3)
    if arm and arm.target:
        x, y = map(int, arm.target)
        t = time.time() * 6
        r = int(26 + 6 * math.sin(t))
        cv2.circle(img, (x, y), r, (0, 0, 255), 3)
        cv2.drawMarker(img, (x, y), (0, 0, 255), cv2.MARKER_CROSS, 60, 2)
    return img


# ============================== web app ==============================
app = Flask(__name__)
STATE = {"teach": False, "teach_marker": None}
cam = det = arm = None


def mjpeg():
    while True:
        f = cam.latest()
        if f is None:
            time.sleep(0.05)
            continue
        f = draw_overlay(f, det.latest(), arm, STATE["teach"], STATE["teach_marker"])
        h = int(f.shape[0] * STREAM_W / f.shape[1])
        f = cv2.resize(f, (STREAM_W, h), interpolation=cv2.INTER_AREA)
        ok, jpg = cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if ok:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg.tobytes() + b"\r\n"
        time.sleep(0.03)


@app.route("/video")
def video():
    return Response(mjpeg(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/api/state")
def api_state():
    return jsonify({
        "frame": [FRAME_W, FRAME_H],
        "fps": round(cam.fps, 1), "det_fps": round(det.fps, 1),
        "model": det.model_name, "model_error": det.error, "background": det.bg is not None,
        "dets": [{k: (round(v, 1) if isinstance(v, float) else v) for k, v in d.items()}
                 for d in det.latest()],
        "arm": {"busy": arm.busy, "action": arm.action, "pos": arm.pos, "log": list(arm.log)[-14:],
                "connected": arm.connected, "port": arm.port},
        "teach": STATE["teach"], "teach_marker": STATE["teach_marker"],
        "calib": {"carry": CALIB["carry"], "show": CALIB["show"],
                  "points": len(CALIB["points"]), "ready": calib_ready()},
        "limits": LIMITS,
    })


def busy_reply():
    if not arm.connected:
        return jsonify({"ok": False, "msg": "arm not connected - check the Arduino USB cable"}), 409
    return jsonify({"ok": False, "msg": "arm is busy - press STOP or wait"}), 409


@app.route("/api/pick", methods=["POST"])
def api_pick():
    data = request.get_json(force=True)
    if not calib_ready():
        return jsonify({"ok": False, "msg": "teach first: carry, show and at least 3 points"}), 400
    dets = det.latest()
    target = None
    if "id" in data:
        target = next((d for d in dets if d["id"] == int(data["id"])), None)
    elif "name" in data:
        name = str(data["name"]).strip().lower()
        matches = [d for d in dets if name in d["label"].lower() and d["pickable"]]
        target = max(matches, key=lambda d: d["conf"]) if matches else None
    elif "x" in data:
        x, y = float(data["x"]), float(data["y"])
        inside = [d for d in dets if d["box"][0] <= x <= d["box"][2] and d["box"][1] <= y <= d["box"][3]]
        target = min(inside, key=lambda d: (d["box"][2] - d["box"][0]) * (d["box"][3] - d["box"][1])) \
            if inside else {"label": "spot", "cx": x, "cy": y, "pickable": True}
    if target is None:
        return jsonify({"ok": False, "msg": "no such object in view"}), 404
    if not target["pickable"]:
        return jsonify({"ok": False, "msg": f"I won't pick up a {target['label']}"}), 400
    if not arm.submit(f"pick {target['label']}", pick_job(target["cx"], target["cy"], target["label"])):
        return busy_reply()
    return jsonify({"ok": True, "msg": f"picking {target['label']}"})


@app.route("/api/cmd", methods=["POST"])
def api_cmd():
    cmd = str(request.get_json(force=True).get("cmd", "")).strip()
    if not cmd:
        return jsonify({"ok": False}), 400
    if not arm.submit(cmd, lambda a: a.run_cmd(cmd)):
        return busy_reply()
    return jsonify({"ok": True})


@app.route("/api/stop", methods=["POST"])
def api_stop():
    arm.stop_now()
    return jsonify({"ok": True})


@app.route("/api/teach/mode", methods=["POST"])
def api_teach_mode():
    STATE["teach"] = bool(request.get_json(force=True).get("on"))
    STATE["teach_marker"] = None
    return jsonify({"ok": True})


@app.route("/api/teach/marker", methods=["POST"])
def api_teach_marker():
    d = request.get_json(force=True)
    STATE["teach_marker"] = [float(d["x"]), float(d["y"])]
    return jsonify({"ok": True})


def current_pose():
    if arm.busy:
        return None
    p = dict(arm.pos)
    return {j: p[j] for j in JOINTS} if all(j in p for j in JOINTS) else None


@app.route("/api/teach/save", methods=["POST"])
def api_teach_save():
    kind = request.get_json(force=True).get("kind")
    pose = current_pose()
    if pose is None:
        return jsonify({"ok": False, "msg": "wait until the arm stops moving"}), 409
    with calib_lock:
        if kind in ("carry", "show"):
            CALIB[kind] = pose
            msg = f"{kind} pose saved"
        elif kind == "point":
            if not STATE["teach_marker"]:
                return jsonify({"ok": False, "msg": "click the object's spot on the video first"}), 400
            CALIB["frame"] = [FRAME_W, FRAME_H]
            CALIB["points"].append({"px": STATE["teach_marker"], "pose": pose})
            STATE["teach_marker"] = None
            msg = f"point {len(CALIB['points'])} saved"
        else:
            return jsonify({"ok": False}), 400
        save_calib(CALIB)
    arm._say(msg)
    return jsonify({"ok": True, "msg": msg})


@app.route("/api/teach/undo", methods=["POST"])
def api_teach_undo():
    with calib_lock:
        if CALIB["points"]:
            CALIB["points"].pop()
            save_calib(CALIB)
    return jsonify({"ok": True, "points": len(CALIB["points"])})


@app.route("/api/background", methods=["POST"])
def api_background():
    """Arm goes home, then the empty table is photographed (for 'any object')."""
    def job(a):
        a.run_cmd("home")
        det.enabled = False
        try:
            settings = cam.lock_settings()
            img = cam.latest()
            cv2.imwrite(BG_FILE, img)
            det.set_background(img)
            with calib_lock:
                CALIB["camera"] = settings
                save_calib(CALIB)
            a._say("empty-table snapshot saved - 'any object' detection is on")
        finally:
            det.enabled = True
    if not arm.submit("snapshot empty table", job):
        return busy_reply()
    return jsonify({"ok": True})


@app.route("/api/background/clear", methods=["POST"])
def api_background_clear():
    det.set_background(None)
    if os.path.exists(BG_FILE):
        os.remove(BG_FILE)
    with calib_lock:
        CALIB["camera"] = None
        save_calib(CALIB)
    cam.unlock()
    return jsonify({"ok": True})


@app.route("/")
def index():
    return PAGE


PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Arm Vision</title>
<style>
:root{--bg:#07090d;--panel:#0e131b;--line:#1d2633;--txt:#d7e3f4;--dim:#7b8aa0;--acc:#00ff8c;--warn:#ffb000;--bad:#ff4d4d}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--txt);font:14px/1.4 system-ui,Segoe UI,sans-serif}
header{display:flex;align-items:center;gap:14px;padding:10px 18px;border-bottom:1px solid var(--line)}
header h1{margin:0;font:700 18px ui-monospace,Consolas,monospace;letter-spacing:3px;color:var(--acc)}
.pill{font:12px ui-monospace,Consolas,monospace;padding:3px 8px;border:1px solid var(--line);border-radius:20px;color:var(--dim)}
.pill b{color:var(--txt)}
main{display:grid;grid-template-columns:minmax(0,1fr) 360px;gap:14px;padding:14px}
@media(max-width:1000px){main{grid-template-columns:1fr}}
.vid{position:relative;background:#000;border:1px solid var(--line);border-radius:10px;overflow:hidden}
.vid img{width:100%;display:block;cursor:crosshair}
.vid .mode{position:absolute;top:10px;left:10px;font:700 12px ui-monospace,Consolas,monospace;padding:4px 10px;border-radius:4px;background:#000a;border:1px solid var(--acc);color:var(--acc)}
.vid .mode.teach{border-color:var(--warn);color:var(--warn)}
.hint{color:var(--dim);font-size:12px;margin:6px 2px}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:12px;margin-bottom:12px}
.panel h2{margin:0 0 10px;font:600 12px ui-monospace,Consolas,monospace;letter-spacing:2px;color:var(--dim);text-transform:uppercase}
button{background:#151c27;color:var(--txt);border:1px solid #2a3647;border-radius:6px;padding:7px 10px;cursor:pointer;font:inherit}
button:hover{border-color:var(--acc)}button:disabled{opacity:.4;cursor:default}
button.go{background:var(--acc);color:#04120a;border-color:var(--acc);font-weight:700}
button.stop{background:var(--bad);border-color:var(--bad);color:#fff;font-weight:800;width:100%;padding:12px;font-size:16px;letter-spacing:2px}
.row{display:flex;gap:6px;flex-wrap:wrap}
.obj{display:flex;align-items:center;gap:8px;padding:6px 8px;border:1px solid var(--line);border-radius:6px;margin-bottom:6px}
.obj .n{font:700 12px ui-monospace,Consolas,monospace;color:var(--acc);width:28px}
.obj .l{flex:1}.obj .c{color:var(--dim);font-size:12px}
input[type=text]{flex:1;background:#0a0f16;border:1px solid #2a3647;color:var(--txt);border-radius:6px;padding:8px}
.sl{display:grid;grid-template-columns:70px 1fr 64px;align-items:center;gap:8px;margin:4px 0;font-size:13px}
.num{width:64px;background:#0a0f16;border:1px solid #2a3647;color:var(--txt);border-radius:6px;padding:4px 6px;font:13px ui-monospace,Consolas,monospace;text-align:right}
.num:focus{outline:none;border-color:var(--acc)}
.objgrid{height:122px;overflow-y:auto;display:grid;grid-template-columns:repeat(auto-fill,minmax(220px,1fr));gap:6px;align-content:start}
.objgrid .obj{margin-bottom:0}
input[type=range]{width:100%;accent-color:var(--acc)}
.log{font:12px ui-monospace,Consolas,monospace;color:var(--dim);max-height:170px;overflow:auto;white-space:pre-wrap}
.status{font:600 13px ui-monospace,Consolas,monospace}.busy{color:var(--warn)}.idle{color:var(--acc)}
.toast{position:fixed;bottom:18px;left:50%;transform:translateX(-50%);background:#111a;border:1px solid var(--line);padding:10px 16px;border-radius:8px;display:none;backdrop-filter:blur(6px)}
.ok{color:var(--acc)}.no{color:var(--bad)}
</style></head><body>
<header><h1>ARM&nbsp;VISION</h1>
<span class="pill">camera <b id="fps">-</b> fps</span>
<span class="pill">AI <b id="dfps">-</b> fps</span>
<span class="pill" id="model">model -</span>
<span class="pill" id="bgpill">any-object: off</span>
<span style="flex:1"></span><span class="status idle" id="armstat">ARM: -</span></header>
<main>
<section>
  <div class="vid"><img id="video" src="/video" alt="live video"><div class="mode" id="modetag">PICK MODE</div></div>
  <div class="hint" id="hint">Click an object in the video to pick it up.</div>
  <div class="panel"><h2>Tell it what to pick</h2>
    <div class="row"><input type="text" id="name" placeholder="e.g. cup, bottle, apple, object">
    <button class="go" onclick="pickName()">PICK</button></div></div>
  <div class="panel"><h2>Objects in view</h2><div id="objs" class="objgrid"><span class="hint">nothing yet</span></div></div>
</section>
<aside>
  <button class="stop" onclick="post('/api/stop')">■ STOP</button><div style="height:12px"></div>
  <div class="panel"><h2>Arm</h2>
    <div class="row" style="margin-bottom:8px">
      <button onclick="cmd('home')">home</button><button onclick="cmd('yes')">yes</button>
      <button onclick="cmd('no')">no</button><button onclick="cmd('b 90 s 100 u 40 e 60 w 95 g 85')">all up</button>
      <button onclick="cmd('open')">open</button><button onclick="cmd('close')">close</button></div>
    <div id="sliders"></div></div>
  <div class="panel"><h2>Teach</h2>
    <div class="row" style="margin-bottom:8px"><button id="teachbtn" onclick="toggleTeach()">Start teaching</button>
      <span class="hint" id="calibinfo"></span></div>
    <div id="teachbox" style="display:none">
      <div class="hint">1. Move the arm (sliders) to a high <b>carry</b> pose → save.<br>
      2. Move it to a <b>show</b> pose → save.<br>
      3. Put the object on a spot, <b>click it in the video</b>, steer the gripper around it, close the grip → save point. Do 6-9 spots.</div>
      <div class="row"><button onclick="save('carry')">save carry</button><button onclick="save('show')">save show</button>
      <button class="go" onclick="save('point')">save point</button><button onclick="post('/api/teach/undo')">undo point</button></div></div>
    <div class="row" style="margin-top:10px"><button onclick="snap()">snapshot empty table</button>
      <button onclick="post('/api/background/clear')">clear</button></div>
    <div class="hint">Snapshot = "any object" mode: remove everything, then press it.</div></div>
  <div class="panel"><h2>Log</h2><div class="log" id="log"></div></div>
</aside></main>
<div class="toast" id="toast"></div>
<script>
const J=["base","shoulder","upper","elbow","wrist","grip"],S={base:"b",shoulder:"s",upper:"u",elbow:"e",wrist:"w",grip:"g"};
let st=null,teach=false,dragging={};
function toast(m,ok=true){const t=document.getElementById('toast');t.innerHTML='<span class="'+(ok?'ok':'no')+'">'+m+'</span>';t.style.display='block';clearTimeout(t._h);t._h=setTimeout(()=>t.style.display='none',3000)}
async function post(u,b={}){try{const r=await fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b)});const j=await r.json();if(j.msg)toast(j.msg,j.ok);return j}catch(e){toast('connection error',false)}}
function cmd(c){post('/api/cmd',{cmd:c})}
function pickName(){const n=document.getElementById('name').value.trim();if(n)post('/api/pick',{name:n})}
document.getElementById('name').addEventListener('keydown',e=>{if(e.key==='Enter')pickName()});
function save(k){post('/api/teach/save',{kind:k})}
function snap(){if(confirm('Remove every object from the table first. Arm goes home. Continue?'))post('/api/background')}
function toggleTeach(){teach=!teach;post('/api/teach/mode',{on:teach});
  document.getElementById('teachbox').style.display=teach?'block':'none';
  document.getElementById('teachbtn').textContent=teach?'Stop teaching':'Start teaching';
  const m=document.getElementById('modetag');m.textContent=teach?'TEACH MODE':'PICK MODE';m.className='mode'+(teach?' teach':'');
  document.getElementById('hint').textContent=teach?'Click where the object is, then steer the gripper onto it.':'Click an object in the video to pick it up.'}
document.getElementById('video').addEventListener('click',e=>{if(!st)return;const im=e.target,r=im.getBoundingClientRect();
  const x=(e.clientX-r.left)*st.frame[0]/r.width,y=(e.clientY-r.top)*st.frame[1]/r.height;
  if(teach)post('/api/teach/marker',{x,y});else post('/api/pick',{x,y})});
function buildSliders(lim){const box=document.getElementById('sliders');box.innerHTML='';
  J.forEach(j=>{const lo=lim[j][0],hi=lim[j][1],d=document.createElement('div');d.className='sl';
  d.innerHTML='<span>'+j+'</span><input type="range" id="sl_'+j+'" min="'+lo+'" max="'+hi+'"><input type="number" class="num" id="n_'+j+'" min="'+lo+'" max="'+hi+'" step="1">';box.appendChild(d);
  const s=d.querySelector('input[type=range]'),n=d.querySelector('.num');
  const send=v=>{v=Math.max(lo,Math.min(hi,Math.round(Number(v))));if(isNaN(v))return;s.value=v;n.value=v;dragging[j]=true;
    post('/api/cmd',{cmd:S[j]+' '+v});setTimeout(()=>dragging[j]=false,1500)};
  s.addEventListener('input',()=>{dragging[j]=true;n.value=s.value});
  s.addEventListener('change',()=>send(s.value));
  n.addEventListener('keydown',e=>{if(e.key==='Enter'){send(n.value);n.blur()}});
  n.addEventListener('change',()=>{if(document.activeElement!==n)return;send(n.value)})})}
async function poll(){try{const r=await fetch('/api/state');st=await r.json();
  if(!document.getElementById('sl_base'))buildSliders(st.limits);
  document.getElementById('fps').textContent=st.fps;document.getElementById('dfps').textContent=st.det_fps;
  document.getElementById('model').innerHTML=st.model?'model <b>'+st.model+'</b>':'<span class="no">'+(st.model_error||'no model')+'</span>';
  document.getElementById('bgpill').innerHTML='any-object: <b>'+(st.background?'on':'off')+'</b>';
  const a=document.getElementById('armstat');
  if(!st.arm.connected){a.textContent='ARM: NOT CONNECTED';a.className='status no'}
  else{a.textContent='ARM: '+(st.arm.busy?st.arm.action.toUpperCase():'READY');a.className='status '+(st.arm.busy?'busy':'idle')}
  J.forEach(j=>{const v=st.arm.pos[j],s=document.getElementById('sl_'+j),n=document.getElementById('n_'+j);
    if(v!==undefined&&s&&!dragging[j]&&document.activeElement!==n){s.value=v;n.value=v}});
  const o=document.getElementById('objs');
  if(!st.dets.length)o.innerHTML='<span class="hint">nothing detected</span>';
  else o.innerHTML=st.dets.map(d=>'<div class="obj"><span class="n">#'+d.id+'</span><span class="l">'+d.label+'</span><span class="c">'+Math.round(d.conf*100)+'%</span>'+
    (d.pickable?'<button class="go" '+(st.arm.busy||!st.calib.ready?'disabled':'')+' onclick="post(\'/api/pick\',{id:'+d.id+'})">pick</button>':'<span class="c">—</span>')+'</div>').join('');
  const c=st.calib;document.getElementById('calibinfo').innerHTML=(c.carry?'carry ✓ ':'carry ✗ ')+(c.show?'show ✓ ':'show ✗ ')+'points '+c.points+(c.ready?' <span class="ok">ready</span>':' <span class="no">not ready</span>');
  document.getElementById('log').textContent=st.arm.log.slice().reverse().join('\n');
}catch(e){}setTimeout(poll,350)}
poll();
</script></body></html>"""


# ============================== main ==============================
def main():
    global cam, det, arm
    print("Starting camera...")
    cam = CameraThread()
    cam.start()
    print("Loading object detector...")
    det = Detector(cam)
    if det.error:
        print("  " + det.error)
    else:
        print(f"  model: {det.model_name}")
    det.start()
    print("Connecting to the arm...")
    arm = ArmWorker(SERIAL_PORT)
    arm.start()

    ip = os.popen("hostname -I").read().split()
    ip = ip[0] if ip else "<pi-ip>"
    print(f"\n  ARM VISION is running ->  http://{ip}:{WEB_PORT}\n  (Ctrl+C to quit)\n")
    try:
        app.run(host="0.0.0.0", port=WEB_PORT, threaded=True, debug=False, use_reloader=False)
    finally:
        arm.close()
        det.running = False
        cam.stop()


if __name__ == "__main__":
    main()
