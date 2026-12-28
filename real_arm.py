"""
real_arm.py - the bridge between the simulator and the real arm.

The real arm is driven by the program that already runs on the Raspberry Pi (app.py): this file
sends it the same text commands you can type there ("s 120 u 88 e 70") through its web address.

Three parts:
  Link    talks to the Pi (or to a pretend arm, for testing without hardware)
  Calib   converts simulator joint angles into the firmware's numbers:  number = zero + scale * angle
          (zero and scale of every joint are found by calibrate.py and kept in arm_calib.json)
  RealArm repeats on the real arm a move that the simulator has just done

Nothing here needs installing: it uses only Python itself and numpy.
"""
import itertools
import json
import math
import os
import time
import urllib.error
import urllib.request

import numpy as np

import robot as R
import sim as S

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_FILE = os.path.join(HERE, "arm_calib.json")
DEFAULT_URL = "http://localhost:8000"

# the firmware's joints (arm_control.ino) and which simulator joint each one is
FW_JOINTS = ["base", "shoulder", "upper", "elbow", "wrist"]
LETTER = {"base": "b", "shoulder": "s", "upper": "u", "elbow": "e", "wrist": "w", "grip": "g"}
FW_LIMITS = {"base": (0, 180), "shoulder": (40, 160), "upper": (15, 150), "elbow": (0, 180), "wrist": (0, 180), "grip": (30, 120)}
SIM_JOINT = {"base": "base", "shoulder": "shoulder", "upper": "elbow", "elbow": "wrist", "wrist": "roll"}
FITTED = ["base", "shoulder", "upper", "elbow"]          # joints whose zero and scale the calibration finds
# The only grip numbers that are ever sent: open, closed, and a closed number of its own for each kind of piece that
# has one (GRIP_CLOSED_BY; a kind without one is closed to GRIP_CLOSED) - nothing in between.
# In control.py "grip 45 100" changes open / closed and "grip rook 85" one kind (saved in arm_settings.json). The
# Arduino program has limits of its own (arm_control.ino, the "grip" line of its joint table): a number outside them
# is silently cut back to the limit.
GRIP_OPEN, GRIP_CLOSED = 45, 100            # never wider than 45: wider, the open jaws hit the pieces next door
GRIP_CLOSED_BY = {"rook": 85}                            # the rook is the thickest piece: the jaws close less far on it
PIECE_KINDS = ("king", "queen", "rook", "bishop", "knight", "pawn")
SERVOS_AT_ONCE = 4                                       # firmware "load": 4 lets shoulder, upper and elbow move together (default is 2)
SETTINGS_FILE = os.path.join(HERE, "arm_settings.json")  # {"base_past": 5, "fold": 50}
BASE_OVER = 3                                            # the base runs this many numbers past its target and comes back, both ways
                                                         # (the Arduino does it: BASE_BACKLASH in arm_control.ino - keep them equal)
BASE_PAST = 5                                            # (no longer used) every base move first went this many numbers past its target, then came
                                                         # back. On top of it the Arduino always adds 5 numbers of its own.
if os.path.exists(SETTINGS_FILE):
    with open(SETTINGS_FILE) as _f:
        _saved = json.load(_f)
    BASE_PAST = int(_saved.get("base_past", BASE_PAST))
    GRIP_OPEN, GRIP_CLOSED = int(_saved.get("grip_open", GRIP_OPEN)), int(_saved.get("grip_closed", GRIP_CLOSED))
    if "grip_closed_by" in _saved:
        GRIP_CLOSED_BY = {k: int(v) for k, v in _saved["grip_closed_by"].items() if k in PIECE_KINDS}
    elif "grip_closed_knight" in _saved:                 # the older way of writing it: only the knight had its own number
        GRIP_CLOSED_BY = {"knight": int(_saved["grip_closed_knight"])}
FW_LIMITS["grip"] = (GRIP_OPEN, max([GRIP_CLOSED] + list(GRIP_CLOSED_BY.values())))
_saved_empty = None                                      # "grip empty 85" sets it; None = worked out from the closed numbers
if os.path.exists(SETTINGS_FILE):
    with open(SETTINGS_FILE) as _f:
        _saved_empty = json.load(_f).get("grip_empty")


def grip_empty():
    """
    The number the jaws close to when nothing is between them (at rest, pointing, pushing a piece over): the smallest
    of the closed numbers, so no further than they close on the thickest piece. The jaws then never press against
    each other. A servo that is told to go further than its jaws can keeps pushing with full force for as long as
    it stands there - at rest that is for minutes - and burns out.
    """
    return int(_saved_empty) if _saved_empty is not None else min([GRIP_CLOSED] + list(GRIP_CLOSED_BY.values()))


def grip_closed(kind=None):
    """The number the jaws close to on this kind of piece (None = on nothing; "full" = the closed number itself)."""
    if kind is None:
        return grip_empty()
    return GRIP_CLOSED_BY.get(kind, GRIP_CLOSED)


def set_grip(open_number, closed_number, knight_number=None):
    """Change the open and the closed number (and, the old way, the knight's own) and remember them."""
    global GRIP_OPEN, GRIP_CLOSED
    a, b = int(open_number), int(closed_number)
    if not 0 <= a < b <= 180:
        raise ValueError("the open number must be the smaller one, both between 0 and 180")
    if any(v <= a for v in GRIP_CLOSED_BY.values()):
        raise ValueError("the open number must be smaller than every piece's closed number")
    GRIP_OPEN, GRIP_CLOSED = a, b
    S.save_setting("grip_open", a)
    S.save_setting("grip_closed", b)
    if knight_number is not None:
        return a, b, set_grip_kind("knight", knight_number)
    _grip_changed()
    return a, b, grip_closed("knight")


def set_grip_kind(kind, number):
    """Give one kind of piece a closed number of its own and remember it."""
    n = int(number)
    if kind not in PIECE_KINDS:
        raise ValueError("the piece must be one of: " + ", ".join(PIECE_KINDS))
    if not GRIP_OPEN < n <= 180:
        raise ValueError(f"the number must be above the open number ({GRIP_OPEN}) and at most 180")
    GRIP_CLOSED_BY[kind] = n
    _grip_changed()
    return n


def _grip_changed():
    FW_LIMITS["grip"] = (GRIP_OPEN, max([GRIP_CLOSED] + list(GRIP_CLOSED_BY.values())))
    S.save_setting("grip_closed_by", dict(GRIP_CLOSED_BY))


def set_grip_empty(number):
    """The number the jaws close to with nothing between them."""
    global _saved_empty
    n = int(number)
    if not GRIP_OPEN < n <= 180:
        raise ValueError(f"the number must be above the open number ({GRIP_OPEN}) and at most 180")
    _saved_empty = n
    S.save_setting("grip_empty", n)
    return n


def grip_text():
    """The grip numbers in words."""
    return (f"grip numbers: open {GRIP_OPEN}, closed {GRIP_CLOSED}, closed on nothing (at rest) {grip_empty()}; closed on a "
            + ", ".join(f"{k} {grip_closed(k)}" for k in PIECE_KINDS))


def set_base_past(n):
    """Change how far past its target the base goes (0-30 base numbers; one number is about 1.5 degrees) and remember it."""
    global BASE_PAST
    BASE_PAST = min(max(int(n), 0), 30)
    S.save_setting("base_past", BASE_PAST)               # keeps the other settings in the file (the rest pose's "fold")
    return BASE_PAST


GRIP_DEG_PER_UNIT = 15.0 / 16.0                          # gear between the grip servo and the finger links


class ArmError(Exception):
    pass


# ------------------------------------------------------------------ links
class PiLink:
    """The arm through the Pi's web program (app.py)."""

    def __init__(self, url=DEFAULT_URL):
        self.url = url.rstrip("/")

    def _get(self, path, data=None, timeout=5.0):
        req = urllib.request.Request(self.url + path, data=None if data is None else json.dumps(data).encode(),
                                     headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=timeout) as f:
            return json.loads(f.read().decode())

    def state(self):
        try:
            return self._get("/api/state")["arm"]
        except (urllib.error.URLError, OSError, ValueError, KeyError) as e:
            raise ArmError(f"cannot reach the arm's program at {self.url} ({e})")

    def pos(self):
        st = self.state()
        if not st.get("connected"):
            raise ArmError("the Pi answers, but the Arduino is not connected to it")
        return {k: int(v) for k, v in st["pos"].items() if k in FW_LIMITS}

    @staticmethod
    def finished(before, st):
        """Has the job handed over after `before` (the Pi's log at that moment) ended? Returns its last log line, or None."""
        log = st.get("log", [])
        if st.get("busy") or log == before:
            return None
        for line in reversed(log[-3:]):
            if "done:" in line or "stopped:" in line or "error in" in line:
                return line
        return None

    def wait_job(self, before, timeout):
        """Wait for the job handed over after `before` to end; returns its last log line (None if the log never showed it)."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            st = self.state()
            line = self.finished(before, st)
            if line is not None:
                return line
            if not st.get("busy") and time.time() - t0 > 2.5:      # nothing in the log: take "not busy" as finished
                return None
            time.sleep(0.03)
        raise ArmError(f"the arm did not finish in {timeout:.0f} s")

    def log(self):
        return self.state().get("log", [])

    def send(self, cmd, timeout=40.0):
        """Send one line to the firmware and wait until the arm has finished moving."""
        before = self.log()
        t_end = time.time() + timeout
        while True:                                       # the Pi takes one job at a time
            try:
                self._get("/api/cmd", {"cmd": cmd})
                break
            except urllib.error.HTTPError as e:
                if e.code != 409 or time.time() > t_end:
                    raise ArmError(f"the arm refused '{cmd}' ({e.code})")
                time.sleep(0.1)
            except (urllib.error.URLError, OSError) as e:
                raise ArmError(f"lost the connection to the arm ({e})")
        line = self.wait_job(before, max(1.0, t_end - time.time()))
        if line and "error in" in line:
            raise ArmError(line.split(" ", 1)[-1])

    def send_now(self, cmd):
        """Send one line and return at once, without waiting for the arm to finish."""
        try:
            self._get("/api/cmd", {"cmd": cmd})
        except urllib.error.HTTPError as e:
            raise ArmError("the arm is busy - press STOP or wait" if e.code == 409 else f"the arm refused '{cmd}' ({e.code})")
        except (urllib.error.URLError, OSError) as e:
            raise ArmError(f"lost the connection to the arm ({e})")

    def start(self, cmds):
        """Hand a list of lines to the Pi and return at once (True), or False if the Pi cannot take a whole list."""
        if getattr(self, "fast", None) is False:
            return False
        try:
            self._get("/api/run", {"lines": cmds})
            self.fast = True
            return True
        except urllib.error.HTTPError as e:
            if e.code in (404, 405):
                self.fast = False
                return False
            raise ArmError("the arm is busy - press STOP or wait" if e.code == 409 else f"the arm refused the move ({e.code})")
        except (urllib.error.URLError, OSError) as e:
            raise ArmError(f"lost the connection to the arm ({e})")

    def run(self, cmds, timeout=None):
        """
        Play a whole move (a list of lines). With arm_fast.py running on the Pi the lines go in one
        piece and the arm does not pause between them; with plain app.py they go one at a time.
        """
        if not cmds:
            return
        before = self.log()
        if getattr(self, "fast", None) is not False:
            try:
                self._get("/api/run", {"lines": cmds})
                self.fast = True
            except urllib.error.HTTPError as e:
                if e.code in (404, 405):
                    self.fast = False                     # plain app.py on the Pi
                elif e.code == 409:
                    raise ArmError("the arm is busy - press STOP or wait")
                else:
                    raise ArmError(f"the arm refused the move ({e.code})")
            except (urllib.error.URLError, OSError) as e:
                raise ArmError(f"lost the connection to the arm ({e})")
        if not self.fast:
            for c in cmds:
                self.send(c)
            return
        line = self.wait_job(before, timeout or 30.0 + 4.0 * len(cmds))
        if line and ("error in" in line or "stopped:" in line):
            raise ArmError(line.split(" ", 1)[-1])

    def stop(self):
        try:
            self._get("/api/stop", {})
        except Exception:
            pass


class FakeLink:
    """A pretend arm that only remembers its numbers: for trying everything without the hardware."""

    def __init__(self, pos=None):
        self._pos = dict(pos or {"base": 90, "shoulder": 125, "upper": 150, "elbow": 83, "wrist": 95, "grip": 70})
        self.sent = []

    def state(self):
        return {"busy": False, "connected": True, "pos": dict(self._pos)}

    def pos(self):
        return dict(self._pos)

    def send(self, cmd, timeout=40.0):
        self.sent.append(cmd)
        w = cmd.split()
        while w and w[0] in ("load", "speed", "over"):
            w = w[2:]
        names = {v: k for k, v in LETTER.items()}
        for k in range(0, len(w) - 1, 2):
            j = names[w[k]]
            self._pos[j] = int(min(max(int(w[k + 1]), FW_LIMITS[j][0]), FW_LIMITS[j][1]))

    def send_now(self, cmd):
        self.send(cmd)

    def start(self, cmds):
        return False

    def log(self):
        return []

    @staticmethod
    def finished(before, st):
        return "done"

    def wait_job(self, before, timeout):
        return "done"

    def run(self, cmds, timeout=None):
        for c in cmds:
            self.send(c)

    def stop(self):
        pass


def connect(where=None):
    if where == "fake":
        return FakeLink()
    return PiLink(where or DEFAULT_URL)


# ------------------------------------------------------------------ geometry
def jaw_point(q, gap, back=S.GRIP_BACK):
    """
    Where the jaws are for these simulator joint angles: (x, y, z above the table, hand tilt).
    back = how far up from the jaw ends: GRIP_BACK is the middle of the jaws (the grip point), 0 the very end.
    """
    x, y, z, tilt = R.fk(q, gap)
    yaw, roll = q["base"], q.get("roll", 0.0)
    r = math.hypot(x, y) - back * math.sin(tilt) + R.PAD_Z * math.cos(roll) * math.cos(tilt)
    z = z + back * math.cos(tilt) + R.PAD_Z * math.cos(roll) * math.sin(tilt)
    side = -R.PAD_Z * math.sin(roll)
    return (r * math.cos(yaw) - side * math.sin(yaw), r * math.sin(yaw) + side * math.cos(yaw), z, tilt)


# ------------------------------------------------------------------ calibration
class Calib:
    """number sent to the firmware = zero + scale * (simulator angle in degrees), for every joint."""

    def __init__(self, zero, scale, grip=None, info=None):
        self.zero, self.scale = dict(zero), dict(scale)
        self.grip = grip                                  # optional measured table [[number, gap mm], ...]
        self.info = info or {}

    @classmethod
    def load(cls, path=CALIB_FILE):
        if not os.path.exists(path):
            return None
        with open(path) as f:
            d = json.load(f)
        return cls(d["zero"], d["scale"], d.get("grip"), d.get("info"))

    def save(self, path=CALIB_FILE):
        with open(path, "w") as f:
            json.dump({"zero": self.zero, "scale": self.scale, "grip": self.grip, "info": self.info}, f, indent=1)

    def numbers(self, q):
        """Simulator angles (radians) -> firmware numbers (not yet rounded)."""
        return {j: self.zero[j] + self.scale[j] * math.degrees(q[SIM_JOINT[j]]) for j in FW_JOINTS}

    def angles(self, pos):
        """Firmware numbers -> simulator angles (radians)."""
        return {SIM_JOINT[j]: math.radians((pos[j] - self.zero[j]) / self.scale[j]) for j in FW_JOINTS}

    def whole(self, q, gap, keep_base=None):
        """
        The whole numbers to send for this pose. Rounding each joint on its own can leave the hand 4-5 mm
        off, so the three arm joints are rounded together, to the combination that puts the jaws closest.
        """
        f = self.numbers(q)
        out = {"base": int(round(f["base"])) if keep_base is None else keep_base, "wrist": int(round(f["wrist"]))}
        want = jaw_point(q, gap)
        best = None
        arm = ("shoulder", "upper", "elbow")
        for combo in itertools.product(*[(math.floor(f[j]), math.ceil(f[j])) for j in arm]):
            trial = dict(f, **dict(zip(arm, combo)))
            got = jaw_point(self.angles(trial), gap)
            err = math.dist(got[:3], want[:3]) + 20.0 * abs(got[3] - want[3])
            if best is None or err < best[0]:
                best = (err, combo)
        out.update(dict(zip(arm, (int(c) for c in best[1]))))
        return out

    def grip_number(self, gap):
        """Jaw gap (mm) -> grip number (10 = open ... 70 = closed)."""
        if self.grip:
            pts = sorted(self.grip, key=lambda p: p[1])
            g = float(np.interp(gap, [p[1] for p in pts], [p[0] for p in pts]))
        else:
            turned = math.degrees(R.theta_for_gap(min(max(gap, 0.0), R.GAP_MECH_MAX)) - R.THETA_CLOSED)
            g = GRIP_CLOSED - turned / GRIP_DEG_PER_UNIT
        return int(round(min(max(g, GRIP_OPEN), GRIP_CLOSED)))

    def check(self, numbers):
        for j, v in numbers.items():
            lo, hi = FW_LIMITS[j]
            if not lo <= v <= hi:
                raise ArmError(f"the real arm cannot do this: {j} would need {v}, its range is {lo}-{hi}")


def _solve(fun, p0, rounds=80):
    """Least squares by Levenberg-Marquardt (numpy only)."""
    p = np.array(p0, float)
    r = fun(p)
    cost, lam = float(r @ r), 1e-2
    for _ in range(rounds):
        J = np.empty((len(r), len(p)))
        for k in range(len(p)):
            h = 1e-4 * max(1.0, abs(p[k]))
            d = np.zeros(len(p))
            d[k] = h
            J[:, k] = (fun(p + d) - r) / h
        A, g = J.T @ J, J.T @ r
        improved = False
        while lam < 1e9:
            try:
                step = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), -g)
            except np.linalg.LinAlgError:
                lam *= 4
                continue
            r2 = fun(p + step)
            if float(r2 @ r2) < cost:
                p, r, cost, lam, improved = p + step, r2, float(r2 @ r2), max(lam / 3, 1e-7), True
                break
            lam *= 4
        if not improved or np.linalg.norm(step) < 1e-7:
            break
    return p, cost


def _touch_angles(x, y, z):
    """Simulator angles for the closed jaw ends touching (x, y, z) with the hand as upright as the arm allows."""
    for deg in sorted(range(-30, 61, 3), key=abs):
        t = math.radians(deg)
        r = math.hypot(x, y) - R.PAD_Z * math.cos(t)       # jaw end -> point on the hand's axis
        q = R.ik(r * x / math.hypot(x, y), r * y / math.hypot(x, y), z - R.PAD_Z * math.sin(t), t, 0.0)
        if q is not None:
            return q
    return None


def fit(points, start=None, board_shift=None):
    """
    Work out zero and scale of base, shoulder, upper and elbow from touched points.
    points: [{"xyz": (x, y, z) where the closed jaw ends touched, "pos": the firmware numbers read there}, ...]
    board_shift: also find how far the real board lies from where the simulator has it (forward, sideways mm).
                 Default: yes when there are at least 12 points, some of them raised.
    Returns (Calib, error of each point in mm). The shift found is in calib.info["board_shift"].
    """
    if len(points) < 5:
        raise ArmError("at least 5 touched points are needed")
    wrist_zero = float(np.mean([p["pos"].get("wrist", 95) for p in points]))
    if board_shift is None:
        board_shift = len(points) >= 12 and np.ptp([p["xyz"][2] for p in points]) > 20.0
    nj = 2 * len(FITTED)

    def calib_of(v):
        zero = {j: v[2 * k] for k, j in enumerate(FITTED)}
        scale = {j: v[2 * k + 1] for k, j in enumerate(FITTED)}
        zero["wrist"], scale["wrist"] = wrist_zero, 1.0
        return Calib(zero, scale)

    def errors(v):
        c = calib_of(v)
        dx, dy = (v[nj], v[nj + 1]) if len(v) > nj else (0.0, 0.0)
        out = []
        for p in points:
            got = jaw_point(c.angles(p["pos"]), 0.0, back=0.0)
            out += [got[0] - p["xyz"][0] - dx, got[1] - p["xyz"][1] - dy, got[2] - p["xyz"][2]]
        if len(v) > nj:                                    # the board is not far from where it should be
            out += [0.15 * dx, 0.15 * dy]
        return np.array(out)

    starts = []
    if start is not None:
        starts.append([x for j in FITTED for x in (start.zero[j], start.scale[j])])
    # first guess: assume the hand was upright at every point and fit a straight line for each joint
    guess = []
    qs = [_touch_angles(*p["xyz"]) for p in points]
    ok = [k for k, q in enumerate(qs) if q is not None]
    for j in FITTED:
        a = np.array([math.degrees(qs[k][SIM_JOINT[j]]) for k in ok])
        n = np.array([points[k]["pos"][j] for k in ok], float)
        if len(ok) >= 3 and np.ptp(a) > 3.0:
            s, z = np.polyfit(a, n, 1)
            s = math.copysign(min(max(abs(s), 0.4), 2.5), s)
        else:
            s, z = 1.0, float(np.mean(n))
        guess += [float(np.mean(n) - s * np.mean(a)), float(s)]
    starts.append(guess)
    for signs in itertools.product((1, -1), repeat=3):    # and, in case the hand was far from upright, every turning direction
        v = list(guess)
        for k, sg in zip((1, 2, 3), signs):
            if sg < 0:
                a_mean = (np.mean([points[i]["pos"][FITTED[k]] for i in ok]) - v[2 * k]) / v[2 * k + 1]
                v[2 * k + 1] = -v[2 * k + 1]
                v[2 * k] = float(np.mean([points[i]["pos"][FITTED[k]] for i in ok]) - v[2 * k + 1] * a_mean)
        starts.append(v)
    best = None
    for v0 in starts:
        v, cost = _solve(errors, v0)
        if all(0.3 < abs(v[2 * k + 1]) < 3.0 for k in range(len(FITTED))) and (best is None or cost < best[1]):
            best = (v, cost)
    if best is None:
        raise ArmError("could not make sense of these points")
    v = best[0]
    if board_shift:
        v, _ = _solve(errors, list(v) + [0.0, 0.0])
    e = errors(v)[:3 * len(points)].reshape(-1, 3)
    c = calib_of(v)
    per_point = [float(np.linalg.norm(row)) for row in e]
    c.info = {"points": len(points), "error_mm": round(float(np.sqrt(np.mean(np.sum(e * e, axis=1)))), 2),
              "board_shift": [round(float(v[nj]), 1), round(float(v[nj + 1]), 1)] if board_shift else [0.0, 0.0]}
    return c, per_point


def fit_arm(points, tilt_weight=0.3):
    """
    Shoulder, upper and elbow from touched points, using only how far from the base and how high each
    point is. The base number is left out: the turntable gear has play, so a base number read after
    moving it by hand is good to a few units only. The hand was held roughly upright at every point,
    which is used as a weak hint (tilt_weight mm per degree).
    Returns (zero, scale, how many mm further from the arm the board lies, error of each point in mm).
    """
    if len(points) < 6:
        raise ArmError("at least 6 touched points are needed")
    arm = ("shoulder", "upper", "elbow")

    def calib_of(v):
        zero = dict(zip(arm, v[0:6:2]), base=90.0, wrist=95.0)
        scale = dict(zip(arm, v[1:6:2]), base=1.0, wrist=1.0)
        return Calib(zero, scale)

    def errors(v):
        c, out = calib_of(v), []
        for p in points:
            x, y, z, t = jaw_point(c.angles(dict(p["pos"], base=90)), 0.0, back=0.0)
            out += [x - math.hypot(p["xyz"][0] + v[6], p["xyz"][1]), z - p["xyz"][2], tilt_weight * math.degrees(t)]
        return np.array(out + [0.05 * v[6]])

    best = None
    for ss, su, se in itertools.product((-0.7, 0.7, -1.0, 1.0), (0.77, -0.77, 1.0, -1.0), (1.0, 1.5, -1.0, -1.5)):
        n = {j: float(np.mean([p["pos"][j] for p in points])) for j in arm}
        for ze in (n["elbow"] - 60 * se, n["elbow"] - 30 * se):
            v, cost = _solve(errors, [n["shoulder"] - 10 * ss, ss, n["upper"] - 50 * su, su, ze, se, 10.0], rounds=40)
            if all(0.3 < abs(v[k]) < 3.0 for k in (1, 3, 5)) and (best is None or cost < best[1]):
                best = (v, cost)
    if best is None:
        raise ArmError("could not make sense of these points")
    v, _ = _solve(errors, best[0])
    e = errors(v)[:-1].reshape(-1, 3)
    c = calib_of(v)
    per = [float(math.hypot(r[0], r[1])) for r in e]
    return ({j: float(c.zero[j]) for j in arm}, {j: float(c.scale[j]) for j in arm}, float(v[6]), per)


def fit_base(readings):
    """
    Base zero and scale, and how far sideways the board lies, from base numbers read with the jaws
    centred over known squares. readings: [{"x": mm from the base axis, "y": mm sideways, "base": number}, ...]
    Returns (zero, scale, sideways shift mm, leftover of each reading in mm sideways).
    """
    if len(readings) < 4:
        raise ArmError("at least 4 squares are needed for the base")

    def errors(v):
        return np.array([v[0] + v[1] * math.degrees(math.atan2(r["y"] + v[2], r["x"])) - r["base"] for r in readings] + [0.02 * v[2]])

    a = np.array([math.degrees(math.atan2(r["y"], r["x"])) for r in readings])
    n = np.array([r["base"] for r in readings], float)
    k, z = np.polyfit(a, n, 1)
    v, _ = _solve(errors, [z, k, 0.0])
    left = errors(v)[:-1]
    mm = [float(e / v[1] * math.pi / 180.0 * math.hypot(r["x"], r["y"])) for e, r in zip(left, readings)]
    return float(v[0]), float(v[1]), float(v[2]), mm


BASE_PLAY = 3              # the play in the turntable, in base numbers: turning back, the base's servo runs this far before
                           # the arm follows. (About 4 degrees were measured on this arm; one base number is 1.45 degrees.)
if os.path.exists(SETTINGS_FILE):
    with open(SETTINGS_FILE) as _f:
        BASE_PLAY = int(json.load(_f).get("base_play", BASE_PLAY))

OVER_KNOWN = True          # does the Arduino's program know the word "over"? Found out when the arm is connected (knows_over).
                           # A word it does not know is NEVER sent: an older program answers it with an error, and the
                           # Pi then breaks the move off half way - the arm is left standing somewhere in between.


def knows_over(link):
    """
    Does the program on the Arduino know "over" (how far the base runs past its target)? Tried once, with a line
    that moves nothing: the word, and the grip sent to the number it already stands at.
    """
    if not hasattr(link, "_get"):
        return True                                        # the pretend arm
    try:
        grip = link.pos().get("grip")
        if grip is None:
            return False
        link.send(f"over {BASE_OVER} g {int(grip)}", timeout=15.0)
        return True
    except Exception:
        return False


def _over(n):
    return f"over {n} " if OVER_KNOWN else ""


def base_lines(now, target, force=False):
    """
    The lines for one base move. The turntable has play, so the base runs BASE_OVER numbers past its target and
    comes back, whichever way it turns - the Arduino does that by itself (arm_control.ino, setTarget):
      - going up (10 -> 90): to 93, then back to 90;
      - going down (90 -> 10): to 7, then back to 10.
    So one line is enough. Only to seat a base that already stands on its number (force) it is first sent a
    little below, and then up again.
    """
    if now == target:
        if not force:
            return []
        below = max(target - BASE_OVER, FW_LIMITS["base"][0])
        return ([f"{_over(BASE_OVER)}b {below}"] if below != target else []) + [f"{_over(BASE_OVER)}b {target}"]
    return [f"{_over(BASE_OVER)}b {target}"]


# ------------------------------------------------------------------ the real arm
class RealArm:
    """Repeats the simulator's moves on the real arm."""

    STEP_LOW, STEP_HIGH = 5.0, 16.0        # mm between the poses sent: small steps near the pieces, larger above them
    GRIP_WAIT = 0.35                       # seconds the arm stands still after the jaws opened or closed
    FAR_OUT, FAR_WAIT = 230.0, 0.6         # further from the base than this (mm) it stands still this long before going down
    TURN_LOW, TURN_HIGH = 2.0, 4.0         # and no joint turns more than this many units in one line: the joints of a
                                           # line each run at their own pace, so long lines stray off the path

    warp = None                            # set by control.make: (joint angles, commanded pose) -> (joint angles for the real
                                           # arm, with the single-square corrections of the board added - see robot.Board.fix_xy;
                                           # is this a pose of the hand over the table? - not one of the rest pose's fold)

    def __init__(self, link, calib, tallest=70.0, log=print):
        self.link, self.calib, self.log = link, calib, log
        self.low_z = tallest + 35.0         # below this height (above the table) the hand is among the pieces
        self.now = None                     # numbers the arm is at
        self.abort = False

    def sync(self):
        self.now = self.link.pos()
        return self.now

    def _send(self, numbers):
        changed = {j: v for j, v in numbers.items() if self.now.get(j) != v}
        if not changed:
            return
        self.calib.check(changed)
        if self.abort:
            raise ArmError("stopped")
        if "base" in changed:
            self.seat_base(changed.pop("base"))
        order = [j for j in FW_JOINTS + ["grip"] if j in changed]
        if order:
            self.link.send(" ".join(f"{LETTER[j]} {changed[j]}" for j in order))
        self.now.update(changed)

    def seat_base(self, number, force=False):
        """
        Turn the base to this number, always finishing the turn the same way (see base_lines), so that the
        play in the turntable falls the same way every time.
        """
        self.calib.check({"base": number})
        if self.abort:
            raise ArmError("stopped")
        for line in base_lines(self.now.get("base"), number, force):
            self.link.send(line)
        self.now["base"] = number

    def _lowest(self, numbers):
        """Lowest point of the hand (jaw ends or wrist) above the table for these numbers."""
        q = self.calib.angles(numbers)
        tip = jaw_point(q, 0.0, back=0.0)
        wrist = jaw_point(q, 0.0, back=R.hand_length(0.0))
        return min(tip[2], wrist[2])

    def reach(self, x, y, z, gap=0.0, back=0.0):
        """Numbers that put the jaws at (x, y, z above the table), hand as upright as the real joints allow. None if impossible."""
        for deg in sorted(range(-30, 61, 3), key=abs):
            t = math.radians(deg)
            r0 = math.hypot(x, y)
            r = r0 - R.PAD_Z * math.cos(t) + back * math.sin(t)
            q = R.ik(r * x / r0, r * y / r0, z - R.PAD_Z * math.sin(t) - back * math.cos(t), t, gap)
            if q is None:
                continue
            n = self.calib.whole(q, gap)
            if all(FW_LIMITS[j][0] <= v <= FW_LIMITS[j][1] for j, v in n.items()):
                return n
        return None

    def safe_order(self, now, target):
        """For a big move (start-up): the order of single joints that keeps the hand highest on the way."""
        arm = [j for j in ("shoulder", "upper", "elbow") if now.get(j) != target[j]]
        best = None
        for order in itertools.permutations(arm):
            cur, low = dict(now), 1e9
            for j in order:
                a = cur[j]
                for k in range(1, 11):
                    cur[j] = a + (target[j] - a) * k / 10
                    low = min(low, self._lowest(cur))
            if best is None or low > best[0]:
                best = (low, order)
        ends = min(self._lowest(now), self._lowest(dict(now, **{j: target[j] for j in arm})))
        if best is not None and best[0] < min(40.0, ends - 10.0):
            self.log(f"careful: on the way the hand comes down to {best[0]:.0f} mm above the table")
        return [{j: target[j]} for j in (best[1] if best else ())] + [{"wrist": target["wrist"]}, {"base": target["base"]}]

    def go_safely(self, target):
        """A big move from an unknown pose: one joint at a time, in the order that keeps the hand highest."""
        for step in self.safe_order(self.now, target):
            self._send(step)

    rest_base = 92             # the base's number in the rest pose (set by control.make): every square is come to from there
    step_base = None           # while the hand is moved in small steps: the base number it is meant to stand at

    def commands(self, numbers, now, plain_base=False):
        """The firmware lines that take the arm from `now` to `numbers` (now is updated). The base gets its own lines."""
        changed = {j: v for j, v in numbers.items() if now.get(j) != v}
        out = []
        if plain_base and "base" in numbers:
            # A small step of the arrow buttons. The base's servo goes straight to its place, without running past
            # and back - but the turntable has play, so "its place" depends on the way it turns:
            #   a move from rest left the arm pushed BASE_OVER numbers towards the far side of rest (the servo then
            #   came back, the arm stayed). A step the same way: the servo must stand those BASE_OVER numbers further
            #   to push the arm on. A step back: it first has to cross the play (BASE_PLAY numbers).
            # Reckoned like this every step moves the arm by what it should, at once and both ways, and the arm stands
            # just as a move from rest to that same number would leave it.
            changed.pop("base", None)
            b = numbers["base"]
            before = self.step_base if self.step_base is not None else now.get("base", b)
            if b != before:
                way = 1 if b > before else -1
                side = 1 if b >= self.rest_base else -1
                servo = b + (BASE_OVER * side if way == side else (BASE_OVER - BASE_PLAY) * side)
                servo = int(min(max(servo, FW_LIMITS["base"][0]), FW_LIMITS["base"][1]))
                if servo != now.get("base"):
                    out.append(f"{_over(0)}b {servo}")
                    now["base"] = servo
            self.step_base = b
        elif "base" in changed:
            self.step_base = None
            b = changed.pop("base")
            out += base_lines(now.get("base"), b)         # running past and back (see base_lines)
            now["base"] = b
        else:
            self.step_base = None if not plain_base else self.step_base
        order = [j for j in FW_JOINTS + ["grip"] if j in changed]
        if order:
            out.append(" ".join(f"{LETTER[j]} {changed[j]}" for j in order))
        now.update(changed)
        return out

    def play(self, tape, plain_base=False, hold_base=False):
        """
        plain_base: turn the base straight to its number, without going past it first (keyboard steps).
        hold_base: the base is not turned at all (a step straight out or in).
        tape: what the simulator did, a list of
          ("q", joint angles, (x, y, z, tilt, gap))   a pose on the way
          ("arc", True/False)                         start / end of a swing of the base
          ("gap", mm, piece kind or None)             open or close the jaws (on this kind of piece)
          ("wait", mm from the base)                  the hand stands above the spot where it will go down
        """
        self.sync()                         # the arm may have been moved from its own page since last time
        self.abort = False
        # 1. turn the tape into the lines to send, and check all of them before the arm moves at all
        lines, base, in_arc, last_xyz, pending, last_n = [], None, False, None, None, None
        arm_joints = ("shoulder", "upper", "elbow", "wrist")

        # The simulator's squares lie where they really are; the real arm is sent to where it has to go to arrive
        # there (the board's single-square corrections). shaped: the joint angles with that in. aim: the base number
        # to stand at from a pose on - that of the next place where the hand goes down among the pieces. The base
        # turns there while the hand is still high (at the end of the swing, or above the pieces), never among them.
        shaped, aim = {}, {}
        if self.warp is not None:
            coming = None
            for i in range(len(tape) - 1, -1, -1):
                it = tape[i]
                if it[0] == "arc" and it[1]:
                    coming = None                       # what lies beyond the next swing is that swing's business
                elif it[0] == "q":
                    shaped[i], hand = self.warp(it[1], it[2])
                    if hand and it[2][2] < self.low_z:
                        coming = self.calib.numbers(shaped[i])["base"]
                    if coming is not None:
                        aim[i] = int(round(coming))

        def flush():
            nonlocal pending, base, last_xyz, last_n
            if pending is None:
                return
            q, cmd, i = pending
            turning = in_arc or base is None
            n = self.calib.whole(q, cmd[4], keep_base=None if turning else base)
            if i in aim and (turning or cmd[2] >= self.low_z):
                n["base"] = aim[i]                                          # high up: the base goes where the hand comes down
            elif not turning and abs(self.calib.numbers(q)["base"] - base) >= 2.0:
                n["base"] = int(round(self.calib.numbers(q)["base"]))      # a real turn outside a swing (rare)
            base, last_xyz, pending, last_n = n["base"], cmd[:3], None, n
            self.calib.check(n)
            lines.append(n)

        for i, item in enumerate(tape):
            if item[0] == "q":
                _, q, cmd = item
                q = shaped.get(i, q)
                first = base is None
                pending = (q, cmd, i)
                if first and not in_arc:
                    flush()
                elif not in_arc:
                    low = min(cmd[2], last_xyz[2]) < self.low_z
                    f = self.calib.numbers(q)
                    if (math.dist(cmd[:3], last_xyz) >= (self.STEP_LOW if low else self.STEP_HIGH)
                            or max(abs(f[j] - last_n[j]) for j in arm_joints) >= (self.TURN_LOW if low else self.TURN_HIGH)):
                        flush()
            elif item[0] == "arc":
                if item[1]:
                    flush()
                    in_arc = True
                else:
                    flush()                               # the whole swing is one line: the base turns once
                    in_arc = False
            elif item[0] == "gap":
                flush()
                # the real jaws only ever go all the way: closed (they squeeze the piece; the simulator's jaws stop
                # at it) or open
                closing = item[1] < 0.75 * R.GAP_MAX
                kind = item[2] if len(item) > 2 else None           # every kind of piece may have a closed number of its own
                lines.append({"grip": grip_closed(kind) if closing else GRIP_OPEN})
            elif item[0] == "wait":
                flush()
                if item[1] >= self.FAR_OUT:               # far out the stretched arm swings: it stands still before going down
                    lines.append({"wait": self.FAR_WAIT})
        flush()
        # 2. write them as firmware lines and hand the whole move over in one piece
        now, cmds, first, stops = dict(self.now), [], True, {}        # stops: after this many commands -> seconds to stand still
        for n in lines:
            if "wait" in n:
                if cmds:
                    stops[len(cmds)] = max(stops.get(len(cmds), 0.0), n["wait"])
                continue
            if hold_base:
                n.pop("base", None)
            self.calib.check(n)
            if first and "base" in n:
                if max(abs(n[j] - now.get(j, n[j])) for j in FW_JOINTS) > 6:      # start-up: a big move, one joint at a time
                    for step in self.safe_order(now, n):
                        cmds += self.commands(step, now)
                first = False
            new = self.commands(n, now, plain_base)
            cmds += new
            if new and set(n) == {"grip"}:
                stops[len(cmds)] = max(stops.get(len(cmds), 0.0), self.GRIP_WAIT)     # the jaws have just opened or closed
        if cmds:
            cmds[0] = f"load {SERVOS_AT_ONCE} speed 60 " + cmds[0]
            # the move goes to the arm in pieces that end where the jaws open or close, or where the hand stands far
            # out above the spot it will go down on. After each such piece the arm stands still for a moment: so that
            # the jaws are really all the way open (or shut on the piece) before the hand goes down (or lifts), and
            # so that the stretched arm has stopped swinging.
            start = 0
            for end in sorted(stops) + [len(cmds)]:
                if end > start:
                    if self.abort:
                        raise ArmError("stopped")
                    self.link.run(cmds[start:end])
                    if end < len(cmds):
                        time.sleep(stops[end])
                start = end
            self.now = now
        return len(cmds)
