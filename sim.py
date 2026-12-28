"""
sim.py - physics simulation of the chess arm (MuJoCo).

ChessSim builds the scene (arm + board + pieces) and gives the arm the same
high-level actions the real robot needs: go over a square, grip, lift, carry, place.
All lengths are in mm, angles in radians.
"""
import functools
import json
import math
import os

import mujoco

import robot as R

HERE = os.path.dirname(os.path.abspath(__file__))
GRIP_BACK = R.PAD_LEN / 2   # the "grip point" is the middle of the 29.6 mm jaws
CTRL_DT = 0.01              # new joint targets every 10 ms
START_BACK = ["rook", "knight", "bishop", "queen", "king", "bishop", "knight", "rook"]


SETTINGS_FILE = os.path.join(HERE, "arm_settings.json")     # {"base_past": 2, "fold": 50}


def settings():
    """What is saved in arm_settings.json (empty if there is no such file yet)."""
    try:
        with open(SETTINGS_FILE) as f:
            return dict(json.load(f))
    except (OSError, ValueError):
        return {}


def save_setting(name, value):
    """Remember one setting, keeping the others."""
    s = settings()
    s[name] = value
    with open(SETTINGS_FILE, "w") as f:
        json.dump(s, f)


class Unreachable(Exception):
    pass


def start_position():
    out = []
    for i, f in enumerate("abcdefgh"):
        # yaw: black (the robot's side) faces away from the arm, white faces the arm - this matters for the knights
        out += [dict(name=f"w_{f}1", kind=START_BACK[i], square=f + "1", white=True, yaw=math.pi),
                dict(name=f"w_{f}2", kind="pawn", square=f + "2", white=True, yaw=math.pi),
                dict(name=f"b_{f}8", kind=START_BACK[i], square=f + "8", white=False, yaw=0.0),
                dict(name=f"b_{f}7", kind="pawn", square=f + "7", white=False, yaw=0.0)]
    return out


# ---------------------------------------------------------------- reach / tilt
MAX_SIDE_LEAN = math.radians(3.5)
MAX_SKEW = math.radians(14.0)       # a knight may be gripped this far off square; beyond it, go via another square


def grip_ik(x, y, z, tilt, gap, margin=0.5, align=True):
    """
    Joint angles that put the grip point (middle of the jaws) at (x, y, z).
    align=True also turns the hand (roll) so the jaws close along the board's y axis, whatever the
    base angle. A piece then keeps its direction when it is carried, and a knight that faces
    forwards is held by its flat sides.
    On far squares the hand must lean outwards, and a turned, leaning hand would grip the knight
    with slanted jaws and tip it sideways. So the turn is limited to what keeps that slant under
    3.5 degrees; the knight then ends up turned a few degrees instead, which does no harm.
    """
    rg, pg = math.hypot(x, y), math.atan2(y, x)
    st = abs(math.sin(tilt))
    most = math.pi if st < math.sin(MAX_SIDE_LEAN) else math.asin(math.sin(MAX_SIDE_LEAN) / st)
    yaw = pg
    for _ in range(4):                                   # the jaw block sits off the hand axis, so the base angle
        roll = max(-most, min(most, yaw)) if align else 0.0      # and the roll depend on each other a little
        yaw = pg - math.asin(max(-1.0, min(1.0, -R.PAD_Z * math.sin(roll) / max(rg, 1e-6))))
    roll = max(-most, min(most, yaw)) if align else 0.0
    ar = rg * math.cos(pg - yaw) - R.PAD_Z * math.cos(roll) * math.cos(tilt)      # point on the hand axis, in the arm's plane
    az = z - R.PAD_Z * math.cos(roll) * math.sin(tilt)
    tr = ar + GRIP_BACK * math.sin(tilt)                 # fingertip
    tz = az - GRIP_BACK * math.cos(tilt)
    return R.ik(tr * math.cos(yaw), tr * math.sin(yaw), tz, tilt, gap, roll, margin)


def elbow_angle(q):
    """Angle between upper arm and forearm (deg): 180 = straight, small = folded."""
    a1 = (math.pi / 2 - R.L1_LEAN) - q["shoulder"]
    a2 = -(q["shoulder"] + q["elbow"])
    return math.degrees(math.pi - abs((a1 - a2 + math.pi) % (2 * math.pi) - math.pi))


POSE_CHECK = None       # optional extra test of a pose (joint angles -> True/False): the real arm's joint limits


def set_pose_check(fn):
    """Make the simulator plan only with poses that fn accepts (used when the real arm is connected)."""
    global POSE_CHECK
    POSE_CHECK = fn
    _tilt_range.cache_clear()


def pose_ok(r, z, tilt):
    """Can the arm hold the grip point at radius r, height z (above the table) with this hand tilt?"""
    for gap in (0.0, R.GAP_MAX):                         # the hand is 8 mm longer when closed
        q = grip_ik(r, 0.0, z, tilt, gap, margin=4.0)
        if q is None or elbow_angle(q) < 28.0:
            return False
        if POSE_CHECK is not None and not POSE_CHECK(q):
            return False
    back = R.hand_length(R.GAP_MAX) - GRIP_BACK          # grip point -> wrist joint
    wr = r - back * math.sin(tilt) - R.PAD_Z * math.cos(tilt)
    wz = z + back * math.cos(tilt) - R.PAD_Z * math.sin(tilt)
    if wr < 78.0 and wz < R.TURNTABLE_TOP_Z + 78.0:       # wrist would be inside the servo towers
        return False
    if z - GRIP_BACK * math.cos(tilt) - 8.0 * abs(math.sin(tilt)) < 1.0:   # pad corner below the table
        return False
    return True


def _dist0(run):
    return 0 if run[0] <= 0 <= run[1] else min(abs(run[0]), abs(run[1]))


@functools.lru_cache(maxsize=None)
def _tilt_range(r_mm, z_mm):
    best = None
    run = None
    for deg in range(-40, 66):
        if pose_ok(float(r_mm), float(z_mm), math.radians(deg)):
            run = (run[0], deg) if run else (deg, deg)
        else:
            if run and (best is None or _dist0(run) < _dist0(best)):
                best = run
            run = None
    if run and (best is None or _dist0(run) < _dist0(best)):
        best = run
    return None if best is None else (math.radians(best[0]), math.radians(best[1]))


def tilt_range(x, y, z):
    """(lowest, highest) hand tilt that works at this point, or None if out of reach."""
    return _tilt_range(int(round(math.hypot(x, y))), int(round(z)))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


# ---------------------------------------------------------------- grips
def default_grips(info):
    """Starting guess: bottom edge of the jaws level with the bottom of the grip band; close until the V-grooves squeeze it."""
    return {k: {"z": round(v["grip_z0"] + GRIP_BACK, 1),
                "close": v.get("grip_close", round(max(0.0, R.gap_for_round(v["grip_dia"]) - 1.5), 1)), "open": R.GAP_MAX}
            for k, v in info.items()}


def load_grips(info):
    path = os.path.join(HERE, "grips.json")
    g = default_grips(info)
    if os.path.exists(path):
        with open(path) as f:
            for k, v in json.load(f).items():
                g[k].update(v)
    return g


# ---------------------------------------------------------------- simulation
class ChessSim:
    PARK = (110.0, 0.0, 190.0, 0.0, R.GAP_MAX)        # the "gate": hand hanging in front of the base, where every move starts and ends
    # the rest pose itself: from the gate the arm folds back until the whole hand is behind the front of the
    # base, so that it does not stand between the camera and the board (simulator joint angles, degrees)
    REST = {"shoulder": -66.7, "elbow": 28.8, "wrist": 98.5}
    # how much of that way the arm really folds at rest, in percent: 100 = all the way back, 0 = it stays at the gate.
    # ("fold 50" in control.py changes it; the less it folds, the nearer the hand hangs to the camera's view of the board)
    FOLD = min(max(float(settings().get("fold", 50)), 0.0), 100.0)

    def __init__(self, board=None, pieces=None, pad_friction=0.7, viewer=None, recorder=None, grips=None):
        self.board = board or R.Board()
        self.info = R.load_pieces_info()
        self.pieces = pieces if pieces is not None else start_position()
        xml = R.build_xml(self.board, self.pieces, self.info, pad_friction=pad_friction)
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        self.viewer, self.recorder = viewer, recorder
        names = R.JOINTS + ["finger_right", "finger_left"]
        self.act = {n: mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in names}
        self.qadr = {n: self.m.jnt_qposadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in names + ["jaw_right", "jaw_left"]}
        self.body = {p["name"]: mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, p["name"]) for p in self.pieces}
        self.kind = {p["name"]: p["kind"] for p in self.pieces}
        self.steps_per_ctrl = int(round(CTRL_DT / self.m.opt.timestep))
        self.speed = 180.0                  # mm/s of the grip point
        self.grips = grips or load_grips(self.info)
        self.finger_gap = R.GAP_MAX
        self.align = False                  # True: the hand is turned so the jaws close across the board (for knights)
        # polar = move sideways the way the real arm must: swing the base once, and slide in or out along a
        # ray, instead of a straight line (on the real arm every base move wobbles 5 units past its target)
        self.polar = False
        self.overshoot = math.radians(5.0)  # how far the real base swings past its target before settling
        # seat = (side, before, past): how the real base settles on a new angle. It always arrives from the
        # same side: it swings `past` radians beyond the target towards `side` (+1 = to the arm's left)
        # and comes back; when it comes from that side, it first goes `before` radians short of the target.
        self.seat = None
        self.swing_radius = 140.0           # long swings are not made closer to the base than this (mm)
        self.tape = None                    # set to a list to record every pose, for repeating on the real arm
        self.tallest = max(v["height"] for v in self.info.values())
        self.cmd = None                     # commanded grip point: (x, y, z, tilt, gap); z above the table
        self.folded = False                 # True while the arm is folded back in its rest pose (cmd is then the gate)
        self.park(instant=True)
        mujoco.mj_forward(self.m, self.d)
        self.run(0.4)

    # ------------------------------------------------------------ low level
    def _apply(self, x, y, z, tilt, gap):
        q = grip_ik(x, y, z, tilt, gap, align=self.align)
        if q is None:
            raise Unreachable(f"x={x:.0f} y={y:.0f} z={z:.0f} tilt={math.degrees(tilt):.0f} deg")
        for n in R.JOINTS:
            self.d.ctrl[self.act[n]] = q[n]
        self.cmd = (x, y, z, tilt, gap)
        if self.tape is not None:
            self.tape.append(("q", q, self.cmd))
        return q

    def _fingers_cmd(self, gap):
        th = R.theta_for_gap(clamp(gap, 0.0, R.GAP_MECH_MAX))     # link angle that gives this jaw gap
        self.d.ctrl[self.act["finger_right"]] = th
        self.d.ctrl[self.act["finger_left"]] = th
        self.finger_gap = gap

    def _tick(self):
        for _ in range(self.steps_per_ctrl):
            mujoco.mj_step(self.m, self.d)
        if self.viewer is not None:
            self.viewer.sync()
        if self.recorder is not None:
            self.recorder(self)

    def run(self, seconds):
        for _ in range(int(seconds / CTRL_DT)):
            self._tick()

    def _rest_angles(self):
        """(gate, rest): the joint angles at the gate and folded back; rest is None if the real joints cannot do it."""
        gate = grip_ik(*self.PARK, align=False)
        k = self.FOLD / 100.0
        rest = dict(gate, **{j: gate[j] + (math.radians(v) - gate[j]) * k for j, v in self.REST.items()})
        return gate, (rest if POSE_CHECK is None or POSE_CHECK(rest) else None)

    def _fold(self, back):
        """Between the gate and the rest pose the joints turn evenly (back=True: fold back, False: come forward)."""
        gate, rest = self._rest_angles()
        if rest is None or self.folded == back:
            return
        a, b = (gate, rest) if back else (rest, gate)
        n = max(1, int(1.3 / CTRL_DT))
        for k in range(1, n + 1):
            q = {j: a[j] + (b[j] - a[j]) * k / n for j in a}
            for j in R.JOINTS:
                self.d.ctrl[self.act[j]] = q[j]
            if self.tape is not None:
                x, y, z, tilt = R.fk(q, self.PARK[4])                # where the jaw ends are on the way (for the real arm's step sizes)
                self.tape.append(("q", q, (x, y, z + GRIP_BACK * math.cos(tilt), tilt, self.PARK[4])))
            self._tick()
        self.folded = back
        self.cmd = self.PARK

    def unfold(self):
        """Out of the rest pose, to the gate in front of the base."""
        self._fold(False)

    def set_fold(self, percent):
        """Change how far back the arm folds at rest (0-100 percent), remember it, and go to the new rest pose."""
        self.unfold()
        ChessSim.FOLD = min(max(float(percent), 0.0), 100.0)
        save_setting("fold", ChessSim.FOLD)
        self.park()
        return ChessSim.FOLD

    def _line(self, x, y, z, tilt, gap, speed):
        """Straight line in (x, y, z, tilt, gap) from the current command."""
        if self.folded:
            self._fold(False)
        x0, y0, z0, t0, g0 = self.cmd
        dist = max(math.dist((x, y, z), (x0, y0, z0)), abs(tilt - t0) * 150.0, abs(gap - g0) * 4.0)
        n = max(1, int(dist / speed / CTRL_DT))
        for k in range(1, n + 1):
            a = k / n
            self._apply(x0 + (x - x0) * a, y0 + (y - y0) * a, z0 + (z - z0) * a, t0 + (tilt - t0) * a, g0 + (gap - g0) * a)
            self._tick()

    def move_to(self, x, y, z, tilt=None, gap=None, speed=None):
        """
        Move the grip point in a straight line to (x, y, z above the table).
        The hand tilt follows `tilt` if given, but is always kept inside what the arm can do
        at each point on the way (far squares force the hand to lean outwards).
        `gap` does not move the fingers: it says for which pad gap the grip point is meant
        (the pads sit about 4 mm further out along the hand when closed than when open).
        """
        x0, y0, z0, t0, g0 = self.cmd
        gap = g0 if gap is None else gap
        speed = speed or self.speed
        goal = t0 if tilt is None else tilt
        dist = math.dist((x, y, z), (x0, y0, z0))
        n = max(1, int(math.ceil(dist / 8.0)))
        for k in range(1, n + 1):
            a = k / n
            px, py, pz = x0 + (x - x0) * a, y0 + (y - y0) * a, z0 + (z - z0) * a
            rng = tilt_range(px, py, pz)
            if rng is None:
                raise Unreachable(f"x={px:.0f} y={py:.0f} z={pz:.0f}")
            want = t0 + (goal - t0) * a
            spare = min(math.radians(2.0), (rng[1] - rng[0]) / 2.0)       # not right on the edge of what the arm can do
            self._line(px, py, pz, clamp(want, rng[0] + spare, rng[1] - spare), g0 + (gap - g0) * a, speed)

    def fingers(self, gap, wait=0.3, kind=None):
        """
        Open or close the gripper to this pad gap (mm). The arm itself does not move, as on the real robot.
        kind: the piece the jaws are closing on (the real arm squeezes a knight with another number than the rest).
        """
        g0 = self.finger_gap
        if self.tape is not None:
            self.tape.append(("gap", gap, kind))
        n = max(1, int(abs(gap - g0) / 60.0 / CTRL_DT))     # about 60 mm/s of jaw travel
        for k in range(1, n + 1):
            self._fingers_cmd(g0 + (gap - g0) * k / n)
            self._tick()
        self.run(wait)

    def park(self, instant=False):
        """Rest pose: through the gate in front of the base, then folded back clear of the board and of the camera's view of it."""
        if instant:
            self.align = False
            q = self._apply(*self.PARK)
            self._fingers_cmd(0.0)                  # at rest the jaws are closed
            rest = self._rest_angles()[1]
            if rest is not None:
                q, self.folded = rest, True
                for n in R.JOINTS:
                    self.d.ctrl[self.act[n]] = q[n]
            else:
                self.folded = False
            for n in R.JOINTS:
                self.d.qpos[self.qadr[n]] = q[n]
            th = R.theta_for_gap(R.GAP_MAX)
            for side in ("right", "left"):
                self.d.qpos[self.qadr["finger_" + side]] = th
                self.d.qpos[self.qadr["jaw_" + side]] = -th
            self._fingers_cmd(R.GAP_MAX)
            return
        if self.folded:
            if self.finger_gap > 0.5:
                self.fingers(0.0)                   # at rest the jaws are always closed
            return
        # straight up first, clear of every piece (as high as the arm can go there, far squares allow a little less)
        x, y, z = self.cmd[0], self.cmd[1], self.top + self.tallest + 40.0
        while z > self.cmd[2] + 1.0 and tilt_range(x, y, z) is None:
            z -= 5.0
        self.rise(z)
        self.across(self.PARK[0], self.PARK[1], max(self.cmd[2], self.PARK[2]), 0.0, R.GAP_MAX)
        self.move_to(*self.PARK)
        self.align = False
        self._fold(True)
        if self.finger_gap > 0.5:
            self.fingers(0.0)                       # at rest the jaws are always closed (only once the hand is away from the pieces)

    # ------------------------------------------------------------ helpers
    @property
    def top(self):
        return self.board.top_z

    def xy(self, where):
        """A square name like 'e4', or an (x, y) tuple in mm."""
        return self.board.square_xy(where) if isinstance(where, str) else where

    def rise(self, z):
        """Straight up to z above the table (no move if already higher)."""
        x, y, cz, t, g = self.cmd
        if cz < z:
            self.move_to(x, y, z)

    def travel(self, where, z, tilt=None):
        """Go over `where` at height z above the board, without dipping on the way."""
        x, y = self.xy(where)
        self.rise(self.top + z)
        self.across(x, y, max(self.cmd[2], self.top + z), tilt)
        if self.cmd[2] > self.top + z + 0.5:
            self.move_to(x, y, self.top + z, tilt)

    def legs(self, a, b):
        """
        The way the hand goes sideways from a to b, as a list of legs ("line" | "ray" | "arc", [points]).
        Straight line normally. In polar mode: one swing of the base (arc) at the smaller of the two
        distances from the base, and a slide along a ray for the rest, so the arm lifts over the
        pieces where it can reach highest.
        """
        ax, ay = self.xy(a)
        bx, by = self.xy(b)
        ra, pa, rb, pb = math.hypot(ax, ay), math.atan2(ay, ax), math.hypot(bx, by), math.atan2(by, bx)
        if not self.polar or math.dist((ax, ay), (bx, by)) < 1.0:
            n = max(1, int(math.dist((ax, ay), (bx, by)) / 10.0))
            return [("line", [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(1, n + 1)])]
        r = min(ra, rb)
        if abs(pb - pa) * r > 30.0:
            r = max(r, self.swing_radius)                  # a long swing close to the base throws the piece about

        def ray(ang, r0, r1):
            n = max(1, int(abs(r1 - r0) / 10.0))
            return ("ray", [((r0 + (r1 - r0) * k / n) * math.cos(ang), (r0 + (r1 - r0) * k / n) * math.sin(ang)) for k in range(1, n + 1)])
        n = max(1, int(abs(pb - pa) * r / 8.0))
        arc = ("arc", [(r * math.cos(pa + (pb - pa) * k / n), r * math.sin(pa + (pb - pa) * k / n)) for k in range(1, n + 1)])
        out = []
        if abs(ra - r) > 0.5:
            out.append(ray(pa, ra, r))
        if abs(pb - pa) * r > 0.5:
            out.append(arc)
        if abs(rb - r) > 0.5:
            out.append(ray(pb, r, rb))
        return out

    def settle_stops(self, start, end):
        """Angles the base passes through after reaching `end` (coming from `start`), before it rests on `end`."""
        turn = end - start
        if abs(turn) < 1e-6:
            return []
        if self.seat is None:
            return [end + math.copysign(self.overshoot, turn)]
        side, before, past = self.seat
        return [a for a in [end + math.copysign(past, turn)] if abs(a) < 2.0]     # past the target, the way it was turning, and back

    def path_points(self, a, b):
        """Every point the hand passes over from a to b, including the base's swing past its target."""
        ax, ay = self.xy(a)
        pts = [(ax, ay)]
        for kind, leg in self.legs(a, b):
            if kind == "arc":
                (x0, y0), (x1, y1) = pts[-1], leg[-1]
                r, end = math.hypot(x1, y1), math.atan2(y1, x1)
                for a in self.settle_stops(math.atan2(y0, x0), end):
                    n = max(1, int(abs(a - end) * r / 10.0))
                    leg = leg + [(r * math.cos(end + (a - end) * k / n), r * math.sin(end + (a - end) * k / n)) for k in range(1, n + 1)]
            pts += leg
        return pts

    def across(self, x, y, z, tilt=None, gap=None):
        """Sideways move at height z (above the table) to (x, y)."""
        if not self.polar:
            return self.move_to(x, y, z, tilt, gap)
        for kind, leg in self.legs((self.cmd[0], self.cmd[1]), (x, y)):
            if kind == "arc":                                  # only the base turns; hand tilt stays as it is
                if self.tape is not None:
                    self.tape.append(("arc", True))
                start = math.atan2(self.cmd[1], self.cmd[0])
                for px, py in leg:
                    self.move_to(px, py, z)
                r, end = math.hypot(*leg[-1]), math.atan2(leg[-1][1], leg[-1][0])
                stops = self.settle_stops(start, end)          # the real base swings past and comes back
                for a in stops:
                    self.move_to(r * math.cos(a), r * math.sin(a), z)
                if stops:
                    self.move_to(leg[-1][0], leg[-1][1], z)
                if self.tape is not None:
                    self.tape.append(("arc", False))
            else:
                self.move_to(leg[-1][0], leg[-1][1], z, tilt, gap)
        self.move_to(x, y, z, tilt, gap)

    def surface(self, where):
        """Height of whatever the piece stands on at this spot: the board, or the table beside it."""
        x, y = self.xy(where)
        bd = self.board
        quad = [bd.cell_xy(-0.5, -0.5), bd.cell_xy(-0.5, 7.5), bd.cell_xy(7.5, 7.5), bd.cell_xy(7.5, -0.5)]   # the board as it really lies
        turns = [(q[0] - p[0]) * (y - p[1]) - (q[1] - p[1]) * (x - p[0]) for p, q in zip(quad, quad[1:] + quad[:1])]
        on_board = all(v >= -1e-6 for v in turns) or all(v <= 1e-6 for v in turns)
        return bd.top_z if on_board else 0.0

    def grip_tilts(self, where, kind):
        """Hand tilts that work for gripping AND setting down this kind of piece here, with 2 degrees to spare."""
        x, y = self.xy(where)
        z = self.surface(where) + self.grips[kind]["z"]
        ra, rb = tilt_range(x, y, z), tilt_range(x, y, z + 2.0)
        if ra is None or rb is None:
            return None
        lo, hi = max(ra[0], rb[0]), min(ra[1], rb[1])
        if lo > hi:
            return None
        spare = math.radians(2.0)
        if hi - lo > 2 * spare:
            lo, hi = lo + spare, hi - spare
        return lo, hi

    def common_tilt(self, a, b, kind):
        """
        A piece keeps the angle it was gripped at, so pick and place should use the same hand tilt.
        Returns (tilt_pick, tilt_place); they are equal when both squares allow a common tilt.
        """
        ra, rb = self.grip_tilts(a, kind), self.grip_tilts(b, kind)
        if ra is None or rb is None:
            raise Unreachable(f"{a if ra is None else b} is out of reach for a {kind}")
        lo, hi = max(ra[0], rb[0]), min(ra[1], rb[1])
        if lo <= hi:
            t = clamp(0.0, lo, hi)
            return t, t
        return (ra[1], rb[0]) if ra[1] < rb[0] else (ra[0], rb[1])

    # ------------------------------------------------------------ pick / place
    def pick(self, where, kind, tilt, travel_z, carry_z, offset=(0.0, 0.0)):
        """Grip the piece standing on `where` with the hand at `tilt`, then lift it to carry_z (above the board)."""
        g = self.grips[kind]
        x, y = self.xy(where)
        x, y = x + offset[0], y + offset[1]
        self.rise(self.top + travel_z)
        # a round piece can be gripped from any side; a knight only by its flat sides, so the hand turns for it
        self.align = not self.info[kind].get("round", True)
        self.unfold()                                     # out of the rest pose first
        self.fingers(g["open"], wait=0.1)                 # the jaws open fully first, up here, long before the hand goes down
        self.travel((x, y), travel_z, tilt)
        self.settle(x, y)                                 # lets the hand stop swinging before going down
        # go down with the pads open, to the pose where the CLOSED pads will sit on the grip drum
        self.move_to(x, y, self.surface(where) + g["z"], tilt, gap=g["close"], speed=self.speed * 0.5)
        self.fingers(g["close"], kind=kind)
        self.move_to(x, y, self.top + carry_z, speed=self.speed * 0.6)

    def settle(self, x, y):
        """Stand still above this spot before the hand goes down. The real arm is told how far out that is: far out it waits longer."""
        self.run(0.25)
        if self.tape is not None:
            self.tape.append(("wait", math.hypot(x, y)))

    def set_down_point(self, where, kind, tilt_pick, tilt):
        """Where the grip point must be so that the BASE of a piece gripped at tilt_pick lands on `where`."""
        g = self.grips[kind]
        x, y = self.xy(where)
        d = tilt - tilt_pick                              # how far the piece leans (radians)
        hg = g["z"]
        base_r = self.info[kind]["base_dia"] / 2
        r = math.hypot(x, y)
        r_grip = r - hg * math.sin(d)
        z_grip = hg * math.cos(d) + base_r * abs(math.sin(d)) + 1.0
        return x * r_grip / r, y * r_grip / r, self.surface(where) + z_grip

    def place(self, where, kind, tilt_pick, tilt, carry_z, travel_z):
        """Set the held piece down on `where`, open, and rise to travel_z."""
        g = self.grips[kind]
        gx, gy, gz = self.set_down_point(where, kind, tilt_pick, tilt)
        self.travel((gx, gy), carry_z, tilt)
        self.settle(gx, gy)
        self.move_to(gx, gy, gz, tilt, speed=self.speed * 0.5)
        self.run(0.15)
        self.fingers(g["open"])
        self.move_to(gx, gy, self.top + travel_z)
        self.align = False

    def clear_height(self, a, b, obstacles, margin=38.0):
        """Tallest piece standing near the straight path a -> b (obstacles: list of (x, y, height))."""
        if self.polar:
            pts = self.path_points(a, b)
            return max([oh for ox, oy, oh in obstacles if any(math.hypot(ox - px, oy - py) < margin for px, py in pts)], default=0.0)
        ax, ay = self.xy(a)
        bx, by = self.xy(b)
        h = 0.0
        L2 = (bx - ax) ** 2 + (by - ay) ** 2
        for ox, oy, oh in obstacles:
            t = 0.0 if L2 == 0 else clamp(((ox - ax) * (bx - ax) + (oy - ay) * (by - ay)) / L2, 0.0, 1.0)
            if math.hypot(ox - (ax + t * (bx - ax)), oy - (ay + t * (by - ay))) < margin:
                h = max(h, oh)
        return h

    def jaw_skew(self, where, tilt):
        """How far (radians) the jaws are turned away from a knight's flat sides when gripping here at this hand tilt."""
        x, y = self.xy(where)
        st = abs(math.sin(tilt))
        most = math.pi if st < math.sin(MAX_SIDE_LEAN) else math.asin(math.sin(MAX_SIDE_LEAN) / st)
        return max(0.0, abs(math.atan2(y, x)) - most)

    def path_reachable(self, a, b, z):
        """Can the grip point travel in a straight line from a to b at height z above the board?"""
        if self.polar:
            return all(tilt_range(px, py, self.top + z) is not None for px, py in self.path_points(a, b))
        ax, ay = self.xy(a)
        bx, by = self.xy(b)
        n = max(1, int(math.hypot(bx - ax, by - ay) / 15.0))
        return all(tilt_range(ax + (bx - ax) * k / n, ay + (by - ay) * k / n, self.top + z) is not None for k in range(n + 1))

    def plan(self, a, b, kind, obstacles=None):
        """
        Work out the whole move BEFORE touching the piece: hand tilt at each end and the carry height.
        Raises Unreachable if any part of it cannot be done, so the arm never gives up mid-carry.
        """
        g = self.grips[kind]
        t_pick, t_place = self.common_tilt(a, b, kind)
        if obstacles is None:
            want = self.tallest + g["z"] + 12.0
        else:
            want = self.clear_height(a, b, obstacles) + g["z"] + 12.0
        low = g["z"] + 15.0
        carry_z = max(want, low)
        while carry_z > low and not self.path_reachable(a, b, carry_z):
            carry_z -= 5.0                                 # far squares: the arm cannot lift as high out there
        carry_z = max(carry_z, low)
        if not self.path_reachable(a, b, carry_z):
            raise Unreachable(f"no path from {a} to {b}")
        gx, gy, gz = self.set_down_point(b, kind, t_pick, t_place)
        rng = tilt_range(gx, gy, gz)
        if rng is None:
            raise Unreachable(f"cannot set a {kind} down on {b}")
        t_place = clamp(t_place, rng[0], rng[1])
        return t_pick, t_place, carry_z

    def rest_holding(self, kind):
        """
        With a piece in the jaws: straight up, to the gate in front of the base, folded back into the rest pose, and
        out to the gate again. The jaws stay closed on the piece all the way.
        Every square is then come to from rest - when a piece is put down just as when it is picked up, and just as
        in the calibration - so the play in the joints falls the same way each time.
        """
        g = self.grips[kind]
        x, y, z = self.cmd[0], self.cmd[1], self.top + self.tallest + 40.0
        while z > self.cmd[2] + 1.0 and tilt_range(x, y, z) is None:
            z -= 5.0
        if z > self.cmd[2]:
            self.move_to(x, y, z, speed=self.speed * 0.6)
        self.across(self.PARK[0], self.PARK[1], max(self.cmd[2], self.PARK[2]), 0.0, g["close"])
        self.move_to(self.PARK[0], self.PARK[1], self.PARK[2], self.PARK[3], g["close"])
        self._fold(True)
        self.run(0.3)
        self._fold(False)

    def transfer(self, a, b, kind, obstacles=None, free_squares=(), via_rest=False):
        """
        Move one piece from a to b (square names or (x, y) points).
        via_rest: with the piece picked up the arm first goes back to rest, and comes to b from there.
        obstacles: (x, y, height) of every other piece, used to choose the carry height.
        free_squares: empty squares that may be used to put the piece down and re-grip it when the
        two ends need different hand tilts (a piece set down at a different tilt lands off-centre).
        Returns a list of the steps taken.
        """
        g = self.grips[kind]
        t_pick, t_place, carry_z = self.plan(a, b, kind, obstacles)
        flat = not self.info[kind].get("round", True)      # a knight: also check how squarely the jaws meet its sides

        def skew(p, q, tilts):
            return max(self.jaw_skew(p, tilts[0]), self.jaw_skew(q, tilts[1])) if flat else 0.0
        if abs(t_place - t_pick) > math.radians(3.0) or skew(a, b, (t_pick, t_place)) > MAX_SKEW:
            ax, ay = self.xy(a)
            bx, by = self.xy(b)
            mid = ((ax + bx) / 2, (ay + by) / 2)
            for m in sorted(free_squares, key=lambda q: math.dist(self.xy(q), mid)):
                try:
                    p1 = self.plan(a, m, kind, obstacles)
                    p2 = self.plan(m, b, kind, obstacles)
                except Unreachable:
                    continue
                if abs(p1[0] - p1[1]) < 1e-9 and abs(p2[0] - p2[1]) < 1e-9 and skew(a, m, p1) <= MAX_SKEW and skew(m, b, p2) <= MAX_SKEW:
                    return self.transfer(a, m, kind, obstacles, via_rest=via_rest) + self.transfer(m, b, kind, obstacles, via_rest=via_rest)
        here = (self.cmd[0], self.cmd[1])
        if obstacles is None:
            z_to = self.tallest + GRIP_BACK + 8.0          # pads clear every piece
        else:
            z_to = self.clear_height(here, a, obstacles) + GRIP_BACK + 8.0
        z_to = max(z_to, self.info[kind]["height"] + GRIP_BACK + 8.0)
        while z_to > g["z"] + 20.0 and tilt_range(*self.xy(a), self.top + z_to) is None:
            z_to -= 5.0
        leave_z = max(self.info[kind]["height"] + GRIP_BACK + 8.0, g["z"] + 20.0)
        while leave_z > g["z"] + 20.0 and tilt_range(*self.xy(b), self.top + leave_z) is None:
            leave_z -= 5.0
        self.pick(a, kind, t_pick, z_to, carry_z)
        if via_rest:
            self.rest_holding(kind)
        try:
            self.place(b, kind, t_pick, t_place, carry_z, leave_z)
        except Unreachable:
            self.place(a, kind, t_pick, t_pick, carry_z, leave_z)     # put it back where it was
            raise
        return [(a, b, kind, round(math.degrees(t_pick)), round(math.degrees(t_place)))]

    # ------------------------------------------------------------ piece state
    def reset(self):
        """Everything back to the start: pieces on their squares, arm at rest."""
        mujoco.mj_resetData(self.m, self.d)
        self.park(instant=True)
        mujoco.mj_forward(self.m, self.d)
        self.run(0.3)

    def piece_at(self, where, tol=14.0):
        """Name of the piece standing on this square (or point), or None."""
        x, y = self.xy(where)
        for name in self.body:
            pos, lean = self.piece_pose(name)
            if math.hypot(pos[0] - x, pos[1] - y) <= tol and lean < 20.0 and pos[2] < self.top + 6.0:
                return name
        return None

    def piece_pose(self, name):
        b = self.body[name]
        pos = self.d.xpos[b] * 1000.0
        up = self.d.xmat[b].reshape(3, 3)[:, 2]
        return pos, math.degrees(math.acos(clamp(up[2], -1.0, 1.0)))

    def piece_ok(self, name, x, y, tol=4.0):
        pos, lean = self.piece_pose(name)
        return math.hypot(pos[0] - x, pos[1] - y) <= tol and lean < 6.0 and abs(pos[2] - self.top) < 3.0

    def teleport(self, name, x, y, z=None, yaw=0.0):
        j = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, name + "_free")
        a, v = self.m.jnt_qposadr[j], self.m.jnt_dofadr[j]
        self.d.qpos[a:a + 3] = [x / 1000.0, y / 1000.0, (self.top + 0.3 if z is None else z) / 1000.0]
        self.d.qpos[a + 3:a + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        self.d.qvel[v:v + 6] = 0
        mujoco.mj_forward(self.m, self.d)


def reach_table(board, info, grips):
    """For every square: the range of hand tilt (deg) that can grip both the lowest and the tallest piece there."""
    out = {}
    zs = [board.top_z + g["z"] for g in grips.values()]
    for f in "abcdefgh":
        for rk in "12345678":
            x, y = board.square_xy(f + rk)
            lo_r, hi_r = tilt_range(x, y, min(zs)), tilt_range(x, y, max(zs))
            if lo_r is None or hi_r is None:
                out[f + rk] = None
            else:
                lo, hi = max(lo_r[0], hi_r[0]), min(lo_r[1], hi_r[1])
                out[f + rk] = None if lo > hi else (round(math.degrees(lo)), round(math.degrees(hi)))
    return out
