"""
robot.py - the arm model. Every dimension below is taken from the arm's own STL files
(Alt_Kasa, Alt_Govde, Alt_Kol, On_Kol, Bilek, El, El_Ust, Parmak*, chess_finger_v2).

World frame: origin on the table under the base rotation axis.
  +x = forward (towards the board), +y = robot's left, +z = up.   Units here: millimetres.
"""
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------- dimensions from the files (mm)
CASE_TOP_Z = 70.0          # Alt_Kasa height
TURNTABLE_TOP_Z = 80.0     # Alt_Govde disc (10 mm) sits on the case, its ring (Tabla_Alt) sits in the 114 mm hole
SHOULDER_X = 29.75         # servo window x 0..40, mount holes -5 / 44.5 -> shaft 10 mm from the front end
SHOULDER_Z = TURNTABLE_TOP_Z + 30.0     # servo window z 20..40 above the disc -> 110 mm above the table
ELBOW_IN_UPPER = (47.5, 194.3)          # Alt_Kol: shoulder hole (0,-100), elbow hole (47.5, 94.3)
L1 = math.hypot(*ELBOW_IN_UPPER)        # 200.0 mm  shoulder -> elbow
L1_LEAN = math.atan2(ELBOW_IN_UPPER[0], ELBOW_IN_UPPER[1])   # pivot line leans 13.7 deg forward of the beam
L2 = 141.25                # On_Kol: elbow hole -> wrist hole
WRIST_TO_HAND = 27.5 + 12.0 + 25.0      # Bilek pitch axis->bottom face, MG90S horn stack, El back edge->El origin
# Gripper, as in the handoff document: each finger hangs on two 20 mm links, so it stays parallel.
# theta = angle of the links from the hand axis.  gap between the jaw faces = 2 * (20 sin(theta) - 5.5) mm
LINK = 20.0
LINK_PIVOT = (8.0, 19.3)   # outer link pivot on the hand plate
THETA_CLOSED = math.asin(5.5 / LINK)             # 16 deg: jaws touch
GAP_MECH_MAX = 2 * (LINK - 5.5)                  # 29 mm at theta = 90 deg
GAP_MAX = 27.0             # gap at firmware "grip 10" (assumed: 60 servo units through 15:16 gears; not measured)
TIP_X_CLOSED = 80.6        # hand origin -> fingertip when the jaws touch
PAD_LEN, PAD_WIDTH = 29.6, 16.0                  # V-groove jaw: 29.6 mm along the finger, 16 mm tall
V_DEPTH = 3.5              # depth of the V-groove; it centres round pieces from about 6 to 32 mm
# Which way the yellow jaws are mounted. Each jaw is a 16 mm tall block on a 5 mm finger plate, so it sticks out
# 13.5 mm on one side of the plate and 2.5 mm on the other: the "long part". With the hand pointing down,
#   "front" = the long part points away from the base (towards the player)   <- as the arm is built now
#   "back"  = the long part points towards the base                          <- as it was before
# ("jaws front" / "jaws back" in control.py changes it; arm_settings.json remembers it)
def _jaws():
    import json
    import os
    side = os.environ.get("CHESS_JAWS")
    if not side:
        try:
            with open(os.path.join(HERE, "arm_settings.json")) as f:
                side = json.load(f).get("jaws")
        except (OSError, ValueError):
            side = None
    return "back" if str(side).lower() == "back" else "front"


JAWS = _jaws()
PAD_Z = 5.5 if JAWS == "front" else -5.5      # middle of the jaw block, measured from the hand axis (+ = away from the base)


def theta_for_gap(gap):
    return math.asin(min(1.0, (max(gap, 0.0) / 2 + 5.5) / LINK))


def gap_for_round(dia):
    """Jaw-face gap when the V-grooves hold a round piece of this diameter."""
    return max(0.0, dia / math.sin(math.atan2(PAD_WIDTH / 2 - 1.0, V_DEPTH)) - 2 * V_DEPTH)


JOINTS = ["base", "shoulder", "elbow", "wrist", "roll"]
# joint limits in the simulator (radians). The files do not define servo travel, so these are
# wide mechanical limits; the simulator also checks real collisions.
# elbow: -1.33 rad = arm fully straight, +1.3 rad = folded to about 30 degrees
LIMITS = {"base": (-2.2, 2.2), "shoulder": (-1.2, 1.9), "elbow": (-1.33, 2.0), "wrist": (-1.75, 1.75), "roll": (-1.6, 1.6)}


def tip_x(gap):
    """The fingers swing back towards the hand as they open (by up to 19 mm)."""
    return TIP_X_CLOSED - LINK * (math.cos(THETA_CLOSED) - math.cos(theta_for_gap(gap)))


def hand_length(gap):
    """wrist pitch axis -> fingertip"""
    return WRIST_TO_HAND + tip_x(gap)


# ---------------------------------------------------------------- kinematics
def ik(x, y, z, tilt=0.0, gap=GAP_MAX, roll=0.0, margin=0.5):
    """
    Joint angles that put the fingertip centre at (x, y, z) mm.
    tilt: hand angle from straight-down, radians (+ = fingertips point away from the base).
    Returns dict of joint angles (radians) or None if out of reach.
    """
    yaw = math.atan2(y, x)
    r = math.hypot(x, y)
    L3 = hand_length(gap)
    dx, dz = math.sin(tilt), -math.cos(tilt)          # hand direction in the arm plane
    wx, wz = r - L3 * dx - SHOULDER_X, z - L3 * dz - SHOULDER_Z   # wrist relative to the shoulder
    d = math.hypot(wx, wz)
    if d > L1 + L2 - margin or d < abs(L1 - L2) + margin:
        return None
    a1 = math.atan2(wz, wx) + math.acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d))   # elbow up
    ex, ez = L1 * math.cos(a1), L1 * math.sin(a1)
    a2 = math.atan2(wz - ez, wx - ex)
    a3 = tilt - math.pi / 2
    q1 = (math.pi / 2 - L1_LEAN) - a1
    q2 = -a2 - q1
    q3 = -a3 - q1 - q2
    q = {"base": yaw, "shoulder": q1, "elbow": q2, "wrist": q3, "roll": roll}
    for name, (lo, hi) in LIMITS.items():
        if not (lo <= q[name] <= hi):
            return None
    return q


def fk(q, gap=GAP_MAX):
    """Fingertip centre (x, y, z) mm and tilt for a joint dict."""
    a1 = (math.pi / 2 - L1_LEAN) - q["shoulder"]
    a2 = -(q["shoulder"] + q["elbow"])
    a3 = -(q["shoulder"] + q["elbow"] + q["wrist"])
    L3 = hand_length(gap)
    r = SHOULDER_X + L1 * math.cos(a1) + L2 * math.cos(a2) + L3 * math.cos(a3)
    z = SHOULDER_Z + L1 * math.sin(a1) + L2 * math.sin(a2) + L3 * math.sin(a3)
    return r * math.cos(q["base"]), r * math.sin(q["base"]), z, a3 + math.pi / 2


# ---------------------------------------------------------------- board
class Board:
    """8x8 board lying flat in front of the base (40 mm squares unless told otherwise)."""

    def __init__(self, near_edge_x=75.0, square=40.0, thickness=3.0, robot_plays_white=False, center_y=0.0, corners=None, grid=None):
        self.near_edge_x, self.square, self.thickness = near_edge_x, square, thickness
        self.robot_plays_white, self.center_y = robot_plays_white, center_y
        # optional: a correction map measured with the camera (calibrate_camera.py):
        # {"rows": [0, 2, 5, 7], "cols": [0, 2, 5, 7], "xy": [[[x, y], ...], ...]} - where the arm has to aim so that a
        # piece really lands on the middle of the square in that row (counted from the arm) and column (from its left).
        # Squares between the measured ones are spread evenly; outside the board the nearest part is continued.
        self.holder = (0.0, 0.0)             # correction for the captured-piece holder beside the board (mm): "shift holder ..."
        self.grid = None
        if grid:
            self.grid = dict(rows=[float(v) for v in grid["rows"]], cols=[float(v) for v in grid["cols"]],
                             xy=[[(float(p[0]), float(p[1])) for p in row] for row in grid["xy"]])
        # optional: the centres of the four corner squares as the real arm found them, {"a1": [x, y], "h1": .., "a8": .., "h8": ..}
        self.corners = None
        if corners:
            self.corners = {self._cell(n): (float(p[0]), float(p[1])) for n, p in corners.items()}
            if set(self.corners) != {(0, 0), (0, 7), (7, 0), (7, 7)}:
                raise ValueError("board corners must be a1, h1, a8 and h8")
        # optional: corrections for single squares, found with "Calibrate again" on the page:
        # {(row, col): (dx, dy)} mm, added to where the corners (or the plain board) put that square's middle.
        # Squares in between get a blend of the corrections around them; the four corner squares count as exact.
        self.fix = {}

    def _cell(self, name):
        """Square name -> (row counted from the arm, column counted from the arm's left)."""
        f, r = "abcdefgh".index(name[0]), int(name[1]) - 1
        if not self.robot_plays_white:          # robot sits behind rank 8
            f, r = 7 - f, 7 - r
        return r, f

    def cell_xy(self, r, f):
        """
        Where the middle of this cell really lies (row from the arm, column from its left; fractions allowed).
        The single-square corrections ("fix") are NOT in here: they say where the real arm has to be SENT to arrive
        at a square, not where the square lies. In the simulator the squares stay where they really are, all evenly
        apart; the corrections are added only to what goes to the real arm (see fix_xy and RealArm.warp).
        """
        return self.plain_xy(r, f)

    def fix_at(self, r, f):
        """
        The correction at this cell (fractions allowed): the saved one if it has one, else a blend of the saved ones
        (nearer counts more). Beyond the edge of the board it fades out, to nothing three quarters of a square away.
        Returns (mm forward, mm to the arm's left).
        """
        if not self.fix:
            return 0.0, 0.0
        pts = {c: (0.0, 0.0) for c in ((0, 0), (0, 7), (7, 0), (7, 7))}
        pts.update({c: (p[0], p[1]) for c, p in self.fix.items()})
        return self._blend(r, f, pts)

    def lift_at(self, r, f):
        """
        How much higher than asked the real hand has to be sent at this cell to stand at the asked height (mm; far out
        the stretched arm sags). Only squares that were saved "with height" count; the four corners count as right
        (their heights were measured when the board was set up) unless they were saved with height themselves.
        """
        high = {c: (p[2],) for c, p in self.fix.items() if len(p) > 2}
        if not high:
            return 0.0
        pts = {c: (0.0,) for c in ((0, 0), (0, 7), (7, 0), (7, 7))}
        pts.update(high)
        return self._blend(r, f, pts)[0]

    @staticmethod
    def _blend(r, f, pts):
        """The values (tuples) saved at some cells, blended for this cell; faded out beyond the edge of the board."""
        n = len(next(iter(pts.values())))
        out = max(-0.5 - r, r - 7.5, -0.5 - f, f - 7.5, 0.0)
        fade = min(max(1.0 - out / 0.75, 0.0), 1.0)
        if fade <= 0.0:
            return (0.0,) * n
        sums, sw = [0.0] * n, 0.0
        for (pr, pc), p in pts.items():
            d2 = (r - pr) ** 2 + (f - pc) ** 2
            if d2 < 1e-6:
                return tuple(v * fade for v in p)
            w = d2 ** -1.5
            sums, sw = [a + w * v for a, v in zip(sums, p)], sw + w
        return tuple(fade * a / sw for a in sums)

    def cell_at(self, x, y):
        """The (row, column), with fractions, of a spot on the table: plain_xy the other way round."""
        r, f = 3.5, 3.5
        for _ in range(6):
            x0, y0 = self.plain_xy(r, f)
            xr, yr = self.plain_xy(r + 0.01, f)
            xf, yf = self.plain_xy(r, f + 0.01)
            a, b, c, d = (xr - x0) / 0.01, (xf - x0) / 0.01, (yr - y0) / 0.01, (yf - y0) / 0.01
            det = a * d - b * c
            if abs(det) < 1e-9:
                break
            ex, ey = x - x0, y - y0
            r, f = r + (d * ex - b * ey) / det, f + (a * ey - c * ex) / det
        return r, f

    def fix_xy(self, x, y):
        """How far from this spot the real arm has to be sent to arrive at it (mm: forward, to the arm's left)."""
        if not self.fix:
            return 0.0, 0.0
        return self.fix_at(*self.cell_at(x, y))

    def lift_xy(self, x, y):
        """How much higher than asked the real hand has to be sent above this spot to stand at the asked height (mm)."""
        if not any(len(p) > 2 for p in self.fix.values()):
            return 0.0
        return self.lift_at(*self.cell_at(x, y))

    def name_of(self, r, f):
        """(row from the arm, column from its left) -> square name, for the side the arm plays now."""
        return "abcdefgh"[f if self.robot_plays_white else 7 - f] + str(r + 1 if self.robot_plays_white else 8 - r)

    def plain_xy(self, r, f):
        """The same without the single-square corrections."""
        if self.grid:
            R_, C_, N = self.grid["rows"], self.grid["cols"], self.grid["xy"]
            i = min(max(sum(1 for v in R_[1:-1] if r >= v), 0), len(R_) - 2)
            j = min(max(sum(1 for v in C_[1:-1] if f >= v), 0), len(C_) - 2)
            v, u = (r - R_[i]) / (R_[i + 1] - R_[i]), (f - C_[j]) / (C_[j + 1] - C_[j])
            return tuple((1 - v) * ((1 - u) * N[i][j][k] + u * N[i][j + 1][k]) + v * ((1 - u) * N[i + 1][j][k] + u * N[i + 1][j + 1][k])
                         for k in (0, 1))
        if self.corners:                        # spread evenly between the four measured corner squares
            v, u = r / 7.0, f / 7.0
            c = self.corners
            return tuple((1 - v) * ((1 - u) * c[(0, 0)][k] + u * c[(0, 7)][k]) + v * ((1 - u) * c[(7, 0)][k] + u * c[(7, 7)][k])
                         for k in (0, 1))
        return self.near_edge_x + self.square * (r + 0.5), self.center_y + self.square * (3.5 - f)

    def square_xy(self, name):
        return self.cell_xy(*self._cell(name))

    @property
    def top_z(self):
        return self.thickness


BOARD_FILE = os.path.join(HERE, "board.json")
CASE_FRONT = 60.0                 # the front of the green base is this far from the arm's turning axis (mm)


def load_board():
    """
    The board as it really lies, from board.json:
      {"square": 30, "gap": 12, "side": 0}
    square = size of one square (mm), gap = from the front of the green base to the first row of squares (mm),
    side = how far the board's middle lies to the arm's left of straight ahead (mm, minus = to its right).
    calibrate_board.py adds "top" (height of the playing surface above the table, mm) and "corners"
    (the centres of the four corner squares as the arm found them); the squares are then spread between those.
    calibrate_camera.py adds "grid": a finer correction map measured with the camera, used instead of the corners.
    Without the file: 40 mm squares, 10 mm gap, centred.
    """
    d = {"square": 40.0, "gap": 10.0, "side": 0.0, "top": 3.0, "corners": None, "grid": None}
    if os.path.exists(BOARD_FILE):
        with open(BOARD_FILE) as f:
            d.update(json.load(f))
    board = Board(near_edge_x=CASE_FRONT + float(d["gap"]), square=float(d["square"]), thickness=float(d["top"]),
                  center_y=float(d["side"]), corners=d["corners"], grid=d["grid"])
    if d.get("holder"):
        board.holder = (float(d["holder"][0]), float(d["holder"][1]))
    # square names in board.json are always those of the arm playing BLACK (it sits behind rank 8), as it was calibrated
    # per square: (mm forward, mm left) and, if it was saved "with height", mm up
    board.fix = {board._cell(n): tuple(float(v) for v in p[:3]) for n, p in (d.get("fix") or {}).items()}
    return board


def file_name(r, f):
    """The name board.json uses for a cell (row from the arm, column from its left): as if the arm played black."""
    return "hgfedcba"[f] + str(8 - r)


# ---------------------------------------------------------------- MuJoCo model
def _f(*v):
    return " ".join(f"{a:.6g}" for a in v)


def _mm(*v):
    return " ".join(f"{a / 1000.0:.6g}" for a in v)


def piece_geoms(info, rgba, kind="", friction="0.5 0.01 0.0005"):
    out = []
    for i, s in enumerate(info["collision"]):
        zc, hz = (s["z0"] + s["z1"]) / 2, (s["z1"] - s["z0"]) / 2
        if s["type"] == "prism":                  # convex block cut from the real shape (already at its height)
            out.append(f'<geom type="mesh" mesh="col_{kind}_{i}" rgba="{rgba}" friction="{friction}" condim="4"/>')
            continue
        if hz < 0.1 or (s["type"] == "cyl" and s["r"] < 0.3) or (s["type"] == "box" and (s["x1"] - s["x0"] < 0.6 or s["hy"] < 0.3)):
            continue                              # too thin to matter for physics
        if s["type"] == "cyl":
            out.append(f'<geom type="cylinder" size="{_mm(s["r"], hz)}" pos="{_mm(0, 0, zc)}" rgba="{rgba}" friction="{friction}" condim="4"/>')
        else:
            xc, hx = (s["x0"] + s["x1"]) / 2, (s["x1"] - s["x0"]) / 2
            out.append(f'<geom type="box" size="{_mm(hx, s["hy"], hz)}" pos="{_mm(xc, 0, zc)}" rgba="{rgba}" friction="{friction}" condim="4"/>')
    return "\n        ".join(out)


def piece_files(kind, info):
    """The STL files that show this piece (a designer's set may have the king in two parts)."""
    return info.get("mesh_files", [kind + ".stl"])


def pieces_missing(pieces_info):
    """Names of the piece STL files that are not in the pieces folder."""
    return sorted({f for k, v in pieces_info.items() for f in piece_files(k, v) if not os.path.exists(os.path.join(HERE, "pieces", f))})


def build_xml(board, pieces=None, pieces_info=None, pad_friction=0.7, show_piece_mesh=True):
    """
    pieces: list of dicts {name, kind, square or xy, white(bool), yaw}
    Returns MJCF text. Mesh paths are relative to this folder.
    """
    pieces = pieces or []
    pi2 = math.pi / 2
    quat_y180 = "0 0 1 0"
    quat_z90 = _f(math.cos(pi2 / 2), 0, 0, math.sin(pi2 / 2))
    # the slab under the squares lies where the squares really are (a calibrated board is usually a little turned and
    # shifted): centred between the four corner squares, turned with them, and reaching half a square past them
    c = [board.cell_xy(0, 0), board.cell_xy(0, 7), board.cell_xy(7, 7), board.cell_xy(7, 0)]
    bx, by = sum(p[0] for p in c) / 4.0, sum(p[1] for p in c) / 4.0
    near = ((c[0][0] + c[1][0]) / 2.0, (c[0][1] + c[1][1]) / 2.0)
    far = ((c[3][0] + c[2][0]) / 2.0, (c[3][1] + c[2][1]) / 2.0)
    yaw = math.atan2(far[1] - near[1], far[0] - near[0])
    ux, uy = math.cos(yaw), math.sin(yaw)
    along = max(abs((p[0] - bx) * ux + (p[1] - by) * uy) for p in c)
    across = max(abs(-(p[0] - bx) * uy + (p[1] - by) * ux) for p in c)
    half_x, half_y = along + board.square / 2.0, across + board.square / 2.0
    board_quat = _f(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))

    squares = []
    for i in range(8):
        for j in range(8):
            dark = (i + j) % 2 == 0
            col = "0.36 0.25 0.18 1" if dark else "0.93 0.88 0.78 1"
            squares.append(f'<geom type="box" size="{_mm(board.square / 2, board.square / 2, 0.2)}" '
                           f'pos="{_mm(*board.cell_xy(i, j), board.thickness + 0.1)}" '
                           f'rgba="{col}" contype="0" conaffinity="0"/>')

    if show_piece_mesh and pieces_missing(pieces_info):
        show_piece_mesh = False                       # no STL files to show: draw the simple physics shapes instead
    piece_xml, piece_mesh_assets = [], set()
    for p in pieces:
        info = pieces_info[p["kind"]]
        x, y = p["xy"] if "xy" in p else board.square_xy(p["square"])
        rgba = "0.94 0.92 0.84 1" if p["white"] else "0.16 0.16 0.18 1"
        mass = info["volume_cm3"] * 0.00062           # kg: PLA shell + 15 % infill is ~0.62 g/cm3
        yaw = p.get("yaw", 0.0)
        vis = ""
        if show_piece_mesh:
            piece_mesh_assets.add(p["kind"])
            turn = math.radians(info.get("mesh_turn", 0)) / 2
            vis = "\n        ".join(f'<geom type="mesh" mesh="piece_{p["kind"]}_{i}" quat="{_f(math.cos(turn), 0, 0, math.sin(turn))}" rgba="{rgba}" '
                                    f'contype="0" conaffinity="0" group="1" mass="0"/>' for i in range(len(piece_files(p["kind"], info))))
            col = piece_geoms(info, "0 0 0 0", p["kind"])
        else:
            col = piece_geoms(info, rgba, p["kind"])
        h = info["height"]
        piece_xml.append(f'''
    <body name="{p["name"]}" pos="{_mm(x, y, board.thickness + 0.3)}" quat="{_f(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))}">
      <freejoint name="{p["name"]}_free"/>
      <inertial pos="{_mm(0, 0, h * 0.33)}" mass="{mass:.5f}" diaginertia="{mass * (h / 1000) ** 2 / 9:.3e} {mass * (h / 1000) ** 2 / 9:.3e} {mass * 0.012 ** 2 / 2:.3e}"/>
        {vis}
        {col}
    </body>''')

    assets = []
    for k in sorted(piece_mesh_assets):               # the pieces as drawn: the original STL files, scaled like in the slicer
        sc = _f(*[pieces_info[k].get("mesh_scale", 1.0) / 1000.0] * 3)
        assets += [f'<mesh name="piece_{k}_{i}" file="pieces/{f}" scale="{sc}"/>' for i, f in enumerate(piece_files(k, pieces_info[k]))]
    for k in sorted({p["kind"] for p in pieces}):     # the non-round layers of a piece, for the physics
        for i, s in enumerate(pieces_info[k]["collision"]):
            if s["type"] == "prism":
                pts = " ".join(_mm(x, y, z) for z in (s["z0"], s["z1"]) for x, y in s["pts"])
                assets.append(f'<mesh name="col_{k}_{i}" vertex="{pts}"/>')
    mesh_assets = "\n    ".join(assets)

    pbx = LINK_PIVOT[0] + LINK * math.cos(THETA_CLOSED)       # crank end (finger hole) when the jaws touch
    pby = LINK_PIVOT[1] + LINK * math.sin(THETA_CLOSED)
    wall = math.hypot(V_DEPTH, PAD_WIDTH / 2 - 1.0)            # width of one V wall
    wa = math.atan2(PAD_WIDTH / 2 - 1.0, V_DEPTH)              # wall angle

    def jaw(side):
        """Collision shape of one V-groove jaw, in the jaw body frame (origin at the finger's mounting hole)."""
        s = 1 if side == "right" else -1
        x0 = TIP_X_CLOSED - PAD_LEN - pbx
        face_y = -pby                                          # the jaw face, seen from the mounting hole
        out = []
        for k, sz in enumerate((1, -1)):                       # the two walls of the V
            my, mz = face_y + V_DEPTH / 2, PAD_Z + sz * (PAD_WIDTH / 2 - 1.0) / 2
            ny, nz = math.sin(wa), sz * math.cos(wa)           # normal pointing into the jaw material
            cy, cz = my + 1.0 * ny, mz + 1.0 * nz
            ang = -sz * wa                                     # rotation about the finger axis
            q = (math.cos(s * ang / 2), math.sin(s * ang / 2), 0, 0)
            out.append(f'<geom name="pad_{side}_{k}" type="box" size="{_mm(PAD_LEN / 2, wall / 2, 1.0)}" '
                       f'pos="{_mm(x0 + PAD_LEN / 2, s * cy, cz)}" quat="{_f(*q)}" rgba="0.95 0.8 0.1 0" '
                       f'friction="{pad_friction} 0.02 0.001" condim="4" solimp="0.95 0.99 0.0005" solref="0.004 1"/>')
        for k, sz in enumerate((1, -1)):                       # the flat rims of the V
            out.append(f'<geom name="rim_{side}_{k}" type="box" size="{_mm(PAD_LEN / 2, 1.5, 0.5)}" '
                       f'pos="{_mm(x0 + PAD_LEN / 2, s * (face_y + 1.5), PAD_Z + sz * (PAD_WIDTH / 2 - 0.5))}" rgba="0 0 0 0" '
                       f'friction="{pad_friction} 0.02 0.001" condim="4"/>')
        return "\n            ".join(out)

    def jaw_picture(side, s):
        """The yellow finger as it is seen. The mesh files have the long part at the back; mounted the other way round,
        each side carries the other side's finger turned over (half a turn about the finger's own axis)."""
        if JAWS == "back":
            return f'<geom class="vis" mesh="finger_{side}" pos="{_mm(-pbx, -s * pby, 0)}" rgba="0.97 0.82 0.1 1"/>'
        other = "left" if side == "right" else "right"
        return f'<geom class="vis" mesh="finger_{other}" pos="{_mm(-pbx, -s * pby, 0)}" quat="0 1 0 0" rgba="0.97 0.82 0.1 1"/>'

    def finger(side):
        s = 1 if side == "right" else -1
        ax = "0 0 1" if side == "right" else "0 0 -1"
        lo, hi = THETA_CLOSED, math.pi / 2
        return f'''<body name="link_{side}" pos="{_mm(LINK_PIVOT[0], s * LINK_PIVOT[1], 0)}">
                <inertial pos="0.01 0 0" mass="0.003" diaginertia="1e-6 1e-6 1e-6"/>
                <joint name="finger_{side}" axis="{ax}" range="{lo - 0.02:.4f} {hi:.4f}" damping="0.02" armature="0.0005"/>
                <geom type="capsule" fromto="0 0 0 {_mm(LINK, 0, 0)}" size="0.004" rgba="0.12 0.12 0.13 1" contype="0" conaffinity="0" group="1" mass="0"/>
                <body name="finger_{side}" pos="{_mm(LINK, 0, 0)}">
                  <inertial pos="0.03 0 0" mass="0.006" diaginertia="2e-6 2e-6 2e-6"/>
                  <joint name="jaw_{side}" axis="{ax}" range="-1.6 0" damping="0.01" armature="0.0003"/>
                  {jaw_picture(side, s)}
                  {jaw(side)}
                </body>
              </body>'''

    return f'''<mujoco model="chess_arm">
  <compiler angle="radian" meshdir="{HERE}" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10">
    <flag multiccd="enable"/>
  </option>
  <visual><global offwidth="1600" offheight="1200"/><quality shadowsize="2048"/><map znear="0.01"/></visual>
  <asset>
    <mesh name="case" file="meshes/case.stl" scale="0.001 0.001 0.001"/>
    <mesh name="turntable" file="meshes/turntable.stl" scale="0.001 0.001 0.001"/>
    <mesh name="turntable_ring" file="meshes/turntable_ring.stl" scale="0.001 0.001 0.001"/>
    <mesh name="upper_arm" file="meshes/upper_arm.stl" scale="0.001 0.001 0.001"/>
    <mesh name="forearm" file="meshes/forearm.stl" scale="0.001 0.001 0.001"/>
    <mesh name="wrist" file="meshes/wrist.stl" scale="0.001 0.001 0.001"/>
    <mesh name="hand_top" file="meshes/hand_top.stl" scale="0.001 0.001 0.001"/>
    <mesh name="hand_bottom" file="meshes/hand_bottom.stl" scale="0.001 0.001 0.001"/>
    <mesh name="finger_right" file="meshes/finger_right.stl" scale="0.001 0.001 0.001"/>
    <mesh name="finger_left" file="meshes/finger_left.stl" scale="0.001 0.001 0.001"/>
    {mesh_assets}
    <texture name="grid" type="2d" builtin="checker" rgb1="0.82 0.83 0.85" rgb2="0.78 0.79 0.81" width="256" height="256"/>
    <material name="table" texture="grid" texrepeat="6 6" reflectance="0.05"/>
  </asset>
  <default>
    <geom solref="0.004 1"/>
    <default class="vis"><geom type="mesh" contype="0" conaffinity="0" group="1" mass="0"/></default>
    <default class="servo"><geom type="box" contype="0" conaffinity="0" group="1" mass="0" rgba="0.1 0.1 0.1 1"/></default>
  </default>
  <worldbody>
    <light pos="0.3 -0.4 1.0" dir="-0.1 0.3 -1" diffuse="0.9 0.9 0.9" castshadow="true"/>
    <light pos="-0.3 0.5 0.8" dir="0.3 -0.4 -1" diffuse="0.4 0.4 0.4" castshadow="false"/>
    <geom name="table" type="plane" size="1 1 0.1" material="table" friction="0.6 0.01 0.0005"/>
    <geom name="board" type="box" size="{_mm(half_x, half_y, board.thickness / 2)}" pos="{_mm(bx, by, board.thickness / 2)}" quat="{board_quat}" rgba="0.2 0.14 0.1 1" friction="0.6 0.01 0.0005" condim="4"/>
    {" ".join(squares)}
    <geom class="vis" mesh="case" rgba="0.1 0.75 0.35 1"/>
    <geom name="case_col" type="box" size="{_mm(105, 60, 35)}" pos="{_mm(-45, 0, 35)}" rgba="0 0 0 0"/>
    <body name="turntable" pos="{_mm(0, 0, TURNTABLE_TOP_Z)}">
      <inertial pos="0 0 0.02" mass="0.35" diaginertia="0.0005 0.0005 0.0006"/>
      <joint name="base" axis="0 0 1" range="{_f(*LIMITS["base"])}" damping="0.5" armature="0.02"/>
      <geom class="vis" mesh="turntable" rgba="0.62 0.62 0.64 1"/>
      <geom class="vis" mesh="turntable_ring" pos="0 0 -0.02" rgba="0.62 0.62 0.64 1"/>
      <geom name="turntable_col" type="cylinder" size="0.06 0.005" pos="0 0 -0.005" rgba="0 0 0 0"/>
      <geom name="tower_col" type="box" size="{_mm(30, 30, 25)}" pos="{_mm(18, 0, 25)}" rgba="0 0 0 0"/>
      <geom class="servo" size="{_mm(20, 19, 10)}" pos="{_mm(20, 44, 30)}" rgba="0.75 0.1 0.1 1"/>
      <geom class="servo" size="{_mm(20, 19, 10)}" pos="{_mm(20, -44, 30)}" rgba="0.75 0.1 0.1 1"/>
      <body name="upper" pos="{_mm(SHOULDER_X, 0, 30)}">
        <inertial pos="0.02 0 0.1" mass="0.26" diaginertia="0.0012 0.0012 0.0001"/>
        <joint name="shoulder" axis="0 1 0" range="{_f(*LIMITS["shoulder"])}" damping="0.6" armature="0.03"/>
        <geom class="vis" mesh="upper_arm" pos="0 0 0.1" rgba="0.85 0.72 0.2 1"/>
        <body name="forearm" pos="{_mm(ELBOW_IN_UPPER[0], 0, ELBOW_IN_UPPER[1])}">
          <inertial pos="0.04 0 0" mass="0.16" diaginertia="0.00005 0.0004 0.0004"/>
          <joint name="elbow" axis="0 1 0" range="{_f(*LIMITS["elbow"])}" damping="0.4" armature="0.02"/>
          <geom class="vis" mesh="forearm" quat="{quat_y180}" rgba="0.12 0.12 0.13 1"/>
          <geom class="servo" size="{_mm(20, 10, 19)}" pos="{_mm(10, 0, 0)}" rgba="0.75 0.1 0.1 1"/>
          <geom name="forearm_col" type="capsule" fromto="{_mm(35, 0, 0)} {_mm(125, 0, 0)}" size="0.011" rgba="0 0 0 0"/>
          <body name="wrist" pos="{_mm(L2, 0, 0)}">
            <inertial pos="0.015 0 0" mass="0.03" diaginertia="0.00001 0.00001 0.00001"/>
            <joint name="wrist" axis="0 1 0" range="{_f(*LIMITS["wrist"])}" damping="0.1" armature="0.005"/>
            <geom class="vis" mesh="wrist" pos="{_mm(7.5, 0, 0)}" quat="{quat_z90}" rgba="0.6 0.12 0.2 1"/>
            <geom class="servo" size="{_mm(6, 6, 6)}" pos="{_mm(27.5 + 6, 0, 0)}"/>
            <body name="hand" pos="{_mm(WRIST_TO_HAND, 0, 0)}">
              <inertial pos="0.01 0 0" mass="0.06" diaginertia="0.00002 0.00002 0.00003"/>
              <joint name="roll" axis="1 0 0" range="{_f(*LIMITS["roll"])}" damping="0.05" armature="0.003"/>
              <geom class="vis" mesh="hand_bottom" pos="0 0 -0.009" rgba="0.12 0.12 0.13 1"/>
              <geom class="vis" mesh="hand_top" pos="0 0 0.006" rgba="0.12 0.12 0.13 1"/>
              <geom name="palm_col" type="box" size="{_mm(25, 24, 9)}" rgba="0 0 0 0"/>
              <site name="tip" pos="{_mm(TIP_X_CLOSED, 0, 0)}" size="0.002" rgba="1 0 0 0"/>
              {finger("right")}
              {finger("left")}
            </body>
          </body>
        </body>
      </body>
    </body>
    {"".join(piece_xml)}
  </worldbody>
  <contact>
    <exclude body1="finger_right" body2="finger_left"/>
    <exclude body1="finger_right" body2="hand"/>
    <exclude body1="finger_left" body2="hand"/>
    <exclude body1="hand" body2="forearm"/>
    <exclude body1="finger_right" body2="forearm"/>
    <exclude body1="finger_left" body2="forearm"/>
    <exclude body1="forearm" body2="turntable"/>
  </contact>
  <equality>
    <joint joint1="jaw_right" joint2="finger_right" polycoef="0 -1 0 0 0" solref="0.002 1"/>
    <joint joint1="jaw_left" joint2="finger_left" polycoef="0 -1 0 0 0" solref="0.002 1"/>
  </equality>
  <actuator>
    <position name="base" joint="base" kp="60" kv="6" forcerange="-2.5 2.5"/>
    <position name="shoulder" joint="shoulder" kp="250" kv="14" forcerange="-4.9 4.9"/>
    <position name="elbow" joint="elbow" kp="120" kv="7" forcerange="-2.45 2.45"/>
    <position name="wrist" joint="wrist" kp="40" kv="1.4" forcerange="-0.25 0.25"/>
    <position name="roll" joint="roll" kp="20" kv="0.7" forcerange="-0.25 0.25"/>
    <position name="finger_right" joint="finger_right" kp="12" kv="0.12" forcerange="-0.11 0.11"/>
    <position name="finger_left" joint="finger_left" kp="12" kv="0.12" forcerange="-0.11 0.11"/>
  </actuator>
</mujoco>'''


def load_pieces_info():
    with open(os.path.join(HERE, "pieces", "pieces.json")) as f:
        return json.load(f)
