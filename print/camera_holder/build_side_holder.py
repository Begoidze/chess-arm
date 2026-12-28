#!/usr/bin/env python3
"""
Camera holder v2 - mounted on the SIDE wall of the arm's case.

The mast leans forward and outward, so the camera sits beside/above the
board and looks down at it from the side: the arm is never between the
camera and the board.

Frame = the arm's STL frame (Alt_Kasa.stl): x forward, y left, z up, table = 0.
Run:  python3 build_side_holder.py <output folder>
Makes LEFT and RIGHT versions (left = +y side, seen from behind the arm).
"""
import math, os, sys
import numpy as np
import trimesh
from build_holder import bx, cyl_z, cyl_x, union, diff, hull, make_plate, PIV_Y, PIV_Z, CAM_W

OUT = sys.argv[1] if len(sys.argv) > 1 else "side"

# ---------------- parameters (mm) ----------------
TUBE, WALL, FIT, SPIG = 24.0, 2.4, 0.15, 22.0
N_SEG, SEG_LEN = 4, 85.0
RISER = 50.0                                   # angled post on the bracket (has the socket)
P0 = np.array([-112.0, 80.0, 40.0])            # start of the angled post
AIM = np.array([64.0, 190.0, 440.0])           # where the mast points (about the camera position)
TARGET = np.array([230.0, 0.0, 0.0])           # what the camera looks at (board centre)
WALL_Y = 60.0                                  # case side wall
PLATE = dict(x0=-142.0, x1=-70.0, z0=8.0, z1=106.0, t=5.0)

H, SP = TUBE / 2, TUBE / 2 - WALL - FIT
U = (AIM - P0) / np.linalg.norm(AIM - P0)       # mast direction
_x = np.array([1.0, 0, 0]) - U[0] * U
MX = _x / np.linalg.norm(_x); MY = np.cross(U, MX)


def mast_frame(t):
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = MX, MY, U, P0 + U * t
    return T


def boxf(x0, x1, y0, y1, z0, z1, T):
    m = bx(x0, x1, y0, y1, z0, z1); m.apply_transform(T); return m


# ---------------- bracket: flat plate glued to the side wall + angled socket ----------------
def make_bracket():
    p = PLATE
    plate = bx(p["x0"], p["x1"], WALL_Y, WALL_Y + p["t"], p["z0"], p["z1"])
    T = mast_frame(0)
    riser = boxf(-H, H, -H, H, 0, RISER, T)
    patch = bx(p["x0"] + 4, p["x1"] - 4, WALL_Y + p["t"] - 1, WALL_Y + p["t"], p["z0"] + 4, p["z1"] - 2)
    gusset = trimesh.boolean.intersection([hull([patch, riser]), boxf(-300, 300, -300, 300, -300, RISER, T)], engine="manifold")
    body = union([plate, gusset, riser])
    pocket = boxf(-SP - FIT, SP + FIT, -SP - FIT, SP + FIT, RISER - SPIG - 0.6, RISER + 1, T)
    keep = bx(-400, 400, WALL_Y, 400, -50, 600)              # never cross the case wall
    return trimesh.boolean.intersection([diff(body, [pocket]), keep], engine="manifold")


# ---------------- mast segment (plug at one end, socket at the other) ----------------
def make_segment():
    body = diff(bx(-H, H, -H, H, 0, SEG_LEN), [bx(-H + WALL, H - WALL, -H + WALL, H - WALL, -1, SEG_LEN - 1.6)])
    spig = diff(bx(-SP, SP, -SP, SP, SEG_LEN - 0.5, SEG_LEN + SPIG),
                [bx(-SP + 2.2, SP - 2.2, -SP + 2.2, SP - 2.2, SEG_LEN + 1.2, SEG_LEN + SPIG + 1)])
    return union([body, spig])


# ---------------- head: plug + level yoke that already points at the board ----------------
T_HEAD = RISER + N_SEG * SEG_LEN
TOP = P0 + U * T_HEAD                                         # top of the last segment
_look0 = TARGET - AIM; _look0 /= np.linalg.norm(_look0)
A = np.cross(_look0, [0, 0, 1.0]); A /= np.linalg.norm(A)     # pivot axis: level, across the view
K = U - (U @ A) * A; K /= np.linalg.norm(K)                   # "up" for the yoke
W = np.cross(A, K)
if W @ _look0 < 0:
    A = -A; W = np.cross(A, K)
BAR_C = TOP + U * 10.0
PIVOT = BAR_C + K * 34.0 + W * 12.0
LOOK = TARGET - PIVOT; LOOK /= np.linalg.norm(LOOK)
ARM_IN, ARM_T = CAM_W / 2 + 0.3, 4.0


def yoke_frame(origin):
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = A, W, K, origin
    return T


def cyl_axis_x(r, x0, x1, T):
    m = cyl_x(r, x0, x1, 0, 0); m.apply_transform(T); return m


def make_head():
    Tm = mast_frame(T_HEAD)
    spig = boxf(-SP, SP, -SP, SP, -SPIG, 0.5, Tm)                       # plugs down into the last segment
    block = boxf(-H, H, -H, H, 0, 14, Tm)
    Tb, Tp = yoke_frame(BAR_C), yoke_frame(PIVOT)
    yo = ARM_IN + ARM_T
    bar = boxf(-yo, yo, -9, 9, -4, 4, Tb)
    neck = trimesh.boolean.intersection([hull([block, bar]), boxf(-300, 300, -300, 300, 0, 300, Tm)], engine="manifold")
    parts = [spig, neck]
    for sgn in (1, -1):
        x0, x1 = sorted([sgn * ARM_IN, sgn * yo])
        arm = hull([boxf(x0, x1, -9, 9, -4, 4, Tb), cyl_axis_x(6.5, x0, x1, Tp)])
        parts.append(trimesh.boolean.intersection([arm, boxf(-300, 300, -300, 300, 0, 300, Tm)], engine="manifold"))
    head = union(parts)
    return diff(head, [cyl_axis_x(1.7, -yo - 1, yo + 1, Tp)])


def plate_transform(look=None):
    look = LOOK if look is None else look
    up = np.cross(A, look); up /= np.linalg.norm(up)
    if up[2] < 0:
        up = -up
    xax = np.cross(up, look)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2] = xax, up, look
    T[:3, 3] = PIVOT - (up * PIV_Y + look * PIV_Z)
    return T


def placed_parts():
    out = {"bracket": make_bracket()}
    for i in range(N_SEG):
        seg = make_segment()
        seg.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0]))   # plug pointing down
        seg.apply_translation([0, 0, SEG_LEN])
        seg.apply_transform(mast_frame(RISER + i * SEG_LEN))
        out[f"segment_{i + 1}"] = seg
    out["head"] = make_head()
    pl = make_plate(); pl.apply_transform(plate_transform()); out["camera_plate"] = pl
    return out


def mirrored(m):
    m = m.copy(); m.apply_scale([1, -1, 1]); return m     # trimesh fixes the facing itself


def to_bed(m, R=None):
    m = m.copy()
    if R is not None:
        m.apply_transform(R)
    b = m.bounds
    m.apply_translation([-(b[0][0] + b[1][0]) / 2, -(b[0][1] + b[1][1]) / 2, -b[0][2]])
    return m


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    rot = trimesh.transformations.rotation_matrix
    bracket, head = make_bracket(), make_head()
    # print orientations: bracket lies on the face that touches the case; head stands on its yoke bar side
    R_br = rot(math.pi / 2, [1, 0, 0])                                   # +y -> +z, wall face down
    Rh = np.eye(4); Rh[:3, :3] = np.array([MX, MY, U])                   # mast axis -> vertical
    R_head = rot(math.pi, [1, 0, 0]) @ Rh                                # plug pointing up
    files = {
        "side_bracket_LEFT": to_bed(bracket, R_br), "side_bracket_RIGHT": to_bed(mirrored(bracket), rot(-math.pi / 2, [1, 0, 0])),
        "side_head_LEFT": to_bed(head, R_head), "side_head_RIGHT": to_bed(mirrored(to_bed(head, R_head))),
        "mast_segment_print_4": to_bed(make_segment()), "camera_plate": to_bed(make_plate()),
    }
    for name, m in files.items():
        m.export(os.path.join(OUT, name + ".stl"))
        print(f"{name:22s} watertight={m.is_watertight} size={np.round(m.extents, 1).tolist()}")
    trimesh.util.concatenate(list(placed_parts().values())).export(os.path.join(OUT, "assembly_preview_LEFT.stl"))
    print("mast lean from vertical: %.1f deg" % math.degrees(math.acos(U[2])))
    print("camera pivot:", np.round(PIVOT, 1).tolist(), " look tilt from straight down: %.1f deg" % math.degrees(math.acos(-LOOK[2])))
    print("bracket min y (must be >= 60):", round(make_bracket().bounds[0][1], 2))
