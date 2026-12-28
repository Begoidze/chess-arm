#!/usr/bin/env python3
"""
Camera holder for the robotic arm (rear mast) - generates the STL files.

Coordinate frame = the arm's own STL frame (Alt_Kasa.stl):
  x = forward (base axis at x=0, case rear wall at x=-150), y = left/right, z = up (table = 0)

Parts
  holder_bracket.stl      glued/taped to the rear wall of the case, hooks over its top edge
  holder_mast_segment.stl print 4x, they plug into each other like Lego
  holder_head.stl         top piece with a yoke for the camera
  holder_camera_plate.stl Camera Module 3 plate, tilts in the yoke
"""
import math, os, sys
import numpy as np
import trimesh
from trimesh.creation import box, cylinder

OUT = sys.argv[1] if len(sys.argv) > 1 else "."

# ---------------- parameters (mm) ----------------
LEAN_DEG   = 20.0          # mast leans back from vertical
N_SEG      = 4             # mast segments
SEG_LEN    = 90.0          # stacking length of one segment
TUBE       = 24.0          # mast outer size (square)
WALL       = 2.4
FIT        = 0.15          # clearance per side on the plug joints
SPIGOT_LEN = 22.0
RISER      = 45.0          # solid part of the bracket's angled post
P0         = np.array([-172.0, 0.0, 56.0])   # where the angled post starts

CASE_REAR_X, CASE_TOP_Z = -150.0, 70.0
PLATE_T, PLATE_HALF_W, PLATE_Z0 = 5.0, 55.0, 24.0   # plate starts above the rear ports
LIP_LEN, LIP_T = 9.0, 4.0

PIVOT_X, PIVOT_Z = 30.0, 52.0     # camera pivot in the head's own frame
CAM_W = 42.0                      # camera plate width (between the yoke arms)

s, c = math.sin(math.radians(LEAN_DEG)), math.cos(math.radians(LEAN_DEG))
U = np.array([-s, 0, c])          # along the mast
N = np.array([c, 0, s])           # perpendicular, pointing forward/up


def frame(origin):
    """Local (X=N, Y=y, Z=U) -> world transform."""
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = N, [0, 1, 0], U, origin
    return T


def bx(x0, x1, y0, y1, z0, z1):
    m = box(extents=[x1 - x0, y1 - y0, z1 - z0])
    m.apply_translation([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
    return m


def cyl_y(r, y0, y1, x, z, sections=48):
    m = cylinder(radius=r, height=y1 - y0, sections=sections)
    m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    m.apply_translation([x, (y0 + y1) / 2, z])
    return m


def cyl_x(r, x0, x1, y, z, sections=48):
    m = cylinder(radius=r, height=x1 - x0, sections=sections)
    m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]))
    m.apply_translation([(x0 + x1) / 2, y, z])
    return m


def cyl_z(r, z0, z1, x, y, sections=32):
    m = cylinder(radius=r, height=z1 - z0, sections=sections)
    m.apply_translation([x, y, (z0 + z1) / 2])
    return m


def union(parts):
    return trimesh.boolean.union(parts, engine="manifold")


def diff(a, b):
    return trimesh.boolean.difference([a] + list(b), engine="manifold")


def hull(parts):
    return trimesh.convex.convex_hull(np.vstack([p.vertices for p in parts]))


H = TUBE / 2
SP = TUBE / 2 - WALL - FIT        # spigot half size


# ---------------- bracket (world frame) ----------------
def make_bracket():
    plate = bx(CASE_REAR_X - PLATE_T, CASE_REAR_X, -PLATE_HALF_W, PLATE_HALF_W, PLATE_Z0, CASE_TOP_Z)
    lip = bx(CASE_REAR_X - PLATE_T, CASE_REAR_X + LIP_LEN, -PLATE_HALF_W, PLATE_HALF_W, CASE_TOP_Z, CASE_TOP_Z + LIP_T)
    riser = bx(-H, H, -H, H, 0, RISER); riser.apply_transform(frame(P0))
    spig = bx(-SP, SP, -SP, SP, RISER - 0.5, RISER + SPIGOT_LEN); spig.apply_transform(frame(P0))
    patch = bx(CASE_REAR_X - PLATE_T, CASE_REAR_X - PLATE_T + 2, -40, 40, PLATE_Z0, CASE_TOP_Z)
    gusset = hull([patch, riser])
    return union([plate, lip, gusset, riser, spig])


# ---------------- mast segment (own frame, prints upright) ----------------
def make_segment():
    body = diff(bx(-H, H, -H, H, 0, SEG_LEN), [bx(-H + WALL, H - WALL, -H + WALL, H - WALL, -1, SEG_LEN - 1.6)])
    spig = diff(bx(-SP, SP, -SP, SP, SEG_LEN - 0.5, SEG_LEN + SPIGOT_LEN),
                [bx(-SP + 2.2, SP - 2.2, -SP + 2.2, SP - 2.2, SEG_LEN + 1.2, SEG_LEN + SPIGOT_LEN + 1)])
    return union([body, spig])


# ---------------- head (own frame, prints upright) ----------------
ARM_IN, ARM_T = CAM_W / 2 + 0.3, 4.0          # yoke arm inner face / thickness


def make_head():
    sleeve = diff(bx(-H, H, -H, H, 0, 26), [bx(-H + WALL, H - WALL, -H + WALL, H - WALL, -1, 24.4)])
    yo = ARM_IN + ARM_T
    flare = hull([bx(-H, H, -H, H, 12, 13), bx(-H, H, -yo, yo, 26, 30)])
    flare = diff(flare, [bx(-H + WALL, H - WALL, -H + WALL, H - WALL, -1, 24.4)])
    arms = []
    for sgn in (1, -1):
        y0, y1 = sorted([sgn * ARM_IN, sgn * yo])
        base = bx(-H, H, y0, y1, 26, 30)
        eye = cyl_y(6.5, y0, y1, PIVOT_X, PIVOT_Z)
        arms.append(hull([base, eye]))
    head = union([sleeve, flare] + arms)
    return diff(head, [cyl_y(1.7, -yo - 1, yo + 1, PIVOT_X, PIVOT_Z)])


# ---------------- camera plate (own frame: X = width, Y = up, Z = look direction) ----------------
PL_H, PL_T = 30.0, 3.0
BOARD_Y0 = 3.0                               # board (25 x 24) sits at Y 3..27
HOLES = [(-10.5, BOARD_Y0 + 24 - 2), (10.5, BOARD_Y0 + 24 - 2), (-10.5, BOARD_Y0 + 24 - 14.5), (10.5, BOARD_Y0 + 24 - 14.5)]
PIV_Y, PIV_Z = 15.0, 4.5


def make_plate():
    hw = CAM_W / 2
    plate = bx(-hw, hw, 0, PL_H, 0, PL_T)
    parts = [plate]
    for sgn in (1, -1):
        x0, x1 = sorted([sgn * 13.2, sgn * hw])
        parts.append(bx(x0, x1, PIV_Y - 4.5, PIV_Y + 4.5, 0, 9))          # side boss for the pivot screw
    for (x, y) in HOLES:
        parts.append(cyl_z(2.6, PL_T - 0.2, PL_T + 2.5, x, y))            # standoffs
    m = union(parts)
    cuts = [bx(-11, 11, -1, 10.0, -1, PL_T + 1)]                          # room for the cable connector
    for (x, y) in HOLES:
        cuts.append(cyl_z(0.85, -1, PL_T + 4, x, y, sections=20))         # M2 self-tapping
    for sgn in (1, -1):
        x0, x1 = sorted([sgn * (hw - 9), sgn * (hw + 1)])
        cuts.append(cyl_x(1.4, x0, x1, PIV_Y, PIV_Z, sections=24))        # M3 self-tapping
    return diff(m, cuts)


def placed_parts(tilt_deg=45.0):
    """All parts in the world frame (for the preview / assembly file)."""
    out = {"bracket": make_bracket()}
    for i in range(N_SEG):
        seg = make_segment(); seg.apply_transform(frame(P0 + U * (RISER + i * SEG_LEN)))
        out[f"segment_{i + 1}"] = seg
    t_head = RISER + N_SEG * SEG_LEN
    head = make_head(); head.apply_transform(frame(P0 + U * t_head))
    out["head"] = head
    pivot = P0 + U * (t_head + PIVOT_Z) + N * PIVOT_X
    t = math.radians(tilt_deg)
    look = np.array([math.sin(t), 0, -math.cos(t)])       # camera looks forward + down
    up = np.array([math.cos(t), 0, math.sin(t)])          # plate's "up" edge
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2] = np.cross(up, look), up, look
    T[:3, 3] = pivot - (T[:3, 1] * PIV_Y + T[:3, 2] * PIV_Z)
    plate = make_plate(); plate.apply_transform(T)
    out["camera_plate"] = plate
    return out, pivot, look


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    parts = {"holder_bracket": make_bracket(), "holder_mast_segment": make_segment(),
             "holder_head": make_head(), "holder_camera_plate": make_plate()}
    # print orientation: bracket + plate as modelled, bracket moved down onto the bed
    for name, m in parts.items():
        m = m.copy()
        m.apply_translation([-(m.bounds[0][0] + m.bounds[1][0]) / 2, -(m.bounds[0][1] + m.bounds[1][1]) / 2, -m.bounds[0][2]])
        m.export(os.path.join(OUT, name + ".stl"))
        print(f"{name:22s} watertight={m.is_watertight}  size={np.round(m.extents, 1).tolist()}  volume={m.volume / 1000:.1f} cm3")
    placed, pivot, look = placed_parts()
    trimesh.util.concatenate(list(placed.values())).export(os.path.join(OUT, "holder_assembly_preview.stl"))
    print("camera pivot (x, y, z):", np.round(pivot, 1).tolist())
