#!/usr/bin/env python3
"""
Chess finger v2 for the robotic arm gripper (replaces Parmak_2).

The gripper is a parallelogram: each finger hangs on two 20 mm links
(Parmak + Parmak_Disli), so the finger stays parallel while it moves.
The edge that touches the object is the long 45-degree edge of Parmak_2
(it ends up parallel to the hand axis). This script keeps the original
finger and its two mounting holes and builds a tall V-grooved jaw on
that edge. Finger length is unchanged.

Usage:  python3 build_chess_finger_v2.py <folder with the arm STLs> <output folder>
"""
import sys, math, os
import numpy as np, trimesh
from shapely.geometry import Polygon

ARM, OUT = sys.argv[1], (sys.argv[2] if len(sys.argv) > 2 else "out_v2")
os.makedirs(OUT, exist_ok=True)

# ---- jaw settings (mm) ----
JAW_H   = 16.0     # jaw height (the original edge is only 5)
JAW_S0  = 3.0      # jaw starts this far along the gripping edge (keeps clear of the gear)
JAW_T   = 8.0      # jaw thickness at the root
JAW_T_TIP = 5.0    # jaw thickness at the tip (slimmer, slides between pieces)
V_DEPTH = 3.5      # depth of the V-groove
V_FLAT  = 1.0      # small flat left at both rims of the V
RIB_PITCH, RIB_W, RIB_D = 3.0, 1.0, 0.6

orig = trimesh.load(os.path.join(ARM, "Parmak_2 X 2.stl"), force="mesh")   # holes at (0,0) and (16,0), z 0..5

# gripping edge: the longest straight edge of the outline that runs at +45 degrees
sec = orig.section(plane_origin=[0, 0, 2.5], plane_normal=[0, 0, 1])
pts = max((np.asarray(d)[:, :2] for d in sec.discrete), key=len)
segs = []
for a, b in zip(pts[:-1], pts[1:]):
    d = b - a; L = np.linalg.norm(d)
    if L > 3 and abs(abs(d[0]) - abs(d[1])) < 0.05 * L and d[0] * d[1] > 0:
        segs += [a, b]
segs = np.array(segs); off = segs[:, 1] - segs[:, 0]
low = segs[off < off.min() + 0.5]                      # the lower of the two 45-degree edges (pieces of one line)
best = (low[low[:, 0].argmin()], low[low[:, 0].argmax()])
P0, P1 = best
EDGE_LEN = float(np.linalg.norm(P1 - P0))
U = (P1 - P0) / EDGE_LEN                 # along the gripping edge, root -> tip
B = np.array([-U[1], U[0]])              # from the edge back into the finger
print("gripping edge from", np.round(P0, 2), "to", np.round(P1, 2), "length %.1f" % EDGE_LEN)

def frame(mesh):
    """mesh built in (s, t, z) -> finger coordinates"""
    M = np.eye(4); M[:2, 0] = U; M[:2, 1] = B; M[:2, 3] = P0
    mesh.apply_transform(M); return mesh

def prism_st(poly_st, z0, z1):           # polygon in (s,t), extruded in z
    m = trimesh.creation.extrude_polygon(Polygon(poly_st), z1 - z0); m.apply_translation([0, 0, z0]); return frame(m)

def prism_tz(poly_tz, s0, s1):           # polygon in (t,z), extruded along s
    m = trimesh.creation.extrude_polygon(Polygon(poly_tz), s1 - s0)   # local x=t, y=z, z=s
    M = np.array([[0, 0, 1, s0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)
    m.apply_transform(M); return frame(m)

S1 = EDGE_LEN
jaw = prism_st([(JAW_S0, 0), (S1, 0), (S1, JAW_T_TIP), (S1 - 11, JAW_T), (JAW_S0, JAW_T)], 0, JAW_H)
body = trimesh.boolean.union([orig, jaw], engine="manifold")

mid = JAW_H / 2
vcut = prism_tz([(-6, V_FLAT), (0, V_FLAT), (V_DEPTH, mid), (0, JAW_H - V_FLAT), (-6, JAW_H - V_FLAT)], JAW_S0 - 0.01, S1 + 1)
cuts = [vcut]
s = JAW_S0 + 2.0
while s + RIB_W < S1 - 1.5:
    cuts.append(prism_tz([(-6, V_FLAT), (RIB_D, V_FLAT), (V_DEPTH + RIB_D, mid), (RIB_D, JAW_H - V_FLAT), (-6, JAW_H - V_FLAT)], s, s + RIB_W))
    s += RIB_PITCH
finger = trimesh.boolean.difference([body] + cuts, engine="manifold")

left = finger
right = finger.copy(); right.apply_transform(trimesh.transformations.reflection_matrix([0, 0, 0], [0, 1, 0]))
for name, m in (("chess_finger_v2_A", left), ("chess_finger_v2_B", right)):
    m.merge_vertices(); m.fix_normals()
    m.export(os.path.join(OUT, name + ".stl"))
    print(name, "watertight", m.is_watertight, "size", np.round(m.extents, 2), "volume cm3 %.2f" % (m.volume / 1000))
