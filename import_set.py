"""
import_set.py - use an existing chess set (a designer's STL files) in the simulation.

It reads the original STL files, works out where the gripper can hold each piece at the
chosen print scale, and writes pieces/pieces.json for the simulator. It also copies the
original files, unchanged, into ./pieces so the simulator can show them. Nothing is modified:
the scale is only a number, the same one you type in the slicer.

Run:   python import_set.py "<folder with the STL files>" [scale]
       e.g.  python import_set.py "<Downloads>/chess-set-model_files/STL" 0.9
Needs: pip install numpy trimesh

File names it looks for: pawn, rook, knight, bishop, queen, king (or king-body + king-cross).
The files must have the piece standing on z = 0, centred on the origin (most sets do).
After it, run learn_grips.py and then control.py.
"""
import json
import math
import os
import shutil
import sys

import numpy as np
import trimesh

import robot as R

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(HERE, "pieces")
JAW = R.PAD_LEN                 # the jaws are 29.6 mm tall
MAX_PASS = 22.0                 # widest part the open jaws can come down over with a few mm to spare
SLAB = 2.0                      # physics shapes are built in 2 mm layers
KING_PARTS = ("king", "king-body", "king_body", "king-cross", "king_cross")


def find_files(folder, kind):
    names = KING_PARTS if kind == "king" else (kind,)
    files = [f for f in sorted(os.listdir(folder)) if f.lower().endswith(".stl") and os.path.splitext(f.lower())[0] in names]
    if not files:
        raise SystemExit(f"no STL file for the {kind} in {folder}")
    return files


def outline(mesh, z):
    """Points (x, y) on the outline of the piece at height z."""
    seg = trimesh.intersections.mesh_plane(mesh, [0, 0, 1], [0, 0, z])
    return seg.reshape(-1, 3)[:, :2] if len(seg) else None


def widths(mesh, z):
    """(width across x, width across y, centre x, centre y) at height z."""
    v = outline(mesh, z)
    if v is None:
        return None
    return (v[:, 0].max() - v[:, 0].min(), v[:, 1].max() - v[:, 1].min(),
            (v[:, 0].max() + v[:, 0].min()) / 2, (v[:, 1].max() + v[:, 1].min()) / 2)


def analyse(mesh):
    """Find where the jaws should hold the piece: around the widest part of its upper half."""
    top = float(mesh.bounds[1][2])
    prof = [(z, widths(mesh, z)) for z in np.arange(0.5, top, 0.5)]
    prof = [(z, w) for z, w in prof if w is not None]
    upper = [(z, w) for z, w in prof if z > 0.4 * top]
    # a piece that is much longer one way than the other (the knight) is held across its narrow side
    long_x, long_y = max(w[0] for z, w in upper), max(w[1] for z, w in upper)
    is_round = abs(long_x - long_y) < 3.0
    narrow_axis = 1 if (is_round or long_y <= long_x) else 0
    wid = (lambda w: max(w[0], w[1])) if is_round else (lambda w: w[narrow_axis])
    w_top = max(wid(w) for z, w in upper)
    band = [z for z, w in upper if wid(w) >= w_top - 0.5]     # the widest part of the head
    z_band0 = min(band)
    at = {round(z, 1): wid(w) for z, w in prof}
    for z in sorted((z for z, w in upper if z < z_band0), reverse=True):
        # also take in a collar just below it (nearly as wide, and wider than what is under it)
        if 6.0 <= z_band0 - z <= 20.0 and at[round(z, 1)] >= w_top - 2.0 and at.get(round(z - 3.0, 1), 99) <= at[round(z, 1)] - 1.5:
            z_band0 = min(zz for zz, w in upper if zz >= z - 1.5 and at[round(zz, 1)] >= w_top - 2.0)
            break
    zb = z_band0 - 2.0                                        # bottom edge of the jaws
    # nothing from the jaw bottom upwards may be wider than what the jaws clamp
    while zb > 0.3 * top and max(wid(w) for z, w in prof if z >= zb) > w_top + 0.3:
        zb += 0.5
    if not is_round:
        # a flat piece (the knight) is held by its head, so that it hangs from the jaws instead of being
        # pinched at its belly, where it swings and slips out
        w_head, z_head = 0.0, top
        for z, w in sorted(prof, reverse=True):            # coming down from the top: the first bulge is the head
            if wid(w) > w_head:
                w_head, z_head = wid(w), z
            elif wid(w) < w_head - 1.0:
                break
        zb = z_head - 12.0
    clamp = max(wid(w) for z, w in prof if zb <= z <= zb + JAW)
    return {"top": top, "round": bool(is_round), "narrow_axis": narrow_axis, "clamp": float(clamp), "zb": float(zb)}


def touch_gap(mesh, zb):
    """
    Jaw gap at which the V-groove jaws first touch the piece, with the jaws' bottom edge at height zb.
    The jaws close along y; each is 16 mm wide (along x) with a 3.5 mm deep V-groove down its middle.
    """
    top = float(mesh.bounds[1][2])
    gap = 0.0
    for z in np.arange(zb + 0.25, min(top, zb + JAW), 0.5):
        v = outline(mesh, z)
        if v is None:
            continue
        v = v[np.abs(v[:, 0]) <= R.PAD_WIDTH / 2]
        if len(v):
            groove = R.V_DEPTH * np.clip(1.0 - np.abs(v[:, 0]) / (R.PAD_WIDTH / 2 - 1.0), 0.0, None)
            gap = max(gap, float(np.max(2.0 * (np.abs(v[:, 1]) - groove))))
    return gap


def hull2d(pts):
    """Convex outline of a set of (x, y) points."""
    pts = sorted(set(map(tuple, np.round(pts, 2).tolist())))
    if len(pts) < 3:
        return pts
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def thin(poly, tol=0.1):
    """Drop outline points that change the shape by less than `tol` mm, to keep the physics shapes light."""
    def far(i, j):                                    # is any point between i and j further than tol from the line i-j?
        a, c = poly[i], poly[j % len(poly)]
        L = max(1e-9, math.dist(a, c))
        return any(abs((c[0] - a[0]) * (a[1] - poly[k][1]) - (a[0] - poly[k][0]) * (c[1] - a[1])) / L > tol for k in range(i + 1, j))
    if len(poly) <= 8:
        return list(poly)
    out, i = [poly[0]], 0
    for j in range(2, len(poly) + 1):
        if far(i, j):
            i = j - 1
            out.append(poly[i])
    return out


def collision(mesh):
    """Physics shape: a stack of 2 mm layers, each a cylinder (round layers) or a convex block (the rest)."""
    top = float(mesh.bounds[1][2])
    vz = mesh.vertices[:, 2]
    out = []
    z = 0.0
    while z < top - 0.05:
        z1 = min(z + SLAB, top)
        cuts = [(zz, outline(mesh, zz)) for zz in np.linspace(z + 0.05, z1 - 0.05, 4)]
        cuts = [c for zz, c in cuts if c is not None]
        if cuts:
            ws = [(c[:, 0].max() - c[:, 0].min(), c[:, 1].max() - c[:, 1].min(),
                   (c[:, 0].max() + c[:, 0].min()) / 2, (c[:, 1].max() + c[:, 1].min()) / 2) for c in cuts]
            if all(abs(w[0] - w[1]) < 0.8 and abs(w[2]) < 0.4 and abs(w[3]) < 0.4 for w in ws):
                out.append({"type": "cyl", "r": round(max(max(w[0], w[1]) for w in ws) / 2, 2), "z0": round(z, 2), "z1": round(z1, 2)})
            else:
                inside = mesh.vertices[(vz >= z) & (vz <= z1)][:, :2]
                poly = thin(hull2d(np.vstack(cuts + [inside])))
                if len(poly) >= 3:
                    out.append({"type": "prism", "pts": [[round(a, 2), round(b, 2)] for a, b in poly], "z0": round(z, 2), "z1": round(z1, 2)})
        z = z1
    merged = []
    for s in out:
        if merged and merged[-1]["type"] == s["type"] == "cyl" and abs(merged[-1]["r"] - s["r"]) < 0.12:
            merged[-1]["z1"] = s["z1"]
        else:
            merged.append(dict(s))
    return merged


def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    folder = sys.argv[1]
    scale = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
    os.makedirs(OUT_DIR, exist_ok=True)
    info = {}
    for kind in ("pawn", "rook", "knight", "bishop", "queen", "king"):
        files = find_files(folder, kind)
        m = trimesh.util.concatenate([trimesh.load(os.path.join(folder, f), force="mesh") for f in files])
        m.apply_scale(scale)
        lo, hi = m.bounds
        if abs(lo[2]) > 0.5 or abs(lo[0] + hi[0]) > 1.0 or abs(lo[1] + hi[1]) > 1.0:
            raise SystemExit(f"{files}: the piece must stand on z = 0, centred on the origin")
        a = analyse(m)
        turn = 0
        if not a["round"] and a["narrow_axis"] == 0:       # turn it so the narrow side is across y (the way the jaws close)
            turn = 90
            m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 0, 1]))
            a = analyse(m)
        size = m.bounds[1] - m.bounds[0]
        touch = touch_gap(m, a["zb"])
        fits = a["clamp"] <= MAX_PASS
        for f in files:                                    # the original files, unchanged, for the picture
            if os.path.abspath(folder) != os.path.abspath(OUT_DIR):
                shutil.copyfile(os.path.join(folder, f), os.path.join(OUT_DIR, f.lower()))
        info[kind] = {"height": round(float(size[2]), 1), "base_dia": round(float(max(size[0], size[1])), 1),
                      "volume_cm3": round(float(abs(m.volume) / 1000), 2), "round": a["round"],
                      "mesh_files": [f.lower() for f in files], "mesh_scale": scale, "mesh_turn": turn,
                      "grip_dia": round(a["clamp"], 1), "grip_z0": round(a["zb"], 1), "grip_z1": round(min(a["top"], a["zb"] + JAW), 1),
                      "grip_touch": round(touch, 1), "grip_close": round(max(0.0, touch - 1.5), 1),
                      # other heights worth trying (jaw bottom edge, gap at which the jaws touch): learn_grips.py tests them
                      "grip_options": [] if a["round"] else [[round(float(zb), 1), round(touch_gap(m, zb), 1)]
                                                             for zb in np.arange(a["zb"] - 12.0, a["top"] - 12.0, 3.0)],
                      "collision": collision(m)}
        print(f"{kind:7s} {size[2]:5.1f} mm tall, base {max(size[0], size[1]):4.1f} mm | jaws hold it from {a['zb']:4.1f} mm up, "
              f"on a part {a['clamp']:4.1f} mm wide ({'round' if a['round'] else 'flat sides: must face forwards'}) "
              f"-> {'fits' if fits else 'TOO WIDE for the gripper, use a smaller scale'}")
    with open(os.path.join(OUT_DIR, "pieces.json"), "w") as f:
        json.dump(info, f, indent=1)
    grips = os.path.join(HERE, "grips.json")
    if os.path.exists(grips):
        os.remove(grips)                                   # old grips belong to the old pieces
    print(f"\nscale {scale:g}: wrote {os.path.join(OUT_DIR, 'pieces.json')}. Now run learn_grips.py, then control.py")


if __name__ == "__main__":
    main()
