#!/usr/bin/env python3
"""
make_finger_meshes.py - turns the two printed chess fingers into the finger meshes the simulator uses.

The simulator wants each finger in the hand's own frame. This script takes chess_finger_v2_A.stl and
chess_finger_v2_B.stl (made by build_chess_finger_v2.py) and writes finger_left.stl and finger_right.stl.

Usage:  python make_finger_meshes.py <folder with chess_finger_v2_A.stl and _B.stl> <the repository's meshes folder>
Needs:  pip install numpy
"""
import os
import struct
import sys

import numpy as np

S = 0.5 ** 0.5                         # the finger is turned by 45 degrees
SHIFT_X, SHIFT_Y = 27.233498, 24.798986
# new point = old point @ TURN + SHIFT   (millimetres)
PARTS = {
    "chess_finger_v2_A.stl": ("finger_left.stl", [[S, S, 0.0], [S, -S, 0.0], [0.0, 0.0, -1.0]], [SHIFT_X, -SHIFT_Y, 2.5]),
    "chess_finger_v2_B.stl": ("finger_right.stl", [[S, -S, 0.0], [-S, -S, 0.0], [0.0, 0.0, -1.0]], [SHIFT_X, SHIFT_Y, 2.5]),
}


def read_stl(path):
    data = open(path, "rb").read()
    n = struct.unpack("<I", data[80:84])[0]
    kind = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    return np.frombuffer(data, dtype=kind, count=n, offset=84)["v"].astype(float)


def write_stl(path, tris):
    kind = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    out = np.zeros(len(tris), dtype=kind)
    normal = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    length = np.linalg.norm(normal, axis=1, keepdims=True)
    out["normal"] = normal / np.where(length > 0, length, 1.0)
    out["v"] = tris
    with open(path, "wb") as f:
        f.write(b"chess arm finger".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        f.write(out.tobytes())


def main():
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    src, dst = sys.argv[1], sys.argv[2]
    os.makedirs(dst, exist_ok=True)
    for name, (target, turn, shift) in PARTS.items():
        tris = read_stl(os.path.join(src, name))
        moved = tris.reshape(-1, 3) @ np.array(turn) + np.array(shift)
        write_stl(os.path.join(dst, target), moved.reshape(-1, 3, 3))
        print(f"{name} -> {os.path.join(dst, target)}")


if __name__ == "__main__":
    main()
