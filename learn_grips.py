"""
learn_grips.py - finds the best grip for each of the six piece types by trial in the simulator.

For every piece type it tries a grid of grips (how high on the piece, how far to close) and
runs each one many times: on near, middle and far squares, with the piece standing a few mm
off-centre, turned at random, and with other pieces on the neighbouring squares.
A grip scores a point when the piece is picked, carried and set down upright on the target
square without disturbing its neighbours. The best grip per piece is written to grips.json.

Run:  python learn_grips.py            (about 5 minutes)
"""
import itertools
import json
import math
import multiprocessing as mp
import os
import random
import sys

import robot as R
import sim as S

HERE = os.path.dirname(os.path.abspath(__file__))
BOARD_NEAR_EDGE = 70.0
# (from, to) test moves: near rank, middle, far rank, and a long diagonal
MOVES = [("c7", "c5"), ("e4", "g4"), ("h1", "h3"), ("e8", "e7"), ("b2", "f6")]
OFFSETS = [(0, 0), (4, 0), (-4, 0), (0, 4), (0, -4)]          # how far the piece stands off-centre (mm)
NEIGHBOUR_KINDS = ["king", "pawn", "queen", "knight"]
FAR_FROM = {"c5": "g3", "g4": "b6", "h3": "a6", "e7": "d2", "f6": "a3"}       # an empty square far from each target square


def neighbours(square):
    f, r = "abcdefgh".index(square[0]), int(square[1])
    out = []
    for df, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        if 0 <= f + df < 8 and 1 <= r + dr <= 8:
            out.append("abcdefgh"[f + df] + str(r + dr))
    return out


def trial(args):
    kind, z, close, move, offset, seed = args
    a, b = move
    rng = random.Random(seed)
    board = R.load_board()
    ax, ay = board.square_xy(a)
    info = R.load_pieces_info()
    # round pieces may stand turned any way; a knight is expected to face roughly forwards (within 15 degrees)
    yaw = rng.uniform(0, 2 * math.pi) if info[kind].get("round", True) else math.radians(rng.uniform(-15, 15))
    pieces = [dict(name="target", kind=kind, xy=(ax + offset[0], ay + offset[1]), white=True, yaw=yaw)]
    around = [s for s in set(neighbours(a) + neighbours(b)) if s not in (a, b)]
    for i, sq in enumerate(sorted(around)):
        pieces.append(dict(name=f"n{i}", kind=NEIGHBOUR_KINDS[i % len(NEIGHBOUR_KINDS)], square=sq, white=False))
    grips = S.default_grips(info)
    grips[kind] = {"z": z, "close": close, "open": R.GAP_MAX}
    try:
        s = S.ChessSim(board, pieces, grips=grips)
        obstacles = [(*board.square_xy(p["square"]), info[p["kind"]]["height"]) for p in pieces[1:]]
        s.transfer(a, b, kind, obstacles)
        if not info[kind].get("round", True):
            # a flat piece is tested harder: picked up again from where it was put and carried right across the board
            s.transfer(b, FAR_FROM[b], kind, obstacles)
            s.transfer(FAR_FROM[b], b, kind, obstacles)
        s.park()
        s.run(0.3)
    except S.Unreachable:
        return 0
    bx, by = board.square_xy(b)
    if not s.piece_ok("target", bx, by, tol=6.0):          # closing the pads re-centres the piece, so judge by the square
        return 0
    for p in pieces[1:]:
        if not s.piece_ok(p["name"], *board.square_xy(p["square"]), tol=2.0):
            return 0
    return 1


def main():
    info = R.load_pieces_info()
    only = sys.argv[1:] or list(info)
    jobs = []
    for kind in only:
        v = info[kind]
        # height of the middle of the pads: their bottom edge from 1.5 mm below the band's bottom to 3 mm above it
        zs = [round(v["grip_z0"] + S.GRIP_BACK + k, 1) for k in (-1.5, 0.0, 1.5, 3.0)]
        # jaw gap at which the jaws just touch the piece
        hold = v["grip_touch"] if "grip_touch" in v else R.gap_for_round(v["grip_dia"])
        tries = [(z, round(max(0.0, hold - d), 1)) for z in zs for d in (1.0, 2.5)]
        for zb, touch in v.get("grip_options", []):       # a knight: also try other heights on the piece
            tries += [(round(zb + S.GRIP_BACK, 1), round(max(0.0, touch - d), 1)) for d in (1.0, 2.5)]
        for z, close in sorted(set(tries)):
            for mi, move in enumerate(MOVES):
                for oi, off in enumerate(OFFSETS):
                    jobs.append((kind, z, close, move, off, 1000 * mi + oi))
    print(f"{len(jobs)} simulated pick-and-place trials...")
    with mp.Pool() as pool:
        results = pool.map(trial, jobs, chunksize=8)
    score = {}
    for job, ok in zip(jobs, results):
        key = (job[0], job[1], job[2])
        n, k = score.get(key, (0, 0))
        score[key] = (n + 1, k + ok)
    best = {}
    for kind in only:
        v = info[kind]
        rows = sorted(((k / n, -abs(z - (v["grip_z0"] + S.GRIP_BACK + 0.5)), close, z, n, k)
                       for (kd, z, close), (n, k) in score.items() if kd == kind), reverse=True)
        print(f"\n{kind}: grip band {v['grip_dia']} mm wide, z {v['grip_z0']}-{v['grip_z1']} mm")
        for rate, _, close, z, n, k in sorted(rows, key=lambda r: (r[3], r[2])):
            print(f"   pad middle at {z:5.1f} mm  close to {close:4.1f} mm : {k:2d}/{n} ok")
        rate, _, close, z, n, k = rows[0]
        best[kind] = {"z": z, "close": close, "open": R.GAP_MAX, "success": f"{k}/{n}"}
    path = os.path.join(HERE, "grips.json")
    old = {}
    if os.path.exists(path):
        with open(path) as f:
            old = json.load(f)
    old.update(best)
    with open(path, "w") as f:
        json.dump(old, f, indent=1)
    print("\nbest grip per piece (saved to grips.json):")
    for kind in only:
        print(f"   {kind:7s} grip height {best[kind]['z']:5.1f} mm, close to {best[kind]['close']:4.1f} mm  ({best[kind]['success']})")


if __name__ == "__main__":
    main()
