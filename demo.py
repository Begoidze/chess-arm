"""
demo.py - watch the simulated arm move every type of piece.

Run:   python demo.py              (opens the MuJoCo window)
       python demo.py --headless   (no window, just prints the results)
Needs: pip install mujoco numpy
"""
import math
import sys
import time

import robot as R
import sim as S

BOARD_NEAR_EDGE = 70.0     # board edge is 70 mm from the base rotation axis = 10 mm in front of the green case
MOVES = [("b_e7", "e7", "e5"), ("b_g8", "g8", "f6"), ("w_e2", "e2", "e4"), ("w_d1", "d1", "h5"),
         ("b_e8", "e8", "e7"), ("w_a1", "a1", "a3"), ("b_h8", "h8", "h6"), ("w_c1", "c1", "g5"), ("w_g1", "g1", "f3")]


def play(s):
    info, board = s.info, s.board
    where = {p["square"]: p["name"] for p in s.pieces}
    for name, a, b in MOVES:
        kind = s.kind[name]
        obstacles = [(*board.square_xy(sq), info[s.kind[n]]["height"]) for sq, n in where.items() if n != name]
        free = [f + r for f in "abcdefgh" for r in "3456" if f + r not in where]
        s.transfer(a, b, kind, obstacles, free)
        s.run(0.2)
        pos, lean = s.piece_pose(name)
        tx, ty = board.square_xy(b)
        print(f"{kind:7s} {a} -> {b}: {math.hypot(pos[0] - tx, pos[1] - ty):.1f} mm from the square centre, "
              f"{'standing' if lean < 6 else 'FELL OVER'}")
        del where[a]
        where[b] = name
    s.park()
    s.run(0.5)


if __name__ == "__main__":
    s = S.ChessSim(R.load_board())
    if "--headless" in sys.argv:
        play(s)
    else:
        import mujoco.viewer
        with mujoco.viewer.launch_passive(s.m, s.d) as viewer:
            viewer.cam.azimuth, viewer.cam.elevation, viewer.cam.distance = 140, -25, 1.0
            viewer.cam.lookat[:] = (0.2, 0.0, 0.08)
            s.viewer = viewer
            clock = [time.time()]

            def realtime(_):
                clock[0] += S.CTRL_DT
                time.sleep(max(0.0, clock[0] - time.time()))
            s.recorder = realtime
            play(s)
            while viewer.is_running():
                s.run(0.1)
