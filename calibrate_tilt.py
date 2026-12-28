"""
calibrate_tilt.py - a few more touches, this time with the hand deliberately tilted.

The first 13 points were all taken with the hand pointing straight down, so they say little
about the joint that tilts the hand (elbow). Here the elbow is set to a given number first,
and you reach the square with the other joints.

Board empty, gripper closed (grip 70), wrist 95.   Run:   python calibrate_tilt.py

For every point:
  1. lift the hand a little with the shoulder slider, so it is clear of the board
  2. type the elbow number shown here into the elbow box on the arm's page
  3. using only base, shoulder and upper, bring the ends of the closed jaws onto the centre
     of the square. The hand will lean: that is the point. One corner of the jaws touching is fine.
  4. press Enter here        (s = skip a point you cannot reach, q = finish)
"""
import json
import os
import sys
import time

import robot as R
import real_arm as A

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_FILE = os.path.join(HERE, "calib_tilt.json")
TASKS = [(65, "d6"), (140, "d6"), (65, "e4"), (140, "e4"), (100, "e2"), (160, "e2")]


def where(sq):
    return f"row {9 - int(sq[1])} from the arm, {'hgfedcba'.index(sq[0]) + 1} from the left (standing behind the arm)"


def main():
    url = next((a for a in sys.argv[1:] if a.startswith("http")), A.DEFAULT_URL)
    link = A.connect(url)
    try:
        link.pos()
    except A.ArmError as e:
        raise SystemExit(f"{e}\nStart the arm's program on the Pi first.")
    print(__doc__)
    board = R.Board(near_edge_x=70.0)
    points = []
    for k, (elbow, sq) in enumerate(TASKS):
        while True:
            print(f"\nPoint {k + 1} of {len(TASKS)}:  set ELBOW to {elbow}, then touch the centre of {sq}   [{where(sq)}]")
            ans = input("  Enter = touching, save | s = skip | q = finish : ").strip().lower()
            if ans in ("s", "q"):
                break
            last = None
            for _ in range(20):                        # wait until the arm has stopped
                st = link.state()
                pos = {j: int(v) for j, v in st["pos"].items() if j in A.FW_LIMITS}
                if not st.get("busy") and pos == last:
                    break
                last = pos
                time.sleep(0.3)
            if abs(pos["elbow"] - elbow) > 3:
                print(f"  the elbow is at {pos['elbow']}, it should be {elbow}: set it, touch the square again with shoulder and upper, press Enter")
                continue
            if abs(pos.get("wrist", 95) - 95) > 1:
                print(f"  the wrist is at {pos['wrist']}: put it back to 95 and press Enter again")
                continue
            x, y = board.square_xy(sq)
            points.append({"sq": sq, "h": 0.0, "xyz": [x, y, board.top_z], "pos": pos, "tilted": True})
            with open(OUT_FILE, "w") as f:
                json.dump(points, f, indent=1)
            print("  saved:", " ".join(f"{j} {pos[j]}" for j in A.FITTED))
            break
        if ans == "q":
            break
    print(f"\n{len(points)} points saved to calib_tilt.json. Tell Claude it is done.")


if __name__ == "__main__":
    main()
