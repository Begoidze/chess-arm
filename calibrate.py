"""
calibrate.py - teach the simulator your real arm (do this once).

The simulator works in millimetres and degrees; the real arm takes numbers 0-180 per joint.
This finds the conversion for every joint by having the real arm touch known places.

Before you start
  - the arm's program is running on the Pi and its page (video + sliders) is open in your browser
  - the board is empty, lying where it will stay, and the gripper is closed (grip 70)
  - leave the "wrist" slider at 95 the whole time

Run:   python calibrate.py              (uses http://localhost:8000)
       python calibrate.py http://chessarm.local:8000

For each point: move the arm with the sliders on the arm's page (base, shoulder, upper, elbow)
until the ENDS OF THE CLOSED JAWS touch the place named here, hand pointing down as straight as
it can. Then come back to this window and press Enter.

Squares are named as in chess, seen from the white side: a1 is white's near-left corner,
the arm sits behind rank 8 (the black side).
"""
import json
import os
import sys
import time

import robot as R
import real_arm as A

HERE = os.path.dirname(os.path.abspath(__file__))
POINTS_FILE = os.path.join(HERE, "calib_points.json")
BOARD_NEAR_EDGE = 70.0
ON_BOARD = ["e7", "b6", "g6", "d5", "a4", "h4", "e3", "c2", "f2"]
ON_ROOK = ["d6", "b4", "g4", "e2"]


def where(sq):
    row = 9 - int(sq[1])                                   # counted from the arm
    col = "abcdefgh".index(sq[0]) + 1                      # counted from white's left
    return f"row {row} from the arm, file {sq[0]} ({col} from white's left)"


def read_pos(link):
    """The arm's numbers, once it has stopped moving."""
    last = None
    for _ in range(40):
        st = link.state()
        pos = {k: int(v) for k, v in st["pos"].items() if k in A.FW_LIMITS}
        if not st.get("busy") and pos == last:
            return pos
        last = pos
        time.sleep(0.3)
    return last


def report(points):
    calib, per = A.fit(points)
    return calib, per


def main():
    url = next((a for a in sys.argv[1:] if a.startswith("http")), A.DEFAULT_URL)
    link = A.connect(url)
    try:
        pos = link.pos()
    except A.ArmError as e:
        raise SystemExit(f"{e}\nStart the arm's program on the Pi first, and check that its page opens in the browser.")
    print(__doc__)
    print("Connected. The arm is at:", " ".join(f"{k} {v}" for k, v in pos.items()))
    board = R.Board(near_edge_x=BOARD_NEAR_EDGE)
    points = []
    if os.path.exists(POINTS_FILE):
        with open(POINTS_FILE) as f:
            old = json.load(f)
        if old and input(f"\nFound {len(old)} points from last time. Keep them? [Enter = yes, n = start again] ").strip().lower() != "n":
            points = old
    ans = input("\nHeight in mm of the rook you will use for the last 4 points [Enter = 40.5, a rook printed at 90%]: ").strip()
    rook = float(ans.replace(",", ".")) if ans else 40.5
    steps = [(sq, 0.0) for sq in ON_BOARD] + [(sq, rook) for sq in ON_ROOK]
    done = {(p["sq"], p["h"] > 0) for p in points}
    calib = None
    k = 0
    while k < len(steps):
        sq, h = steps[k]
        if (sq, h > 0) in done:
            k += 1
            continue
        what = f"the centre of {sq}" if h == 0 else f"the TOP of a rook standing on the centre of {sq}"
        print(f"\nPoint {k + 1} of {len(steps)}:  touch {what}   [{where(sq)}]")
        ans = input("  Enter = it is touching, save | g = let the arm go near it by itself | s = skip | q = finish now : ").strip().lower()
        if ans == "q":
            break
        if ans == "s":
            k += 1
            continue
        x, y = board.square_xy(sq)
        if ans == "g":
            if calib is None or len(points) < 8 or calib.info["error_mm"] > 6.0:
                print("  not yet: the first 8 points have to be done by hand (and agree to within 6 mm)")
                continue
            q = A._touch_angles(x + calib.info["board_shift"][0], y + calib.info["board_shift"][1], board.top_z + h + 50.0)
            if q is None:
                print("  that spot is out of reach for the model, do this one by hand")
                continue
            try:
                arm = A.RealArm(link, calib, log=lambda t: print("  " + t))
                arm.sync()
                n = calib.whole(q, 0.0)
                calib.check(n)
                arm.go_safely(n)
                print("  it should now be about 50 mm above the spot: bring it down with the sliders, then press Enter")
            except A.ArmError as e:
                print(f"  could not go there ({e}), do this one by hand")
            continue
        pos = read_pos(link)
        if abs(pos.get("wrist", 95) - 95) > 1:
            print(f"  the wrist is at {pos['wrist']}: put it back to 95, check the jaws still touch, and press Enter again")
            continue
        points.append({"sq": sq, "h": h, "xyz": [x, y, board.top_z + h], "pos": pos})
        done.add((sq, h > 0))
        with open(POINTS_FILE, "w") as f:
            json.dump(points, f, indent=1)
        print("  saved:", " ".join(f"{j} {pos[j]}" for j in A.FITTED))
        if len(points) >= 6:
            try:
                calib, per = report(points)
                print(f"  the {len(points)} points so far agree to within {calib.info['error_mm']:.1f} mm")
                if per[-1] > max(8.0, 2.5 * calib.info["error_mm"]):
                    print(f"  ! this last point is {per[-1]:.0f} mm off the others. If it was not well centred, press Enter to keep it anyway, or type r to redo it")
                    if input("  ").strip().lower() == "r":
                        points.pop()
                        done.discard((sq, h > 0))
                        continue
            except A.ArmError as e:
                print(f"  (cannot work it out yet: {e})")
        k += 1
    if len(points) < 6:
        raise SystemExit("Not enough points yet (at least 6). Run it again to continue: the saved points are kept.")
    calib, per = report(points)
    print("\nResult")
    for p, e in zip(points, per):
        print(f"   {p['sq']}{' on the rook' if p['h'] else '':13s} {e:4.1f} mm")
    print("   joint      zero   scale")
    for j in A.FITTED:
        print(f"   {j:9s} {calib.zero[j]:6.1f}  {calib.scale[j]:+.3f}")
    sh = calib.info["board_shift"]
    print(f"   the board lies {sh[0]:+.0f} mm further from the arm and {sh[1]:+.0f} mm to the side than the simulator assumed")
    calib.info["points_used"] = [[p["sq"], p["h"]] for p in points]
    calib.save()
    err = calib.info["error_mm"]
    verdict = "good" if err < 4.5 else ("usable, but some points were not well centred" if err < 7 else "too rough: redo the worst points")
    print(f"\nSaved to arm_calib.json. Overall error {err:.1f} mm: {verdict}.")
    if len(points) < len(steps):
        print("Not all points were done; run it again to add the rest (the saved ones are kept).")


if __name__ == "__main__":
    main()
