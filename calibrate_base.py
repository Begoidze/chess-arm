"""
calibrate_base.py - second (short) part of the calibration: the base.

Run it after calibrate.py. It uses the 13 points you already saved for the shoulder, upper and
elbow joints. The base is done again here because its gear has play: this time the ARM goes to
each square by itself, turning the base a little past and back every time, and you only say whether the
jaws sit left or right of the square's centre.

Before you start: take the rook off, board empty and not moved, gripper closed, wrist at 95.
Keep a hand near STOP on the arm's page: the arm moves by itself here.

Run:   python calibrate_base.py              (uses http://localhost:8000)

For every square the arm stops with the closed jaws about 12 mm above it. Look from behind the
arm and answer:
   Enter      the jaws are centred over the square (left-right; forward-back does not matter)
   l  or  r   move the jaws one step to the left / right     (l2, r3 ... = several steps)
   s          skip this square
One step is a few millimetres, so "as close as it gets" is fine.
"""
import json
import math
import os
import sys

import robot as R
import real_arm as A

HERE = os.path.dirname(os.path.abspath(__file__))
POINTS_FILE = os.path.join(HERE, "calib_points.json")
BASE_FILE = os.path.join(HERE, "calib_base.json")
BOARD_NEAR_EDGE = 70.0
SQUARES = ["e6", "h6", "a6", "g5", "b5", "d4", "f3", "c3"]
HOVER, HIGH = 12.0, 70.0            # mm above the board: where it stops, and how high it travels


def main():
    url = next((a for a in sys.argv[1:] if a.startswith("http")), A.DEFAULT_URL)
    if not os.path.exists(POINTS_FILE):
        raise SystemExit("Run calibrate.py first: no saved points found.")
    with open(POINTS_FILE) as f:
        points = json.load(f)
    zero, scale, further, per = A.fit_arm(points)
    err = math.sqrt(sum(e * e for e in per) / len(per))
    print(__doc__)
    print(f"Shoulder, upper and elbow from your {len(points)} points: they agree to within {err:.1f} mm.")
    print(f"The board lies {further:+.0f} mm further from the arm than the simulator assumed.\n")
    # a first idea of the base from the same points (good to a few units), to send the arm near each square
    rough = [{"x": p["xyz"][0] + further, "y": p["xyz"][1], "base": p["pos"]["base"]} for p in points]
    bz, bk, _, _ = A.fit_base(rough)
    calib = A.Calib(dict(zero, base=bz, wrist=95.0), dict(scale, base=bk, wrist=1.0))
    link = A.connect(url)
    try:
        link.pos()
    except A.ArmError as e:
        raise SystemExit(f"{e}\nStart the arm's program on the Pi first, and check that its page opens in the browser.")
    arm = A.RealArm(link, calib, log=lambda t: print("  " + t))
    arm.sync()
    if abs(arm.now.get("wrist", 95) - 95) > 1 or arm.now.get("grip", 70) < 65:
        raise SystemExit("Put wrist at 95 and grip at 70 on the arm's page, then run this again.")
    board = R.Board(near_edge_x=BOARD_NEAR_EDGE + further)
    input("Rook off the board? Press Enter and the arm will start moving. ")
    readings = []
    for k, sq in enumerate(SQUARES):
        x, y = board.square_xy(sq)
        up, down = arm.reach(x, y, board.top_z + HIGH), arm.reach(x, y, board.top_z + HOVER)
        if up is None or down is None:
            print(f"\nSquare {k + 1} of {len(SQUARES)}: {sq} - out of reach for the joints, skipped")
            continue
        print(f"\nSquare {k + 1} of {len(SQUARES)}: {sq} - the arm is going there...")
        try:
            # up where it is, across high, turn the base, then straight down
            here = dict(arm.now)
            lift = arm.reach(*A.jaw_point(calib.angles(here), 0.0, back=0.0)[:2], board.top_z + HIGH) if k else None
            if lift:
                arm.go_safely(dict(lift, base=here["base"]))
            arm.go_safely(dict(up, base=arm.now["base"]))
            arm.seat_base(up["base"], force=True)
            for h in (50.0, 30.0, HOVER):
                step = arm.reach(x, y, board.top_z + h)
                if step:
                    arm._send(dict(step, base=arm.now["base"]))
        except A.ArmError as e:
            print(f"  could not go there ({e}), skipped")
            continue
        while True:
            ans = input("  Enter = centred | l / r = one step left / right | s = skip : ").strip().lower()
            if ans == "" or ans == "s":
                break
            if ans[0] in "lr":
                n = int(ans[1:]) if ans[1:].isdigit() else 1
                # as seen from behind the arm, a higher base number turns the arm to the right
                target = arm.now["base"] + (n if ans[0] == "r" else -n) * (1 if bk < 0 else -1)
                try:
                    arm.seat_base(target)
                except A.ArmError as e:
                    print(f"  cannot ({e})")
            else:
                print("  type l, r, s or just press Enter")
        if ans == "s":
            continue
        readings.append({"sq": sq, "x": x, "y": y, "base": arm.now["base"]})
        with open(BASE_FILE, "w") as f:
            json.dump(readings, f, indent=1)
        print(f"  saved: base {arm.now['base']}")
    # lift clear of the board
    try:
        here = arm.reach(*A.jaw_point(calib.angles(arm.now), 0.0, back=0.0)[:2], board.top_z + HIGH)
        if here:
            arm.go_safely(dict(here, base=arm.now["base"]))
    except A.ArmError:
        pass
    if len(readings) < 4:
        raise SystemExit("Not enough squares (at least 4). Run it again.")
    bz, bk, side, mm = A.fit_base(readings)
    print("\nResult")
    for r, e in zip(readings, mm):
        print(f"   {r['sq']}   base {r['base']:3d}   {abs(e):4.1f} mm off the line")
    worst = max(abs(e) for e in mm)
    final = A.Calib(dict(zero, base=bz, wrist=95.0), dict(scale, base=bk, wrist=1.0))
    final.info = {"points": len(points), "error_mm": round(err, 2), "base_squares": len(readings), "base_error_mm": round(worst, 1),
                  "board_shift": [round(further, 1), round(side, 1)]}
    final.save()
    print("   joint      zero   scale")
    for j in A.FITTED:
        print(f"   {j:9s} {final.zero[j]:6.1f}  {final.scale[j]:+.3f}")
    print(f"   the board lies {further:+.0f} mm further from the arm and {side:+.0f} mm to the side than the simulator assumed")
    verdict = "good" if worst < 5 and err < 5 else "usable, with a few mm to spare" if worst < 9 else "rough: run it again and look closely from behind the arm"
    print(f"\nSaved to arm_calib.json. Arm joints {err:.1f} mm, base within {worst:.1f} mm: {verdict}.")


if __name__ == "__main__":
    main()
