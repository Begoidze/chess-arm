"""
calibrate_board.py - tell the arm where the board lies: 4 touches, one on each corner square.

Use it whenever the board is new or has been moved. The joint calibration (arm_calib.json) stays as it is.

Before you start: board in place (centred in front of the arm, square to it) and EMPTY.
Keep a hand near STOP on the arm's page: the arm moves by itself here.

Run:   python calibrate_board.py              (uses http://localhost:8000)
       python calibrate_board.py new          forget the corners saved before (after the board was MOVED)

Every corner you save is remembered. The next time, the arm goes straight to a little above where each
corner was saved, so you only correct what was wrong.

The arm goes to each corner square by itself and stops a little above it with the jaws closed.
Look from behind the arm and steer the jaw ends onto the MIDDLE of that corner square:
   l  or  r   one step to the left / right
   lh or  rh  the middle is HALF a step to the left / right of the jaws (the arm cannot turn half a step,
              so it stays where it is and the half step is counted in)
   f  or  b   one step further away from the arm / back toward the arm
   d  or  u   one step down / up
   a number after the letter = that many steps:  d5   f3   l2
   Enter      the closed jaw ends TOUCH the middle of the corner square: save it
   p3         from now on the base goes 3 numbers past its target and back (any number 0-30; it is remembered)
   q          stop (the corners saved so far are remembered)
Centre it first, then go down until the jaws just touch the board.
"""
import json
import math
import os
import sys

import robot as R
import real_arm as A

HIGH = 85.0                 # mm above the table: how high the hand travels between the corners
START = 38.0                # mm above the table: where it stops over the first corner
STEP, STEP_Z = 3.0, 3.0     # mm per step
CORNERS = [("h8", "NEAR LEFT"), ("a8", "NEAR RIGHT"), ("a1", "FAR RIGHT"), ("h1", "FAR LEFT")]
TOUCH_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "board_touches.json")


def saved_touches():
    """The corners saved before: {"h8": [x, y, z], ...} (from the last runs, or else from board.json)."""
    if os.path.exists(TOUCH_FILE):
        with open(TOUCH_FILE) as f:
            return {k: tuple(v) for k, v in json.load(f).items()}
    if os.path.exists(R.BOARD_FILE):
        with open(R.BOARD_FILE) as f:
            d = json.load(f)
        if d.get("corners") and d.get("heights"):
            return {k: (*d["corners"][k], d["heights"][k]) for k in d["corners"] if k in d["heights"]}
    return {}


def tip(calib, pos):
    """Where the closed jaw ends are for these numbers: x, y, z above the table (mm)."""
    return A.jaw_point(calib.angles(pos), 0.0, back=0.0)[:3]


def measure(arm, calib, square, gap, ask=input, say=print, known=None, keep=None):
    """
    Drive to the four corner squares, let the user steer onto each. Returns {"h8": (x, y, z), ...} or None.
    known = corners saved before (the arm starts just above those); keep(found) is called after every save.
    """
    board = R.Board(near_edge_x=R.CASE_FRONT + gap, square=square)
    known = dict(known or {})
    per_unit = math.radians(1.0 / calib.scale["base"])
    right = 1 if calib.scale["base"] < 0 else -1          # seen from behind the arm, this many base numbers turn it right
    shift, hover, found = [0.0, 0.0], START, {}
    if known:                                             # corners not saved yet: placed from the saved ones
        off = [[p[i] - board.square_xy(sq)[i] for sq, p in known.items()] for i in (0, 1)]
        shift = [sum(o) / len(o) for o in off]
    for k, (sq, where) in enumerate(CORNERS):
        x, y = (a + b for a, b in zip(board.square_xy(sq), shift))
        if sq in known:
            x, y = known[sq][:2]
            hover = max(known[sq][2] + 12.0, 12.0)
        say(f"\nCorner {k + 1} of 4: the {where} corner square - the arm is going "
            f"{'to just above where it was saved last time' if sq in known else 'there'}...")
        start = arm.reach(x, y, hover)
        if arm.reach(x, y, HIGH) is None or start is None:
            say("  The arm cannot reach that corner. Is the board too far away, or the distance you typed wrong?")
            return None
        # straight up where it is, across high, turn the base (past and back), then down
        here = tip(calib, arm.now)
        lift = arm.reach(here[0], here[1], HIGH)
        if lift:
            arm.go_safely(dict(lift, base=arm.now["base"]))
        arm.go_safely(dict(arm.reach(x, y, HIGH), base=arm.now["base"]))
        arm.seat_base(start["base"], force=True)
        for h in (65.0, 50.0, hover):
            step = arm.reach(x, y, max(h, hover))
            if step:
                arm._send(dict(step, base=arm.now["base"]))
        r, z, half = math.hypot(x, y), hover, 0.0

        def go(r, z):
            yaw = (arm.now["base"] - calib.zero["base"]) * per_unit
            n = arm.reach(r * math.cos(yaw), r * math.sin(yaw), z)
            return dict(n, base=arm.now["base"]) if n else None

        while True:
            ans = ask("  l r = left right (lh rh = half a step) | f b = further, back | d u = down up | Enter = it touches the middle : ").strip().lower()
            if ans == "":
                break
            if ans == "q":
                return None
            if ans[0] == "p" and ans[1:].strip().isdigit():
                say(f"  the base now goes {A.set_base_past(ans[1:])} past its target and back (the Arduino adds 5 of its own)")
                continue
            if ans in ("lh", "rh", "l.5", "r.5", "l0.5", "r0.5"):
                half = (0.5 if ans[0] == "r" else -0.5) * right
                say(f"  noted: the middle is half a step to the {'right' if ans[0] == 'r' else 'left'} of the jaws. "
                    "Now go down (d) until the jaws touch, then press Enter.")
                continue
            n = int(ans[1:]) if ans[1:].strip().isdigit() else 1
            if ans[0] not in "lrfbud" or (ans[1:].strip() and not ans[1:].strip().isdigit()):
                say("  type l, r, f, b, d or u (with a number if you want: d5), or just press Enter")
                continue
            try:
                if ans[0] in "lr":
                    # clear of the board for the turn: the base swings past its target and back
                    up = go(r, z + 12.0)
                    if up:
                        arm._send(up)
                    arm.seat_base(arm.now["base"] + (n if ans[0] == "r" else -n) * right)
                    half = 0.0
                    down = go(r, z)
                    if down:
                        arm._send(down)
                    continue
                for _ in range(n):
                    was = dict(arm.now)
                    for _ in range(4):                    # the joints move in whole numbers: step until something moves
                        r2 = r + (STEP if ans[0] == "f" else -STEP if ans[0] == "b" else 0.0)
                        z2 = z + (STEP_Z if ans[0] == "u" else -STEP_Z if ans[0] == "d" else 0.0)
                        target = go(r2, z2)
                        if target is None:
                            raise A.ArmError("it cannot go further that way")
                        r, z = r2, z2
                        if target != was:
                            arm._send(target)
                            break
            except A.ArmError as e:
                say(f"  cannot ({e})")
        pos = arm.link.pos()
        arm.now = dict(pos)
        p = tip(calib, dict(pos, base=pos["base"] + half))
        found[sq] = p
        say(f"  saved: {p[0]:.0f} mm in front of the arm, {abs(p[1]):.0f} mm to the {'left' if p[1] > 0 else 'right'}, {p[2]:.0f} mm above the table")
        if keep:
            keep(dict(known, **found))
        if k == 0 and not known:                          # the first corner shows where the board really is
            shift = [p[0] - x, p[1] - y]
        hover = max(p[2] + 10.0, 12.0)
    here = tip(calib, arm.now)
    lift = arm.reach(here[0], here[1], HIGH)
    if lift:
        arm.go_safely(dict(lift, base=arm.now["base"]))
    return found


def board_from(found, square):
    """board.json contents from the four touched corners, and how well they fit a real board."""
    cx = sum(p[0] for p in found.values()) / 4
    cy = sum(p[1] for p in found.values()) / 4
    top = sum(p[2] for p in found.values()) / 4
    edges = {"near edge": ("h8", "a8"), "far edge": ("h1", "a1"), "left edge": ("h8", "h1"), "right edge": ("a8", "a1")}
    lengths = {n: math.dist(found[a][:2], found[b][:2]) for n, (a, b) in edges.items()}
    turn = math.degrees(math.atan2((found["h1"][0] + found["h8"][0]) - (found["a1"][0] + found["a8"][0]),
                                   (found["h1"][1] + found["h8"][1]) - (found["a1"][1] + found["a8"][1])))
    data = {"square": square, "gap": round(cx - 4 * square - R.CASE_FRONT, 1), "side": round(cy, 1), "top": round(max(top, 0.5), 1),
            "corners": {sq: [round(p[0], 1), round(p[1], 1)] for sq, p in found.items()},
            "heights": {sq: round(p[2], 1) for sq, p in found.items()}}
    return data, lengths, turn


def main(ask=input, say=print):
    args = sys.argv[1:]
    url = next((a for a in args if a.startswith("http") or a == "fake"), A.DEFAULT_URL)
    square, usual = 30.0, None
    if os.path.exists(R.BOARD_FILE):
        with open(R.BOARD_FILE) as f:
            d = json.load(f)
        square, usual = float(d.get("square", square)), d.get("gap")
    for a in args:
        if a.startswith("square="):
            square = float(a[7:])
        if a.startswith("past=") and a[5:].isdigit():
            A.set_base_past(a[5:])
    calib = A.Calib.load()
    if calib is None:
        raise SystemExit("No arm_calib.json yet: run calibrate.py and then calibrate_base.py first.")
    say(__doc__)
    say(f"Squares: {square:.0f} mm. The base goes {A.BASE_PAST} past its target and back (change it with p and a number).")
    known = {} if "new" in args else saved_touches()
    if known:
        say(f"Using the {len(known)} corner(s) saved before as the starting points  (run it with the word new to forget them).")
    while True:
        if known:
            gap = 0.0
            break
        ans = ask("About how many mm is it from the front of the green base to the first row of squares? Type it and press Enter"
                  + (f" (just Enter = {usual:.0f}): " if usual is not None else ": ")).strip()
        if ans == "" and usual is not None:
            ans = str(usual)
        try:
            gap = float(ans.replace(",", ".").replace("mm", ""))
            break
        except ValueError:
            say("  just the number, for example 25")
    link = A.connect(url)
    try:
        link.pos()
    except A.ArmError as e:
        raise SystemExit(f"{e}\nStart the arm's program on the Pi first, and check that its page opens in the browser.")
    arm = A.RealArm(link, calib, log=lambda t: say("  " + t))
    arm.sync()
    ask("Board empty? Press Enter and the arm will start moving. ")
    try:
        arm._send({"wrist": int(round(calib.zero["wrist"])), "grip": A.GRIP_CLOSED})      # hand straight, jaws closed
        def keep(touches):
            with open(TOUCH_FILE, "w") as f:
                json.dump({k: [round(v, 2) for v in p] for k, p in touches.items()}, f)

        found = measure(arm, calib, square, gap, ask, say, known, keep)
    except A.ArmError as e:
        raise SystemExit(f"Stopped: {e}\nThe corners you saved are remembered; board.json was not changed. Run it again.")
    if found is None:
        raise SystemExit("Stopped. The corners you saved are remembered; board.json was not changed.")
    data, lengths, turn = board_from(found, square)
    want = 7 * square
    say("\nResult")
    say(f"   first row of squares is {data['gap']:.0f} mm from the front of the green base")
    say(f"   the board's middle is {abs(data['side']):.0f} mm to the {'left' if data['side'] > 0 else 'right'} of straight ahead, "
        f"turned {abs(turn):.1f} degrees")
    say(f"   playing surface {data['top']:.0f} mm above the table "
        f"(corners: {', '.join(f'{h:.0f}' for h in data['heights'].values())})")
    worst = 0.0
    for n, v in lengths.items():
        worst = max(worst, abs(v - want))
        say(f"   {n:10s} {v:5.0f} mm between corner squares (a real board: {want:.0f})")
    spread = max(data["heights"].values()) - min(data["heights"].values())
    with open(R.BOARD_FILE, "w") as f:
        json.dump(data, f, indent=1)
    if worst > 12 or spread > 10:
        say("\nSaved to board.json, but the corners do not fit together well. One of them was probably not on the middle "
            "of its square, or not touching. Best run this again.")
    else:
        say(f"\nSaved to board.json. The corners fit together within {worst:.0f} mm: {'good' if worst < 6 else 'usable'}.")
    say("Now start the simulator again:   py -3.14-64 control.py real empty")


if __name__ == "__main__":
    main()
