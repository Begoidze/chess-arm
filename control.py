"""
control.py - drive the simulated arm yourself.

Run:   python control.py
Two windows open: the 3D simulation and a small control panel.

Control panel
  - click a piece, then click the square it should go to  -> the arm moves it
    (if a piece is already there, the arm first carries that one off the board)
  - Rest / Open / Close / Reset buttons
  - or type a command in the box and press Enter

Commands (panel box, or the terminal if the panel cannot open)
  e2 e4        move the piece on e2 to e4; afterwards the arm rises straight up and goes back to rest
  take e2      carry the piece on e2 off the board, to a free spot beside it
  pick e2      grip the piece on e2 and lift it
  place e4     put the held piece down on e4
  go e4        hold the open hand above e4
  open / close open or close the gripper
  rest         fold the arm back to its rest pose
  side white   which colour the arm plays, white or black: that colour's pieces stand on its side of the board (saved)
  cal point e4 | cal pick e4 pawn | cal save | cal try | cal end | cal clear e4 | cal     calibrate single squares (see the page)
  cal save height   the same, and the height too: first lower the closed jaws until they just touch the board
  jaws front   which way the yellow jaws are mounted: long part to the front (away from the base) or back (saved; restart)
  grip 45 100       the grip numbers: open, closed. "grip rook 85" = a closed number of its own for one kind of piece (saved)
  topple e1    push the piece on e1 over with the closed jaws, there where it stands (the loser's king at the end of a game)
  holder right which holder the arm puts captured pieces into: right or left, seen from behind the arm (saved)
  fold 50      how far back the arm folds at rest, in percent (100 = all the way back, 0 = stays in front); saved
  reset        put every piece back, arm at rest
  speed 120    hand speed in mm/s (default 180)

  point e4     closed jaws 10 mm above the centre of e4 (to check the aim; the square must be empty).
               It goes back to rest first every time, so it always arrives the same way.
  lower pawn 4        grip the pawns 4 mm lower from now on (saved in grips.json).  raise pawn 4 = higher again.
                      Kinds: pawn rook knight bishop queen king, or all.
  shift h8 back 3     the arm's idea of where corner square h8 is moves 3 mm back (towards the arm), is saved in
                      board.json, and the arm points at it again. Directions: back, further, left, right (seen from
                      behind the arm). Only the corner squares a1 h1 a8 h8, or "shift all back 3" for the whole board.
  shift holder left 3 the pockets of the captured-piece holder: where the arm drops a piece moves 3 mm (saved).
                      The squares in between follow the corners.

Keyboard: tick "Keyboard control" on the panel, then (with the panel window active)
  arrow up / down       hand away from the arm / back towards it
  arrow left / right    hand to the left / right, as seen standing behind the arm
  U / D                 hand up / down
  O / C                 open / close the grip
  hold a key down and the hand keeps moving until you let go; Shift + key = one 2 mm step
  the hand points straight down all the time, and stops where it could not any more

With the real arm
  python control.py real            the real arm repeats every move after the simulator has done it
  python control.py real empty      same, starting with an empty board (for trying "go" and "point" first)
  python control.py real web        everything on a page in the browser instead of the two windows: the board,
                                    the command box, arrow keys, STOP and the camera picture (http://localhost:8001)
The simulator always goes first. If a move fails or disturbs another piece there, the real arm is
not moved. Needs arm_calib.json (made by calibrate.py and calibrate_base.py) and the arm's program
running on the Pi. STOP on the panel, or on the arm's own page, halts the real arm at once.

Needs: pip install mujoco numpy
"""
import json
import math
import os
import queue
import sys
import threading
import time

import mujoco

import robot as R
import sim as S

BOARD_NEAR_EDGE = 70.0     # board edge 70 mm from the base rotation axis = 10 mm in front of the green case
SYMBOL = {"king": "K", "queen": "Q", "rook": "R", "bishop": "B", "knight": "N", "pawn": "P"}


class Controller:
    """Turns commands into arm actions. Runs in its own thread so the windows stay responsive."""

    def __init__(self, sim, real=None):
        self.hold_dir = None             # direction of the key being held (keyboard control), or None
        self.cal = None                  # the square being calibrated: {"mode", "sq", "kind"}
        self.cal_parked = {}             # the simulator's pieces that stand aside during a calibration: name -> square
        self.s = sim
        self.real = real                 # the real arm (real_arm.RealArm), or None for simulation only
        self.q = queue.Queue()
        self.status = "ready"
        self.busy = False
        self.running = True
        self.sim_thread = None           # the thread that runs loop(), once it runs
        self.held = None                 # (piece name, kind, tilt it was gripped with)
        self.occupancy = {}              # square -> (kind, is_white), refreshed after every action
        self.white = {p["name"]: p["white"] for p in sim.pieces}
        self.captured = 0
        self.refresh()

    # ---------------------------------------------------------- state
    def refresh(self):
        occ = {}
        for f in "abcdefgh":
            for r in "12345678":
                name = self.s.piece_at(f + r)
                if name:
                    occ[f + r] = (self.s.kind[name], self.white[name])
        self.occupancy = occ

    def obstacles(self, skip=None):
        out = []
        for name in self.s.body:
            if name == skip:
                continue
            pos, lean = self.s.piece_pose(name)
            out.append((pos[0], pos[1], self.s.info[self.s.kind[name]]["height"]))
        return out

    def free_squares(self):
        return [f + r for r in "4536" for f in "abcdefgh" if f + r not in self.occupancy]

    # the holders for captured pieces beside the board (piece_holder_left / _right.stl): 4 x 4 pockets, 42 mm apart.
    # The first pocket's middle is 21 mm along the board from its near edge and 42.7 mm out from its side edge.
    HOLDER = dict(along=21.0, out=42.7, pitch=42.0, cols=4, rows=4)
    # which holder the arm uses, seen from behind the arm. The camera's mast stands on the left, so: the right one.
    # ("holder left" / "holder right" changes it and remembers it)
    HOLDER_SIDE = "left" if str(S.settings().get("holder", "right")).lower() == "left" else "right"

    def pocket(self, k):
        """Where pocket number k of the holder is (x, y), worked out from where the board lies. 0 = nearest the arm and the board."""
        h, b = self.HOLDER, self.s.board
        row, col = divmod(k, h["cols"])
        along = (h["along"] + h["pitch"] * col) / b.square - 0.5          # in squares, like a row of the board
        out = (h["out"] + h["pitch"] * row) / b.square                    # in squares, beyond the board's side edge
        out = -0.5 - out if self.HOLDER_SIDE == "left" else 7.5 + out
        x, y = b.cell_xy(along, out)
        return x + b.holder[0], y + b.holder[1]

    PUSH_ON = (75.0, 60.0, 45.0)      # mm past the piece's square the jaws go on when it has no room to fall

    def push_way(self, a, name):
        """
        How the closed jaws can push the piece on `a` over, there where it stands: (start, end, height), or None if the arm
        cannot reach. Nothing is carried away first - the pieces next to it may fall too. Tried in this order:
          1. a clean way: room to come down beside it, and room for it to fall;
          2. no room to fall: it is pushed at the very top of its head, and the push goes on through the neighbour (pushed
             lower it only leans on the neighbour, slides along with it and stands up again). That high the jaws can also
             come down above a short neighbour (a pawn, a rook);
          3. the same, starting one or two squares further back.
        """
        s = self.s
        kx, ky = s.xy(a)
        height = s.info[s.kind[name]]["height"]
        low, high = s.surface(a) + 0.72 * height, s.surface(a) + 0.90 * height
        r = math.hypot(kx, ky)
        rad, tan = (kx / r, ky / r), (-ky / r, kx / r)
        k = 1.0 if (s.board.center_y - ky) * tan[1] >= 0 else -1.0          # sideways, towards the middle of the board first
        ways = [(tan[0] * k, tan[1] * k), (-tan[0] * k, -tan[1] * k), rad, (-rad[0], -rad[1])]
        ways += [((u[0] + v[0]) * 0.7071, (u[1] + v[1]) * 0.7071) for u in ways[:2] for v in ways[2:]]
        others = [(s.piece_pose(n)[0], s.info[s.kind[n]]["height"]) for n in s.body if n != name]

        def room(spot, z):
            """Can the closed jaws come down here to this height? (Not onto a piece - above a short one is fine.)"""
            return all(math.dist(spot, p[:2]) >= 25.0 or p[2] + h <= z - S.GRIP_BACK - 3.0 for p, h in others)

        def reach(start, end, z):
            return S.tilt_range(*start, z) is not None and S.tilt_range(*end, z) is not None

        for back, z, clean in ((30.0, low, True), (30.0, high, False), (60.0, high, False), (90.0, high, False)):
            for d in ways:
                start = (kx - d[0] * back, ky - d[1] * back)
                if not room(start, z):
                    continue
                if clean:
                    lands = [(kx + d[0] * m, ky + d[1] * m) for m in (26.0, 40.0, 55.0, 70.0)]   # where the piece will lie
                    if any(math.dist(q, p[:2]) < 21.0 for q in lands for p, _ in others):    # it would only lean on a neighbour
                        continue
                # With a neighbour in the way the push goes on, through it: a piece that only leans stands up again.
                for far in ((32.0,) if clean else self.PUSH_ON):
                    end = (kx + d[0] * far, ky + d[1] * far)
                    if reach(start, end, z):
                        return start, end, z
        return None

    def reset_board(self):
        """The simulator's pieces back on their start squares - where those squares are now, for the side the arm plays now."""
        s = self.s
        s.reset()
        self.held, self.captured, self.cal, self.cal_parked = None, 0, None, {}
        for piece in s.pieces:
            s.teleport(piece["name"], *s.board.square_xy(piece["square"]), yaw=piece.get("yaw", 0.0))
        if s.pieces:
            s.run(0.3)
        self.refresh()

    def topple(self, a):
        """
        Lay the piece on this square down (the loser's king at the end of a game): the closed jaws push it over at its head,
        there where it stands. Nothing is taken away first: the pieces next to it may be knocked over too.
        """
        s = self.s
        name = s.piece_at(a)
        if name is None:
            return f"no piece on {a}"
        way = self.push_way(a, name)
        if way is None:
            raise S.Unreachable(f"no reach to push the piece on {a} over")
        start, end, z = way
        s.fingers(0.0)
        s.travel(start, s.tallest + S.GRIP_BACK + 8.0)
        s.move_to(*start, z, gap=0.0, speed=s.speed * 0.5)
        s.move_to(*end, z, gap=0.0, speed=s.speed * 0.4)
        s.run(0.6)
        s.park()
        if s.piece_pose(name)[1] > 45.0:
            return f"laid the {s.kind[name]} down on {a}, back at rest"
        return f"pushed the {s.kind[name]} on {a}, but in the simulator it did not fall; back at rest"

    def side_slot(self):
        """The next free pocket of the holder beside the board, for a captured piece."""
        h = self.HOLDER
        for k in range(self.captured, h["cols"] * h["rows"]):
            x, y = self.pocket(k)
            if S.tilt_range(x, y, self.s.top + 45.0) is not None and self.s.piece_at((x, y)) is None:
                self.captured = k + 1
                self.last_slot = (x, y)
                return (x, y)
        raise S.Unreachable("no free pocket left in the holder")

    # ---------------------------------------------------------- actions
    film = None                # the page's picture of the simulator: told when a command begins, ends, or is undone
    last_slot = None           # the pocket beside the board that the last captured piece went to
    VIA_REST = True            # a move: pick the piece up, go back to rest with it, and only then go and put it down

    def move(self, a, b):
        s = self.s
        name = s.piece_at(a)
        if name is None:
            return f"no piece on {a}"
        if a == b:
            return "same square"
        target = s.piece_at(b)
        if target is not None:                       # capture: clear the square first
            slot = self.side_slot()
            s.transfer(b, slot, s.kind[target], self.obstacles(target), self.free_squares())
            self.refresh()
            s.park()                                 # back to rest before the move itself: every move starts from rest
        # with the piece picked up the arm goes back to rest first, and comes to the square from there (VIA_REST)
        s.transfer(a, b, s.kind[name], self.obstacles(name), self.free_squares(), via_rest=self.VIA_REST)
        s.park()                                     # the turn is over: straight up, then back to rest
        return f"{s.kind[name]} {a} -> {b}" + (f" (took the {s.kind[target]})" if target else "") + ", back at rest"

    def take(self, a):
        """Carry the piece on this square off the board (to the next free spot beside it), then back to rest."""
        s = self.s
        name = s.piece_at(a)
        if name is None:
            return f"no piece on {a}"
        if self.held:
            return "holding a piece: place it first"
        slot = self.side_slot()
        s.transfer(a, slot, s.kind[name], self.obstacles(name), self.free_squares())
        s.park()
        return f"took the {s.kind[name]} off {a}, back at rest"

    def pick(self, a):
        s = self.s
        if self.held:
            return "already holding a piece: place it first"
        name = s.piece_at(a)
        if name is None:
            return f"no piece on {a}"
        kind = s.kind[name]
        rng = s.grip_tilts(a, kind)
        if rng is None:
            return f"{a} is out of reach"
        tilt = S.clamp(0.0, rng[0], rng[1])
        g = s.grips[kind]
        carry = s.tallest + g["z"] + 12.0
        while carry > g["z"] + 15.0 and S.tilt_range(*s.xy(a), s.top + carry) is None:
            carry -= 5.0
        s.pick(a, kind, tilt, s.tallest + S.GRIP_BACK + 8.0, carry)
        self.held = (name, kind, tilt)
        return f"holding the {kind} from {a}"

    def place(self, b):
        s = self.s
        if not self.held:
            return "not holding anything"
        if s.piece_at(b) is not None:
            return f"{b} is occupied"
        name, kind, tilt_pick = self.held
        rng = s.grip_tilts(b, kind)
        if rng is None:
            return f"{b} is out of reach"
        tilt = S.clamp(tilt_pick, rng[0], rng[1])
        g = s.grips[kind]
        carry = s.cmd[2] - s.top
        s.place(b, kind, tilt_pick, tilt, carry, s.info[kind]["height"] + S.GRIP_BACK + 8.0)
        self.held = None
        return f"{kind} placed on {b}"

    def go(self, a):
        self.s.travel(a, self.s.tallest + S.GRIP_BACK + 8.0)
        return f"above {a}"

    def point(self, a):
        """Closed jaws 10 mm above the centre of a square: shows how well the arm is aimed."""
        s = self.s
        if self.held:
            return "holding a piece: place it first"
        if s.piece_at(a) is not None:
            return f"{a} is occupied"
        if not s.folded:
            s.park()                                  # every pointing starts from rest, so the arm always arrives the same way
        x, y = s.xy(a)
        s.fingers(0.0)
        s.travel(a, s.tallest + S.GRIP_BACK + 8.0)
        z = s.surface(a) + S.GRIP_BACK + 10.0
        rng = S.tilt_range(x, y, z)
        down = S.clamp(0.0, *rng) if rng else None    # hand straight down (as far as the arm can there): then the jaw
        s.move_to(x, y, z, down, gap=0.0, speed=s.speed * 0.5)      # ends are exactly under the point the arm aims with
        lean = abs(math.degrees(s.cmd[3]))
        return f"pointing at {a}" + (f" (the hand leans {lean:.0f} degrees here, it cannot stand straight)" if lean > 2 else "")

    # ---------------------------------------------------------- calibrating single squares
    def cal_go(self, mode, a, kind=None):
        """
        Bring the hand to square a to calibrate it there:
          point - closed jaws 10 mm above the middle of the (empty) square
          pick  - open jaws around a piece that stands on the square, at the height that kind of piece is gripped at
        Then the keyboard moves the hand until it is exactly right, and cal_save() remembers the difference.
        The simulator's own pieces stand aside for as long as the calibration lasts (the hand is steered by hand, and
        the real board need not look like the simulator's): "cal end" puts them back.
        """
        s = self.s
        if self.held:
            return "holding a piece: place it first"
        name = s.piece_at(a) or next((n for n, sq in self.cal_parked.items() if sq == a), None)   # (it may stand aside already)
        kind = kind or (s.kind[name] if name else "pawn")
        if mode == "pick" and kind not in s.grips:
            return f"no such piece: {kind}"
        self.cal_park()
        self.cal = None
        if mode == "point":
            msg = self.point(a)
            self.cal = dict(mode="point", sq=a, kind=None)
            return msg
        g = s.grips[kind]
        if not s.folded:
            s.park()
        x, y = s.xy(a)
        z = s.surface(a) + g["z"]
        rng = S.tilt_range(x, y, z)
        if rng is None:
            raise S.Unreachable(f"cannot reach {a} at the height a {kind} is gripped at")
        tilt = S.clamp(0.0, *rng)
        s.unfold()
        s.fingers(g["open"], wait=0.1)
        s.travel((x, y), s.tallest + S.GRIP_BACK + 8.0, tilt)
        s.run(0.25)
        s.move_to(x, y, z, tilt, gap=g["close"], speed=s.speed * 0.5)
        self.cal = dict(mode="pick", sq=a, kind=kind)
        return f"open jaws around the {kind} on {a}"

    def cal_park(self):
        """The simulator's pieces that stand on the board go beside it, and it is remembered which square each belongs to."""
        s = self.s
        for sq in (f + r for f in "abcdefgh" for r in "12345678"):
            name = s.piece_at(sq)
            if name:
                self.cal_parked[name] = sq
        for name in self.cal_parked:
            k = list(s.body).index(name)
            s.teleport(name, 900.0 + 45.0 * (k // 8), 300.0 + 45.0 * (k % 8), z=0.3)
        if self.cal_parked:
            s.run(0.2)
            self.refresh()

    def cal_try(self):
        """Pick calibration: close on the piece, lift it 30 mm, set it down again and open - to see whether the grip holds."""
        s, c = self.s, self.cal
        if not c or c["mode"] != "pick":
            return "nothing to try: start a pick calibration first"
        g = s.grips[c["kind"]]
        x, y, z, tilt, _ = s.cmd
        s.fingers(g["close"], kind=c["kind"])
        s.move_to(x, y, z + 30.0, tilt, speed=s.speed * 0.6)
        s.run(0.4)
        s.move_to(x, y, z, tilt, speed=s.speed * 0.5)
        s.run(0.15)
        s.fingers(g["open"])
        return "closed, lifted, set down, opened"

    LIFT_MOST = 25.0           # mm: a height correction larger than this is not believed

    def cal_save(self, height=False):
        """
        Remember where the hand stands now as the right place for the square being calibrated.
        height=True (point calibration only): the jaws have been lowered until they just touch the board, and that
        is saved too - how much higher than asked the real hand must be sent here (far out the stretched arm sags).
        """
        s, b, c = self.s, self.s.board, self.cal
        if not c:
            return "nothing to save: start a calibration first"
        x, y, z, tilt = s.cmd[:4]
        cell = b._cell(c["sq"])
        px, py = b.plain_xy(*cell)
        fx, fy = b.fix_xy(x, y)                       # the real arm stands this far from where the simulator's hand is
        dx, dy = x + fx - px, y + fy - py             # ... so it had to be sent this far from the square to stand right
        if math.hypot(dx, dy) > 90.0:
            return f"not saved: the hand is {math.hypot(dx, dy):.0f} mm from where {c['sq']} should be - that cannot be right"
        said = ""
        if c["mode"] == "pick":
            g = s.grips[c["kind"]]
            lower = g["z"] - (z - s.surface(c["sq"]))
            if abs(lower) >= 0.5:
                said = " " + self.grip_height(c["kind"], lower)
        old = b.fix.get(cell, ())
        lift = tuple(old[2:3])                        # a height saved here before stays, unless it is saved again now
        if height and c["mode"] == "point":
            # the real jaws touch the board, while the simulator's stand this high above it - and the real hand was
            # already sent up by what is saved around here
            up = z - s.surface(c["sq"]) - S.GRIP_BACK * math.cos(tilt) + b.lift_xy(x, y)
            if abs(up) > self.LIFT_MOST:
                return (f"not saved: that would be {abs(up):.0f} mm {'higher' if up > 0 else 'lower'} than the board should be - "
                        "too much to be right. Lower the jaws until they just touch the board, then Save.")
            lift = (up,)
            said += f" Height: the hand is sent {abs(up):.0f} mm {'higher' if up >= 0 else 'lower'} here."
        standing = {n: sq for sq in (f + r for f in "abcdefgh" for r in "12345678") for n in [s.piece_at(sq)] if n}
        b.fix[cell] = (dx, dy) + lift
        self.save_fix()
        # In the simulator the hand now goes onto the square itself: that is where the real hand stands. Only the
        # simulator does this (nothing of it is recorded for the real arm): the real arm stays exactly where it is.
        rng = S.tilt_range(px, py, z)
        if rng is not None:
            tape, s.tape = s.tape, None
            try:
                s.move_to(px, py, z, S.clamp(tilt, *rng))
            finally:
                s.tape = tape
        for n, sq in standing.items():
            s.teleport(n, *s.board.square_xy(sq))
        s.run(0.2)
        self.refresh()
        ox, oy = b.fix_at(*cell)
        return (f"{c['sq']} saved: {abs(ox):.0f} mm {'further' if ox >= 0 else 'back'}, {abs(oy):.0f} mm {'left' if oy >= 0 else 'right'} "
                f"of where the corners put it.{said}")

    def cal_end(self):
        """The calibration is over: the simulator's pieces go back onto their squares (where those are now)."""
        s = self.s
        self.cal = None
        for name, sq in self.cal_parked.items():
            s.teleport(name, *s.board.square_xy(sq))
        if self.cal_parked:
            s.run(0.3)
            self.refresh()
        self.cal_parked = {}

    def save_fix(self):
        b = self.s.board
        data = {"square": b.square, "gap": round(b.near_edge_x - R.CASE_FRONT, 1), "side": b.center_y, "top": b.thickness}
        if os.path.exists(R.BOARD_FILE):
            with open(R.BOARD_FILE) as f:
                data = json.load(f)
        data["fix"] = {R.file_name(*cell): [round(v, 1) for v in p] for cell, p in sorted(b.fix.items())}
        with open(R.BOARD_FILE, "w") as f:
            json.dump(data, f, indent=1)

    def cal_clear(self, which):
        """Forget the correction of one square, or of all of them. The four corners stay."""
        s, b = self.s, self.s.board
        standing = {n: sq for sq in (f + r for f in "abcdefgh" for r in "12345678") for n in [s.piece_at(sq)] if n}
        if which == "all":
            n = len(b.fix)
            b.fix = {}
        else:
            n = 1 if b.fix.pop(b._cell(which), None) is not None else 0
        self.save_fix()
        for name, sq in standing.items():
            s.teleport(name, *s.board.square_xy(sq))
        s.run(0.2)
        self.refresh()
        return f"forgot the corrections of {n} square{'s' if n != 1 else ''}; the four corners stay as they are"

    def cal_list(self):
        b = self.s.board
        if not b.fix:
            return "no single squares are calibrated yet: only the four corners"
        return "calibrated squares: " + ", ".join(
            f"{b.name_of(*c)} ({p[0]:+.0f} out, {p[1]:+.0f} left)" for c, p in sorted(b.fix.items()))

    def grip_height(self, kind, mm):
        """Grip this kind of piece mm lower (minus = higher) from now on; kept in grips.json."""
        s = self.s
        kinds = list(s.grips) if kind == "all" else [kind]
        if any(k not in s.grips for k in kinds) or not 0 < abs(mm) <= 30:
            return "like this:  lower pawn 4   or   raise pawn 4   (pawn rook knight bishop queen king, or all; up to 30 mm)"
        path = os.path.join(S.HERE, "grips.json")
        saved = {}
        if os.path.exists(path):
            with open(path) as f:
                saved = json.load(f)
        said = []
        for k in kinds:
            lowest = S.GRIP_BACK + 3.0                    # the jaws' lower edge stays 3 mm above the board
            z = max(s.grips[k]["z"] - mm, lowest)
            s.grips[k]["z"] = round(z, 1)
            saved.setdefault(k, dict(s.grips[k]))["z"] = round(z, 1)
            saved[k]["success"] = "height set by hand"
            said.append(f"{k}: lower edge of the jaws {z - S.GRIP_BACK:.0f} mm above the board" + (" (as low as it goes)" if z == lowest else ""))
        with open(path, "w") as f:
            json.dump(saved, f, indent=1)
        return "saved. " + "; ".join(said)

    def shift(self, sq, way, mm):
        """Correct where the arm thinks a corner square is (or all four), save it in board.json, and point at it again."""
        s, b = self.s, self.s.board
        names = ("a1", "h1", "a8", "h8")
        which = names if sq == "all" else (sq,)
        step = {"b": (-1, 0, "back"), "f": (1, 0, "further"), "l": (0, 1, "left"), "r": (0, -1, "right")}.get(way[:1])
        if sq == "holder" and step is not None and 0 < mm <= 30:          # where the arm drops captured pieces
            b.holder = (b.holder[0] + step[0] * mm, b.holder[1] + step[1] * mm)
            data = {"square": b.square, "gap": round(b.near_edge_x - R.CASE_FRONT, 1), "side": b.center_y, "top": b.thickness}
            if os.path.exists(R.BOARD_FILE):
                with open(R.BOARD_FILE) as f:
                    data = json.load(f)
            data["holder"] = [round(v, 1) for v in b.holder]
            with open(R.BOARD_FILE, "w") as f:
                json.dump(data, f, indent=1)
            return f"holder pockets moved {mm:.0f} mm {step[2]} and saved (now {b.holder[0]:+.0f} forward, {b.holder[1]:+.0f} left in all)."
        if any(n not in names for n in which) or step is None or not 0 < mm <= 30:
            return "like this:  shift h8 back 3   (a corner square a1 h1 a8 h8, or all; back / further / left / right; up to 30 mm)"
        old = b.corners
        corners = {n: list(b.square_xy(n)) for n in names}
        for n in which:
            corners[n][0] += step[0] * mm
            corners[n][1] += step[1] * mm
        data = {"square": b.square, "gap": round(b.near_edge_x - R.CASE_FRONT, 1), "side": b.center_y, "top": b.thickness}
        before = None
        if os.path.exists(R.BOARD_FILE):
            with open(R.BOARD_FILE) as f:
                before = f.read()
            data = json.loads(before)
        data["corners"] = {R.file_name(*b._cell(n)): [round(v, 1) for v in p] for n, p in corners.items()}
        b.corners = {b._cell(n): tuple(p) for n, p in corners.items()}
        try:
            if sq != "all" and not self.held and s.piece_at(sq) is None:
                self.point(sq)
        except Exception:
            b.corners = old
            raise
        with open(R.BOARD_FILE, "w") as f:
            json.dump(data, f, indent=1)
        note = " Close and start the simulator again before playing with pieces." if s.body else ""
        return f"{sq} moved {mm:.0f} mm {step[2]} and saved.{note}"

    BASE_UNIT = math.radians(1.0)      # one base number as an angle (set for the real arm by make)

    def step(self, way, mm):
        """
        One step of the arrow buttons, the way an arm moves:
          out / in      - straight away from the arm's own middle, or towards it. The base does not turn at all.
          left / right  - the base turns (by whole numbers: at least one), the reach stays the same.
        So "out" never drifts sideways, and "left" never changes how far the hand reaches.
        """
        x, y = self.s.cmd[0], self.s.cmd[1]
        r, a = math.hypot(x, y), math.atan2(y, x)
        if way in ("out", "in"):
            r2 = r + (mm if way == "out" else -mm)
            self.hold_base = True
            return self.jog(r2 * math.cos(a) - x, r2 * math.sin(a) - y, 0.0)
        turn = max(1, int(round(mm / max(r * self.BASE_UNIT, 1e-6)))) * self.BASE_UNIT
        a2 = a + (turn if way == "left" else -turn)
        return self.jog(r * math.cos(a2) - x, r * math.sin(a2) - y, 0.0)

    def jog(self, dx, dy, dz):
        """Move the hand a little from where it is (keyboard control). mm: forward, to the arm's left, up."""
        s = self.s
        x, y, z, tilt, gap = s.cmd
        # The servos turn in whole numbers: a small step can fall between two of them, and then nothing would move.
        # So the step is made a little longer, until the real arm really gets another number - the base's for a step
        # to the side, an arm joint's for a step out or in.
        if self.real is not None and (dx or dy):
            def numbers(px, py):
                rng = S.tilt_range(px, py, z)
                q = S.grip_ik(px, py, z, S.clamp(0.0, *rng), gap, align=s.align) if rng is not None else None
                if q is None:
                    return None
                q = self.real.warp(q, (px, py, z, S.clamp(0.0, *rng), gap))[0] if self.real.warp else q
                return self.real.calib.whole(q, gap)
            r = max(math.hypot(x, y), 1.0)
            sideways = abs(-y * dx + x * dy) >= abs(x * dx + y * dy)
            here = numbers(x, y)
            for k in (1.0, 1.5, 2.0, 3.0):
                there = numbers(x + k * dx, y + k * dy)
                if here is None or there is None:
                    break
                if (there["base"] != here["base"]) if sideways else any(there[j] != here[j] for j in ("shoulder", "upper", "elbow")):
                    dx, dy = k * dx, k * dy
                    break
        x, y, z = x + dx, y + dy, z + dz
        if z < s.top + S.GRIP_BACK + 2.0:
            return "that is as low as the hand goes"
        if S.tilt_range(x, y, z) is None:
            return "cannot reach further that way"
        if math.hypot(x, y) < 90.0:
            return "no closer to the arm's own base than this"
        if abs(S.clamp(0.0, *S.tilt_range(x, y, z))) > self._lean_allowed() + math.radians(6.0):    # a step may lean the hand a little more
            return "cannot go further that way with the hand pointing straight down"
        if s.tape is not None:                       # one small move: sent to the real arm as a single line
            s.tape.append(("arc", True))
        for pose in self._upright():                 # the hand points straight down under keyboard control
            s.move_to(*pose)
        s.move_to(x, y, z, S.clamp(0.0, *S.tilt_range(x, y, z)))
        if s.tape is not None:
            s.tape.append(("arc", False))
        # A small step: the base goes straight to its new number, without running past it and back (that looks, and
        # feels, like going the wrong way). The turntable's play can then fall either way - so in a calibration a
        # square is only taken as right after the arm has come to it once more from rest, the way a game move does
        # (web_ui.WebCal: Save sends it to rest and back).
        self.plain_base = True
        return f"hand {x:.0f} mm out, {y:+.0f} mm to the left, jaws {z - s.top - S.GRIP_BACK:.0f} mm above the board"

    # ---------------------------------------------------------- hold a key to move
    HOLD_STEP = 5.0            # mm between the poses of a held move
    TILT_STEP = math.radians(4.0)   # the hand is turned straight down in steps of this size

    def _lean_allowed(self):
        """Keyboard moves keep the hand pointing straight down: they stop where it would have to lean more than it must here."""
        rng = S.tilt_range(*self.s.cmd[:3])
        return max(abs(S.clamp(0.0, *rng)) if rng else 0.0, math.radians(2.0)) + 1e-6

    def _upright(self):
        """Poses (x, y, z, tilt) that turn the hand to point straight down where it is (as far as the arm allows there)."""
        x, y, z, tilt, gap = self.s.cmd
        rng = S.tilt_range(x, y, z)
        if rng is None:
            return []
        goal = S.clamp(0.0, *rng)
        n = int(math.ceil(abs(goal - tilt) / self.TILT_STEP - 1e-6))
        return [(x, y, z, tilt + (goal - tilt) * k / n) for k in range(1, n + 1)]
    HOLD_BASE_SPEED = 12       # base numbers per second while a left/right key is held

    def _hold_steps(self, d):
        """
        Poses (x, y, z, tilt) the hand passes through while the key for direction d is held, until it can go no
        further. They start where the hand points straight down (see _upright) and keep it that way.
        """
        s = self.s
        x, y, z, tilt, gap = s.cmd
        rng = S.tilt_range(x, y, z)
        if rng is not None:
            tilt = S.clamp(0.0, *rng)
        lean = self._lean_allowed()
        out = []
        if d[1]:                                              # left / right: the base turns, the hand goes round on a circle
            r, a = math.hypot(x, y), math.atan2(y, x)
            for k in range(1, 400):
                b = a + d[1] * k * self.HOLD_STEP / max(r, 1.0)
                if abs(b) > math.radians(75):
                    break
                out.append((r * math.cos(b), r * math.sin(b), z, tilt))
            return out
        r = max(math.hypot(x, y), 1.0)
        for k in range(1, 120):
            px, py = x + d[0] * k * self.HOLD_STEP * x / r, y + d[0] * k * self.HOLD_STEP * y / r
            pz = z + d[2] * k * self.HOLD_STEP
            rng = S.tilt_range(px, py, pz)
            if rng is None or pz < s.top + S.GRIP_BACK + 2.0 or abs(S.clamp(0.0, *rng)) > lean:
                break
            out.append((px, py, pz, S.clamp(0.0, *rng)))
        return out

    def _mirror(self, pos):
        """Put the simulated arm where the real arm says it is."""
        import real_arm as A
        s = self.s
        x, y, z, t = A.jaw_point(self.real.calib.angles(pos), s.cmd[4])
        try:
            s.move_to(x, y, z, t, speed=800.0)
        except S.Unreachable:
            pass

    def hold(self, d):
        """Keep moving in direction d (forward, left, up: each -1, 0 or 1) for as long as the key is held."""
        s, real = self.s, self.real
        first = self._upright()                               # first the hand turns straight down, where it is
        steps = self._hold_steps(d)
        if not steps and not first:
            return "cannot go further that way"
        if real is None:                                      # simulator only
            for x, y, z, t in first:
                s.move_to(x, y, z, t)
            for k, (x, y, z, t) in enumerate(steps):
                if k and self.hold_dir != d:
                    break
                s.move_to(x, y, z, t)
            return "ready"
        import real_arm as A
        link, calib = real.link, real.calib
        try:
            real.sync()
            real.abort = False
            grip = real.now.get("grip", A.GRIP_CLOSED)

            def chunks(poses, now):
                """The firmware lines for each of these poses (base left alone); stops at the first the real arm cannot do."""
                out = []
                for x, y, z, t in poses:
                    q = S.grip_ik(x, y, z, t, s.cmd[4], align=s.align)
                    if q is None:
                        break
                    n = calib.whole(q, s.cmd[4], keep_base=now["base"])
                    if any(not A.FW_LIMITS[j][0] <= v <= A.FW_LIMITS[j][1] for j, v in n.items()):
                        break
                    out.append(real.commands(n, now, plain_base=True))
                return out

            now = dict(real.now)
            turn = [line for chunk in chunks(first, now) for line in chunk]
            tap = self.hold_dir != d                          # the key is already up again: a short tap
            if d[1] and not steps:
                return "cannot go further that way"
            if d[1] and turn:                                 # left / right: the hand turns down first, then the base goes
                turn[0] = f"load {A.SERVOS_AT_ONCE} speed 60 " + turn[0]
                link.run(turn)
                real.now = dict(now)
                for x, y, z, t in first:
                    s.move_to(x, y, z, t, speed=800.0)
            if d[1]:                                          # one long, slow turn of the base, stopped when the key is let go
                x, y, z, t = steps[-1]
                b0 = real.now["base"]
                target = int(round(calib.zero["base"] + calib.scale["base"] * math.degrees(math.atan2(y, x))))
                target = min(max(target, 2), 178)
                if target == b0:
                    return "cannot turn further that way"
                way = 1 if target > b0 else -1
                if self.hold_dir != d:                        # a short tap: one number
                    target = b0 + way
                before = link.log()
                link.send_now(f"speed {self.HOLD_BASE_SPEED} b {target}")
                r, t0 = math.hypot(x, y), time.time()
                while True:
                    st = link.state()
                    est = b0 + way * min(self.HOLD_BASE_SPEED * (time.time() - t0), abs(target - b0))
                    a = math.radians((est - calib.zero["base"]) / calib.scale["base"])
                    try:
                        s.move_to(r * math.cos(a), r * math.sin(a), z, speed=800.0)
                    except S.Unreachable:
                        pass
                    if link.finished(before, st) or (not st.get("busy") and time.time() - t0 > 2.5):
                        break
                    if self.hold_dir != d and abs(target - b0) > 1:
                        link.stop()
                        break
                    time.sleep(0.04)
            else:                                             # forward / back / up / down: many small lines, played back to back
                per_step = chunks(steps, now)
                if tap:                                       # a short tap: the first step that moves anything
                    per_step = [chunk for chunk in per_step if chunk][:1]
                lines = turn + [line for chunk in per_step for line in chunk]
                if not lines:
                    return "cannot go further that way"
                lines[0] = f"load {A.SERVOS_AT_ONCE} speed 60 " + lines[0]
                before = link.log()
                if link.start(lines):
                    t0 = time.time()
                    while True:
                        st = link.state()
                        self._mirror({j: int(v) for j, v in st["pos"].items() if j in A.FW_LIMITS})
                        if link.finished(before, st) or (not st.get("busy") and time.time() - t0 > 2.5):
                            break
                        if not tap and self.hold_dir != d and len(lines) > 2:
                            link.stop()
                            break
                        time.sleep(0.04)
                else:                                         # plain app.py on the Pi: one line at a time
                    for k, line in enumerate(lines):
                        if k and self.hold_dir != d:
                            break
                        link.send(line)
                        self._mirror(link.pos())
            t0 = time.time()                                  # let it come to rest, then ask where it really is
            while link.state().get("busy") and time.time() - t0 < 3.0:
                time.sleep(0.02)
            link.run([f"speed 60 g {grip}"])
            self._mirror(real.sync())
        except A.ArmError as e:
            return f"REAL ARM: {e}"
        x, y, z = s.cmd[:3]
        return f"hand {math.hypot(x, y):.0f} mm out, jaws {z - s.top - S.GRIP_BACK:.0f} mm above the board"

    # ---------------------------------------------------------- real arm
    def snapshot(self):
        s = self.s
        return dict(qpos=s.d.qpos.copy(), qvel=s.d.qvel.copy(), ctrl=s.d.ctrl.copy(), time=s.d.time, cmd=s.cmd, folded=s.folded,
                    gap=s.finger_gap, align=s.align, held=self.held, captured=self.captured,
                    poses={n: s.piece_pose(n) for n in s.body})

    def restore(self, snap):
        s = self.s
        s.d.qpos[:], s.d.qvel[:], s.d.ctrl[:], s.d.time = snap["qpos"], snap["qvel"], snap["ctrl"], snap["time"]
        s.cmd, s.finger_gap, s.align, self.held, self.captured = snap["cmd"], snap["gap"], snap["align"], snap["held"], snap["captured"]
        s.folded = snap["folded"]
        mujoco.mj_forward(s.m, s.d)

    def set_right(self, words, snap):
        """
        A piece fell over or was pushed in the simulator during this command. No piece stays like that: the pieces the
        command moves are stood where it meant them to end up (the moved piece on its new square, a captured one in its
        pocket beside the board), and every other piece goes back to where it stood before the command.
        """
        s = self.s
        is_sq = lambda t: len(t) == 2 and t[0] in "abcdefgh" and t[1] in "12345678"

        def stood_on(square):                           # the piece that stood on this square before the command
            x, y = s.board.square_xy(square)
            return next((n for n, (pos, lean) in snap["poses"].items() if lean <= 8.0 and math.dist(pos[:2], (x, y)) < 12.0), None)

        goes = {}                                       # name -> where it belongs now
        if len(words) == 2 and is_sq(words[0]) and is_sq(words[1]):             # a move, perhaps a capture
            mover, victim = stood_on(words[0]), stood_on(words[1])
            if mover:
                goes[mover] = s.board.square_xy(words[1])
            if victim and self.last_slot:
                goes[victim] = self.last_slot
        elif len(words) == 2 and words[0] == "take" and is_sq(words[1]) and self.last_slot and stood_on(words[1]):
            goes[stood_on(words[1])] = self.last_slot
        elif len(words) == 2 and words[0] == "place" and is_sq(words[1]) and snap["held"]:
            goes[snap["held"][0]] = s.board.square_xy(words[1])
        held = self.held[0] if self.held else None      # (a piece in the jaws is left there)
        for n, (pos0, lean0) in snap["poses"].items():
            if n == held:
                continue
            j = mujoco.mj_name2id(s.m, mujoco.mjtObj.mjOBJ_JOINT, n + "_free")
            a, v = s.m.jnt_qposadr[j], s.m.jnt_dofadr[j]
            pos, lean = s.piece_pose(n)
            if n in goes:
                x, y = goes[n]
                if lean > 8.0 or math.dist(pos[:2], (x, y)) > 6.0:
                    s.d.qpos[a:a + 3] = [x / 1000.0, y / 1000.0, (s.top + 0.3) / 1000.0]
                    s.d.qpos[a + 3:a + 7] = snap["qpos"][a + 3:a + 7] if lean0 <= 8.0 else [1, 0, 0, 0]     # upright, turned as before
                    s.d.qvel[v:v + 6] = 0
            elif math.dist(pos[:2], pos0[:2]) > 1.0 or abs(lean - lean0) > 2.0:
                s.d.qpos[a:a + 7] = snap["qpos"][a:a + 7]
                s.d.qvel[v:v + 6] = 0
        mujoco.mj_forward(s.m, s.d)
        s.run(0.3)
        self.refresh()

    def disturbed(self, snap, allowed):
        """Did the simulated move knock over or push a piece it was not meant to touch?"""
        s = self.s
        for n, (pos0, lean0) in snap["poses"].items():
            pos, lean = s.piece_pose(n)
            if lean > 8.0 and lean0 <= 8.0:
                return f"the {s.kind[n]} fell over in the simulator"
            if n not in allowed and math.dist(pos[:2], pos0[:2]) > 5.0:
                return f"a {s.kind[n]} standing nearby was pushed in the simulator"
        return None

    def stop(self):
        if self.real is not None:
            self.real.abort = True
            self.real.link.stop()
            self.status = "STOP sent to the real arm"

    def execute(self, text):
        s = self.s
        w = text.strip().lower().split()
        if not w:
            return ""
        is_sq = lambda t: len(t) == 2 and t[0] in "abcdefgh" and t[1] in "12345678"
        if len(w) == 1 and len(w[0]) == 4 and is_sq(w[0][:2]) and is_sq(w[0][2:]):
            w = [w[0][:2], w[0][2:]]
        if len(w) == 2 and is_sq(w[0]) and is_sq(w[1]):
            return self.move(w[0], w[1])
        if w[0] == "take" and len(w) == 2 and is_sq(w[1]):
            return self.take(w[1])
        if w[0] == "pick" and len(w) == 2 and is_sq(w[1]):
            return self.pick(w[1])
        if w[0] == "place" and len(w) == 2 and is_sq(w[1]):
            return self.place(w[1])
        if w[0] == "go" and len(w) == 2 and is_sq(w[1]):
            return self.go(w[1])
        if w[0] == "point" and len(w) == 2 and is_sq(w[1]):
            return self.point(w[1])
        if w[0] in ("lower", "raise") and len(w) in (2, 3):
            try:
                mm = float(w[2]) if len(w) == 3 else 3.0
            except ValueError:
                mm = 0.0
            return self.grip_height(w[1], mm if w[0] == "lower" else -mm)
        if w[0] == "shift" and len(w) in (3, 4):
            try:
                mm = float(w[3]) if len(w) == 4 else 3.0
            except ValueError:
                mm = -1.0
            return self.shift(w[1], w[2], mm)
        if w[0] == "jog" and len(w) == 4:
            return self.jog(float(w[1]), float(w[2]), float(w[3]))
        if w[0] == "step" and len(w) in (2, 3) and w[1] in ("out", "in", "left", "right"):
            try:
                return self.step(w[1], float(w[2]) if len(w) == 3 else 5.0)
            except ValueError:
                return "like this: step out 5"
        if w[0] == "open":
            s.fingers(R.GAP_MAX)
            self.held = None
            return "gripper open"
        if w[0] == "close":
            s.fingers(0.0, kind="full")                # asked for by hand: all the way to the closed number
            return "gripper closed"
        if w[0] == "unfold":
            s.unfold()
            return "ready, in front of the base"
        if w[0] == "cal":                                      # calibrating single squares (the page's "Calibrate again")
            sq_ok = lambda q: len(q) == 2 and q[0] in "abcdefgh" and q[1] in "12345678"
            if len(w) == 1:
                return self.cal_list()
            if w[1] in ("point", "pick") and len(w) >= 3 and sq_ok(w[2]):
                try:
                    return self.cal_go(w[1], w[2], w[3] if len(w) > 3 else None)
                except S.Unreachable as e:
                    return f"cannot reach ({e})"
            if w[1] == "save" and len(w) == 3 and w[2] == "height":
                return self.cal_save(height=True)
            if w[1] == "save":
                return self.cal_save()
            if w[1] == "try":
                return self.cal_try()
            if w[1] == "end":
                s.park()                                      # the hand goes away first: a piece put back under it would be knocked off
                self.cal_end()
                return "calibration ended, back at rest"
            if w[1] == "clear" and len(w) == 3 and (w[2] == "all" or sq_ok(w[2])):
                return self.cal_clear(w[2])
            return "like this:  cal point e4 | cal pick e4 pawn | cal save | cal try | cal end | cal clear e4 | cal clear all | cal"
        if w[0] == "jaws" and len(w) <= 2:                     # which way the yellow jaws are mounted
            if len(w) == 2 and w[1] in ("front", "back"):
                S.save_setting("jaws", w[1])
                return f"jaws: long part to the {w[1]} - saved. Stop the program (Ctrl+C) and start it again to use it."
            return f"the jaws' long part points to the {R.JAWS} ('jaws front' = away from the base, 'jaws back' = towards the base)"
        if w[0] == "grip" and len(w) in (1, 3, 4):             # the grip numbers: open, closed, and one per kind of piece
            import real_arm as A
            if len(w) > 1:
                try:
                    if len(w) == 3 and w[1] == "empty":                     # "grip empty 85": closed with nothing in the jaws
                        A.set_grip_empty(int(w[2]))
                    elif len(w) == 3 and not w[1].lstrip("-").isdigit():    # "grip rook 85"
                        A.set_grip_kind({"horse": "knight", "tower": "rook"}.get(w[1], w[1]), int(w[2]))
                    else:                                          # "grip 45 100"
                        A.set_grip(*[int(v) for v in w[1:]])
                except ValueError as e:
                    return f"not changed: {e}"
            return A.grip_text() + (" (saved)" if len(w) > 1 else "  ('grip 45 100' changes open / closed, 'grip rook 85' one piece, 'grip empty 85' the closing on nothing)")
        if w[0] == "topple" and len(w) == 2 and len(w[1]) == 2:
            return self.topple(w[1])
        if w[0] == "holder" and len(w) <= 2:                   # which holder the arm puts the pieces it takes into
            if len(w) == 2 and w[1] in ("left", "right"):
                Controller.HOLDER_SIDE = w[1]
                S.save_setting("holder", w[1])
                self.captured = 0
                return f"captured pieces now go into the {w[1]} holder (saved)"
            return f"captured pieces go into the {self.HOLDER_SIDE} holder ('holder left' or 'holder right' changes it)"
        if w[0] == "fold" and len(w) <= 2:                     # how far back the arm folds at rest, in percent
            if len(w) == 1:
                return f"rest folds back {S.ChessSim.FOLD:.0f}% (fold 0 = hand stays in front of the base, fold 100 = all the way back)"
            return f"rest now folds back {s.set_fold(float(w[1])):.0f}% (saved)"
        if w[0] in ("rest", "home", "park"):
            s.park()
            return "at rest"
        if w[0] == "reset":
            self.reset_board()
            return "board reset"
        if w[0] == "side" and len(w) <= 2:                     # which colour the arm plays (= which colour stands on its side)
            if len(w) == 2 and w[1] in ("white", "black"):
                s.board.robot_plays_white = w[1] == "white"
                S.save_setting("arm_white", s.board.robot_plays_white)
                self.reset_board()
                return f"the arm plays {w[1]} now: its side of the board is rank {'1' if s.board.robot_plays_white else '8'} (saved); board reset"
            return f"the arm plays {'white' if s.board.robot_plays_white else 'black'}  ('side white' or 'side black' changes it)"
        if w[0] == "speed" and len(w) == 2:
            s.speed = S.clamp(float(w[1]), 30.0, 400.0)
            return f"speed {s.speed:.0f} mm/s"
        return f"unknown command: {text.strip()}"

    def run_command(self, text):
        film = self.film                    # the page's picture of the simulator (web_ui.SimView), if there is one
        if film is None:
            return self._run_command(text)
        film.begin()
        try:
            return self._run_command(text)
        finally:
            film.end()

    def _run_command(self, text):
        self.busy = True
        self.status = f"working: {text.strip()}"
        real = self.real
        words = text.strip().lower().split()
        if words and words[0] == "hold" and len(words) == 4:         # a held key: runs until the key is let go
            if self.s.folded:                                        # out of the rest pose first
                self.run_command("unfold")
                self.busy = True
            try:
                msg = self.hold(tuple(int(v) for v in words[1:]))
            except Exception as e:
                msg = f"error: {e}"
            self.status = msg or "ready"
            self.busy = False
            return msg
        if real is not None:
            snap = self.snapshot()
            named = [t[k:k + 2] for t in words for k in (0, 2) if len(t[k:k + 2]) == 2 and t[k] in "abcdefgh" and t[k + 1] in "12345678"]
            allowed = {self.s.piece_at(sq) for sq in named} | ({self.held[0]} if self.held else set())
            self.s.tape = []
            was_folded = self.s.folded
        ok = True
        self.plain_base = False
        self.hold_base = False
        try:
            msg = self.execute(text)
        except S.Unreachable as e:
            msg, ok = f"cannot reach ({e})", False
            if real is None:
                try:
                    self.s.park()
                except S.Unreachable:
                    self.s.park(instant=True)
        except Exception as e:                      # keep the simulation alive whatever happens
            msg, ok = f"error: {e}", False
        self.s.run(0.2)
        if real is not None:
            tape, self.s.tape = self.s.tape, None
            # "reset" and "side" move every piece on purpose, "topple" is meant to knock one over, "cal" moves the
            # simulator's pieces along with their squares: nothing to undo there
            meant = bool(words) and words[0] in ("reset", "side", "topple", "cal")
            problem = None if (not ok or meant) else self.disturbed(snap, allowed)
            if problem:                             # a piece fell or was pushed in the simulator: the real arm makes the move all
                self.set_right(words, snap)         # the same (on the real board such a piece is set right by hand), and the
                msg += f" (simulator: {problem.replace(' in the simulator', '')} - made anyway)"      # simulator's pieces are stood
                problem = None                      # where the move meant them to be
            if not ok or problem:                   # the simulator could not do it cleanly: undo it there, leave the real arm alone
                self.restore(snap)
                if self.film is not None:
                    self.film.cancel()              # its pictures of this try are not shown
                msg = f"{problem or msg} - not done, the real arm was not moved"
            elif words and words[0] == "reset":
                msg += " (simulator only: put the real pieces back by hand)"
            elif words and words[0] in ("rest", "home", "park") and was_folded and self.s.folded:
                # the simulator was at rest already (it starts there), but the real arm may stand anywhere: send it to
                # rest, and only then close the jaws (never where it stands: there may be a piece between them)
                try:
                    import real_arm as A
                    rest = self.s._rest_angles()[1]
                    target = real.calib.whole(rest, self.s.PARK[4])
                    real.sync()
                    real.abort = False
                    closed = real.now.get("grip", -1) == A.grip_empty()          # (never squeezed further: see grip_empty)
                    if any(real.now.get(j) != v for j, v in target.items()) or not closed:
                        self.status = f"{msg} - now the real arm..."
                        print(self.status)
                        real.go_safely(target)
                        if not closed:                               # at rest the jaws are always closed, without pressing
                            real._send({"grip": A.grip_empty()})
                        msg += " | real arm: done"
                except Exception as e:
                    msg += f" | REAL ARM STOPPED: {e}"
            elif tape:
                self.status = f"{msg} - now the real arm..."
                print(self.status)
                try:
                    real.play(tape, plain_base=self.plain_base, hold_base=self.hold_base)
                    msg += " | real arm: done"
                except Exception as e:
                    msg += f" | REAL ARM STOPPED: {e}"
        self.refresh()
        self.status = msg or "ready"
        self.busy = False
        print(self.status)
        return msg

    def do(self, job):
        """
        Run a command (text) or a function in the simulation thread and wait for what it returns.
        For other threads (the chess game on the page): only one thread may ever touch the simulator.
        """
        if self.sim_thread is None or threading.current_thread() is self.sim_thread:
            return self.run_command(job) if isinstance(job, str) else job()
        box, done = [], threading.Event()
        self.q.put((job, box, done))
        done.wait()
        return box[0]

    def loop(self, viewer=None):
        """Simulation thread: run queued commands, otherwise just keep the world ticking."""
        self.sim_thread = threading.current_thread()
        while self.running and (viewer is None or viewer.is_running()):
            try:
                text = self.q.get_nowait()
            except queue.Empty:
                self.s.run(0.03)
                continue
            if isinstance(text, tuple):                       # from do(): someone is waiting for the answer
                job, box, done = text
                try:
                    box.append(self.run_command(job) if isinstance(job, str) else job())
                except Exception as e:
                    box.append(f"error: {e}")
                finally:
                    self.busy = False
                    done.set()
                continue
            self.run_command(text)
        self.running = False
        self.sim_thread = None


# -------------------------------------------------------------- control panel
def panel(ctl):
    import tkinter as tk

    root = tk.Tk()
    root.title("Chess arm control")
    selected = [None]
    cells = {}
    status = tk.StringVar(value="click a piece, then the square to move it to")

    def click(sq):
        if ctl.busy:
            return
        if selected[0] is None:
            if sq in ctl.occupancy:
                selected[0] = sq
        else:
            a, selected[0] = selected[0], None
            if a != sq:
                ctl.q.put(f"{a} {sq}")
        draw()

    def draw():
        for sq, btn in cells.items():
            f, r = "abcdefgh".index(sq[0]), int(sq[1])
            dark = (f + r) % 2 == 1
            bg = "#f6d04d" if sq == selected[0] else ("#8a6a4f" if dark else "#eadfc8")
            occ = ctl.occupancy.get(sq)
            btn.config(text=SYMBOL[occ[0]] if occ else "", bg=bg, activebackground=bg,
                       fg=("#ffffff" if occ and occ[1] else "#000000"))
        status.set(ctl.status)

    def tick():
        draw()
        if ctl.running:
            root.after(250, tick)
        else:
            root.destroy()

    grid = tk.Frame(root)
    grid.pack(padx=8, pady=8)
    tk.Label(grid, text="robot side").grid(row=0, column=1, columnspan=8)
    # drawn like a chess diagram: a on the left, rank 1 at the bottom - the board as seen from the side
    # opposite the arm (the robot sits behind rank 8, at the top)
    for ri, r in enumerate("87654321"):
        tk.Label(grid, text=r, width=2).grid(row=ri + 1, column=0)
        for fi, f in enumerate("abcdefgh"):
            b = tk.Button(grid, width=3, height=1, font=("Arial", 14, "bold"), relief="flat",
                          command=lambda sq=f + r: click(sq))
            b.grid(row=ri + 1, column=fi + 1)
            cells[f + r] = b
    for fi, f in enumerate("abcdefgh"):
        tk.Label(grid, text=f).grid(row=9, column=fi + 1)
    tk.Label(grid, text="your side (seen from opposite the arm)").grid(row=10, column=1, columnspan=8)

    bar = tk.Frame(root)
    bar.pack(pady=4)
    for label, cmd in (("Rest", "rest"), ("Open", "open"), ("Close", "close"), ("Reset", "reset")):
        tk.Button(bar, text=label, width=8, command=lambda c=cmd: ctl.q.put(c)).pack(side="left", padx=3)
    if ctl.real is not None:
        root.title("Chess arm control - REAL ARM")
        tk.Button(root, text="STOP the real arm", bg="#d33", fg="white", font=("Arial", 12, "bold"), command=ctl.stop).pack(fill="x", padx=8, pady=4)

    entry = tk.Entry(root, width=34)
    entry.pack(pady=4)

    # keyboard control: arrows move the hand over the board, U and D move it up and down
    keys = tk.BooleanVar(value=False)

    def keys_toggled():
        if keys.get():
            entry.config(state="disabled")           # so that typing U or D is not taken as text
            root.focus_set()
        else:
            entry.config(state="normal")
            entry.focus_set()

    held = [None]

    def press(event, d):
        if not keys.get():
            return
        if event.state & 0x0001:                      # Shift = one small step, no holding
            if not ctl.busy and ctl.q.empty():
                ctl.q.put(f"jog {d[0] * 2} {d[1] * 2} {d[2] * 2}")
            return
        if held[0] is not None or ctl.busy or not ctl.q.empty():
            return                                    # already moving (a held key repeats itself)
        held[0] = event.keysym.lower()
        ctl.hold_dir = d
        ctl.q.put(f"hold {d[0]} {d[1]} {d[2]}")

    def release(event):
        if held[0] is not None and event.keysym.lower() == held[0]:
            held[0] = None
            ctl.hold_dir = None

    def grip_key(cmd):
        if keys.get() and not ctl.busy and ctl.q.empty():
            ctl.q.put(cmd)

    tk.Checkbutton(root, text="Keyboard control: HOLD an arrow to move the hand, U / D up and down, O / C open and close the grip, Shift + key = one small step",
                   variable=keys, command=keys_toggled, wraplength=320, justify="left").pack(padx=8, anchor="w")
    for key, cmd in (("<o>", "open"), ("<O>", "open"), ("<c>", "close"), ("<C>", "close")):
        root.bind(key, lambda e, cmd=cmd: grip_key(cmd))
    for key, d in (("Up", (1, 0, 0)), ("Down", (-1, 0, 0)), ("Left", (0, 1, 0)), ("Right", (0, -1, 0)),
                   ("u", (0, 0, 1)), ("d", (0, 0, -1)), ("U", (0, 0, 1)), ("D", (0, 0, -1))):
        root.bind(f"<KeyPress-{key}>", lambda e, d=d: press(e, d))
        root.bind(f"<KeyRelease-{key}>", release)

    def submit(_=None):
        if entry.get().strip():
            ctl.q.put(entry.get())
            entry.delete(0, "end")
    entry.bind("<Return>", submit)
    tk.Label(root, textvariable=status, wraplength=320, justify="left").pack(padx=8, pady=6)
    root.protocol("WM_DELETE_WINDOW", lambda: setattr(ctl, "running", False))
    tick()
    root.mainloop()


def terminal(ctl):
    print(__doc__)
    while ctl.running:
        try:
            text = input("> ")
        except (EOFError, KeyboardInterrupt):
            break
        if text.strip() in ("quit", "exit"):
            break
        ctl.q.put(text)
    ctl.running = False


def connect_real(where):
    """Set the simulator up like the real arm (board position, joint limits, base behaviour) and connect to it."""
    import real_arm as A
    calib = A.Calib.load()
    if calib is None:
        raise SystemExit("No arm_calib.json yet: run calibrate.py and then calibrate_base.py first.")
    if os.path.exists(R.BOARD_FILE):                   # the board as measured (board.json)
        board = R.load_board()
    else:                                              # the board the calibration was done on
        shift = calib.info.get("board_shift", [0.0, 0.0])
        board = R.Board(near_edge_x=BOARD_NEAR_EDGE + shift[0], center_y=shift[1])
    arm_joints = ("shoulder", "upper", "elbow")
    S.set_pose_check(lambda q: all(A.FW_LIMITS[j][0] + 1 <= v <= A.FW_LIMITS[j][1] - 1
                                   for j, v in calib.numbers(q).items() if j in arm_joints))
    link = A.connect(where)
    arm = A.RealArm(link, calib)
    try:
        arm.sync()
    except A.ArmError as e:
        raise SystemExit(f"{e}\nStart the arm's program on the Pi first, and check that its page opens in the browser.")
    A.OVER_KNOWN = A.knows_over(link)
    if not A.OVER_KNOWN:
        print("\n" + "!" * 78 + "\nThe Arduino still has an OLDER program than this PC program expects.\n"
              "It works, but the arrow steps are not smooth and the base turns the old way.\n"
              "Put the new one on it:   Desktop\\chess_robot_sim\\arm upload\n" + "!" * 78 + "\n")
    per_unit = math.radians(1.0 / abs(calib.scale["base"]))             # one base number, as an angle
    # the base always finishes its turn going UP in numbers (see real_arm.base_lines), and the firmware runs 5
    # numbers past every target and comes back. For the simulator: "side" is the way the base turns when its
    # number rises; coming from the other side it first swings (BASE_PAST + 5) numbers beyond the target, and it
    # always ends by passing 5 numbers past it and returning.
    side = 1.0 if calib.scale["base"] > 0 else -1.0
    # (now: the base runs A.BASE_OVER numbers past its target and comes back, whichever way it turns - the simulator
    # swings the same way, see sim.settle_stops)
    return board, arm, (side, 0.0, A.BASE_OVER * per_unit)


def make(where="", empty=False):
    """The simulator and its controller, without any windows. where: "" = simulator only, None = the real arm at its usual address, or its address / "fake"."""
    real = None
    if where != "":
        board, real, seat = connect_real(where)
        board.robot_plays_white = bool(S.settings().get("arm_white", False))
        sim = S.ChessSim(board, pieces=[] if empty else None)
        sim.polar, sim.seat = True, seat
        real.low_z = sim.top + sim.tallest + 35.0

        def warp(q, cmd, sim=sim, board=board):
            """
            For one pose of the simulator: (the joint angles to send to the real arm - the board's corrections added;
            whether this is a pose of the hand over the table, and not one of the rest pose's fold).
            """
            x, y, z, tilt, gap = cmd
            for align in (False, True):                  # (the hand may have been turned for a knight when this was recorded)
                q0 = S.grip_ik(x, y, z, tilt, gap, align=align)
                if q0 is not None and max(abs(q0[n] - q[n]) for n in R.JOINTS) < 1e-3:
                    dx, dy = board.fix_xy(x, y)
                    dz = board.lift_xy(x, y)                 # the height saved with the squares around here
                    if abs(dx) < 0.05 and abs(dy) < 0.05 and abs(dz) < 0.05:
                        return q, True
                    for up in ((dz, 0.0) if abs(dz) >= 0.05 else (0.0,)):     # (without the height if the arm cannot reach with it)
                        rng = S.tilt_range(x + dx, y + dy, z + up)
                        q1 = S.grip_ik(x + dx, y + dy, z + up, S.clamp(tilt, *rng), gap, align=align) if rng is not None else None
                        if q1 is not None:
                            return q1, True
                    return q, True
            return q, False
        real.warp = warp
        Controller.BASE_UNIT = math.radians(1.0 / abs(real.calib.scale["base"]))
        rest = sim._rest_angles()[1]
        if rest is not None:
            real.rest_base = real.calib.whole(rest, sim.PARK[4])["base"]
    else:
        board = R.load_board()
        board.robot_plays_white = bool(S.settings().get("arm_white", False))
        sim = S.ChessSim(board, pieces=[] if empty else None)
    return Controller(sim, real)


def main():
    args, tests = sys.argv[1:], None
    if "--selftest" in args:                           # no windows: run a few commands and print the results
        k = args.index("--selftest")
        args, tests = args[:k], args[k + 1:] or ["e2 e4", "rest"]
    where = next((a[5:] or None for a in args if a == "real" or a.startswith("real=")), "")
    for a in args:
        if a.startswith("past=") and a[5:].isdigit():      # how far past its target the base goes, in base numbers
            import real_arm
            print(f"The base now goes {real_arm.set_base_past(a[5:])} past its target and back (saved).")
    ctl = make(where, "empty" in args)
    sim = ctl.s
    if tests is not None:
        for c in tests:
            ctl.run_command(c)
        return ctl
    if ctl.real is not None:                           # whatever pose the arm was left in: start from rest
        print("Bringing the arm to rest...")
        ctl.run_command("rest")
    if "web" in args:                                  # everything on a page in the browser (web_ui.py)
        import web_ui
        web_ui.serve(ctl)
        os._exit(0)
    import mujoco.viewer
    with mujoco.viewer.launch_passive(sim.m, sim.d) as viewer:
        viewer.cam.azimuth, viewer.cam.elevation, viewer.cam.distance = 140, -25, 1.0
        viewer.cam.lookat[:] = (0.2, 0.0, 0.08)
        sim.viewer = viewer
        clock = [time.time()]

        def realtime(_):
            clock[0] = max(clock[0] + S.CTRL_DT, time.time() - 0.2)
            time.sleep(max(0.0, clock[0] - time.time()))
        sim.recorder = realtime
        worker = threading.Thread(target=ctl.loop, args=(viewer,), daemon=True)
        worker.start()
        try:
            panel(ctl)
        except Exception as e:                         # no tkinter on this Python: type commands instead
            print(f"(control panel not available: {e})")
            terminal(ctl)
        ctl.running = False
        worker.join(timeout=3)
        viewer.close()
        time.sleep(0.2)
        os._exit(0)                                    # skip the graphics teardown, which can crash on exit


if __name__ == "__main__":
    main()
