"""
play.py - play chess against the arm.

The arm plays the colour that stands on its side of the board (black unless 'side white' was set in control.py).
The camera sees your move, the chess engine answers, the arm plays the answer and folds back to rest.
Then it is your turn again.

Before the first game
  - the camera must know where the board is: run camera_test.py once and mark the four corners
  - chess engine: download Stockfish from https://stockfishchess.org/download/  (Windows x64, AVX2),
    unzip it and put the folder into this folder. Without it the arm still plays, with a simple
    engine of its own that is easy to beat.

Run:   py -3.14-64 play.py              the real arm
       py -3.14-64 play.py level=4      1 Beginner, 2 Easy, 3 Medium, 4 Hard; 3 if you say nothing

At your turn: make your move on the board, take your hand away, press Enter.
              If the camera gets it wrong, type the move instead, like  e2e4
              q = stop the game
Keep the pieces you capture away from the two sides of the board: the arm puts the pieces it captures there.
"""
import glob
import json
import os
import random
import shutil
import sys
import time

try:
    import numpy as np
    import chess
    import chess.engine
    import camera_test as CT
except ImportError as e:
    raise SystemExit(f"Missing: {e.name}. Run this once in PowerShell, then start it again:\n   py -3.14-64 -m pip install pillow chess")
import control as C

HERE = os.path.dirname(os.path.abspath(__file__))
VALUE = {chess.PAWN: 1.0, chess.KNIGHT: 3.0, chess.BISHOP: 3.2, chess.ROOK: 5.0, chess.QUEEN: 9.0, chess.KING: 0.0}


# ------------------------------------------------------------------ the engine
def find_stockfish():
    """The Stockfish program, if it is somewhere in this folder (or installed on the computer)."""
    if os.environ.get("STOCKFISH") and os.path.exists(os.environ["STOCKFISH"]):
        return os.environ["STOCKFISH"]
    for p in sorted(glob.glob(os.path.join(HERE, "**", "*tockfish*"), recursive=True)):
        if os.path.isfile(p) and (p.lower().endswith(".exe") if os.name == "nt" else os.access(p, os.X_OK) and "." not in os.path.basename(p)):
            return p
    return shutil.which("stockfish")


# The four levels. Stockfish (if it is there): its own skill, 0 to 20, and the seconds it thinks. The simple engine:
# how many pawns it may misjudge a move by - the weaker levels overlook things.
LEVELS = ("Beginner", "Easy", "Medium", "Hard")
SKILL = {1: (0, 0.2), 2: (5, 0.3), 3: (10, 0.5), 4: (20, 1.0)}
SLIP = {1: 3.0, 2: 1.2, 3: 0.5, 4: 0.1}
AHEAD = {3: 2, 4: 3}       # the stronger levels also look for a forced mate: this many of their own moves ahead


def simple_ranked(board, slip=0.1):
    """
    Every legal move, the best first, by a small engine of its own: it looks one move and one answer ahead and
    counts the pieces. (Used when Stockfish is not there, and to find another move when the arm cannot make one.)
    """
    me = board.turn

    def material(b):
        return sum(VALUE[p.piece_type] * (1 if p.color == me else -1) for p in b.piece_map().values())

    scored = []
    for mv in list(board.legal_moves):
        board.push(mv)
        if board.is_checkmate():
            score = 1000.0
        elif board.is_game_over():
            score = 0.0
        else:
            score = 99.0
            for reply in list(board.legal_moves):
                board.push(reply)
                score = min(score, -100.0 if board.is_checkmate() else material(board))
                board.pop()
        board.pop()
        scored.append((score + random.uniform(0.0, slip), mv))
    return [mv for _, mv in sorted(scored, key=lambda t: -t[0])]


def simple_move(board, slip=0.1):
    """The small engine's move (None if there is none)."""
    return next(iter(simple_ranked(board, slip)), None)


def mates(board, moves, checks=False):
    """
    Does the side to move give mate within this many of its own moves, whatever the other side answers?
    (checks: it looks only at lines where every move but the last one is a check - much faster.)
    """
    for mv in list(board.legal_moves):
        board.push(mv)
        try:
            if board.is_checkmate():
                return True
            if moves > 1 and (board.is_check() or not checks) and not board.is_game_over():
                held = True
                for reply in list(board.legal_moves):
                    board.push(reply)
                    held = mates(board, moves - 1, True)
                    board.pop()
                    if not held:
                        break
                if held:
                    return True
        finally:
            board.pop()
    return False


def keen_ranked(board, ahead, slip=0.1):
    """
    Every legal move, the best first, for a level that also looks for a mate. A mate comes first, then a mate that
    cannot be stopped (the shorter the better). Otherwise the move counts as in simple_ranked, and a little more
    the more answers walk into a mate at once and the more of its pieces look at the squares around the other king.
    """
    me = board.turn

    def material(b):
        return sum(VALUE[p.piece_type] * (1 if p.color == me else -1) for p in b.piece_map().values())

    scored = []
    for mv in list(board.legal_moves):
        board.push(mv)
        if board.is_checkmate():
            score = 1000.0
        elif board.is_game_over():
            score = 0.0
        else:
            king = board.king(not me)
            around = [king] + list(chess.SquareSet(chess.BB_KING_ATTACKS[king]))
            near = min(0.6, 0.06 * sum(len(board.attackers(me, sq)) for sq in around))
            check, worst, open_, replies = board.is_check(), 99.0, 0, list(board.legal_moves)
            for reply in replies:
                board.push(reply)
                if board.is_checkmate():
                    worst = -100.0
                else:
                    worst = min(worst, material(board))
                    open_ += mates(board, 1)
                board.pop()
            if open_ == len(replies) and worst > -100.0:
                score = 900.0
            else:
                score = worst + 1.5 * open_ / len(replies) + near
                if check and ahead >= 3 and worst > -100.0:           # a mate in three, through checks
                    held = True
                    for reply in replies:
                        board.push(reply)
                        held = mates(board, 2, True)
                        board.pop()
                        if not held:
                            break
                    if held:
                        score = 800.0
        board.pop()
        scored.append((score + random.uniform(0.0, slip), mv))
    return [mv for _, mv in sorted(scored, key=lambda t: -t[0])]


class Brain:
    """Chooses the arm's moves: Stockfish if it is there, else the simple engine."""

    def __init__(self, level=3):
        self.level = min(max(int(level), 1), len(LEVELS))
        self.engine, self.name = None, f"the built-in engine, level {LEVELS[self.level - 1]}"
        path = find_stockfish()
        if path:
            try:
                self.engine = chess.engine.SimpleEngine.popen_uci(path)
                try:
                    self.engine.configure({"Skill Level": SKILL[self.level][0]})
                except Exception:
                    pass
                self.name = f"Stockfish, level {LEVELS[self.level - 1]}"
            except Exception as e:
                print(f"Stockfish would not start ({e}): using the simple engine.")
                self.engine = None

    def move(self, board):
        ahead, keen = AHEAD.get(self.level, 0), None
        if ahead:
            keen = keen_ranked(board, ahead, SLIP[self.level])
            if not keen:
                return None
            if self.engine is None or mates(board, 1) or mates(board, min(ahead, 2)):
                return keen[0]
        if self.engine is not None:
            try:
                limit = chess.engine.Limit(time=SKILL[self.level][1])
                best = self.engine.play(board, limit)
                if best.move is None:
                    return None
                return best.move
            except Exception as e:
                print(f"Stockfish stopped ({e}): using the simple engine from here.")
                self.engine = None
        return keen[0] if keen else simple_move(board, SLIP[self.level])

    def close(self):
        if self.engine is not None:
            try:
                self.engine.quit()
            except Exception:
                pass


# ------------------------------------------------------------------ the game
def parse(board, text):
    """A typed move (e2e4, e2-e4, Nf3 ...) -> a legal move, or None."""
    t = text.replace(" ", "").replace("-", "")
    try:
        mv = chess.Move.from_uci(t.lower())
        if mv in board.legal_moves:
            return mv
        if chess.Move.from_uci(t.lower() + "q") in board.legal_moves:        # a pawn reaching the last row: a queen
            return chess.Move.from_uci(t.lower() + "q")
    except ValueError:
        pass
    for cand in (text.strip(), text.strip().capitalize()):
        try:
            return board.parse_san(cand)
        except ValueError:
            pass
    return None


def squares(move):
    return chess.square_name(move.from_square), chess.square_name(move.to_square)


class Game:
    def __init__(self, ctl, url, view, brain, ask=input, say=print):
        self.ctl, self.url, self.view, self.brain, self.ask, self.say = ctl, url, view, brain, ask, say
        self.away = 0                        # pieces taken off the simulator's board by hand so far

    # ---- camera
    def picture(self):
        return CT.picture(self.url)

    def wait_still(self):
        """Until the arm has finished and stands still at rest."""
        link, t0 = self.ctl.real.link, time.time()
        try:
            while time.time() - t0 < 20.0 and link.state().get("busy"):
                time.sleep(0.1)
        except Exception:
            pass
        time.sleep(1.0)

    # ---- keeping the simulator's board the same as the real one
    def sim_apply(self, board, move):
        """A move that was made by hand on the real board: put the simulator's pieces the same way. board = before the move."""
        self.ctl.do(lambda: self._sim_apply(board, move))

    def _sim_apply(self, board, move):
        s, ctl = self.ctl.s, self.ctl
        frm, to = squares(move)
        mover_white = board.turn
        victim = None
        if board.is_en_passant(move):
            victim = to[0] + frm[1]
        elif board.is_capture(move):
            victim = to
        if victim:
            name = s.piece_at(victim)
            if name is not None and ctl.white[name] != mover_white:
                self.away += 1
                s.teleport(name, 700.0 + 45.0 * (self.away // 12), -270.0 + 45.0 * (self.away % 12))
        pairs = [(frm, to)]
        if board.is_castling(move):
            rank, kingside = frm[1], to[0] == "g"
            pairs.append((("h" if kingside else "a") + rank, ("f" if kingside else "d") + rank))
        for a, b in pairs:
            name = s.piece_at(a)
            if name is not None and ctl.white[name] == mover_white:
                s.teleport(name, *s.board.square_xy(b))
        s.run(0.3)
        ctl.refresh()

    # ---- the arm's move
    def arm_play(self, board, move):
        """The arm plays this move on the real board. Returns (done, what went wrong)."""
        frm, to = squares(move)
        cmds = []
        if board.is_en_passant(move):
            cmds.append(f"take {to[0] + frm[1]}")
        cmds.append(f"{frm} {to}")                              # a normal capture: the arm first carries the taken piece off
        if board.is_castling(move):
            rank, kingside = frm[1], to[0] == "g"
            cmds.append(f"{('h' if kingside else 'a') + rank} {('f' if kingside else 'd') + rank}")
        for k, c in enumerate(cmds):
            msg = self.ctl.do(c)
            if self.ctl.real is None:                           # simulator only: done unless it says why not
                failed = any(w in msg for w in ("cannot", "no piece", "error", "not done", "unknown", "stopped"))
            else:
                failed = "real arm: done" not in msg
            if failed:
                if k > 0:                                       # (castling, en passant: the first half is already on the board)
                    msg = "only part of the move was made: " + msg.replace("the real arm was not moved", "the rest was not made")
                return False, msg
        return True, ""

    def lay_down(self, where):
        """The arm pushes the piece on this square over. Returns what went wrong, or '' when it is done."""
        msg = self.ctl.do(f"topple {where}")
        if self.ctl.real is not None:                           # the real arm made its push: that is all there is to do
            return "" if "real arm: done" in msg else msg
        return "" if "laid" in msg else msg

    def shows(self, board, move, before, after):
        """Do the two pictures show this move (and nothing else)? Asked after every move of the arm, also one made by hand."""
        seen, sure, _ = CT.read_move(board, CT.changes(self.view, before, after), self.view)
        return seen == move

    def describe(self, board, move):
        frm, to = squares(move)
        text = f"{board.san(move)}  (from {frm} to {to}"
        if board.is_castling(move):
            text += ", and the rook jumps over the king"
        elif board.is_en_passant(move):
            text += f", the pawn on {to[0] + frm[1]} comes off"
        elif board.is_capture(move):
            text += f", the piece on {to} comes off"
        return text + ")"

    # ---- your move
    def human_turn(self, board, before):
        """Returns (move, the picture after it), or None to stop."""
        while True:
            ans = self.ask("\nYour move: make it on the board, hand away, then press Enter  (or type it, like e2e4;  q = stop) : ").strip()
            if ans.lower() == "q":
                return None
            typed = parse(board, ans) if ans else None
            if ans and typed is None:
                self.say(f"   '{ans}' is not a move you can make here. Try again.")
                continue
            self.wait_still()
            after = self.picture()
            if typed is not None:
                return typed, after
            change = CT.changes(self.view, before, after)
            move, sure, noise = CT.read_move(board, change, self.view)
            try:
                CT.keep(before, "camera_before.jpg")
                CT.keep(after, "camera_after.jpg")
                CT.grid_picture(after, self.view, change, noise, move, "camera_last.png")
            except Exception:
                pass
            if move is None:
                self.say("   I did not see a move. Make your move and press Enter again - or type it, like e2e4.")
                continue
            if sure >= 0.75:
                self.say(f"   You played {self.describe(board, move)}")
                return move, after
            ans = self.ask(f"   I think you played {self.describe(board, move)}, but I am not sure.\n"
                           "   Enter = yes | or type the move you made, like e2e4 : ").strip()
            if not ans:
                return move, after
            typed = parse(board, ans)
            if typed is not None:
                return typed, after
            self.say(f"   '{ans}' is not a move you can make here. Let us look again.")

    # ---- the whole game
    def setup(self):
        """Arm to rest, pieces set up, first picture. Returns that picture."""
        self.ctl.do("rest")
        self.ask("Set all the pieces up in the start position, hands out of the picture. Press Enter to start. ")
        self.wait_still()
        return self.picture()

    OTHER_MOVES = 12           # how many other moves are tried when the arm cannot make the one it wants

    def run(self):
        board = chess.Board()
        before = self.setup()
        arm = CT.ARM_WHITE = bool(self.ctl.s.board.robot_plays_white)      # the colour that stands on the arm's side
        mine, yours = ("WHITE", "BLACK") if arm else ("BLACK", "WHITE")
        self.say(f"\nI play {mine} with {self.brain.name}. You are {yours}" + (": I move first." if arm else " and move first."))
        self.say("Keep the pieces you capture away from the two sides of the board: I put mine there.")
        while not board.is_game_over():
            if board.turn != arm:                               # your move
                turn = self.human_turn(board, before)
                if turn is None:
                    self.say("Game stopped.")
                    return board
                move, after = turn
                self.sim_apply(board, move)
                board.push(move)
                before = after
                continue
            # My move. Nobody is ever asked to make it, or to put it right, by hand: a move that the arm cannot make
            # (the simulator shows that beforehand, and the real arm is then not moved at all) is given up for the
            # next best one.
            first = self.brain.move(board)
            if first is None:
                break
            reply, done, problem = None, False, ""
            for reply in [first] + [m for m in simple_ranked(board) if m != first][:self.OTHER_MOVES]:
                what = self.describe(board, reply)
                self.say(f"   My move: {what}" + ("  - check!" if board.gives_check(reply) else ""))
                done, problem = self.arm_play(board, reply)
                if done or problem.startswith("only part") or (self.ctl.real is not None and "the real arm was not moved" not in problem):
                    break
                self.say(f"   (The arm cannot make that move: {problem.split(' - not done')[0]}. I choose another one.)")
            if not done:
                self.say(f"   The arm stopped: {problem}")
                self.say("Game stopped. Set the pieces up again and start a new game.")
                return board
            if reply.promotion:
                self.say(f"   My pawn on {squares(reply)[1]} is a queen from now on.")
            self.wait_still()
            new = self.picture()
            if not reply.promotion and not self.shows(board, reply, before, new):     # does the board really show my move?
                self.say("   (The camera does not show my move clearly. I go on.)")
            board.push(reply)
            before = new
        if board.is_checkmate():                                # the loser's king is laid down
            loser = board.turn
            where = chess.square_name(board.king(loser))
            self.say(f"\nCheckmate: the {'white' if loser else 'black'} king on {where} goes down.")
            msg = self.lay_down(where)
            if msg:
                self.say(f"   (the arm could not lay it down: {msg})")
        result = board.result()
        if board.is_checkmate():
            self.say("\nCheckmate. " + ("You win!" if (result == "1-0") != arm else "I win."))
        else:
            self.say(f"\nThe game is over: {result}.")
        return board


def main():
    args = sys.argv[1:]
    level = next((int(a[6:]) for a in args if a.startswith("level=") and a[6:].isdigit()), 3)
    where = "fake" if "fake" in args else next((a for a in args if a.startswith("http")), None)
    print(__doc__)
    if not os.path.exists(CT.CAM_FILE):
        raise SystemExit("The camera does not know where the board is yet. Run this first and mark the four corners:\n   py -3.14-64 camera_test.py")
    with open(CT.CAM_FILE) as f:
        saved = json.load(f)
    print("Getting the simulator ready (a few seconds)...")
    ctl = C.make(where)
    url = getattr(ctl.real.link, "url", CT.DEFAULT_URL)
    try:
        first = CT.picture(url, 1)
    except Exception as e:
        raise SystemExit(f"No picture from the camera ({e}).\nIs arm_fast.py running on the Pi, and does http://localhost:8000 open in the browser?")
    view = CT.View(saved["corners"], (first.shape[1], first.shape[0]), saved.get("inset", 0))
    brain = Brain(level)
    game = Game(ctl, url, view, brain)
    try:
        game.run()
    except KeyboardInterrupt:
        ctl.stop()
        print("\nStopped.")
    finally:
        brain.close()


if __name__ == "__main__":
    main()
