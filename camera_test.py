"""
camera_test.py - can the camera see which move was made on the board?

It takes a picture before a move and one after it, finds the squares that changed, and says which
move that was (from where to where). It only looks: the arm does not move.

One-time install (in PowerShell):   py -3.14-64 -m pip install pillow chess

Run:   py -3.14-64 camera_test.py            (uses http://localhost:8000, the arm's program on the Pi)
       py -3.14-64 camera_test.py corners    mark the board's corners again (after the camera or board moved)

First time it shows the camera picture and asks you to click the four corners of the board.
Then: set the pieces up in the start position, and make moves by hand, white first, one at a time.
Keep the arm at rest and your hands out of the picture when you press Enter.

It leaves three pictures in this folder after every move: camera_before.jpg, camera_after.jpg and
camera_last.png (the camera picture with the squares it saw changing).
"""
import io
import json
import os
import sys
import time
import urllib.error
import urllib.request

try:
    import numpy as np
    from PIL import Image, ImageDraw
    import chess
except ImportError as e:
    raise SystemExit(f"Missing: {e.name}. Run this once in PowerShell, then start it again:\n   py -3.14-64 -m pip install pillow chess")

HERE = os.path.dirname(os.path.abspath(__file__))
CAM_FILE = os.path.join(HERE, "camera_board.json")
DEFAULT_URL = "http://localhost:8000"
CORNERS = ["NEAR LEFT", "NEAR RIGHT", "FAR RIGHT", "FAR LEFT"]     # seen from behind the arm; near = next to the arm
UNEXPLAINED = 1.0            # how strongly a changed square that a move does not explain counts against that move


# ------------------------------------------------------------------ pictures from the Pi
def grab(url):
    """One camera picture from the Pi, as a PIL image."""
    try:
        with urllib.request.urlopen(url + "/api/frame.jpg", timeout=6) as f:        # clean, full size (arm_fast.py)
            return Image.open(io.BytesIO(f.read())).convert("RGB")
    except urllib.error.HTTPError as e:
        if e.code != 404:
            raise
    with urllib.request.urlopen(url + "/video", timeout=6) as f:                    # older program: one picture of the video
        buf = b""
        while len(buf) < 4_000_000:
            buf += f.read(8192)
            a = buf.find(b"\xff\xd8")
            b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
            if b > 0:
                return Image.open(io.BytesIO(buf[a:b + 2])).convert("RGB")
    raise OSError("no picture came from the camera")


def picture(url, n=3):
    """A calm picture: the middle value of n pictures taken shortly after each other (float array, height x width x 3)."""
    shots = []
    for k in range(n):
        shots.append(np.asarray(grab(url), dtype=np.float32))
        if k < n - 1:
            time.sleep(0.15)
    return np.median(np.stack(shots), axis=0)


# ------------------------------------------------------------------ the board in the picture
def homography(src, dst):
    """The 3x3 matrix that takes the four points src onto dst."""
    A, b = [], []
    for (x, y), (u, v) in zip(src, dst):
        A.append([x, y, 1, 0, 0, 0, -u * x, -u * y])
        A.append([0, 0, 0, x, y, 1, -v * x, -v * y])
        b += [u, v]
    h = np.linalg.solve(np.array(A, float), np.array(b, float))
    return np.append(h, 1.0).reshape(3, 3)


class View:
    """
    Where the board is in the camera picture.
    Board places are (col, row, height) in squares: row 0 is next to the arm (rank 8), col 0 on the arm's left
    (file h), height up from the playing surface. From the four marked corners the camera's position is worked
    out too, so that a piece standing on a square can be looked for where it really shows in the picture
    (the camera looks from the side: a piece covers its own square and the one behind it).
    """

    def __init__(self, corners, size, inset=0):
        self.w, self.h = size
        i = inset
        grid = [(i, i), (8 - i, i), (8 - i, 8 - i), (i, 8 - i)]
        self.H = homography(grid, [(cx * self.w, cy * self.h) for cx, cy in corners])
        self.pose = None
        try:
            self._find_camera()
        except (np.linalg.LinAlgError, FloatingPointError, ValueError):
            self.pose = None

    def _find_camera(self):
        c = np.array([[1, 0, -self.w / 2], [0, 1, -self.h / 2], [0, 0, 1.0]]) @ self.H
        h1, h2, h3 = c[:, 0], c[:, 1], c[:, 2]
        a1, b1 = h1[0] * h2[0] + h1[1] * h2[1], h1[2] * h2[2]
        a2, b2 = (h1[0] ** 2 + h1[1] ** 2) - (h2[0] ** 2 + h2[1] ** 2), h1[2] ** 2 - h2[2] ** 2
        wq = -(a1 * b1 + a2 * b2) / (a1 * a1 + a2 * a2)              # 1 / focal length squared
        f = 1.0 / np.sqrt(wq) if wq > 0 else 0.0
        if not 0.4 * self.w <= f <= 4.0 * self.w:
            f = 0.9 * self.w                                          # could not tell: a usual Pi camera
        k = lambda v: np.array([v[0] / f, v[1] / f, v[2]])
        lam = 2.0 / (np.linalg.norm(k(h1)) + np.linalg.norm(k(h2)))
        r1, r2, t = lam * k(h1), lam * k(h2), lam * k(h3)
        if t[2] < 0:
            r1, r2, t = -r1, -r2, -t
        r3 = np.cross(r1, r2)
        r3 /= np.linalg.norm(r3)
        cam = np.linalg.solve(np.column_stack([r1, r2, r3]), -t)
        if cam[2] < 0:                                                # the camera is above the board, not under it
            r3 = -r3
            cam = np.linalg.solve(np.column_stack([r1, r2, r3]), -t)
        self.pose = (f, np.column_stack([r1, r2, r3]), t)
        self.cam = cam

    def point(self, col, row, z=0.0):
        """Board place -> picture pixel (x, y)."""
        if self.pose is None or z == 0.0:
            p = self.H @ np.array([col, row, 1.0])
            return p[0] / p[2], p[1] / p[2]
        f, R, t = self.pose
        p = R @ np.array([col, row, z]) + t
        return f * p[0] / p[2] + self.w / 2, f * p[1] / p[2] + self.h / 2

    def behind(self, row, col):
        """The squares behind this one as the camera sees it (up to two away): a piece standing here shows in front of them."""
        if self.pose is None:
            return []
        d = np.array([(col + 0.5) - self.cam[0], (row + 0.5) - self.cam[1]])
        n = np.linalg.norm(d)
        if n < 0.8:
            return []
        d /= n
        out = []
        for k in (0.75, 1.0, 1.5, 2.0):
            cell = (int(np.floor(row + 0.5 + k * d[1])), int(np.floor(col + 0.5 + k * d[0])))
            if cell != (row, col) and 0 <= cell[0] < 8 and 0 <= cell[1] < 8 and cell not in out:
                out.append(cell)
        return out


ARM_WHITE = False      # which colour stands on the arm's side of the board: False = black (rank 8 next to the arm)


def square_name(row, col):
    return "abcdefgh"[col] + str(row + 1) if ARM_WHITE else "abcdefgh"[7 - col] + str(8 - row)


def cell_of(square):
    """chess square number -> (row from the arm, column from the arm's left)."""
    if ARM_WHITE:
        return chess.square_rank(square), chess.square_file(square)
    return 7 - chess.square_rank(square), 7 - chess.square_file(square)


def arm_side(view, pic):
    """
    Which colour stands on the arm's side in this picture of the start position: True = white, False = black,
    None = cannot tell. (The two rows next to the arm are compared with the two rows furthest from it: the white
    pieces are the brighter ones.)
    """
    gray = pic.mean(axis=2)
    h, w = gray.shape

    def bright(rows):
        vals = []
        for r in rows:
            for c in range(8):
                for up in (0.35, 0.6, 0.85):
                    x, y = view.point(c + 0.5, r + 0.5, up)
                    x, y = int(round(x)), int(round(y))
                    if 2 <= x < w - 2 and 2 <= y < h - 2:
                        vals.append(float(gray[y - 2:y + 3, x - 2:x + 3].mean()))
        return float(np.mean(vals)) if vals else None
    near, far = bright((0, 1)), bright((6, 7))
    if near is None or far is None or abs(near - far) < 15.0:
        return None
    return near > far


def _blur(img, k):
    """Every pixel becomes the average of the (2k+1) x (2k+1) pixels around it."""
    p = np.pad(img, ((k, k), (k, k), (0, 0)), mode="edge").cumsum(0).cumsum(1)
    p = np.pad(p, ((1, 0), (1, 0), (0, 0)))
    n = 2 * k + 1
    return (p[n:, n:] - p[:-n, n:] - p[n:, :-n] + p[:-n, :-n]) / (n * n)


def changes(view, before, after):
    """
    How much each square changed between two camera pictures: 8 x 8 numbers (0 = nothing).
    Each square is looked at where a piece standing on it shows: a short column above the square's middle.
    Slow changes over a wide area (a shadow, the lamp, the camera's brightness) are taken out first:
    only what changed against its surroundings counts.
    """
    side = np.hypot(*np.subtract(view.point(4, 4), view.point(5, 4)))        # one square in pixels, mid-board
    if getattr(view, "dark", None) is None:
        view.dark = dark_parity(view, before)
    diff = after - before
    diff = diff - _blur(diff, max(6, int(round(0.55 * side))))
    d = _blur(np.abs(diff).mean(axis=2, keepdims=True), 2)[..., 0]
    heights = (0.15, 0.3, 0.45, 0.6, 0.8, 1.0) if view.pose is not None else (0.0,)
    spots = ((0, 0), (0.18, 0), (-0.18, 0), (0, 0.18), (0, -0.18))
    out = np.zeros((8, 8))
    for r in range(8):
        for c in range(8):
            vals = []
            for z in heights:
                for dx, dy in spots:
                    x, y = view.point(c + 0.5 + dx, r + 0.5 + dy, z)
                    xi, yi = int(round(x)), int(round(y))
                    if 0 <= xi < view.w and 0 <= yi < view.h:
                        vals.append(d[yi, xi])
            out[r, c] = float(np.mean(vals)) if len(vals) >= 0.4 * len(heights) * len(spots) else 0.0
    return out


def difference(view, before, after):
    """How much every pixel changed against its surroundings (wide, slow changes like a shadow or the lamp are taken out)."""
    side = np.hypot(*np.subtract(view.point(4, 4), view.point(5, 4)))        # one square in pixels, mid-board
    diff = after - before
    diff = diff - _blur(diff, max(6, int(round(0.55 * side))))
    return _blur(np.abs(diff).mean(axis=2, keepdims=True), 2)[..., 0]


def locate(view, empty, img, guess, base_radius, reach=1.7):
    """
    Where ONE WHITE piece stands on a DARK square of an otherwise empty board, to about a millimetre.
    empty = a picture of the empty board, img = the same with the piece; guess = (col, row) near which it stands
    and base_radius = half the width of its foot, both in squares (see View).
    Returns ((col, row), how many sample points showed the piece) or None if it is not there.

    How: the part of the picture around the guess is laid flat (as if seen from straight above the board).
    Everything that became BRIGHTER is the piece (its shadow became darker and drops out). Seen from the side a
    standing piece is smeared away from the camera, but the edge of its foot nearest the camera is where it
    really touches the board. So: the middle of the piece is one foot-radius behind that nearest edge, on the
    line through the middle of the bright patch.
    """
    if view.pose is None:
        return None
    step = 1.0 / 60.0                                       # half a millimetre on a 30 mm square
    cols = np.arange(guess[0] - reach, guess[0] + reach, step)
    rows = np.arange(guess[1] - reach, guess[1] + reach, step)
    C, Rw = np.meshgrid(cols, rows)
    p = view.H @ np.stack([C.ravel(), Rw.ravel(), np.ones(C.size)])
    xi, yi = np.round(p[0] / p[2]).astype(int), np.round(p[1] / p[2]).astype(int)
    inside = (xi >= 0) & (xi < view.w) & (yi >= 0) & (yi < view.h)
    gain = empty.mean() / max(img.mean(), 1e-6)             # the camera may have changed its brightness a little
    d = np.zeros(C.size, np.float32)
    d[inside] = (img[yi[inside], xi[inside]] * gain - empty[yi[inside], xi[inside]]).mean(axis=1)
    d = _blur(d.reshape(C.shape)[..., None], 1)[..., 0]
    peak = float(np.percentile(d, 99.5))
    if peak < 18.0:
        return None
    mask = d > max(0.4 * peak, 12.0)
    if mask.sum() < 150:
        return None
    # keep the biggest connected bright patch
    todo, patch = mask.copy(), None
    while todo.any():
        seed = tuple(np.argwhere(todo)[0])
        part = np.zeros_like(mask)
        stack = [seed]
        while stack:
            i, j = stack.pop()
            if 0 <= i < mask.shape[0] and 0 <= j < mask.shape[1] and todo[i, j]:
                todo[i, j] = False
                part[i, j] = True
                stack += [(i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1), (i + 1, j + 1), (i - 1, j - 1), (i + 1, j - 1), (i - 1, j + 1)]
        if patch is None or part.sum() > patch.sum():
            patch = part
    if patch.sum() < 150:
        return None
    pc, pr = C[patch], Rw[patch]
    away = np.array([pc.mean() - view.cam[0], pr.mean() - view.cam[1]])
    away /= np.linalg.norm(away)
    side = np.array([-away[1], away[0]])
    t = pc * away[0] + pr * away[1]                         # how far from the camera
    l = pc * side[0] + pr * side[1]                         # sideways
    t0 = float(np.percentile(t, 1.0))
    foot = t < t0 + 1.2 * base_radius                       # the part of the patch that is the foot itself
    l0 = float((l[foot].min() + l[foot].max()) / 2.0)
    centre = (t0 + base_radius) * away + l0 * side
    return (float(centre[0]), float(centre[1])), int(patch.sum())


def occupancy(view, empty, img, level=9.0):
    """
    Which squares have a piece on them, from a picture of the EMPTY board and a picture of the board now.
    Returns ({square name: "w" or "b"}, {square name: how strongly it differs from empty}).
    It can tell a white piece from a black one, but not which kind of piece it is.

    A square is judged by the far half of its own floor, where the body of a piece standing on it shows.
    A piece on the square in front (nearer the camera) does not reach that far unless it is very tall.
    """
    d = difference(view, empty, img)
    lum = img.mean(axis=2)
    base = empty.mean(axis=2)
    heights = (0.5, 0.65, 0.8, 0.95) if view.pose is not None else (0.0,)
    spots = ((0, 0), (0.15, 0), (-0.15, 0), (0, 0.15), (0, -0.15))
    floor = []
    for r in range(8):
        for c in range(8):
            x, y = view.point(c + 0.5, r + 0.5)
            if 0 <= int(y) < view.h and 0 <= int(x) < view.w:
                floor.append(base[int(y), int(x)])
    middle = (np.percentile(floor, 85) + np.percentile(floor, 15)) / 2.0 if floor else 128.0     # between a light and a dark square
    seen, strength = {}, {}
    for r in range(8):
        for c in range(8):
            vals, lums = [], []
            for z in heights:
                for dx, dy in spots:
                    x, y = view.point(c + 0.5 + dx, r + 0.5 + dy, z)
                    xi, yi = int(round(x)), int(round(y))
                    if 0 <= xi < view.w and 0 <= yi < view.h:
                        vals.append(d[yi, xi])
                        lums.append(lum[yi, xi])
            name = square_name(r, c)
            strength[name] = float(np.mean(vals)) if len(vals) >= 0.5 * len(heights) * len(spots) else 0.0
            if strength[name] >= level:
                seen[name] = "w" if float(np.mean(lums)) > middle else "b"
    return seen, strength


def touched(board, move):
    """The squares whose contents change when this move is played."""
    sq = {move.from_square, move.to_square}
    if board.is_castling(move):
        rank = chess.square_rank(move.from_square)
        kingside = chess.square_file(move.to_square) > chess.square_file(move.from_square)
        sq |= {chess.square(7 if kingside else 0, rank), chess.square(5 if kingside else 3, rank)}
    if board.is_en_passant(move):
        sq.add(chess.square(chess.square_file(move.to_square), chess.square_rank(move.from_square)))
    return sq


def dark_parity(view, pic):
    """
    Which squares are the dark ones, measured in the picture: 0 = a1 is dark (as a chess board lies), 1 = the board
    lies a quarter turned, so that a1 is light. Looked at on the four middle ranks, which are mostly empty.
    """
    grey, light = pic.mean(axis=2), {0: [], 1: []}
    for sq in chess.SQUARES:
        if 2 <= chess.square_rank(sq) <= 5:
            r, c = cell_of(sq)
            x, y = view.point(c + 0.5, r + 0.5, 0.0)
            xi, yi = int(round(x)), int(round(y))
            if 3 <= xi < view.w - 3 and 3 <= yi < view.h - 3:
                light[(chess.square_file(sq) + chess.square_rank(sq)) % 2].append(float(grey[yi - 2:yi + 3, xi - 2:xi + 3].mean()))
    if not light[0] or not light[1]:
        return 0
    return 0 if np.mean(light[0]) <= np.mean(light[1]) else 1


def clearly_seen(board, move, square, dark=0):
    """
    Does the look of this square change clearly when the move is made? Not when a black piece comes to, or leaves,
    a dark square (and no white piece is involved there): black on black hardly shows in the camera's picture.
    """
    was = board.piece_at(square)
    board.push(move)
    now = board.piece_at(square)
    board.pop()
    if (was is not None and was.color) or (now is not None and now.color):
        return True
    return (chess.square_file(square) + chess.square_rank(square)) % 2 != dark


def read_move(board, change, view=None):
    """
    Which legal move explains the changed squares best. Returns (move, how sure 0-1, noise level); move None if nothing moved.
    The camera looks from the side, so a piece that comes or goes also changes the look of the squares behind it.
    Every legal move is therefore scored like this: its own squares must have changed (that counts for it), and
    every other changed square that is not just behind one of them counts against it.
    sure: 1 = every square of the move was seen to change and no other move fits; 0.6 = no other move fits, but a
    square of the move did not show (a black piece on a dark square): ask, do not take it over unasked;
    0.5 = another move fits nearly as well; 0.2 = only part of the move was seen.
    """
    noise = max(3.0 * float(np.median(change)), 4.0)
    if change.max() < noise:
        return None, 0.0, noise
    over = np.maximum(change - noise, 0.0)
    dark = getattr(view, "dark", None) or 0
    strong = max(6.0 * noise, 30.0)                  # a change this big is a piece that came or went, not one that was nudged
    scored = []
    for mv in board.legal_moves:
        if mv.promotion and mv.promotion != chess.QUEEN:
            continue
        squares = touched(board, mv)
        cells = {cell_of(s) for s in squares}
        shadow = {b for c in cells for b in (view.behind(*c) if view is not None else [])} - cells
        # A black piece on a dark square hardly shows: such a square of the move need not have changed. Every other
        # square of the move must have. A capture must show on all its squares: otherwise a piece that was only
        # set straight on its square would pass for having been taken by something standing on a dark square.
        must = board.is_capture(mv)
        clear = [change[cell_of(s)] - noise for s in squares if must or clearly_seen(board, mv, s, dark)]
        faint = [change[cell_of(s)] - noise for s in squares if not (must or clearly_seen(board, mv, s, dark))]
        unexplained = over.sum() - sum(over[c] for c in cells | shadow)
        score = sum(clear) + sum(max(v, 0.0) for v in faint) - UNEXPLAINED * unexplained
        every = all(v > 0 for v in clear + faint)                          # all its squares were seen to change
        whole = every or (bool(clear) and min(clear) > 0)                  # ... or at least all those that show clearly
        firm = every or (whole and min(clear) + noise >= strong)           # (and those changed a lot: no rocking piece)
        scored.append((score, whole, mv, firm, every))
    if not scored:
        return None, 0.0, noise
    whole = sorted((t for t in scored if t[1]), key=lambda t: -t[0])
    if whole and whole[0][0] > 0:
        rival = whole[1][0] if len(whole) > 1 else 0.0
        alone = rival < 0.75 * whole[0][0]
        return whole[0][2], (1.0 if alone and whole[0][4] else 0.6 if alone and whole[0][3] else 0.5), noise
    best = max(scored, key=lambda t: t[0])
    if best[0] <= 0:
        return None, 0.0, noise
    return best[2], 0.2, noise


# ------------------------------------------------------------------ marking the corners
def mark_corners(img, inset=0):
    """Show the picture; the user clicks four corners of the board. Returns them as fractions of the picture, or None."""
    import tkinter as tk
    from PIL import ImageTk
    pil = Image.fromarray(img.astype(np.uint8))
    k = min(1.0, 1150 / pil.width, 640 / pil.height)
    shown = pil.resize((int(pil.width * k), int(pil.height * k)))
    root = tk.Tk()
    root.title("Camera - click the four corners of the board")
    text = tk.StringVar()
    tk.Label(root, textvariable=text, font=("Arial", 13, "bold"), fg="#b00020").pack(pady=4)
    what = ("the outer corner of the playing squares (not of a frame around them)" if inset == 0 else
            "ONE SQUARE IN from each corner: the point where the corner square touches its diagonal neighbour")
    tk.Label(root, text=f"Click {what}. 'Near' is the side next to the arm; left and right as seen standing behind the arm.").pack()
    canvas = tk.Canvas(root, width=shown.width, height=shown.height, cursor="crosshair")
    canvas.pack()
    photo = ImageTk.PhotoImage(shown)
    canvas.create_image(0, 0, image=photo, anchor="nw")
    pts, done = [], [False]

    def prompt():
        text.set(f"Click the {CORNERS[len(pts)]} corner  ({len(pts) + 1} of 4)" if len(pts) < 4
                 else "Good? Press Enter to save - or click 'Start again'")

    def click(e):
        if len(pts) >= 4:
            return
        pts.append((e.x / shown.width, e.y / shown.height))
        canvas.create_oval(e.x - 5, e.y - 5, e.x + 5, e.y + 5, outline="#00e0ff", width=2, tags="m")
        canvas.create_text(e.x + 10, e.y - 10, text=CORNERS[len(pts) - 1].title(), fill="#00e0ff", anchor="w", font=("Arial", 11, "bold"), tags="m")
        if len(pts) == 4:
            canvas.create_polygon(*[v for x, y in pts for v in (x * shown.width, y * shown.height)], outline="#00e0ff", fill="", width=2, tags="m")
        prompt()

    def again():
        pts.clear()
        canvas.delete("m")
        prompt()

    def save(_=None):
        if len(pts) == 4:
            done[0] = True
            root.destroy()

    canvas.bind("<Button-1>", click)
    root.bind("<Return>", save)
    bar = tk.Frame(root)
    bar.pack(pady=4)
    tk.Button(bar, text="Start again", command=again).pack(side="left", padx=6)
    tk.Button(bar, text="Save (Enter)", command=save).pack(side="left", padx=6)
    prompt()
    root.mainloop()
    return pts if done[0] else None


def grid_picture(img, view, change=None, noise=0.0, move=None, path="camera_grid.png"):
    """Save the camera picture with the board's grid drawn on it (and the changed squares, if given)."""
    pil = Image.fromarray(img.astype(np.uint8))
    d = ImageDraw.Draw(pil, "RGBA")
    for k in range(9):
        d.line([view.point(k, 0), view.point(k, 8)], fill=(0, 224, 255, 255), width=2)
        d.line([view.point(0, k), view.point(8, k)], fill=(0, 224, 255, 255), width=2)
    hot = set()
    if move is not None:
        hot = {cell_of(move.from_square), cell_of(move.to_square)}
    for r in range(8):
        for c in range(8):
            name = square_name(r, c)
            strong = change is not None and change[r, c] >= noise
            if (r, c) in hot or strong:
                d.polygon([view.point(c, r), view.point(c + 1, r), view.point(c + 1, r + 1), view.point(c, r + 1)],
                          fill=(255, 40, 40, 110) if (r, c) in hot else (255, 200, 0, 70))
            if change is None and name not in ("a1", "h1", "a8", "h8"):
                continue
            if change is not None and not (strong or (r, c) in hot):
                continue
            x, y = view.point(c + 0.5, r + 0.5)
            label = name if change is None else f"{name} {change[r, c]:.0f}"
            d.text((x - 3 * len(label), y - 6), label, fill=(255, 255, 255, 255), stroke_width=2, stroke_fill=(0, 0, 0, 255))
    full = os.path.join(HERE, path)
    pil.save(full)
    return full


def show(path):
    try:
        os.startfile(path)                                 # Windows: opens it in the picture viewer
    except Exception:
        pass


def keep(img, name):
    Image.fromarray(img.astype(np.uint8)).save(os.path.join(HERE, name), quality=90)


# ------------------------------------------------------------------ the test
def main():
    args = sys.argv[1:]
    url = next((a for a in args if a.startswith("http")), DEFAULT_URL).rstrip("/")
    print(__doc__)
    try:
        first = picture(url, 1)
    except (urllib.error.URLError, OSError) as e:
        raise SystemExit(f"No picture from the camera ({e}).\nIs the arm's program running on the Pi, and does http://localhost:8000 open in the browser?")
    size = (first.shape[1], first.shape[0])
    saved = None
    if os.path.exists(CAM_FILE) and "corners" not in args:
        with open(CAM_FILE) as f:
            saved = json.load(f)
    while saved is None:
        ans = input("Can you see all four corners of the board in the camera picture (on the arm's page)?  Enter = yes | n = no, one is hidden or cut off : ").strip().lower()
        inset = 1 if ans.startswith("n") else 0
        print("A window with the camera picture opens: click the four corners there, as the red text asks.")
        corners = mark_corners(first, inset)
        if corners is None:
            raise SystemExit("No corners marked. Nothing was saved.")
        p = grid_picture(first, View(corners, size, inset))
        show(p)
        ans = input(f"I saved {os.path.basename(p)} and opened it: does the blue grid sit on the squares, with a1, h1, a8, h8 "
                    "written on the right corner squares?  Enter = yes | n = mark again : ").strip().lower()
        if ans.startswith("n"):
            first = picture(url, 1)
        else:
            saved = {"corners": corners, "inset": inset}
            with open(CAM_FILE, "w") as f:
                json.dump(saved, f)
    view = View(saved["corners"], size, saved.get("inset", 0))
    board = chess.Board()
    print("\nSet all the pieces up in the start position. White is on the side away from the arm.")
    input("Arm at rest, hands out of the picture. Press Enter and I take the first picture. ")
    before = picture(url)
    while True:
        side = "WHITE" if board.turn else "BLACK"
        ans = input(f"\nMake one move for {side} by hand, take your hand away, then press Enter  (q = stop, new = pieces back at the start) : ").strip().lower()
        if ans == "q":
            break
        if ans == "new":
            board = chess.Board()
            input("Pieces back in the start position? Press Enter. ")
            before = picture(url)
            continue
        after = picture(url)
        keep(before, "camera_before.jpg")
        keep(after, "camera_after.jpg")
        change = changes(view, before, after)
        move, sure, noise = read_move(board, change, view)
        ranked = sorted(((change[r, c], square_name(r, c)) for r in range(8) for c in range(8)), reverse=True)[:6]
        print("   squares that changed most: " + ",  ".join(f"{n} {v:.0f}" for v, n in ranked) + f"   (below {noise:.0f} counts as nothing)")
        grid_picture(after, view, change, noise, move, "camera_last.png")
        if move is None:
            print("   I saw no move. (Was a piece moved? The picture is saved as camera_last.png)")
            continue
        print(f"   I SAW:  {board.san(move)}   from {chess.square_name(move.from_square)} to {chess.square_name(move.to_square)}"
              f"   ({'sure' if sure > 0.75 else 'two moves look alike' if sure > 0.25 else 'NOT sure: only part of it was seen'})   picture: camera_last.png")
        ans = input("   Correct?  Enter = yes | or type the move that was really made, like e2e4 : ").strip().lower()
        if ans:
            real = None
            try:
                real = chess.Move.from_uci(ans.replace(" ", "").replace("-", ""))
                if real not in board.legal_moves:
                    real = None
            except ValueError:
                pass
            if real is None:
                try:
                    real = board.parse_san(ans)
                except ValueError:
                    print("   I did not understand that move: I keep the one I saw.")
                    real = move
            move = real
        board.push(move)
        before = after
    print("Done.")


if __name__ == "__main__":
    main()


# ------------------------------------------------------------------ is something reaching into the board?
def edge_spots(view):
    """Spots in the picture all round the board, a little outside the playing squares: whatever reaches in crosses them."""
    spots = []
    for out in (0.45, 0.9):
        lo, hi = -out, 8.0 + out
        n = 48
        for k in range(n):
            t = lo + (hi - lo) * k / (n - 1)
            for c, r in ((t, lo), (t, hi), (lo, t), (hi, t)):
                x, y = view.point(c, r, 0.0)
                if 4 <= x < view.w - 4 and 4 <= y < view.h - 4:
                    spots.append((x, y))
    return spots


def edge_change(view, before, after, board=None, move=None):
    """
    How much the strip round the board changed between two pictures: the changes at its spots, biggest first.
    A hand, a sleeve or an arm that reaches over the board always crosses this strip; a piece that was moved does not -
    except that a tall piece standing at the edge shows in front of the strip, so the spots a piece of the move itself
    can cover (seen from the camera) are left out.
    """
    d = difference(view, before, after)
    side = float(np.hypot(*np.subtract(view.point(4, 4), view.point(5, 4))))
    hide = []
    if board is not None and move is not None and view.pose is not None:
        for sq in touched(board, move):
            r, c = cell_of(sq)
            hide += [view.point(c + 0.5, r + 0.5, z) for z in np.linspace(0.0, 2.8, 12)]
    vals = []
    for x, y in edge_spots(view):
        if any((x - hx) ** 2 + (y - hy) ** 2 < (0.75 * side) ** 2 for hx, hy in hide):
            continue
        vals.append(float(d[int(round(y)), int(round(x))]))
    return sorted(vals, reverse=True)


def else_changed(board, move, change, view, noise):
    """
    How much changed on squares that the move does not explain, against how much changed on the move's own squares
    (0 = nothing else changed). A piece that was moved changes its own squares and little else; a hand or a sleeve
    over the board changes a lot more.
    """
    over = np.maximum(change - noise, 0.0)
    cells = {cell_of(s) for s in touched(board, move)}
    shadow = {b for c in cells for b in (view.behind(*c) if view is not None else [])} - cells
    own = sum(over[c] for c in cells)
    other = over.sum() - sum(over[c] for c in cells | shadow)
    return float(other) / max(float(own), 1.0)
