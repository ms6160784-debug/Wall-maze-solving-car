"""maze_map.py - turns the wall mask into a grid, finds start / finish and the shortest path.

Pure numpy / Python (no OpenCV, no network), so it can be tested on synthetic images.

Grid conventions
  cell (r, c): r = row from the top, c = column from the left.   directions: 0 N, 1 E, 2 S, 3 W
  h_walls[r][c]  (rows+1 x cols) : wall on the TOP edge of cell (r, c)  (r = rows -> bottom outer wall)
  v_walls[r][c]  (rows x cols+1) : wall on the LEFT edge of cell (r, c) (c = cols -> right outer wall)
Start = the single open gap in the top outer wall, finish = the single open gap in the bottom wall.
"""
import json
import math
from collections import deque
from typing import List, Optional, Tuple

import numpy as np

import config

DIRS = [(-1, 0), (0, 1), (1, 0), (0, -1)]


# ------------------------------------------------------------------ sampling the mask
def _coverage(mask, valid, x0, x1, y0, y1, along_x):
    """Share of the strip's length that has wall colour anywhere across the strip's width.
    NaN if too little of the strip is visible (e.g. the car covers it)."""
    h, w = mask.shape
    x0, x1 = max(0, int(round(x0))), min(w, int(round(x1)))
    y0, y1 = max(0, int(round(y0))), min(h, int(round(y1)))
    if x1 - x0 < 2 or y1 - y0 < 1:
        return math.nan
    wall = mask[y0:y1, x0:x1] > 0
    ok = valid[y0:y1, x0:x1] > 0
    axis = 0 if along_x else 1                      # collapse the width, keep the length
    seen = ok.any(axis=axis)
    if seen.mean() < 0.6:
        return math.nan
    hit = (wall & ok).any(axis=axis)
    return float(hit[seen].mean())


def edge_fractions(wall_mask, valid):
    """Wall coverage of every grid edge. Returns (hf, vf): hf (rows+1, cols), vf (rows, cols+1)."""
    cols, rows = config.MAZE_COLS, config.MAZE_ROWS
    cp, mp = config.CELL_PX, config.MARGIN_PX
    n = np.array(config.nadir_px())
    H, hw = config.CAM_HEIGHT_CM, config.WALL_HEIGHT_CM
    f_mid = f_top = 1.0
    if H > hw > 0:                                   # camera lean correction
        f_mid = 1.0 / (1.0 - hw / (2.0 * H))
        f_top = 1.0 / (1.0 - hw / H)
    band = config.EDGE_BAND_CM * config.PX_PER_CM
    inset = cp * config.EDGE_INSET_FRAC

    def strip(px, py, along_x):
        """Sampling box around the edge's centre (px, py) with the lean shift and widening applied."""
        sx, sy = (px - n[0]) * (f_mid - 1.0), (py - n[1]) * (f_mid - 1.0)
        cx, cy = px + sx, py + sy
        half_len = cp / 2.0 - inset
        if along_x:
            half_w = band + abs(py - n[1]) * (f_top - 1.0) / 2.0
            return cx - half_len, cx + half_len, cy - half_w, cy + half_w
        half_w = band + abs(px - n[0]) * (f_top - 1.0) / 2.0
        return cx - half_w, cx + half_w, cy - half_len, cy + half_len

    hf = np.full((rows + 1, cols), math.nan)
    vf = np.full((rows, cols + 1), math.nan)
    for r in range(rows + 1):
        for c in range(cols):
            x0, x1, y0, y1 = strip(mp + (c + 0.5) * cp, mp + r * cp, True)
            hf[r, c] = _coverage(wall_mask, valid, x0, x1, y0, y1, True)
    for r in range(rows):
        for c in range(cols + 1):
            x0, x1, y0, y1 = strip(mp + c * cp, mp + (r + 0.5) * cp, False)
            vf[r, c] = _coverage(wall_mask, valid, x0, x1, y0, y1, False)
    return hf, vf


# ------------------------------------------------------------------ the map
class MazeMap:
    def __init__(self, cols, rows, h_walls, v_walls):
        self.cols, self.rows = cols, rows
        self.h = np.array(h_walls, bool)
        self.v = np.array(v_walls, bool)
        self.problems: List[str] = []
        top_gaps = [c for c in range(cols) if not self.h[0, c]]
        bottom_gaps = [c for c in range(cols) if not self.h[rows, c]]
        self.start: Optional[Tuple[int, int]] = (0, top_gaps[0]) if len(top_gaps) == 1 else None
        self.finish: Optional[Tuple[int, int]] = (rows - 1, bottom_gaps[0]) if len(bottom_gaps) == 1 else None
        if self.start is None:
            self.problems.append(f"expected 1 gap in the top wall, found {len(top_gaps)}")
        if self.finish is None:
            self.problems.append(f"expected 1 gap in the bottom wall, found {len(bottom_gaps)}")
        if self.v[:, 0].sum() < rows * 0.8 or self.v[:, cols].sum() < rows * 0.8:
            self.problems.append("left or right outer wall is mostly missing (calibration? wall colour?)")

    # ---- walls / neighbours
    def wall(self, r, c, d):
        if d == 0:
            return bool(self.h[r, c])
        if d == 2:
            return bool(self.h[r + 1, c])
        if d == 3:
            return bool(self.v[r, c])
        return bool(self.v[r, c + 1])

    def open_neighbours(self, cell):
        r, c = cell
        out = []
        for d, (dr, dc) in enumerate(DIRS):
            nr, nc = r + dr, c + dc
            if 0 <= nr < self.rows and 0 <= nc < self.cols and not self.wall(r, c, d):
                out.append((nr, nc))
        return out

    # ---- shortest path
    def shortest_path(self, start=None, goal=None):
        start, goal = start or self.start, goal or self.finish
        if start is None or goal is None:
            return None
        prev = {start: None}
        queue = deque([start])
        while queue:
            cell = queue.popleft()
            if cell == goal:
                break
            for nxt in self.open_neighbours(cell):
                if nxt not in prev:
                    prev[nxt] = cell
                    queue.append(nxt)
        if goal not in prev:
            return None
        path, cur = [], goal
        while cur is not None:
            path.append(cur)
            cur = prev[cur]
        return path[::-1]

    # ---- geometry in cm (map coordinates, margin included)
    def cell_centre_cm(self, cell):
        cp, mp, k = config.CELL_PX, config.MARGIN_PX, config.PX_PER_CM
        return ((mp + (cell[1] + 0.5) * cp) / k, (mp + (cell[0] + 0.5) * cp) / k)

    def cell_of_cm(self, x_cm, y_cm):
        cp, mp, k = config.CELL_PX, config.MARGIN_PX, config.PX_PER_CM
        c = int(math.floor((x_cm * k - mp) / cp))
        r = int(math.floor((y_cm * k - mp) / cp))
        return r, c

    def waypoints_cm(self, path):
        """Corner points of the route: one cell above the start, every turn, one cell below the finish."""
        if not path:
            return []
        s, f = self.cell_centre_cm(path[0]), self.cell_centre_cm(path[-1])
        cell = config.CELL_PX / config.PX_PER_CM
        pts = [(s[0], s[1] - cell)] + [self.cell_centre_cm(c) for c in path] + [(f[0], f[1] + cell)]
        out = [pts[0]]
        for i in range(1, len(pts) - 1):                       # keep only real corners
            a, b, c = out[-1], pts[i], pts[i + 1]
            cross = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
            if abs(cross) > 1e-6:
                out.append(b)
        out.append(pts[-1])
        return out

    # ---- text / files
    def ascii(self, path=None):
        on_path = set(path or [])
        lines = []
        for r in range(self.rows + 1):
            lines.append("".join("+" + ("--" if self.h[r, c] else "  ") for c in range(self.cols)) + "+")
            if r == self.rows:
                break
            row = ""
            for c in range(self.cols + 1):
                row += "|" if self.v[r, c] else " "
                if c < self.cols:
                    row += " *" if (r, c) in on_path else "  "
            lines.append(row)
        return "\n".join(lines)

    def save(self, filename):
        with open(filename, "w") as f:
            json.dump({"cols": self.cols, "rows": self.rows, "h": self.h.astype(int).tolist(),
                       "v": self.v.astype(int).tolist()}, f)

    @staticmethod
    def load(filename):
        with open(filename) as f:
            d = json.load(f)
        return MazeMap(d["cols"], d["rows"], d["h"], d["v"])


# ------------------------------------------------------------------ scanning over several frames
class Scanner:
    def __init__(self, frames=None):
        self.need = frames or config.SCAN_FRAMES
        self.hs, self.vs = [], []
        self._mask_sum = None

    @property
    def done(self):
        return len(self.hs) >= self.need

    def add(self, wall_mask, valid):
        hf, vf = edge_fractions(wall_mask, valid)
        self.hs.append(hf)
        self.vs.append(vf)
        m = wall_mask.astype(np.float32)
        self._mask_sum = m if self._mask_sum is None else self._mask_sum + m

    def reference_mask(self):
        """Average wall picture of the scan (uint8): the reference for the automatic re-calibration."""
        return (self._mask_sum / max(1, len(self.hs))).astype(np.uint8)

    def result(self):
        """(MazeMap or None, message)."""
        def avg(stack):
            arr = np.stack(stack)
            known = ~np.isnan(arr)
            total = np.where(known, arr, 0).sum(axis=0)
            count = known.sum(axis=0)
            with np.errstate(invalid="ignore", divide="ignore"):
                return np.where(count > 0, total / np.maximum(count, 1), math.nan)
        hf, vf = avg(self.hs), avg(self.vs)
        unknown = int(np.isnan(hf).sum() + np.isnan(vf).sum())
        if unknown:
            return None, (f"{unknown} wall positions are hidden (is the car inside the maze? "
                          f"is the maze fully inside the picture?). Move the car out and scan again.")
        mm = MazeMap(config.MAZE_COLS, config.MAZE_ROWS,
                     hf >= config.EDGE_WALL_COVERAGE, vf >= config.EDGE_WALL_COVERAGE)
        if mm.problems:
            return mm, "PROBLEM: " + "; ".join(mm.problems)
        path = mm.shortest_path()
        if path is None:
            return mm, "PROBLEM: no route from the start to the finish (a wall too many? check the Wall mask)"
        return mm, f"OK: shortest route is {len(path)} cells"
