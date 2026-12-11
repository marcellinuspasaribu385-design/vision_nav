#!/usr/bin/env python3
"""A* dengan obstacle dinamis dari perception. Tidak ada data obstacle statis di config."""
import heapq
import math
import numpy as np
import config as C


class Grid:
    def __init__(self):
        self.xmin, self.xmax = -C.FIELD_W / 2.0, C.FIELD_W / 2.0
        self.ymin, self.ymax = -C.FIELD_H / 2.0, C.FIELD_H / 2.0
        self.nx = int(round(C.FIELD_W / C.RES))
        self.ny = int(round(C.FIELD_H / C.RES))
        self.occ = np.zeros((self.ny, self.nx), dtype=bool)
        self._wall_margin()

    def _wall_margin(self):
        clearance = C.ROBOT_SAFE_R + 0.05
        x_lim = C.WALL_INNER - clearance
        y_lim = C.WALL_INNER - clearance
        xs = self.xmin + (np.arange(self.nx) + 0.5) * C.RES
        ys = self.ymin + (np.arange(self.ny) + 0.5) * C.RES
        self.occ[:, (xs < -x_lim) | (xs > x_lim)] = True
        self.occ[(ys < -y_lim) | (ys > y_lim), :] = True

    def reset(self):
        """Reset obstacle dinamis, hanya dinding yang tetap."""
        self.occ[:] = False
        self._wall_margin()

    def to_cell(self, x, y):
        return (int(math.floor((y - self.ymin) / C.RES)),
                int(math.floor((x - self.xmin) / C.RES)))

    def to_xy(self, iy, ix):
        return (self.xmin + (ix + 0.5) * C.RES,
                self.ymin + (iy + 0.5) * C.RES)

    def in_bounds(self, iy, ix):
        return 0 <= iy < self.ny and 0 <= ix < self.nx

    def add_disk(self, x, y, r):
        xs = self.xmin + (np.arange(self.nx) + 0.5) * C.RES
        ys = self.ymin + (np.arange(self.ny) + 0.5) * C.RES
        xx, yy = np.meshgrid(xs, ys)
        self.occ |= (xx - x) ** 2 + (yy - y) ** 2 <= r ** 2

    def add_rect(self, x, y, w, h, margin):
        xs = self.xmin + (np.arange(self.nx) + 0.5) * C.RES
        ys = self.ymin + (np.arange(self.ny) + 0.5) * C.RES
        xx, yy = np.meshgrid(xs, ys)
        dx = np.maximum(np.abs(xx - x) - w / 2.0, 0.0)
        dy = np.maximum(np.abs(yy - y) - h / 2.0, 0.0)
        self.occ |= dx ** 2 + dy ** 2 <= margin ** 2

    def build_from_perception(self, perception):
        """Bangun ulang occupancy dari memori persepsi."""
        self.reset()
        # balok gerbang yang diingat navigator
        for p in perception.buoys:
            self.add_disk(*p, C.BUOY_RADIUS + C.GATE_BUOY_INFLATE)

    def free(self, x, y):
        iy, ix = self.to_cell(x, y)
        return self.in_bounds(iy, ix) and not self.occ[iy, ix]


def astar(grid, start, goal):
    s = grid.to_cell(*start)
    g = grid.to_cell(*goal)
    if not grid.in_bounds(*s) or not grid.in_bounds(*g):
        raise ValueError(f"start/goal di luar field: {start} -> {goal}")
    if grid.occ[s]:
        raise ValueError(f"start di rintangan: {start}")
    # cari goal free terdekat jika goal di obstacle (biasanya target = titik dekat obstacle)
    if grid.occ[g]:
        best, best_d = None, float('inf')
        for dy in range(-4, 5):
            for dx in range(-4, 5):
                niy, nix = g[0] + dy, g[1] + dx
                if not grid.in_bounds(niy, nix) or grid.occ[niy, nix]:
                    continue
                d = dy * dy + dx * dx
                if d < best_d:
                    best_d, best = d, (niy, nix)
        if best is None:
            raise ValueError(f"goal di rintangan, tidak ada free cell dekat: {goal}")
        g = best

    moves = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
             (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]

    def h(c):
        return math.hypot(c[0] - g[0], c[1] - g[1])

    openq = [(h(s), 0.0, s)]
    came = {s: None}
    cost = {s: 0.0}
    while openq:
        _, c0, cur = heapq.heappop(openq)
        if cur == g:
            break
        if c0 > cost.get(cur, math.inf):
            continue
        for dy, dx, w in moves:
            nxt = (cur[0] + dy, cur[1] + dx)
            if not grid.in_bounds(*nxt) or grid.occ[nxt]:
                continue
            if dy and dx:
                if grid.occ[cur[0] + dy, cur[1]] or grid.occ[cur[0], cur[1] + dx]:
                    continue
            nc = c0 + w
            if nc < cost.get(nxt, math.inf):
                cost[nxt] = nc
                came[nxt] = cur
                heapq.heappush(openq, (nc + h(nxt), nc, nxt))

    if g not in came:
        raise RuntimeError(f"A* gagal: {start} -> {goal}")

    cells = []
    cur = g
    while cur is not None:
        cells.append(cur)
        cur = came[cur]
    pts = [grid.to_xy(*c) for c in reversed(cells)]
    pts[0] = start
    pts[-1] = goal
    return pts


def shortcut(grid, pts):
    if len(pts) <= 2:
        return list(pts)
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not grid.line_free(pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def _line_free(grid, a, b):
    d = math.dist(a, b)
    n = max(2, int(math.ceil(d / (C.RES * 0.4))))
    for i in range(n + 1):
        t = i / n
        if not grid.free(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t):
            return False
    return True


Grid.line_free = _line_free


def thetastar(grid, start, goal):
    """Theta*: seperti A*, tetapi boleh menyambung langsung ke parent bila garis bebas."""
    s, g = grid.to_cell(*start), grid.to_cell(*goal)
    if not (grid.in_bounds(*s) and grid.in_bounds(*g)) or grid.occ[s] or grid.occ[g]:
        raise ValueError(f"start/goal tidak bebas: {start} -> {goal}")
    came, cost, done = {s: s}, {s: 0.0}, set()
    openq = [(math.dist(s, g), s)]
    while openq:
        _, cur = heapq.heappop(openq)
        if cur == g:
            break
        if cur in done:
            continue
        done.add(cur)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                n = (cur[0] + dy, cur[1] + dx)
                if (not dy and not dx) or not grid.in_bounds(*n) or grid.occ[n] or n in done:
                    continue
                par = came[cur]
                if not _line_free(grid, grid.to_xy(*par), grid.to_xy(*n)):
                    par = cur
                    if dy and dx and (grid.occ[cur[0] + dy, cur[1]] or grid.occ[cur[0], cur[1] + dx]):
                        continue
                c = cost[par] + math.dist(par, n)
                if c < cost.get(n, math.inf):
                    cost[n], came[n] = c, par
                    heapq.heappush(openq, (c + math.dist(n, g), n))
    if g not in came:
        raise RuntimeError(f"Theta* gagal: {start} -> {goal}")
    cells = [g]
    while cells[-1] != s:
        cells.append(came[cells[-1]])
    pts = [grid.to_xy(*c) for c in reversed(cells)]
    pts[0], pts[-1] = start, goal
    return pts


def resample(pts, step=0.10):
    if not pts:
        return np.empty((0, 2))
    out = [tuple(pts[0])]
    for a, b in zip(pts[:-1], pts[1:]):
        d = math.dist(a, b)
        n = max(1, int(math.ceil(d / step)))
        for k in range(1, n + 1):
            t = k / n
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    return np.asarray(out, dtype=float)