# Real world: walls, goal, drone start pose | editable | JSON
# Limits: 1 drone, 1 goal (lists kept for future multi-drone)
import json
import random
from dataclasses import dataclass, field

FREE, WALL = 0, 1
MAX_DRONES = 1
MAX_GOALS = 1

# Grid: square, size x size | 25x25 max: GUI smooth + Webots export small (row-merged boxes)
SIZE_MIN, SIZE_MAX = 7, 25


@dataclass
class Scenario:
    cells: list                                   # cells[r][c] = FREE | WALL
    goals: list = field(default_factory=list)     # [(r, c)]
    drones: list = field(default_factory=list)    # [(r, c, heading)]

    @property
    def rows(self):
        return len(self.cells)

    @property
    def cols(self):
        return len(self.cells[0])

    def inside(self, r, c):
        return 0 <= r < self.rows and 0 <= c < self.cols

    def is_border(self, r, c):
        return r in (0, self.rows - 1) or c in (0, self.cols - 1)

    # Outside grid = wall
    def is_wall(self, r, c):
        return not self.inside(r, c) or self.cells[r][c] == WALL

    def _occupied(self, r, c):
        return (r, c) in self.goals or any((d[0], d[1]) == (r, c) for d in self.drones)

    # Edit: walls (border fixed, goal/drone cells protected)
    def add_wall(self, r, c):
        if self.inside(r, c) and not self.is_border(r, c) and not self._occupied(r, c):
            self.cells[r][c] = WALL

    def remove_wall(self, r, c):
        if self.inside(r, c) and not self.is_border(r, c):
            self.cells[r][c] = FREE

    # Edit: goal | click elsewhere: move | click on goal: remove
    def toggle_goal(self, r, c):
        if self.is_wall(r, c):
            return
        if (r, c) in self.goals:
            self.goals.remove((r, c))
        else:
            self.goals = (self.goals + [(r, c)])[-MAX_GOALS:]

    # Edit: drone | click elsewhere: move (keep heading) | click on drone: rotate 45°
    def place_drone(self, r, c):
        if self.is_wall(r, c):
            return
        for i, (dr, dc, h) in enumerate(self.drones):
            if (dr, dc) == (r, c):
                self.drones[i] = (r, c, (h + 1) % 8)
                return
        h = self.drones[-1][2] if self.drones else 0
        self.drones = (self.drones + [(r, c, h)])[-MAX_DRONES:]

    # Edit: remove | priority: drone > goal > wall
    def remove_at(self, r, c):
        for i, d in enumerate(self.drones):
            if (d[0], d[1]) == (r, c):
                del self.drones[i]
                return
        if (r, c) in self.goals:
            self.goals.remove((r, c))
            return
        self.remove_wall(r, c)

    # Copy / JSON
    def copy(self):
        return Scenario([row[:] for row in self.cells], list(self.goals), list(self.drones))

    def to_dict(self):
        return {"cells": self.cells,
                "goals": [list(g) for g in self.goals],
                "drones": [list(d) for d in self.drones]}

    # Size check: square grid, SIZE_MIN..SIZE_MAX
    @classmethod
    def from_dict(cls, data):
        rows, cols = len(data["cells"]), len(data["cells"][0])
        if rows != cols or not SIZE_MIN <= rows <= SIZE_MAX:
            raise ValueError(f"Scenario is {rows}x{cols}; it must be square, from "
                             f"{SIZE_MIN}x{SIZE_MIN} to {SIZE_MAX}x{SIZE_MAX}.")
        return cls([list(row) for row in data["cells"]],
                   [tuple(g) for g in data["goals"]][:MAX_GOALS],
                   [tuple(d) for d in data["drones"]][:MAX_DRONES])

    def save(self, path, params=None):
        data = {"scenario": self.to_dict()}
        if params is not None:
            data["params"] = params.to_dict()
        with open(path, "w", encoding="utf-8") as f:
            json.dump(data, f)

    # Returns: (scenario, params dict | None)
    @classmethod
    def load(cls, path):
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        return cls.from_dict(data["scenario"]), data.get("params")


# Generators
def _bordered(rows, cols, fill):
    return [[WALL if r in (0, rows - 1) or c in (0, cols - 1) else fill
             for c in range(cols)] for r in range(rows)]


def _random(rows, cols, density, rnd):
    cells = _bordered(rows, cols, FREE)
    for r in range(1, rows - 1):
        for c in range(1, cols - 1):
            if rnd.random() < density:
                cells[r][c] = WALL
    return cells


# Maze: randomized Kruskal | union-find (path halving) | perfect maze
def _maze(rows, cols, rnd):
    cells = _bordered(rows, cols, WALL)
    nodes = [(r, c) for r in range(1, rows - 1, 2) for c in range(1, cols - 1, 2)]
    for r, c in nodes:
        cells[r][c] = FREE
    edges = []
    for r, c in nodes:
        if r + 2 < rows - 1:
            edges.append(((r, c), (r + 2, c)))
        if c + 2 < cols - 1:
            edges.append(((r, c), (r, c + 2)))
    rnd.shuffle(edges)
    leader = {n: n for n in nodes}

    def find(x):
        while leader[x] != x:
            leader[x] = leader[leader[x]]
            x = leader[x]
        return x

    for a, b in edges:
        la, lb = find(a), find(b)
        if la != lb:
            leader[lb] = la
            cells[(a[0] + b[0]) // 2][(a[1] + b[1]) // 2] = FREE
    return cells


# Generate: square, size clamped | drone near top-left | goal near bottom-right
def generate(kind, size, density=0.25, seed=0):
    rows = cols = max(SIZE_MIN, min(SIZE_MAX, int(size)))
    rnd = random.Random(seed)
    if kind == "maze":
        cells = _maze(rows, cols, rnd)
    elif kind == "empty":
        cells = _bordered(rows, cols, FREE)
    else:
        cells = _random(rows, cols, density, rnd)

    free = [(r, c) for r in range(rows) for c in range(cols) if cells[r][c] == FREE]
    if not free:                                   # saturated map: open one cell
        cells[1][1] = FREE
        free = [(1, 1)]
    free.sort(key=lambda p: (p[0] + p[1], p[0]))
    drones = [(r, c, 0) for r, c in free[:MAX_DRONES]]
    goal = min(free, key=lambda p: abs(p[0] - (rows - 2)) + abs(p[1] - (cols - 2)))
    goals = [] if any((d[0], d[1]) == goal for d in drones) else [goal]
    return Scenario(cells, goals, drones)


def from_params(p):
    return generate(p.map_type, p.size, p.density, p.seed)
