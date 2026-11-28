# Baseline planners (not the own algorithm)
import math
from collections import deque

from .model import DIRS, PlanResult, can_move, path_cost


# BFS over cells: fewest cells | ignores turns + costs | turns inserted afterwards
def bfs_2d(kmap, start, goal, p):
    r0, c0, h0 = start
    goal = tuple(goal)
    if (r0, c0) == goal:
        return PlanResult([start], 0.0, 0)
    parent = {(r0, c0): None}
    queue = deque([(r0, c0)])
    expanded = 0
    while queue:
        r, c = queue.popleft()
        expanded += 1
        if (r, c) == goal:
            break
        for h in range(8):
            if can_move(kmap, r, c, h):
                n = (r + DIRS[h][0], c + DIRS[h][1])
                if n not in parent:
                    parent[n] = (r, c)
                    queue.append(n)
    if goal not in parent:
        return PlanResult(None, math.inf, expanded)

    cells = []
    cur = goal
    while cur is not None:
        cells.append(cur)
        cur = parent[cur]
    cells.reverse()

    path = [start]
    r, c, h = start
    for nr, nc in cells[1:]:
        d = DIRS.index((nr - r, nc - c))
        while h != d:                                   # turn the short way
            h = (h + 1) % 8 if (d - h) % 8 <= 4 else (h - 1) % 8
            path.append((r, c, h))
        r, c = nr, nc
        path.append((r, c, h))
    return PlanResult(path, path_cost(path, kmap, p), expanded)


# Reachability: any route start cell -> goal on this map
def reachable(kmap, start, goal):
    class _Unit:
        t_rot = t_move = t_diag = 1.0
        c_unknown = 0.0
    return bfs_2d(kmap, (start[0], start[1], 0), goal, _Unit()).path is not None
