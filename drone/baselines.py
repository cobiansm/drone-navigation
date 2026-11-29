# Baseline planners: uninformed search over cells
# BFS: fewest cells (shortest in cells, not in time) | DFS: first route found (brute force, no optimality)
# Both ignore heading + costs -> turns inserted afterwards -> real cost computed with path_cost
import math
from collections import deque

from .model import DIRS, PlanResult, can_move, path_cost


# Grid as an implicit graph | replaces the adjacency matrix row: graph[current][i] == True
# Neighbors of a cell: the 8 surrounding cells the drone can move to (no walls, no corner cutting)
def cell_neighbors(kmap, cell):
    r, c = cell
    result = []
    for h in range(8):
        if can_move(kmap, r, c, h):
            result.append((r + DIRS[h][0], c + DIRS[h][1]))
    return result


# Route from parents: end -> ... -> start, then reversed
def _route(parent, end):
    path = []
    current = end
    while current is not None:
        path.append(current)
        current = parent[current]
    return path[::-1]


# BFS (queue, FIFO) | parent dict = visited + where each cell came from | mark when enqueued
# Returns (found, path of cells, expanded)
def BFS(kmap, start, end):
    parent = {start: None}
    queue = deque([start])
    expanded = 0
    while queue:
        current = queue.popleft()
        expanded += 1
        if current == end:
            return True, _route(parent, end), expanded
        for i in cell_neighbors(kmap, current):
            if i not in parent:
                parent[i] = current
                queue.append(i)
    return False, [], expanded


# DFS (stack, LIFO) | stack holds (cell, cell it came from) | mark when popped (true DFS order)
# Returns (found, path of cells, expanded)
def DFS(kmap, start, end):
    parent = {}
    stack = [(start, None)]
    expanded = 0
    while stack:
        current, came_from = stack.pop()
        if current in parent:                       # already visited
            continue
        parent[current] = came_from
        expanded += 1
        if current == end:
            return True, _route(parent, end), expanded
        for i in cell_neighbors(kmap, current):
            if i not in parent:
                stack.append((i, current))
    return False, [], expanded


# Cells -> drone states: before each move, turn 45° at a time the short way
def add_turns(start, cells):
    path = [start]
    r, c, h = start
    for nr, nc in cells[1:]:
        d = DIRS.index((nr - r, nc - c))
        while h != d:
            h = (h + 1) % 8 if (d - h) % 8 <= 4 else (h - 1) % 8
            path.append((r, c, h))
        r, c = nr, nc
        path.append((r, c, h))
    return path


# Planner contract (same as a_star): (kmap, start state, goal cell, params) -> PlanResult
def _cell_planner(search, kmap, start, goal, p):
    found, cells, expanded = search(kmap, (start[0], start[1]), tuple(goal))
    if not found:
        return PlanResult(None, math.inf, expanded)
    path = add_turns(start, cells)
    return PlanResult(path, path_cost(path, kmap, p), expanded)


def bfs_2d(kmap, start, goal, p):
    return _cell_planner(BFS, kmap, start, goal, p)


def dfs_2d(kmap, start, goal, p):
    return _cell_planner(DFS, kmap, start, goal, p)


# Reachability: any route start cell -> goal on this map
def reachable(kmap, start, goal):
    return BFS(kmap, tuple(start), tuple(goal))[0]
