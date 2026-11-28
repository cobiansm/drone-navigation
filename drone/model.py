# Drone model: states, actions, costs
#
# State: (row, col, heading) | heading 0..7, 45° steps:
#   0=E  1=SE  2=S  3=SW  4=W  5=NW  6=N  7=NE
#
# Actions:
#   turn right / left 45°        cost: t_rot
#   move 1 cell (where it faces) cost: t_move (straight) | t_diag (diagonal) | + c_unknown if unknown
#
# Planning assumption: unknown = free (optimistic)
from dataclasses import dataclass

from .scenario import WALL

DIRS = [(0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1)]
DIR_NAMES = ["E", "SE", "S", "SW", "W", "NW", "N", "NE"]


@dataclass
class PlanResult:
    path: list            # states start -> goal | None if no route
    cost: float           # total path cost | math.inf if no route
    expanded: int         # nodes expanded by the search


# Move check: no walls | no diagonal corner cutting (known map)
def can_move(kmap, r, c, h):
    dr, dc = DIRS[h]
    if kmap.state((r + dr, c + dc)) == WALL:
        return False
    if dr and dc and (kmap.state((r, c + dc)) == WALL or kmap.state((r + dr, c)) == WALL):
        return False
    return True


# Successors: [(next_state, cost), ...] | one action each
def neighbors(state, kmap, p):
    r, c, h = state
    result = [((r, c, (h + 1) % 8), p.t_rot),
              ((r, c, (h - 1) % 8), p.t_rot)]
    if can_move(kmap, r, c, h):
        dr, dc = DIRS[h]
        target = (r + dr, c + dc)
        cost = p.t_diag if dr and dc else p.t_move
        if kmap.state(target) is None:
            cost += p.c_unknown
        result.append(((target[0], target[1], h), cost))
    return result


# Step check: b reachable from a with one allowed action
def valid_step(a, b, kmap):
    ra, ca, ha = a
    rb, cb, hb = b
    if (ra, ca) == (rb, cb):
        return hb in ((ha + 1) % 8, (ha - 1) % 8)
    dr, dc = DIRS[ha]
    return hb == ha and (ra + dr, ca + dc) == (rb, cb) and can_move(kmap, ra, ca, ha)


# Real time of one action (no unknown penalty)
def action_time(a, b, p):
    if (a[0], a[1]) == (b[0], b[1]):
        return p.t_rot
    return p.t_diag if a[2] % 2 == 1 else p.t_move


# Planning cost of a path | ValueError on invalid action
def path_cost(path, kmap, p):
    total = 0.0
    for a, b in zip(path, path[1:]):
        for v, cost in neighbors(a, kmap, p):
            if v == b:
                total += cost
                break
        else:
            raise ValueError(f"Invalid action in path: {a} -> {b}")
    return total
