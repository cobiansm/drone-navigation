# Frontier exploration (hidden goal mode)
# Frontier: known FREE cell with an unknown 4-neighbor | visiting one always reveals something
# Greedy rule: closest frontier via known cells (BFS) | tie: smallest turn
import math
from collections import deque

from .model import DIRS, can_move
from .scenario import FREE

NEIGHBORS_4 = [(0, 1), (1, 0), (0, -1), (-1, 0)]


def is_frontier(kmap, cell):
    if kmap.state(cell) != FREE:
        return False
    for dr, dc in NEIGHBORS_4:
        n = (cell[0] + dr, cell[1] + dc)
        if kmap.inside(n) and kmap.state(n) is None:
            return True
    return False


# All frontiers (drawing)
def frontiers(kmap):
    return [cell for cell, value in kmap.cells.items() if value == FREE and is_frontier(kmap, cell)]


# Greedy target: fewest steps through known free cells | tie: least turning | None if none left
def nearest_frontier(kmap, state, discarded=()):
    r0, c0, h0 = state
    start = (r0, c0)
    dist = {start: 0}
    queue = deque([start])
    candidates = []
    best = None
    while queue:
        cell = queue.popleft()
        d = dist[cell]
        if best is not None and d > best:
            break                                   # no frontier this close anymore
        if cell != start and cell not in discarded and is_frontier(kmap, cell):
            best = d
            candidates.append(cell)
            continue
        for h in range(8):
            if can_move(kmap, cell[0], cell[1], h):
                n = (cell[0] + DIRS[h][0], cell[1] + DIRS[h][1])
                if n not in dist and kmap.state(n) == FREE:
                    dist[n] = d + 1
                    queue.append(n)
    if not candidates:
        return None

    heading = math.atan2(*DIRS[h0])

    def turn(cell):
        angle = math.atan2(cell[0] - r0, cell[1] - c0)
        return abs((angle - heading + math.pi) % (2 * math.pi) - math.pi)

    return min(candidates, key=lambda cell: (turn(cell), cell))
