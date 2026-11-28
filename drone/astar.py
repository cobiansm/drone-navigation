# =====================================================================
#   YOUR PART: A* algorithm
# =====================================================================
#
# Implement `heuristic` and `a_star`. Simulation, dashboard and tests already use them.
#
# CONTRACT
# --------
# a_star(kmap, start, goal, p) -> PlanResult
#
#   kmap    KnownMap | kmap.state((r, c)) -> FREE, WALL or None (unknown) | outside = WALL
#   start   drone state (row, col, heading) | heading 0..7
#   goal    cell (row, col) | any heading counts as arrived
#           hidden goal mode: before the goal is seen, this is the chosen frontier (same for A*)
#   p       Params: p.t_rot, p.t_move, p.t_diag, p.c_unknown, ...
#
#   Returns PlanResult(path, cost, expanded):
#     path      states from `start` to a state on `goal`, both included
#               each consecutive pair = ONE action (turn 45° or move 1 cell)
#               start already on goal: [start] | no route: None
#     cost      sum of action costs | math.inf if no route
#     expanded  states popped from the priority queue and expanded
#
# heuristic(state, goal, p) -> float
#
#   Estimated cost from `state` to `goal`. Must be ADMISSIBLE (never above the real cost)
#   for A* to return the optimum. a_star must call THIS function by name: tests replace
#   it with 0 to check that your result is optimal.
#
# AVAILABLE (drone/model.py)
# --------------------------
#   neighbors(state, kmap, p) -> [(next_state, cost), ...]
#       Possible actions and their costs. Rules already applied: no walls, no corner
#       cutting, unknown = free (+ p.c_unknown).
#   Priority queue: `heapq` (as in Prim / Dijkstra in class).
#
# HOW TO TEST
# -----------
#   py -m unittest tests.test_astar -v
#   py main.py   (select "A* (own)" in the dashboard)
import heapq      # noqa: F401  (priority queue)
import math       # noqa: F401

from .model import PlanResult, neighbors  # noqa: F401


def heuristic(state, goal, p):
    raise NotImplementedError("Implement the heuristic in drone/astar.py")


def a_star(kmap, start, goal, p):
    raise NotImplementedError("Implement A* in drone/astar.py")
