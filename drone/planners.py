# Planner registry | dashboard + benchmark
# Planner interface: .plan(kmap, start, goal, p, changed) -> PlanResult | .full_map: bool
# full_map=True: simulation passes the real map (knows everything, ideal reference)
# Add a version (greedy, DFS, AI version, ...): same contract as a_star + register below
from . import astar
from .baselines import bfs_2d, dfs_2d
from .dstar_lite import DStarLite


# Wrapper: stateless function -> planner object
class FunctionPlanner:
    def __init__(self, fn, full_map=False):
        self.fn = fn
        self.full_map = full_map

    def plan(self, kmap, start, goal, p, changed=()):
        return self.fn(kmap, start, goal, p)


# Late lookup: picks up edits to astar.py
def _a_star(kmap, start, goal, p):
    return astar.a_star(kmap, start, goal, p)


def as_planner(obj):
    return obj if hasattr(obj, "plan") else FunctionPlanner(obj)


# Name -> factory (fresh instance per simulation)
PLANNERS = {
    "A*": lambda: FunctionPlanner(_a_star),
    "A* ideal": lambda: FunctionPlanner(_a_star, full_map=True),
    "D* Lite": DStarLite,
    "BFS 2D": lambda: FunctionPlanner(bfs_2d),
    "DFS 2D": lambda: FunctionPlanner(dfs_2d),
}
