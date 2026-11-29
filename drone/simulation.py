# Step-by-step simulation
# Loop per step:
#   1. Target: goal (known or already seen) | hidden + not seen: greedy frontier
#   2. Plan invalid or target changed -> replan
#   3. Execute ONE action (turn 45° | move 1 cell)
#   4. Sense -> update known map
#   5. Goal reached?
# Drone list kept for future multi-drone | now: 1 drone, 1 goal
import time
from dataclasses import dataclass, field

from .exploration import is_frontier, nearest_frontier
from .known_map import KnownMap
from .model import action_time, valid_step
from .planners import as_planner
from .sensor import sense


@dataclass
class Drone:
    id: int
    state: tuple
    goal: tuple = None             # real goal (hidden mode: used only once seen)
    target: tuple = None           # current plan target: goal | frontier
    plan: list = None
    time: float = 0.0
    turns: int = 0
    moves: int = 0
    replans: int = 0
    expanded: int = 0
    cpu: float = 0.0
    done: bool = False
    success: bool = False
    reason: str = "running"
    exploring: bool = False
    discarded: set = field(default_factory=set)
    trail: list = field(default_factory=list)


class Simulation:
    def __init__(self, scenario, p, planner, max_actions=50000):
        self.scn = scenario.copy()
        self.p = p
        self.planner = as_planner(planner)
        self.max_actions = max_actions
        self.kmap = KnownMap(self.scn.rows, self.scn.cols)
        self.real = KnownMap.full(self.scn)
        self.actions = 0
        self.history = []              # [(sim time, % discovered)]
        self._new = []                 # sensed cells not drawn yet (GUI)
        self._changed = []             # sensed cells since last plan (incremental planners)
        goal = tuple(self.scn.goals[0]) if self.scn.goals else None
        self.drones = [Drone(i, tuple(d), goal=goal, trail=[tuple(d)]) for i, d in enumerate(self.scn.drones)]
        for d in self.drones:
            self._sense(d)
            if d.goal is None:
                d.done, d.reason = True, "no goal"
            elif d.state[:2] == d.goal:
                d.done, d.success, d.reason = True, True, "reached"
        self.history.append((0.0, self.kmap.percent()))

    # Queries
    @property
    def finished(self):
        return all(d.done for d in self.drones)

    # Goal known: normal mode | full-map planner | hidden mode once seen
    def goal_known(self, d):
        return not self.p.hidden_goal or self.planner.full_map or self.kmap.state(d.goal) is not None

    def take_new(self):
        new, self._new = self._new, []
        return new

    def _sense(self, d):
        cells = sense(self.scn, self.kmap, *d.state, self.p)
        self._new += cells
        self._changed += cells

    # Run: one action of the most delayed drone | False when nothing left
    def step(self):
        active = [d for d in self.drones if not d.done]
        if not active:
            return False
        d = min(active, key=lambda x: (x.time, x.id))
        t_before = d.time
        self._advance(d)
        self.actions += 1
        self.history.append((t_before, self.kmap.percent()))
        if self.actions >= self.max_actions:
            for x in self.drones:
                if not x.done:
                    x.done, x.reason = True, "action limit"
        return True

    def run(self):
        while self.step():
            pass
        return self.metrics()

    # Target choice: goal | keep current frontier while valid | new greedy frontier
    def _choose_target(self, d):
        if self.goal_known(d):
            d.exploring = False
            return d.goal
        d.exploring = True
        t = d.target
        if t is not None and t != d.goal and t not in d.discarded and is_frontier(self.kmap, t):
            return t
        return nearest_frontier(self.kmap, d.state, d.discarded)

    def _plan_valid(self, d):
        states = [d.state] + d.plan
        return all(valid_step(a, b, self.kmap) for a, b in zip(states, states[1:]))

    # Grid simulation: decide + apply with model action time
    def _advance(self, d):
        nxt = self.decide(d)
        if nxt is not None:
            self.apply(d, nxt, action_time(d.state, nxt, self.p))

    # Decide: target + replan if needed | returns next state, or None (finished / retry next call)
    # Shared with the Webots controller (there the action is flown, then apply() with real time)
    def decide(self, d):
        target = self._choose_target(d)
        if target is None:
            d.done, d.reason = True, "goal not found"
            return None
        if target != d.target:
            d.target, d.plan = target, None

        if not d.plan or not self._plan_valid(d):
            kmap = self.real if self.planner.full_map else self.kmap
            t0 = time.perf_counter()
            res = self.planner.plan(kmap, d.state, d.target, self.p, self._changed)
            d.cpu += time.perf_counter() - t0
            self._changed = []
            d.replans += 1
            d.expanded += res.expanded
            if res.path is None:
                if d.exploring:                      # unreachable frontier: try another
                    d.discarded.add(d.target)
                    d.target, d.plan = None, None
                else:
                    d.done, d.reason = True, "no path"
                return None
            if not res.path or tuple(res.path[0]) != d.state:
                raise ValueError(f"Path must start at the drone's current state {d.state}")
            d.plan = [tuple(s) for s in res.path[1:]]
            if not d.plan:
                d.done, d.reason = True, "empty plan"
                return None

        nxt = d.plan.pop(0)
        if not valid_step(d.state, nxt, self.real):
            d.done, d.reason = True, "collision (invalid action)"
            return None
        return nxt

    # Apply: action executed in `elapsed` seconds -> stats, sense, goal check
    def apply(self, d, nxt, elapsed):
        d.time += elapsed
        if nxt[:2] == d.state[:2]:
            d.turns += 1
        else:
            d.moves += 1
        d.state = nxt
        d.trail.append(nxt)
        self._sense(d)
        if nxt[:2] == d.goal:
            d.done, d.success, d.reason = True, True, "reached"

    # Results
    def metrics(self):
        out = []
        for d in self.drones:
            status = d.reason
            if not d.done:
                status = "exploring" if d.exploring else "to goal"
            out.append({"drone": d.id, "target": d.target, "status": status, "success": d.success,
                        "time": d.time, "turns": d.turns, "moves": d.moves, "replans": d.replans,
                        "expanded": d.expanded, "cpu_ms": d.cpu * 1000})
        return out


# Optimal cost with full map + known goal (lower bound for validation)
def optimal_cost(scenario, p, planner):
    if not scenario.goals or not scenario.drones:
        return None
    return as_planner(planner).plan(KnownMap.full(scenario), tuple(scenario.drones[0]),
                                    tuple(scenario.goals[0]), p).cost
