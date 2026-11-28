# D* Lite tests | hand cases + incremental == from scratch + simulation
import math
import random
import unittest

from drone import astar
from drone.baselines import reachable
from drone.dstar_lite import DStarLite
from drone.known_map import KnownMap
from drone.model import path_cost
from drone.params import Params
from drone.scenario import FREE, WALL, generate
from drone.simulation import Simulation
from tests.helpers import map_from_text

P = Params()


def plan(kmap, start, goal, p=P):
    return DStarLite().plan(kmap, start, goal, p)


class TestHandCases(unittest.TestCase):
    def test_already_on_goal(self):
        res = plan(map_from_text(["###", "#.#", "###"]), (1, 1, 3), (1, 1))
        self.assertEqual(res.path, [(1, 1, 3)])
        self.assertEqual(res.cost, 0)

    def test_known_costs(self):
        corridor = map_from_text(["#######", "#.....#", "#######"])
        column = map_from_text(["###", "#.#", "#.#", "#.#", "###"])
        room = map_from_text(["#####", "#...#", "#...#", "#...#", "#####"])
        cases = [(corridor, (1, 1, 0), (1, 5), 4.0),
                 (corridor, (1, 1, 4), (1, 5), 4 * 0.5 + 4.0),
                 (column, (1, 1, 0), (3, 1), 2 * 0.5 + 2.0),
                 (room, (1, 1, 0), (3, 3), 0.5 + 2 * math.sqrt(2))]
        for kmap, start, goal, cost in cases:
            res = plan(kmap, start, goal)
            self.assertAlmostEqual(res.cost, cost)
            self.assertAlmostEqual(path_cost(res.path, kmap, P), cost)
            self.assertEqual((res.path[0], res.path[-1][:2]), (start, goal))

    def test_no_path_and_no_corner_cutting(self):
        self.assertIsNone(plan(map_from_text(["####", "#.##", "##.#", "####"]), (1, 1, 1), (2, 2)).path)
        self.assertIsNone(plan(map_from_text(["#######", "#..#..#", "#..#..#", "#######"]), (1, 1, 0), (1, 5)).path)

    def test_unknown_penalized(self):
        kmap = map_from_text(["#####", "#...#", "#?#.#", "#...#", "#####"])
        self.assertAlmostEqual(plan(kmap, (1, 1, 2), (3, 1)).cost, 2.0)
        res = plan(kmap, (1, 1, 2), (3, 1), Params(c_unknown=100))
        self.assertNotIn((2, 1), [s[:2] for s in res.path])


class TestIncremental(unittest.TestCase):
    # Reveal cells + move start: incremental result == fresh search | fewer expansions overall
    def test_incremental_equals_fresh(self):
        rnd = random.Random(3)
        incremental_expanded = fresh_expanded = 0
        for _ in range(60):
            n = 14
            truth = {(r, c): WALL if r in (0, n - 1) or c in (0, n - 1) or rnd.random() < 0.25 else FREE
                     for r in range(n) for c in range(n)}
            kmap = KnownMap(n, n)
            for cell, v in truth.items():
                if rnd.random() < 0.4:
                    kmap.cells[cell] = v
            free = [c for c, v in truth.items() if v == FREE]
            a, goal = rnd.sample(free, 2)
            p = Params(t_rot=rnd.choice([0.1, 0.5, 2]), c_unknown=rnd.choice([0, 1.5]))
            start, planner, changed = (a[0], a[1], rnd.randrange(8)), DStarLite(), []
            for _ in range(6):
                res = planner.plan(kmap, start, goal, p, changed)
                fresh = DStarLite().plan(kmap, start, goal, p)
                incremental_expanded += res.expanded
                fresh_expanded += fresh.expanded
                self.assertEqual(res.path is None, fresh.path is None)
                if res.path is not None:
                    self.assertAlmostEqual(res.cost, fresh.cost, places=9)
                    self.assertAlmostEqual(path_cost(res.path, kmap, p), res.cost, places=9)
                unknown = [c for c in truth if c not in kmap.cells]
                changed = rnd.sample(unknown, min(len(unknown), 8))
                for c in changed:
                    kmap.cells[c] = truth[c]
                if res.path and len(res.path) > 3 and truth[res.path[2][:2]] == FREE:
                    start = res.path[2]
        self.assertLess(incremental_expanded, fresh_expanded)

    # Optimal: same cost as your A* (only once A* is implemented)
    def test_matches_your_a_star(self):
        rnd = random.Random(5)
        try:
            astar.a_star(map_from_text(["###", "#.#", "###"]), (1, 1, 0), (1, 1), P)
        except NotImplementedError:
            self.skipTest("A* is not implemented yet")
        for seed in range(40):
            scn = generate("random", 16, 0.25, seed)
            kmap = KnownMap.full(scn)
            start, goal = scn.drones[0], scn.goals[0]
            p = Params(t_rot=rnd.choice([0.1, 0.5, 2]))
            self.assertAlmostEqual(plan(kmap, start, goal, p).cost, astar.a_star(kmap, start, goal, p).cost, places=9)


class TestInSimulation(unittest.TestCase):
    def test_reaches_goal_and_never_beats_optimum(self):
        for hidden in (False, True):
            p = Params(hidden_goal=hidden)
            for seed in range(30):
                scn = generate("maze" if seed % 2 else "random", 21, 0.25, seed)
                sim = Simulation(scn, p, DStarLite())
                sim.run()
                d = sim.drones[0]
                real = KnownMap.full(scn)
                self.assertNotIn("collision", d.reason)
                self.assertEqual(d.success, reachable(real, scn.drones[0][:2], d.goal), (hidden, seed, d.reason))
                if d.success and not hidden:
                    self.assertGreaterEqual(d.time, plan(real, scn.drones[0], d.goal, p).cost - 1e-9)


if __name__ == "__main__":
    unittest.main()
