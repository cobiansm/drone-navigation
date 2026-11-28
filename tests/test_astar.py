# Tests for YOUR A* (drone/astar.py)
# Run: py -m unittest tests.test_astar -v
# Skipped while a_star raises NotImplementedError
# Default costs: straight 1.0 | diagonal √2 ≈ 1.414 | 45° turn 0.5
import math
import random
import unittest
from unittest import mock

from drone import astar
from drone.baselines import reachable
from drone.known_map import KnownMap
from drone.model import path_cost
from drone.params import Params
from drone.planners import PLANNERS
from drone.scenario import FREE, WALL, generate
from drone.simulation import Simulation
from tests.helpers import map_from_text

P = Params()


def a_star(kmap, start, goal, p=P):
    return astar.a_star(kmap, start, goal, p)


class Base(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            a_star(map_from_text(["###", "#.#", "###"]), (1, 1, 0), (1, 1))
        except NotImplementedError:
            raise unittest.SkipTest("A* is not implemented yet in drone/astar.py")

    def assertValidPath(self, res, kmap, start, goal, p=P):
        self.assertIsNotNone(res.path, "A path should exist")
        self.assertEqual(tuple(res.path[0]), start, "Path must start at start")
        self.assertEqual(tuple(res.path[-1][:2]), goal, "Path must end on the goal")
        self.assertAlmostEqual(res.cost, path_cost(res.path, kmap, p), places=9,
                               msg="Cost must equal the sum of the action costs")
        self.assertIsInstance(res.expanded, int)


class TestHandCases(Base):
    def test_already_on_goal(self):
        kmap = map_from_text(["###", "#.#", "###"])
        res = a_star(kmap, (1, 1, 3), (1, 1))
        self.assertEqual([tuple(s) for s in res.path], [(1, 1, 3)])
        self.assertEqual(res.cost, 0)

    def test_corridor_facing(self):
        kmap = map_from_text(["#######",
                              "#.....#",
                              "#######"])
        res = a_star(kmap, (1, 1, 0), (1, 5))             # facing East
        self.assertValidPath(res, kmap, (1, 1, 0), (1, 5))
        self.assertAlmostEqual(res.cost, 4.0)
        self.assertEqual(len(res.path), 5)

    def test_corridor_backwards(self):
        kmap = map_from_text(["#######",
                              "#.....#",
                              "#######"])
        res = a_star(kmap, (1, 1, 4), (1, 5))             # facing West: turn 180°
        self.assertValidPath(res, kmap, (1, 1, 4), (1, 5))
        self.assertAlmostEqual(res.cost, 4 * 0.5 + 4.0)

    def test_turn_90_and_go_down(self):
        kmap = map_from_text(["###",
                              "#.#",
                              "#.#",
                              "#.#",
                              "###"])
        res = a_star(kmap, (1, 1, 0), (3, 1))             # East -> South: 2 turns
        self.assertValidPath(res, kmap, (1, 1, 0), (3, 1))
        self.assertAlmostEqual(res.cost, 2 * 0.5 + 2.0)

    def test_diagonal(self):
        kmap = map_from_text(["#####",
                              "#...#",
                              "#...#",
                              "#...#",
                              "#####"])
        res = a_star(kmap, (1, 1, 1), (3, 3))             # already facing SE
        self.assertAlmostEqual(res.cost, 2 * math.sqrt(2))
        res = a_star(kmap, (1, 1, 0), (3, 3))             # facing E: one turn + diagonal
        self.assertValidPath(res, kmap, (1, 1, 0), (3, 3))
        self.assertAlmostEqual(res.cost, 0.5 + 2 * math.sqrt(2))

    def test_no_corner_cutting(self):
        kmap = map_from_text(["####",
                              "#.##",
                              "##.#",
                              "####"])
        self.assertIsNone(a_star(kmap, (1, 1, 1), (2, 2)).path)

    def test_no_path(self):
        kmap = map_from_text(["#######",
                              "#..#..#",
                              "#..#..#",
                              "#######"])
        res = a_star(kmap, (1, 1, 0), (1, 5))
        self.assertIsNone(res.path)
        self.assertEqual(res.cost, math.inf)

    def test_unknown_is_optimistic(self):
        kmap = map_from_text(["#####",
                              "#...#",
                              "#?#.#",
                              "#...#",
                              "#####"])
        res = a_star(kmap, (1, 1, 2), (3, 1))             # crosses the unknown cell
        self.assertValidPath(res, kmap, (1, 1, 2), (3, 1))
        self.assertAlmostEqual(res.cost, 2.0)

    def test_unknown_penalized(self):
        kmap = map_from_text(["#####",
                              "#...#",
                              "#?#.#",
                              "#...#",
                              "#####"])
        p = Params(c_unknown=100)
        res = a_star(kmap, (1, 1, 2), (3, 1), p)          # now going around is cheaper
        self.assertValidPath(res, kmap, (1, 1, 2), (3, 1), p)
        self.assertNotIn((2, 1), [tuple(s[:2]) for s in res.path])
        self.assertLess(res.cost, 100)


def random_map(rnd, n=12, density=0.25, hidden=0.3):
    m = KnownMap(n, n)
    for r in range(n):
        for c in range(n):
            border = r in (0, n - 1) or c in (0, n - 1)
            value = WALL if border or rnd.random() < density else FREE
            if border or rnd.random() >= hidden:
                m.cells[(r, c)] = value
    return m


class TestProperties(Base):
    # Optimality: same cost as A* with heuristic 0 (= Dijkstra)
    def test_optimal_and_admissible(self):
        rnd = random.Random(1)
        tested = 0
        for _ in range(150):
            kmap = random_map(rnd)
            open_cells = [(r, c) for r in range(12) for c in range(12) if kmap.state((r, c)) != WALL]
            a, b = rnd.sample(open_cells, 2)
            p = Params(t_rot=rnd.choice([0.1, 0.5, 2.0]), c_unknown=rnd.choice([0, 0.5, 3]))
            start = (a[0], a[1], rnd.randrange(8))
            res = a_star(kmap, start, b, p)
            with mock.patch.object(astar, "heuristic", lambda s, g, q: 0.0):
                ref = a_star(kmap, start, b, p)
            if ref.path is None:
                self.assertIsNone(res.path)
                continue
            tested += 1
            self.assertValidPath(res, kmap, start, b, p)
            self.assertAlmostEqual(res.cost, ref.cost, places=9,
                                   msg="Not optimal: check the heuristic or the priority queue")
            self.assertLessEqual(astar.heuristic(start, b, p), res.cost + 1e-9,
                                 "Heuristic overestimates: not admissible")
        self.assertGreater(tested, 50)

    def test_heuristic_zero_on_goal(self):
        self.assertLessEqual(astar.heuristic((4, 4, 3), (4, 4), P), 1e-9)


class TestInSimulation(Base):
    # Reaches goal iff path exists | never collides | never beats the full-map optimum
    def test_simulation_with_your_a_star(self):
        p = Params()
        for seed in range(40):
            scn = generate("random", 20, 0.25, seed)
            sim = Simulation(scn, p, astar.a_star)
            sim.run()
            d = sim.drones[0]
            real = KnownMap.full(scn)
            self.assertNotIn("collision", d.reason)
            self.assertEqual(d.success, reachable(real, d.trail[0][:2], d.goal), (seed, d.reason))
            if d.success:
                optimum = astar.a_star(real, d.trail[0], d.goal, p).cost
                self.assertGreaterEqual(d.time, optimum - 1e-9, seed)

    def test_hidden_goal_with_your_a_star(self):
        p = Params(hidden_goal=True)
        for seed in range(30):
            for kind in ("random", "maze"):
                scn = generate(kind, 21, 0.25, seed)
                sim = Simulation(scn, p, astar.a_star)
                sim.run()
                d = sim.drones[0]
                self.assertNotIn("collision", d.reason)
                expected = reachable(KnownMap.full(scn), scn.drones[0][:2], d.goal)
                self.assertEqual(d.success, expected, (kind, seed, d.reason))

    # A* ideal: full map from the start -> plans once, time = optimum
    def test_ideal_a_star_matches_optimum(self):
        p = Params(hidden_goal=True)
        for seed in range(15):
            scn = generate("random", 20, 0.25, seed)
            sim = Simulation(scn, p, PLANNERS["A* ideal (full map)"]())
            sim.run()
            d = sim.drones[0]
            optimum = astar.a_star(KnownMap.full(scn), d.trail[0], d.goal, p).cost
            if d.success:
                self.assertEqual(d.replans, 1)
                self.assertAlmostEqual(d.time, optimum, places=9)
            else:
                self.assertEqual(optimum, math.inf)


if __name__ == "__main__":
    unittest.main()
