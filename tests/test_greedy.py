# Greedy best-first tests: valid routes, finds one iff it exists, never cheaper than A*
import unittest

from drone.astar import a_star
from drone.baselines import reachable
from drone.greedy import greedy
from drone.known_map import KnownMap
from drone.model import path_cost, valid_step
from drone.params import Params
from drone.scenario import generate
from drone.simulation import Simulation
from tests.helpers import map_from_text


class TestGreedyPlan(unittest.TestCase):
    def test_corridor(self):
        kmap = map_from_text(["######",
                              "#....#",
                              "######"])
        res = greedy(kmap, (1, 1, 0), (1, 4), Params())
        self.assertEqual(res.path, [(1, 1, 0), (1, 2, 0), (1, 3, 0), (1, 4, 0)])
        self.assertAlmostEqual(res.cost, 3.0)

    def test_no_path(self):
        kmap = map_from_text(["#####",
                              "#.#.#",
                              "#####"])
        res = greedy(kmap, (1, 1, 0), (1, 3), Params())
        self.assertIsNone(res.path)

    def test_valid_and_not_cheaper_than_astar(self):
        p = Params()
        worse = 0
        for seed in range(40):
            scn = generate("random", 15, 0.3, seed)
            kmap = KnownMap.full(scn)
            start, goal = tuple(scn.drones[0]), tuple(scn.goals[0])
            g, a = greedy(kmap, start, goal, p), a_star(kmap, start, goal, p)
            self.assertEqual(g.path is None, a.path is None, seed)
            if g.path is None:
                continue
            self.assertEqual(g.path[0], start)
            self.assertEqual(g.path[-1][:2], goal)
            for x, y in zip(g.path, g.path[1:]):
                self.assertTrue(valid_step(x, y, kmap))
            self.assertAlmostEqual(g.cost, path_cost(g.path, kmap, p))
            self.assertGreaterEqual(g.cost, a.cost - 1e-9)
            worse += g.cost > a.cost + 1e-9
        self.assertGreater(worse, 0)                                    # greedy is not optimal


class TestGreedySimulation(unittest.TestCase):
    def test_reaches_goal_iff_path_exists(self):
        for hidden in (False, True):
            for seed in range(25):
                scn = generate("random", 17, 0.25, seed)
                sim = Simulation(scn, Params(hidden_goal=hidden), greedy)
                sim.run()
                d = sim.drones[0]
                real = KnownMap.full(scn)
                self.assertEqual(d.success, reachable(real, scn.drones[0][:2], d.goal), (hidden, seed, d.reason))
                self.assertNotIn("collision", d.reason)


if __name__ == "__main__":
    unittest.main()
