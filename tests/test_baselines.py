# Baseline tests | BFS (fewest cells) vs DFS (first route found) over the cell graph
import unittest

from drone.baselines import BFS, DFS, dfs_2d
from drone.known_map import KnownMap
from drone.model import path_cost, valid_step
from drone.params import Params
from drone.scenario import generate
from drone.simulation import Simulation
from tests.helpers import map_from_text


def _connected(cells):
    return all(max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1 for a, b in zip(cells, cells[1:]))


class TestCellSearch(unittest.TestCase):
    def test_bfs_and_dfs_agree_on_existence(self):
        for seed in range(40):
            kmap = KnownMap.full(generate("random", 15, 0.35, seed))
            free = [(r, c) for r in range(15) for c in range(15) if kmap.state((r, c)) == 0]
            start, end = free[0], free[-1]
            found_b, cells_b, _ = BFS(kmap, start, end)
            found_d, cells_d, _ = DFS(kmap, start, end)
            self.assertEqual(found_b, found_d, seed)
            if found_b:
                for cells in (cells_b, cells_d):
                    self.assertEqual((cells[0], cells[-1]), (start, end))
                    self.assertTrue(_connected(cells))
                    self.assertEqual(len(cells), len(set(cells)))           # no repeated cell
                self.assertLessEqual(len(cells_b), len(cells_d))           # BFS: fewest cells

    def test_dfs_not_optimal(self):
        # Open room: DFS wanders, BFS goes straight
        kmap = KnownMap.full(generate("empty", 11))
        _, cells_b, _ = BFS(kmap, (1, 1), (1, 9))
        _, cells_d, _ = DFS(kmap, (1, 1), (1, 9))
        self.assertEqual(len(cells_b), 9)
        self.assertGreater(len(cells_d), len(cells_b))

    def test_no_path(self):
        kmap = map_from_text(["#####",
                              "#.#.#",
                              "#####"])
        self.assertFalse(BFS(kmap, (1, 1), (1, 3))[0])
        self.assertFalse(DFS(kmap, (1, 1), (1, 3))[0])

    def test_dfs_plan_valid(self):
        kmap = map_from_text(["#####",
                              "#...#",
                              "#.#.#",
                              "#...#",
                              "#####"])
        res = dfs_2d(kmap, (1, 1, 0), (3, 3), Params())
        self.assertEqual(res.path[-1][:2], (3, 3))
        for a, b in zip(res.path, res.path[1:]):
            self.assertTrue(valid_step(a, b, kmap))
        self.assertAlmostEqual(res.cost, path_cost(res.path, kmap, Params()))


class TestSimulationDFS(unittest.TestCase):
    def test_reaches_goal_iff_path_exists(self):
        for hidden in (False, True):
            for seed in range(25):
                scn = generate("random", 17, 0.25, seed)
                sim = Simulation(scn, Params(hidden_goal=hidden), dfs_2d)
                sim.run()
                real = KnownMap.full(scn)
                d = sim.drones[0]
                expected = BFS(real, scn.drones[0][:2], d.goal)[0]
                self.assertEqual(d.success, expected, (hidden, seed, d.reason))
                self.assertNotIn("collision", d.reason)
                for a, b in zip(d.trail, d.trail[1:]):
                    self.assertTrue(valid_step(a, b, real))


if __name__ == "__main__":
    unittest.main()
