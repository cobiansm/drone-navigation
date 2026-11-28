# Core tests: scenario, sensor, simulation | planner: BFS baseline
import os
import tempfile
import unittest

from drone.baselines import bfs_2d, reachable
from drone.known_map import KnownMap
from drone.model import path_cost, valid_step
from drone.params import Params
from drone.scenario import FREE, SIZE_MAX, SIZE_MIN, WALL, Scenario, generate
from drone.sensor import sense
from drone.simulation import Simulation
from tests.helpers import map_from_text, scenario_from_text


class TestScenario(unittest.TestCase):
    def test_same_seed_same_scenario(self):
        for kind in ("random", "maze", "empty"):
            self.assertEqual(generate(kind, 23, 0.3, 7).to_dict(), generate(kind, 23, 0.3, 7).to_dict())

    def test_save_and_load_json(self):
        scn = generate("random", 20, 0.2, 3)
        p = Params(fov=120, view_range=7, hidden_goal=True)
        path = os.path.join(tempfile.mkdtemp(), "scn.json")
        scn.save(path, p)
        scn2, data = Scenario.load(path)
        self.assertEqual(scn.to_dict(), scn2.to_dict())
        self.assertEqual(Params.from_dict(data), p)

    def test_editing(self):
        scn = generate("empty", 10)
        scn.add_wall(5, 5)
        self.assertTrue(scn.is_wall(5, 5))
        scn.remove_wall(0, 0)                      # border is fixed
        self.assertTrue(scn.is_wall(0, 0))
        scn.place_drone(3, 3)                      # moves the only drone
        scn.place_drone(3, 3)                      # second click: turn 45°
        self.assertEqual(scn.drones, [(3, 3, 1)])
        scn.toggle_goal(7, 7)                      # moves the only goal
        self.assertEqual(scn.goals, [(7, 7)])
        scn.toggle_goal(2, 6)
        self.assertEqual(scn.goals, [(2, 6)])
        scn.remove_at(2, 6)
        self.assertEqual(scn.goals, [])

    def test_size_limits(self):
        self.assertEqual((generate("empty", 500).rows, generate("empty", 500).cols), (SIZE_MAX, SIZE_MAX))
        self.assertEqual(generate("empty", 3).rows, SIZE_MIN)
        big = {"cells": [[0] * (SIZE_MAX + 1)] * (SIZE_MAX + 1), "goals": [], "drones": []}
        with self.assertRaises(ValueError):
            Scenario.from_dict(big)
        not_square = {"cells": [[0] * 12] * 10, "goals": [], "drones": []}
        with self.assertRaises(ValueError):
            Scenario.from_dict(not_square)

    def test_json_with_several_goals_keeps_one(self):
        data = generate("empty", 10).to_dict()
        data["goals"] = [[2, 2], [5, 5]]
        data["drones"] = [[1, 1, 0], [3, 3, 0]]
        scn = Scenario.from_dict(data)
        self.assertEqual((scn.goals, scn.drones), ([(2, 2)], [(1, 1, 0)]))

    def test_maze_is_connected(self):
        scn = generate("maze", 21, seed=4)
        real = KnownMap.full(scn)
        free = [(r, c) for r in range(21) for c in range(21) if not scn.is_wall(r, c)]
        for cell in free[::7]:
            self.assertTrue(reachable(real, free[0], cell))


class TestSensor(unittest.TestCase):
    def test_occlusion(self):
        scn = scenario_from_text(["#########",
                                  "#...#...#",
                                  "#########"], [], [])
        kmap = KnownMap(scn.rows, scn.cols)
        sense(scn, kmap, 1, 1, 0, Params(fov=30, view_range=8))
        self.assertEqual(kmap.state((1, 4)), WALL)
        self.assertIsNone(kmap.state((1, 6)))     # behind the wall: not seen

    def test_range(self):
        scn = generate("empty", 20)
        kmap = KnownMap(scn.rows, scn.cols)
        sense(scn, kmap, 1, 1, 0, Params(fov=10, view_range=4))
        self.assertEqual(kmap.state((1, 5)), FREE)
        self.assertIsNone(kmap.state((1, 9)))

    def test_wider_view_sees_more(self):
        scn = generate("empty", 25)
        narrow, wide = KnownMap(25, 25), KnownMap(25, 25)
        sense(scn, narrow, 12, 12, 0, Params(fov=60, view_range=4))
        sense(scn, wide, 12, 12, 0, Params(fov=180, view_range=8))
        self.assertGreater(len(wide.cells), len(narrow.cells))


class TestSimulationBFS(unittest.TestCase):
    def test_reaches_goal_iff_path_exists(self):
        p = Params()
        for seed in range(60):
            for density in (0.15, 0.3):
                scn = generate("random", 20, density, seed)
                sim = Simulation(scn, p, bfs_2d)
                sim.run()
                real = KnownMap.full(scn)
                for d in sim.drones:
                    self.assertEqual(d.success, reachable(real, d.trail[0][:2], d.goal), (seed, density, d.reason))
                    self.assertNotIn("collision", d.reason)
                    for a, b in zip(d.trail, d.trail[1:]):
                        self.assertTrue(valid_step(a, b, real))

    def test_bfs_valid_path(self):
        kmap = map_from_text(["#####",
                              "#...#",
                              "#.#.#",
                              "#...#",
                              "#####"])
        res = bfs_2d(kmap, (1, 1, 0), (3, 3), Params())
        self.assertEqual(res.path[-1][:2], (3, 3))
        self.assertAlmostEqual(res.cost, path_cost(res.path, kmap, Params()))


class TestHiddenGoal(unittest.TestCase):
    # Run while checking the goal is never used before being seen
    def _run(self, scn, p):
        sim = Simulation(scn, p, bfs_2d)
        d = sim.drones[0]
        while sim.step():
            if sim.kmap.state(d.goal) is None:
                self.assertNotEqual(d.target, d.goal, "Used the goal before seeing it")
        return sim, d

    def test_finds_goal_if_reachable(self):
        p = Params(hidden_goal=True)
        for seed in range(40):
            for kind in ("random", "maze"):
                scn = generate(kind, 21, 0.25, seed)
                sim, d = self._run(scn, p)
                expected = reachable(KnownMap.full(scn), scn.drones[0][:2], d.goal)
                self.assertEqual(d.success, expected, (kind, seed, d.reason))
                if not expected:
                    self.assertEqual(d.reason, "goal not found")
                self.assertNotIn("collision", d.reason)

    def test_explores_until_seen(self):
        scn = scenario_from_text(["##########",
                                  "#........#",
                                  "#.######.#",
                                  "#.#....#.#",
                                  "#.#.##.#.#",
                                  "#...#..#.#",
                                  "##########"], [(1, 1, 0)], [(4, 3)])
        sim, d = self._run(scn, Params(hidden_goal=True, fov=60, view_range=3))
        self.assertTrue(d.success, d.reason)
        self.assertGreater(d.replans, 1)          # frontier to frontier

    def test_enclosed_goal(self):
        scn = scenario_from_text(["#######",
                                  "#..#..#",
                                  "#..#..#",
                                  "#######"], [(1, 1, 0)], [(1, 5)])
        sim, d = self._run(scn, Params(hidden_goal=True))
        self.assertFalse(d.success)
        self.assertEqual(d.reason, "goal not found")

    def test_known_goal_does_not_explore(self):
        sim = Simulation(generate("empty", 15), Params(hidden_goal=False), bfs_2d)
        sim.step()
        self.assertEqual(sim.drones[0].target, sim.drones[0].goal)
        self.assertFalse(sim.drones[0].exploring)


if __name__ == "__main__":
    unittest.main()
