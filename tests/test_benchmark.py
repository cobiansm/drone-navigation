# Benchmark tests: same scenario for every planner, ratio against the optimum
import csv
import os
import tempfile
import unittest

from drone.baselines import reachable
from drone.benchmark import benchmark_maps, run_benchmark, run_maps, save_csv
from drone.known_map import KnownMap
from drone.params import Params
from drone.planners import PLANNERS
from drone.scenario import Scenario, generate


class TestBenchmark(unittest.TestCase):
    def test_all_planners_one_row_each(self):
        scn = generate("random", 13, 0.2, 3)
        rows = run_benchmark(scn, Params(), list(PLANNERS))
        self.assertEqual([r["planner"] for r in rows], list(PLANNERS))
        ideal = rows[list(PLANNERS).index("A* ideal")]
        if ideal["success"]:
            self.assertAlmostEqual(ideal["ratio"], 1.0)                 # ideal flies the optimal route
            for r in rows:
                if r["success"]:
                    self.assertGreaterEqual(r["ratio"], 1.0 - 1e-9)     # nobody beats the optimum
        for r in rows:
            self.assertEqual(r["history"][0][0], 0.0)

    def test_scenario_not_modified(self):
        scn = generate("maze", 11, seed=1)
        before = scn.to_dict()
        run_benchmark(scn, Params(hidden_goal=True), ["A*", "BFS 2D"])
        self.assertEqual(scn.to_dict(), before)

    def test_no_route_has_no_ratio(self):
        cells = [[1] * 7] + [[1, 0, 0, 0, 0, 0, 1] for _ in range(5)] + [[1] * 7]
        cells[3] = [1] * 7                                              # wall splits the map
        scn = Scenario(cells, [(5, 5)], [(1, 1, 0)])
        rows = run_benchmark(scn, Params(), ["A*", "D* Lite"])
        for r in rows:
            self.assertFalse(r["success"])
            self.assertIsNone(r["ratio"])

    def test_needs_drone_and_goal(self):
        scn = generate("empty", 7)
        scn.drones = []
        with self.assertRaises(ValueError):
            run_benchmark(scn, Params(), ["A*"])


class TestSeveralMaps(unittest.TestCase):
    def test_maps_have_route_and_consecutive_seeds(self):
        p = Params(size=11, density=0.35, seed=7)
        maps, skipped = benchmark_maps(p, 8)
        self.assertEqual(len(maps), 8)
        seeds = [seed for seed, _ in maps]
        self.assertEqual(seeds, sorted(seeds))
        self.assertGreaterEqual(seeds[0], 7)
        self.assertEqual(seeds[-1], 7 + len(maps) + skipped - 1)      # skipped seeds = maps without route
        for _, scn in maps:
            self.assertTrue(reachable(KnownMap.full(scn), scn.drones[0][:2], scn.goals[0]))

    def test_summary_means(self):
        p = Params(size=11, density=0.2)
        data = run_maps(p, ["A*", "A* ideal", "BFS 2D"], count=5)
        self.assertEqual(data["maps"], 5)
        self.assertEqual(len(data["runs"]), 15)
        for item in data["summary"]:
            rows = [r for r in data["runs"] if r["planner"] == item["planner"]]
            self.assertEqual(item["runs"], 5)
            self.assertEqual(item["success"], 5)                       # every map has a route
            self.assertAlmostEqual(item["time"], sum(r["time"] for r in rows) / 5)
            self.assertEqual(len(item["ratios"]), 5)
        ideal = data["summary"][1]
        self.assertAlmostEqual(ideal["ratio"], 1.0)

    def test_current_scenario_only(self):
        scn = generate("random", 9, 0.2, 4)
        data = run_maps(Params(), ["A*"], count=50, scenario=scn)
        self.assertEqual(data["maps"], 1)
        self.assertIsNone(data["runs"][0]["seed"])

    def test_progress_can_stop(self):
        def progress(done, total, text):
            if done == 2:
                raise InterruptedError
        with self.assertRaises(InterruptedError):
            run_maps(Params(size=9), ["A*", "BFS 2D"], count=3, progress=progress)

    def test_csv(self):
        data = run_maps(Params(size=9), ["A*", "D* Lite"], count=2)
        path = os.path.join(tempfile.mkdtemp(), "b.csv")
        save_csv(data["runs"], path)
        with open(path, encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 4)
        self.assertEqual(rows[0]["planner"], "A*")
        self.assertIn("ratio", rows[0])


if __name__ == "__main__":
    unittest.main()
