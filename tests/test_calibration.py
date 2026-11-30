# Calibration tests: weighted means, prediction, leave-one-out validation, params as fields
import json
import os
import tempfile
import unittest

from drone import calibration
from drone.calibration import calibrate, load_results, predict, summary_text, validate
from drone.export_webots import export
from drone.params import Params
from drone.planners import PLANNERS
from drone.scenario import generate
from drone.simulation import Simulation


def result(turns, straight, diag, t_turn, t_straight, t_diag, name="run.json"):
    actions = {}
    for kind, count, mean in (("turn 45", turns, t_turn), ("move straight", straight, t_straight),
                              ("move diagonal", diag, t_diag)):
        if count:
            actions[kind] = {"count": count, "mean_time_s": mean}
    flight = turns * t_turn + straight * t_straight + diag * t_diag
    return {"file": name, "planner": "A*", "flight_time_s": flight, "actions": actions}


class TestCalibration(unittest.TestCase):
    def test_weighted_mean(self):
        times, counts = calibrate([result(10, 4, 0, 2.0, 3.0, 0, "a"), result(30, 4, 2, 3.0, 2.0, 4.0, "b")])
        self.assertAlmostEqual(times["t_rot"], (10 * 2.0 + 30 * 3.0) / 40)
        self.assertAlmostEqual(times["t_move"], 2.5)
        self.assertAlmostEqual(times["t_diag"], 4.0)
        self.assertEqual(counts, {"t_rot": 40, "t_move": 8, "t_diag": 2})

    def test_type_never_flown_left_out(self):
        times, _ = calibrate([result(5, 3, 0, 2.0, 3.0, 0)])
        self.assertNotIn("t_diag", times)

    def test_predict(self):
        data = result(4, 2, 1, 2.0, 3.0, 4.0)
        self.assertAlmostEqual(predict(data, {"t_rot": 0.5, "t_move": 1.0, "t_diag": 1.5}), 2 + 2 + 1.5)

    def test_in_sample_is_exact(self):
        rows, out_of_sample = validate([result(6, 5, 3, 2.7, 2.6, 3.1)])
        self.assertFalse(out_of_sample)
        self.assertAlmostEqual(rows[0]["error_after"], 0.0)
        self.assertLess(rows[0]["error_before"], -50)                  # ideal model: far too fast

    def test_leave_one_out(self):
        runs = [result(10, 8, 2, 2.6, 2.7, 3.1, "a"), result(12, 6, 4, 2.8, 2.7, 3.0, "b"),
                result(8, 9, 3, 2.7, 2.8, 3.2, "c")]
        rows, out_of_sample = validate(runs)
        self.assertTrue(out_of_sample)
        for row in rows:
            self.assertLess(abs(row["error_after"]), 5)
            self.assertLess(abs(row["error_after"]), abs(row["error_before"]))
        self.assertIn("other runs only", summary_text(runs))

    def test_load_rejects_other_json(self):
        folder = tempfile.mkdtemp()
        path = os.path.join(folder, "x.json")
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"scenario": {}}, f)
        with self.assertRaises(ValueError):
            load_results([path])


class TestCalibratedParams(unittest.TestCase):
    def test_times_saved_and_loaded(self):
        p = Params.from_dict(Params(t_rot=2.7, t_move=2.6, t_diag=3.1).to_dict())
        self.assertEqual((p.t_rot, p.t_move, p.t_diag), (2.7, 2.6, 3.1))

    def test_old_json_keeps_defaults(self):
        p = Params.from_dict({"t_rot": 0.5})
        self.assertAlmostEqual(p.t_move, 1.0)
        self.assertAlmostEqual(p.t_diag, 2 ** 0.5)

    def test_planners_still_optimal_with_calibrated_times(self):
        p = Params(t_rot=2.7, t_move=2.6, t_diag=3.1)
        for seed in range(15):
            scn = generate("random", 13, 0.25, seed)
            ideal = Simulation(scn, p, PLANNERS["A* ideal"]())
            ideal.run()
            d = ideal.drones[0]
            if not d.success:
                continue
            for name in ("A*", "AI", "D* Lite"):
                sim = Simulation(scn, p, PLANNERS[name]())
                sim.run()
                self.assertTrue(sim.drones[0].success, (name, seed))
                self.assertGreaterEqual(sim.drones[0].time, d.time - 1e-6, (name, seed))


class TestSavedCalibration(unittest.TestCase):
    def test_save_load_apply(self):
        path = os.path.join(tempfile.mkdtemp(), "calibration.json")
        self.assertIsNone(calibration.load(path))                          # no file: ideal times
        calibration.save([result(10, 4, 2, 2.5, 2.7, 3.1, "a.json")], path)
        data = calibration.load(path)
        self.assertEqual(data["files"], ["a.json"])
        p = calibration.apply(Params(c_unknown=0.3), data)
        self.assertAlmostEqual(p.t_rot, 2.5)
        self.assertAlmostEqual(p.t_move, 2.7)
        self.assertAlmostEqual(p.t_diag, 3.1)
        self.assertEqual(p.c_unknown, 0.3)                                 # rest untouched
        self.assertIs(calibration.apply(Params(), None).t_move, Params().t_move)
        self.assertIn("calibrated (1 runs)", calibration.describe(data))
        self.assertIn("ideal", calibration.describe(None))

    def test_broken_file_ignored(self):
        path = os.path.join(tempfile.mkdtemp(), "calibration.json")
        with open(path, "w") as f:
            f.write("{not json")
        self.assertIsNone(calibration.load(path))

    def test_export_plans_with_calibrated_times(self):
        folder = tempfile.mkdtemp()
        data = {"times": {"t_rot": 2.5, "t_move": 2.7, "t_diag": 3.1}}
        export(generate("random", 9, seed=1), calibration.apply(Params(), data), os.path.join(folder, "w.wbt"))
        with open(os.path.join(folder, "w.json"), encoding="utf-8") as f:
            saved = json.load(f)["params"]
        self.assertEqual((saved["t_rot"], saved["t_move"], saved["t_diag"]), (2.5, 2.7, 3.1))


if __name__ == "__main__":
    unittest.main()
