# Webots exporter tests | geometry + world file content (Webots itself not required)
import math
import os
import re
import sys
import tempfile
import time
import unittest
from unittest import mock

from drone.export_webots import cell_to_world, export, find_webots, heading_to_yaw, open_in_webots, wall_runs
from drone.params import Params
from drone.scenario import Scenario, generate
from drone.webots_overlay import explored_node, frontier_node, plan_node


class TestGeometry(unittest.TestCase):
    def test_grid_center_at_origin(self):
        self.assertEqual(cell_to_world(2, 2, 5, 1.0), (0.0, 0.0))
        self.assertEqual(cell_to_world(0, 0, 5, 1.0), (-2.0, 2.0))      # top-left: west, north
        self.assertEqual(cell_to_world(4, 4, 5, 2.0), (4.0, -4.0))      # bottom-right, 2 m cells

    def test_heading_to_yaw(self):
        self.assertAlmostEqual(heading_to_yaw(0), 0.0)                  # East
        self.assertAlmostEqual(heading_to_yaw(2), -math.pi / 2)         # South
        self.assertAlmostEqual(heading_to_yaw(6), math.pi / 2)          # North

    def test_wall_runs_cover_every_wall_once(self):
        scn = generate("random", 21, 0.3, 5)
        covered = [(r, c) for r, c0, length in wall_runs(scn) for c in range(c0, c0 + length)]
        walls = [(r, c) for r in range(scn.rows) for c in range(scn.cols) if scn.is_wall(r, c)]
        self.assertEqual(sorted(covered), sorted(walls))
        self.assertLess(len(wall_runs(scn)), len(walls))                # merged: fewer boxes than cells


class TestWorldFile(unittest.TestCase):
    def test_export_writes_world_and_scenario(self):
        scn = generate("maze", 15, seed=2)
        folder = tempfile.mkdtemp()
        world = os.path.join(folder, "maze.wbt")
        export(scn, Params(hidden_goal=True), world, planner="BFS 2D")
        text = open(world, encoding="utf-8").read()
        self.assertTrue(text.startswith("#VRML_SIM R2025a utf8"))
        self.assertIn("Mavic2Pro {", text)
        self.assertIn('"--planner" "BFS 2D"', text)
        self.assertIn('"--scenario" "maze.json"', text)
        self.assertEqual(text.count("Solid {"), len(wall_runs(scn)))
        scn2, params = Scenario.load(os.path.join(folder, "maze.json"))
        self.assertEqual(scn2.to_dict(), scn.to_dict())
        self.assertTrue(params["hidden_goal"])

    def test_drone_pose(self):
        scn = generate("empty", 9)
        scn.place_drone(4, 4)
        scn.place_drone(4, 4)                                           # heading 1 (SE)
        world = os.path.join(tempfile.mkdtemp(), "w.wbt")
        export(scn, Params(), world)
        text = open(world, encoding="utf-8").read()
        block = text[text.index("Mavic2Pro {"):]
        self.assertRegex(block, r"translation 0 0 0\.1")
        yaw = float(re.search(r"rotation 0 0 1 (\S+)", block).group(1))
        self.assertAlmostEqual(yaw, -math.pi / 4, places=3)

    def test_altitude_must_be_below_walls(self):
        with self.assertRaises(ValueError):
            export(generate("empty", 9), Params(), os.path.join(tempfile.mkdtemp(), "w.wbt"), altitude=2.5)


class TestOverlay(unittest.TestCase):
    def test_world_ready_for_overlay(self):
        world = os.path.join(tempfile.mkdtemp(), "w.wbt")
        export(generate("random", 9, seed=1), Params(), world)
        with open(world, encoding="utf-8") as f:
            text = f.read()
        self.assertIn("DEF OVERLAY Group {", text)
        self.assertIn("supervisor TRUE", text)
        self.assertIn('"--camera"', text)                             # camera on by default
        self.assertIn("fieldOfView 1.5708", text)                      # = sensor field of view (90°)
        export(generate("random", 9, seed=1), Params(), world, camera=False)
        with open(world, encoding="utf-8") as f:
            text = f.read()
        self.assertIn("cameraSlot [ ]", text)
        self.assertNotIn('"--camera"', text)

    def test_overlay_nodes(self):
        self.assertIsNone(explored_node([], 9, 1.0))
        self.assertEqual(explored_node([(1, 1), (1, 2)], 9, 1.0).count("Box {"), 2)
        self.assertIsNone(plan_node([(1, 1), (1, 1)], 9, 1.0))                 # only a turn: no line
        line = plan_node([(1, 1), (1, 1), (1, 2), (2, 3)], 9, 1.0)
        self.assertEqual(line.count("Box {"), 2)                              # 2 segments, turn skipped
        self.assertEqual(line.count("transparency 0 "), 2)                     # all known: solid
        guess = plan_node([(1, 1), (1, 2), (2, 3)], 9, 1.0, unknown=[(2, 3)])
        self.assertEqual(guess.count("transparency 0.7"), 1)                   # unseen part: faint
        self.assertEqual(frontier_node([(3, 3), (4, 4), (5, 5)], 9, 1.0).count("Cylinder {"), 3)
        self.assertEqual(line.count("{"), line.count("}"))                    # balanced VRML


class TestOpenWebots(unittest.TestCase):
    def test_find_with_webots_home(self):
        home = tempfile.mkdtemp()
        exe = os.path.join(home, "msys64", "mingw64", "bin", "webots.exe")
        os.makedirs(os.path.dirname(exe))
        open(exe, "w").close()
        with mock.patch.dict(os.environ, {"WEBOTS_HOME": home}):
            self.assertEqual(find_webots(), exe)

    def test_not_found(self):
        with mock.patch("drone.export_webots.find_webots", return_value=None):
            with self.assertRaises(FileNotFoundError):
                open_in_webots("w.wbt")

    def test_launches_with_world_path(self):
        # Fake "Webots": Python running a script that writes a marker next to it
        folder = tempfile.mkdtemp()
        script = os.path.join(folder, "fake_world.py")
        marker = os.path.join(folder, "opened.txt")
        with open(script, "w", encoding="utf-8") as f:
            f.write(f"open({marker!r}, 'w').write('ok')\n")
        open_in_webots(script, executable=sys.executable)
        for _ in range(100):
            if os.path.exists(marker):
                break
            time.sleep(0.05)
        self.assertTrue(os.path.exists(marker))


if __name__ == "__main__":
    unittest.main()
