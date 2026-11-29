# drone-navigation

Simulation of autonomous drone navigation with **limited visibility**: the drone only sees a cone
in front of it (configurable angle and distance), walls hide what is behind them, and the drone
builds the map as it moves and replans when it discovers that its route is blocked.

Project for the Algorithm Analysis and Design course (Master's in Computer Systems, ITESO).

## Running

Requires Python 3.10+, matplotlib and [CustomTkinter](https://github.com/TomSchimansky/CustomTkinter)
(dark-mode UI).

```bash
py -m pip install -r requirements.txt
py main.py
```

Tests:

```bash
py -m unittest discover tests -v
```

## Dashboard

Fixed-size window that fits the screen (takes Windows display scaling into account).

- **Grid:** square, from 7x7 to 25x25 (one Size slider). This keeps the simulation smooth and the scenario small enough to
  export to Webots.
- **Parameters:** map type (random, maze, empty), size, obstacle density, seed, goal mode
  (known or hidden), field of view, view distance, 45° turn time and extra cost of
  unknown cells.
- **Scenario editing** with the mouse on the real world: add or erase walls (drag supported), move
  the goal, move the drone (click it again to turn it 45°). Right click removes. One drone and one
  goal for now.
- **Save / load** scenarios and parameters as JSON (`scenarios/` folder).
- **Simulation:** start, pause, step, run to end, speed. Shows the real world and the drone's known
  map, the view cone, the trail, the current plan and, in hidden-goal mode, the frontiers.
- **Metrics:** status, current target, simulated time, turns, moves, replans, expanded nodes and
  CPU time, plus a chart of the discovered map percentage.

## Planners

| Planner | Description |
|---|---|
| A* | `drone/astar.py`: own implementation (octile heuristic) over the state graph (position + heading) |
| A* ideal | Same A* but given the whole map from the start: optimal reference |
| D* Lite | Koenig & Likhachev (2002): incremental replanning, reuses the previous search |
| BFS 2D | `drone/baselines.py`: baseline, queue over cells, fewest cells, ignores turns and costs (turns added afterwards) |
| DFS 2D | `drone/baselines.py`: brute force, stack over cells, first route found, no optimality (long, zigzag routes) |

## Model

- Drone state: `(row, col, heading)`, 8 headings of 45°.
- Actions: turn 45° (`t_rot`), move straight (1 s) or diagonally (√2 s).
  No entering walls, no diagonal corner cutting.
- While planning, unknown cells are assumed free (plus `c_unknown` to penalize them).
- The drone only replans when newly sensed cells invalidate its current plan.

## Mission modes

- **Known goal:** the drone knows the goal coordinates from the start (not the map) and plans
  straight to it.
- **Hidden goal:** the drone does not know where the goal is until it enters its field of view.
  Meanwhile it explores **frontiers** (known free cells next to unknown cells): a greedy rule picks
  the closest frontier through known cells (tie: least turning) and the planner drives it there.
  If no frontier is left and the goal was never seen, it ends with "goal not found".

## Webots (3D)

Tested with **Webots R2025a** and the DJI Mavic 2 PRO model. 1 cell = 1 m, walls 2 m high, flight
altitude 1 m (the drone cannot fly over walls, as in the 2D model).

1. In the dashboard, select the planner and press **Export to Webots** (or run
   `py -m drone.export_webots scenarios/<name>.json --planner "D* Lite"`). This writes
   `webots/worlds/<name>.wbt` and `<name>.json`. `webots/worlds/sample.wbt` is ready to try.
2. Open the `.wbt` in Webots and press **Play**. The first time, Webots downloads the PROTO models
   (internet needed).

Controller `webots/controllers/drone_nav`:

- **High level (own):** the same `Simulation` logic as the dashboard (target choice, planner,
  replanning). Each action (turn 45° or move one cell) is flown, and its real simulated duration
  is measured and used as the drone's time.
- **Low level:** attitude/altitude stabilization from the Cyberbotics `mavic2pro_patrol.py` example
  (Apache 2.0), plus own position/yaw hold to stop on each cell center and heading.
- **Sensor:** virtual (view cone + occlusion over the scenario grid) at the cell reached.
- **Python:** `runtime.ini` tells Webots to run the controller with the `py` launcher
  (on Linux/macOS change it to `python3`). The core only uses the standard library.
- **Results:** `webots/results/<world>_<planner>.json` with status, flight time, turns, moves,
  replans, relative energy (Σω³) and the measured mean time of each action type against the
  model time (cost calibration).

