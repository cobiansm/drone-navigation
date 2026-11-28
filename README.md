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
| A* (own) | `drone/astar.py`: own implementation over the state graph (position + heading) |
| A* ideal (full map) | Same A* but given the whole map from the start: optimal reference |
| D* Lite | Koenig & Likhachev (2002): incremental replanning, reuses the previous search |
| BFS 2D (baseline) | Fewest cells, ignores turns and costs |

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

