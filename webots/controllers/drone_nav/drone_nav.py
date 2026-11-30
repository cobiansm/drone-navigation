# Webots controller: drone navigation with limited visibility
# High level (own): drone/ package -> target choice, planner, replanning (same code as the dashboard)
# Low level: Mavic 2 PRO attitude/altitude stabilization from the Cyberbotics example controller
#            mavic2pro_patrol.py (Copyright 1996-2024 Cyberbotics Ltd., Apache License 2.0)
# Position hold (own): PD on body-frame error -> pitch/roll disturbances | P on yaw error
# Sensor: virtual (view cone + occlusion over the scenario grid) at the cell reached by the drone
# Costs: each action is flown; its real simulated duration is measured and passed to apply()
# Overlay (supervisor): explored cells, planned route, trail and frontiers drawn on the floor
import argparse
import json
import math
import os
import sys
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
WORLDS_DIR = os.path.join(ROOT, "webots", "worlds")
RESULTS_DIR = os.path.join(ROOT, "webots", "results")
sys.path.insert(0, ROOT)

from controller import Supervisor  # noqa: E402  (Webots Python API)

from drone.exploration import frontiers  # noqa: E402
from drone.export_webots import cell_to_world, heading_to_yaw  # noqa: E402
from drone.params import Params  # noqa: E402
from drone.planners import PLANNERS  # noqa: E402
from drone.scenario import FREE, Scenario  # noqa: E402
from drone.simulation import Simulation  # noqa: E402
from drone.webots_overlay import explored_node, frontier_node, plan_node, trail_node  # noqa: E402

# Settle tolerances: action done when the drone is stable on the target
POS_TOL = 0.12          # m
YAW_TOL = 0.07          # rad (~4°)
SPEED_TOL = 0.15        # m/s
YAW_RATE_TOL = 0.15     # rad/s
ALT_TOL = 0.1           # m
ACTION_TIMEOUT = 30.0   # s


def clamp(value, lo, hi):
    return min(max(value, lo), hi)


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class Mavic(Supervisor):
    # Stabilization constants (Cyberbotics example, empirically found)
    K_VERTICAL_THRUST = 68.5
    K_VERTICAL_OFFSET = 0.6
    K_VERTICAL_P = 3.0
    K_ROLL_P = 50.0
    K_PITCH_P = 30.0

    # Position / yaw hold (own tuning in headless runs: fastest stable set, no timeouts on 15x15 maps)
    K_POS = 5.0         # error (m) -> tilt command
    K_VEL = 3.5         # damping on velocity (m/s)
    MAX_TILT = 2.5
    K_YAW = 9.0
    K_YAW_RATE = 1.5
    MAX_YAW = 4.5

    def __init__(self, camera_on=False):
        super().__init__()
        self.time_step = int(self.getBasicTimeStep())
        self.imu = self.getDevice("inertial unit")
        self.gps = self.getDevice("gps")
        self.gyro = self.getDevice("gyro")
        for dev in (self.imu, self.gps, self.gyro):
            dev.enable(self.time_step)
        camera = self.getDevice("camera") if camera_on else None
        if camera:
            camera.enable(self.time_step)                   # on-board view (not used by the planner)
        pitch_motor = self.getDevice("camera pitch")
        if pitch_motor:
            pitch_motor.setPosition(0.2)                    # camera slightly down: sees the walls ahead
        self.motors = [self.getDevice(name) for name in
                       ("front left propeller", "front right propeller",
                        "rear left propeller", "rear right propeller")]
        for m in self.motors:
            m.setPosition(float("inf"))
            m.setVelocity(1)
        self.prev = None
        self.velocity = (0.0, 0.0)
        self.speeds = [0.0] * 4

    # Pose: x, y, altitude, roll, pitch, yaw, yaw rate | velocity from GPS differences
    def read(self):
        x, y, z = self.gps.getValues()
        roll, pitch, yaw = self.imu.getRollPitchYaw()
        roll_rate, pitch_rate, yaw_rate = self.gyro.getValues()
        dt = self.time_step / 1000.0
        if self.prev is not None:
            self.velocity = ((x - self.prev[0]) / dt, (y - self.prev[1]) / dt)
        self.prev = (x, y)
        return x, y, z, roll, pitch, yaw, roll_rate, pitch_rate, yaw_rate

    # One control step towards (tx, ty, target yaw) at `altitude` | returns settle errors
    def control(self, tx, ty, tyaw, altitude):
        x, y, z, roll, pitch, yaw, roll_rate, pitch_rate, yaw_rate = self.read()
        ex, ey = tx - x, ty - y
        vx, vy = self.velocity
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        forward_err, left_err = cos_y * ex + sin_y * ey, -sin_y * ex + cos_y * ey
        forward_vel, left_vel = cos_y * vx + sin_y * vy, -sin_y * vx + cos_y * vy

        airborne = z > 0.5 * altitude
        if airborne:
            pitch_dist = -clamp(self.K_POS * forward_err - self.K_VEL * forward_vel, -self.MAX_TILT, self.MAX_TILT)
            roll_dist = clamp(self.K_POS * left_err - self.K_VEL * left_vel, -self.MAX_TILT, self.MAX_TILT)
            yaw_err = wrap(tyaw - yaw)
            yaw_dist = clamp(self.K_YAW * yaw_err - self.K_YAW_RATE * yaw_rate, -self.MAX_YAW, self.MAX_YAW)
        else:
            pitch_dist = roll_dist = yaw_dist = 0.0
            yaw_err = wrap(tyaw - yaw)

        roll_input = self.K_ROLL_P * clamp(roll, -1, 1) + roll_rate + roll_dist
        pitch_input = self.K_PITCH_P * clamp(pitch, -1, 1) + pitch_rate + pitch_dist
        vertical_input = self.K_VERTICAL_P * pow(clamp(altitude - z + self.K_VERTICAL_OFFSET, -1, 1), 3.0)

        fl = self.K_VERTICAL_THRUST + vertical_input - yaw_dist + pitch_input - roll_input
        fr = self.K_VERTICAL_THRUST + vertical_input + yaw_dist + pitch_input + roll_input
        rl = self.K_VERTICAL_THRUST + vertical_input + yaw_dist - pitch_input - roll_input
        rr = self.K_VERTICAL_THRUST + vertical_input - yaw_dist - pitch_input + roll_input
        self.speeds = [fl, fr, rl, rr]
        self.motors[0].setVelocity(fl)
        self.motors[1].setVelocity(-fr)
        self.motors[2].setVelocity(-rl)
        self.motors[3].setVelocity(rr)
        return {"pos": math.hypot(ex, ey), "yaw": abs(yaw_err), "speed": math.hypot(vx, vy),
                "yaw_rate": abs(yaw_rate), "alt": abs(altitude - z), "x": x, "y": y, "z": z}

    # Relative power ~ sum(omega^3) (propeller power grows with the cube of its speed)
    def power(self):
        return sum(abs(w) ** 3 for w in self.speeds) * 1e-6


# Overlay: nodes inserted in the world's OVERLAY group | does nothing if the world has no such group
class Overlay:
    def __init__(self, robot, n, cell, enabled=True):
        group = robot.getFromDef("OVERLAY") if enabled else None
        self.field = group.getField("children") if group else None
        self.n, self.cell = n, cell
        self.nodes = {}                                     # replaceable layers: plan, frontiers

    def _insert(self, text):
        if self.field is None or not text:
            return None
        self.field.importMFNodeFromString(-1, text)
        return self.field.getMFNode(-1)

    def _replace(self, key, text):
        old = self.nodes.pop(key, None)
        if old:
            old.remove()
        node = self._insert(text)
        if node:
            self.nodes[key] = node

    # Newly sensed cells: the free ones become explored tiles
    def explored(self, sim, cells):
        self._insert(explored_node([c for c in cells if sim.kmap.state(c) == FREE], self.n, self.cell))

    # Remaining route + frontiers while exploring (hidden goal)
    def plan(self, sim, d, nxt):
        cells = [d.state[:2], nxt[:2]] + [s[:2] for s in d.plan]
        unknown = [c for c in cells if sim.kmap.state(c) is None]           # not seen yet: drawn faint
        self._replace("plan", plan_node(cells, self.n, self.cell, unknown))
        self._replace("frontiers", frontier_node(frontiers(sim.kmap), self.n, self.cell) if d.exploring else None)

    def trail(self, a, b):
        if a[:2] != b[:2]:
            self._insert(trail_node([a[:2], b[:2]], self.n, self.cell))

    def finish(self):
        self._replace("plan", None)
        self._replace("frontiers", None)


def settled(err):
    return (err["pos"] < POS_TOL and err["yaw"] < YAW_TOL and err["speed"] < SPEED_TOL
            and err["yaw_rate"] < YAW_RATE_TOL and err["alt"] < ALT_TOL)


def action_kind(a, b):
    if a[:2] == b[:2]:
        return "turn 45"
    return "move diagonal" if a[2] % 2 else "move straight"


def parse_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", required=True, help="scenario JSON (relative to webots/worlds)")
    ap.add_argument("--planner", default="D* Lite")
    ap.add_argument("--cell", type=float, default=1.0)
    ap.add_argument("--altitude", type=float, default=1.0)
    ap.add_argument("--exit-when-done", action="store_true", help="stop the controller after the report")
    ap.add_argument("--camera", action="store_true", help="enable the on-board camera (point-of-view window)")
    ap.add_argument("--no-overlay", action="store_true", help="do not draw explored cells / plan / trail")
    ap.add_argument("--snapshot", action="store_true", help="save the 3D view as PNG next to the results")
    ap.add_argument("--snapshot-at", type=float, default=None, help="also save the 3D view at this time (s)")
    return ap.parse_args()


def main():
    args = parse_args()
    path = args.scenario if os.path.isabs(args.scenario) else os.path.join(WORLDS_DIR, args.scenario)
    scenario, data = Scenario.load(path)
    p = Params.from_dict(data or {})
    robot = Mavic(camera_on=args.camera)
    n, cell, alt = scenario.rows, args.cell, args.altitude

    try:
        sim = Simulation(scenario, p, PLANNERS[args.planner]())
    except KeyError:
        print(f"[drone_nav] Unknown planner '{args.planner}'. Options: {list(PLANNERS)}")
        return
    if not sim.drones:
        print("[drone_nav] Scenario has no drone.")
        return
    d = sim.drones[0]
    overlay = Overlay(robot, n, cell, enabled=not args.no_overlay)
    overlay.explored(sim, sim.take_new())                   # cells seen from the start

    def setpoint(state):
        x, y = cell_to_world(state[0], state[1], n, cell)
        return x, y, heading_to_yaw(state[2])

    tx, ty, tyaw = setpoint(d.state)
    phase, current, t_start = "takeoff", None, 0.0
    energy, action_energy = 0.0, 0.0
    measured = defaultdict(list)
    dt = robot.time_step / 1000.0
    print(f"[drone_nav] Scenario {os.path.basename(path)} | planner {args.planner} | "
          f"hidden goal {p.hidden_goal} | cell {cell} m | altitude {alt} m")

    while robot.step(robot.time_step) != -1:
        if args.snapshot_at is not None and robot.getTime() >= args.snapshot_at:
            image = os.path.join(RESULTS_DIR, f"{os.path.splitext(os.path.basename(args.scenario))[0]}"
                                              f"_t{args.snapshot_at:g}.png")
            os.makedirs(RESULTS_DIR, exist_ok=True)
            robot.exportImage(image, 90)
            print("[drone_nav] 3D view saved to", image)
            args.snapshot_at = None
        err = robot.control(tx, ty, tyaw, alt)
        e = robot.power() * dt
        energy += e
        action_energy += e

        if phase == "takeoff":
            if settled(err):
                phase = "nav"
                print(f"[drone_nav] Take-off done at t={robot.getTime():.1f} s")

        elif phase == "nav":
            if current is None:
                if d.done:
                    phase = "done"
                    overlay.finish()
                    report(sim, d, args, measured, energy, robot.getTime(), robot)
                    if args.exit_when_done:
                        break
                    continue
                try:
                    current = sim.decide(d)
                except NotImplementedError as exc:
                    print(f"[drone_nav] {exc}. Use 'D* Lite' or 'BFS 2D' meanwhile.")
                    phase = "done"
                    continue
                if current is not None:
                    overlay.plan(sim, d, current)
                    tx, ty, tyaw = setpoint(current)
                    t_start, action_energy = robot.getTime(), 0.0
            elif settled(err) or robot.getTime() - t_start > ACTION_TIMEOUT:
                elapsed = robot.getTime() - t_start
                if elapsed > ACTION_TIMEOUT:
                    print(f"[drone_nav] Action timeout {d.state} -> {current}")
                measured[action_kind(d.state, current)].append((elapsed, action_energy))
                before = d.state
                sim.apply(d, current, elapsed)
                overlay.trail(before, d.state)
                overlay.explored(sim, sim.take_new())
                current = None


# Report: console + webots/results/<scenario>_<planner>.json
def report(sim, d, args, measured, energy, t_total, robot=None):
    m = sim.metrics()[0]
    model = {"turn 45": sim.p.t_rot, "move straight": sim.p.t_move, "move diagonal": sim.p.t_diag}
    actions = {}
    for kind, values in measured.items():
        times = [t for t, _ in values]
        actions[kind] = {"count": len(values), "mean_time_s": sum(times) / len(times),
                         "min_time_s": min(times), "max_time_s": max(times),
                         "mean_energy": sum(en for _, en in values) / len(values),
                         "model_time_s": model[kind]}
    result = {"scenario": args.scenario, "planner": args.planner, "status": m["status"],
              "success": m["success"], "flight_time_s": m["time"], "sim_time_total_s": t_total,
              "turns": m["turns"], "moves": m["moves"], "replans": m["replans"],
              "expanded": m["expanded"], "cpu_ms": m["cpu_ms"], "energy_rel": energy,
              "map_discovered_pct": sim.kmap.percent(), "actions": actions}
    print("[drone_nav] Finished:", m["status"])
    for kind, a in actions.items():
        print(f"[drone_nav]   {kind}: {a['count']} x {a['mean_time_s']:.2f} s (model {a['model_time_s']:.2f} s)")
    print(f"[drone_nav]   flight time {m['time']:.1f} s | turns {m['turns']} | moves {m['moves']} | "
          f"replans {m['replans']} | relative energy {energy:.1f}")
    os.makedirs(RESULTS_DIR, exist_ok=True)
    name = os.path.splitext(os.path.basename(args.scenario))[0]
    planner = "".join(ch if ch.isalnum() else "_" for ch in args.planner).strip("_")
    out = os.path.join(RESULTS_DIR, f"{name}_{planner}.json")
    with open(out, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=2)
    print("[drone_nav] Results saved to", out)
    if args.snapshot and robot is not None:
        image = os.path.splitext(out)[0] + ".png"
        robot.exportImage(image, 90)
        print("[drone_nav] 3D view saved to", image)


if __name__ == "__main__":
    main()
