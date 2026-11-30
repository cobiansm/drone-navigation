# Export scenario -> Webots world (.wbt) | Webots R2025a
# 1 cell = `cell` meters | walls: boxes merged per row (fewer objects) | goal: visual only
# Drone: DJI Mavic 2 PRO (Webots PROTO) | controller: webots/controllers/drone_nav
# CLI: py -m drone.export_webots scenarios/my_map.json [--planner "D* Lite"] [--cell 1.0]
import argparse
import math
import os
import shutil
import subprocess
import sys

from .model import DIRS
from .params import Params
from .scenario import Scenario

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WORLDS_DIR = os.path.join(ROOT, "webots", "worlds")

PROTO_URL = "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects"
EXTERNPROTOS = [
    "objects/backgrounds/protos/TexturedBackground.proto",
    "objects/backgrounds/protos/TexturedBackgroundLight.proto",
    "objects/floors/protos/Floor.proto",
    "robots/dji/mavic/protos/Mavic2Pro.proto",
]


# Grid -> world | grid center at origin | row grows south (-y) | col grows east (+x)
def cell_to_world(r, c, n, cell):
    return (c - (n - 1) / 2) * cell, -(r - (n - 1) / 2) * cell


# Heading -> yaw (rad) | 0=E -> 0 | 2=S -> -pi/2
def heading_to_yaw(h):
    dr, dc = DIRS[h]
    return math.atan2(-dr, dc)


# Wall runs: [(row, first col, length)] | consecutive walls in a row -> one box
def wall_runs(scenario):
    runs = []
    for r in range(scenario.rows):
        c = 0
        while c < scenario.cols:
            if scenario.is_wall(r, c):
                start = c
                while c < scenario.cols and scenario.is_wall(r, c):
                    c += 1
                runs.append((r, start, c - start))
            else:
                c += 1
    return runs


def _f(x):
    text = f"{x:.4f}".rstrip("0").rstrip(".")
    return "0" if text in ("", "-0") else text


# Camera rotation: yaw 90° (face +y / north) then pitch down | quaternion -> axis-angle
def _look_north_down(pitch):
    cz, sz = math.cos(math.pi / 4), math.sin(math.pi / 4)
    cy, sy = math.cos(pitch / 2), math.sin(pitch / 2)
    w, x, y, z = cz * cy, -sz * sy, cz * sy, sz * cy
    s = math.sqrt(1 - w * w)
    return x / s, y / s, z / s, 2 * math.acos(w)


def world_text(scenario, scenario_file, planner="D* Lite", cell=1.0, wall_height=2.0,
               altitude=1.0, controller="drone_nav", camera=True, fov=90.0):
    n = scenario.rows
    side = n * cell
    lines = ["#VRML_SIM R2025a utf8", ""]
    lines += [f'EXTERNPROTO "{PROTO_URL}/{p}"' for p in EXTERNPROTOS]
    lines += ["",
              "WorldInfo {",
              '  info [ "Drone navigation with limited visibility (exported from drone-navigation)" ]',
              '  title "Drone navigation"',
              "  basicTimeStep 8",                       # Mavic stabilization tuned for 8 ms
              "  defaultDamping Damping { linear 0.5 angular 0.5 }",
              "}"]

    # Viewpoint: south of the map, looking north, tilted down ~50°
    pitch = 0.95
    dist = side * 1.25
    ax, ay, az, angle = _look_north_down(pitch)
    lines += ["Viewpoint {",
              f"  orientation {_f(ax)} {_f(ay)} {_f(az)} {_f(angle)}",
              f"  position 0 {_f(-dist)} {_f(dist * math.tan(pitch))}",
              "}",
              "TexturedBackground {", "}",
              "TexturedBackgroundLight {", "}",
              "Floor {",
              f"  size {_f(side + 2 * cell)} {_f(side + 2 * cell)}",
              f"  tileSize {_f(cell)} {_f(cell)}",
              "  appearance PBRAppearance { baseColor 0.16 0.17 0.2 roughness 1 metalness 0 }",   # dark: unknown
              "}"]

    # Walls
    for i, (r, c0, length) in enumerate(wall_runs(scenario)):
        x0, y = cell_to_world(r, c0, n, cell)
        x = x0 + (length - 1) * cell / 2
        size = f"{_f(length * cell)} {_f(cell)} {_f(wall_height)}"
        appearance = ("DEF WALL_LOOK PBRAppearance { baseColor 0.54 0.58 0.65 roughness 1 metalness 0 }"
                      if i == 0 else "USE WALL_LOOK")
        lines += ["Solid {",
                  f"  translation {_f(x)} {_f(y)} {_f(wall_height / 2)}",
                  f"  children [ Shape {{ appearance {appearance} geometry Box {{ size {size} }} }} ]",
                  f'  name "wall_{i}"',
                  f"  boundingObject Box {{ size {size} }}",
                  "}"]

    # Goal marker (no collision)
    for i, (r, c) in enumerate(scenario.goals):
        x, y = cell_to_world(r, c, n, cell)
        lines += ["Pose {",
                  f"  translation {_f(x)} {_f(y)} 0.01",
                  "  children [ Shape { appearance PBRAppearance { baseColor 0.13 0.77 0.37 "
                  "emissiveColor 0.05 0.3 0.1 roughness 1 metalness 0 } "
                  f"geometry Cylinder {{ height 0.02 radius {_f(cell * 0.35)} }} }} ]",
                  "}"]

    # Overlay: empty group filled by the controller (explored cells, plan, trail, frontiers)
    lines += ["DEF OVERLAY Group {", "}"]

    # Drone | supervisor: lets its controller draw the overlay
    for r, c, h in scenario.drones[:1]:
        x, y = cell_to_world(r, c, n, cell)
        args = ["--scenario", scenario_file, "--planner", planner,
                "--cell", _f(cell), "--altitude", _f(altitude)] + (["--camera"] if camera else [])
        lines += ["Mavic2Pro {",
                  f"  translation {_f(x)} {_f(y)} 0.1",
                  f"  rotation 0 0 1 {_f(heading_to_yaw(h))}",
                  f'  controller "{controller}"',
                  "  controllerArgs [ " + " ".join(f'"{a}"' for a in args) + " ]",
                  "  supervisor TRUE",
                  # on-board camera: same horizontal field of view as the drone's sensor (max 150°)
                  f"  cameraSlot [ Camera {{ width 480 height 270 near 0.1 "
                  f"fieldOfView {_f(math.radians(min(fov, 150.0)))} }} ]" if camera else "  cameraSlot [ ]",
                  "}"]
    return "\n".join(lines) + "\n"


# Export: writes <name>.wbt + <name>.json (scenario + params) in the same folder
# camera: on-board camera, its point-of-view window appears in the 3D view (camera=False: no window)
def export(scenario, params, world_path, planner="D* Lite", cell=1.0, wall_height=2.0,
           altitude=1.0, controller="drone_nav", camera=True):
    if altitude >= wall_height:
        raise ValueError("Flight altitude must be below the wall height (2D model: no flying over walls).")
    folder = os.path.dirname(os.path.abspath(world_path))
    os.makedirs(folder, exist_ok=True)
    name = os.path.splitext(os.path.basename(world_path))[0]
    scenario.save(os.path.join(folder, name + ".json"), params)
    with open(world_path, "w", encoding="utf-8") as f:
        f.write(world_text(scenario, name + ".json", planner, cell, wall_height, altitude, controller, camera,
                           params.fov))
    return world_path


# Webots executable: WEBOTS_HOME | usual install folders | PATH | None if not found
def find_webots():
    candidates = []
    home = os.environ.get("WEBOTS_HOME")
    if home:
        candidates += [os.path.join(home, "msys64", "mingw64", "bin", "webots.exe"), os.path.join(home, "webots")]
    if sys.platform == "win32":
        folders = [os.path.join(os.environ.get("LOCALAPPDATA", ""), "Programs", "Webots"),   # install for one user
                   os.path.join(os.environ.get("ProgramFiles", ""), "Webots"),                # install for all users
                   os.path.join(os.environ.get("ProgramW6432", ""), "Webots")]
        candidates += [os.path.join(f, "msys64", "mingw64", "bin", "webots.exe") for f in folders]
    elif sys.platform == "darwin":
        candidates.append("/Applications/Webots.app/Contents/MacOS/webots")
    for path in candidates:
        if os.path.isfile(path):
            return path
    return shutil.which("webots")


# Opens the world in a new Webots window (does not wait for it)
def open_in_webots(world_path, executable=None):
    executable = executable or find_webots()
    if not executable:
        raise FileNotFoundError("Webots was not found. Install it or set the WEBOTS_HOME variable.")
    subprocess.Popen([executable, os.path.abspath(world_path)], close_fds=True,
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return executable


def main():
    ap = argparse.ArgumentParser(description="Export a scenario JSON to a Webots world")
    ap.add_argument("scenario", help="scenario JSON saved from the dashboard")
    ap.add_argument("--out", help="output .wbt (default: webots/worlds/<name>.wbt)")
    ap.add_argument("--planner", default="D* Lite")
    ap.add_argument("--cell", type=float, default=1.0, help="cell size (m)")
    ap.add_argument("--altitude", type=float, default=1.0, help="flight altitude (m)")
    ap.add_argument("--controller", default="drone_nav")
    ap.add_argument("--no-camera", action="store_true", help="no on-board camera (no point-of-view window)")
    a = ap.parse_args()
    scenario, data = Scenario.load(a.scenario)
    name = os.path.splitext(os.path.basename(a.scenario))[0]
    out = a.out or os.path.join(WORLDS_DIR, name + ".wbt")
    export(scenario, Params.from_dict(data or {}), out, a.planner, a.cell,
           altitude=a.altitude, controller=a.controller, camera=not a.no_camera)
    print("World written to", out)


if __name__ == "__main__":
    main()
