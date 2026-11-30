# 3D overlay for Webots: what the drone knows, drawn on the floor while it flies
# Builds VRML node strings (no Webots needed here); the controller inserts them in the OVERLAY group
#   explored cells: gray tiles over the dark floor (known free cells), as in the 2D known map
#   plan: blue line through the remaining route (faint where it crosses cells not seen yet: optimistic guess)
#   trail: pink line through the cells already flown
#   frontiers (hidden goal, exploring): purple discs
import math

from .export_webots import cell_to_world

# Same colors as the 2D dashboard (RGB 0..1)
EXPLORED = (0.42, 0.45, 0.53)
PLAN = (0.3, 0.5, 1.0)
TRAIL = (1.0, 0.18, 0.58)
FRONTIER = (0.66, 0.33, 0.97)

# Heights above the floor (m): stacked so they never hide each other
Z_EXPLORED, Z_FRONTIER, Z_TRAIL, Z_PLAN = 0.004, 0.012, 0.02, 0.028


def _f(x):
    return f"{x:.4f}".rstrip("0").rstrip(".") if abs(x) > 1e-9 else "0"


def _look(color, transparency=0.0, glow=0.35):
    r, g, b = color
    return (f"PBRAppearance {{ baseColor {_f(r)} {_f(g)} {_f(b)} transparency {_f(transparency)} "
            f"emissiveColor {_f(r * glow)} {_f(g * glow)} {_f(b * glow)} roughness 1 metalness 0 }}")


# Flat box centered on (x, y) | yaw rotates it around the vertical axis
def _box(x, y, z, sx, sy, sz, look, yaw=0.0):
    return (f"Pose {{ translation {_f(x)} {_f(y)} {_f(z)} rotation 0 0 1 {_f(yaw)} "
            f"children [ Shape {{ appearance {look} geometry Box {{ size {_f(sx)} {_f(sy)} {_f(sz)} }} }} ] }}")


# Known free cells as one Group (one insert per batch of newly sensed cells)
def explored_node(cells, n, cell):
    if not cells:
        return None
    look = _look(EXPLORED, transparency=0.15, glow=0.15)
    side = cell * 0.94
    boxes = [_box(*cell_to_world(r, c, n, cell), Z_EXPLORED, side, side, 0.004, look) for r, c in cells]
    return "Group { children [ " + " ".join(boxes) + " ] }"


# Line through cell centers: one thin box per segment (consecutive equal cells = turns, skipped)
# faint: cells whose incoming segment is drawn translucent (route through cells not seen yet)
def line_node(cells, n, cell, color, z, width=0.07, faint=()):
    points = []
    for rc in cells:
        if not points or points[-1] != tuple(rc):
            points.append(tuple(rc))
    if len(points) < 2:
        return None
    solid, light = _look(color, glow=0.6), _look(color, transparency=0.7, glow=0.3)
    boxes = []
    for (r0, c0), (r1, c1) in zip(points, points[1:]):
        look = light if (r1, c1) in faint else solid
        x0, y0 = cell_to_world(r0, c0, n, cell)
        x1, y1 = cell_to_world(r1, c1, n, cell)
        length = math.hypot(x1 - x0, y1 - y0) + width                  # overlap: no gaps at the joints
        boxes.append(_box((x0 + x1) / 2, (y0 + y1) / 2, z, length, width, 0.006, look,
                          yaw=math.atan2(y1 - y0, x1 - x0)))
    return "Group { children [ " + " ".join(boxes) + " ] }"


# unknown: cells not sensed yet | the route through them is the optimistic guess (unknown = free)
def plan_node(cells, n, cell, unknown=()):
    return line_node(cells, n, cell, PLAN, Z_PLAN, width=0.1, faint=set(map(tuple, unknown)))


def trail_node(cells, n, cell):
    return line_node(cells, n, cell, TRAIL, Z_TRAIL, width=0.09)


def frontier_node(cells, n, cell):
    if not cells:
        return None
    look = _look(FRONTIER, glow=0.5)
    discs = []
    for r, c in cells:
        x, y = cell_to_world(r, c, n, cell)
        discs.append(f"Pose {{ translation {_f(x)} {_f(y)} {_f(Z_FRONTIER)} children [ Shape {{ appearance {look} "
                     f"geometry Cylinder {{ height 0.006 radius {_f(cell * 0.18)} }} }} ] }}")
    return "Group { children [ " + " ".join(discs) + " ] }"
