# Sensor: view cone + occlusion | proximity ring (radius 1, 360°)
import math

from .model import DIRS
from .scenario import FREE, WALL


def _base_angle(h):
    dr, dc = DIRS[h]
    return math.atan2(dr, dc)


# Sense: update known map | returns newly known / changed cells
def sense(scenario, kmap, r, c, h, p):
    new = []

    def observe(cell):
        value = WALL if scenario.is_wall(*cell) else FREE
        if kmap.mark(cell, value):
            new.append(cell)

    observe((r, c))
    base = _base_angle(h)
    rays = max(2, int(p.fov // 5))
    for k in range(rays + 1):
        ang = base + math.radians(-p.fov / 2 + p.fov * k / rays)
        sin_a, cos_a = math.sin(ang), math.cos(ang)
        d = 0.5
        while d <= p.view_range:
            cell = (int(round(r + d * sin_a)), int(round(c + d * cos_a)))
            if not kmap.inside(cell):
                break
            observe(cell)
            if scenario.is_wall(*cell):
                break                    # occlusion: nothing behind a wall
            d += 0.5
    for dr, dc in DIRS:                  # proximity: always knows 8 neighbors
        cell = (r + dr, c + dc)
        if kmap.inside(cell):
            observe(cell)
    return new


# Cone outline (row, col) for drawing | cell center = +0.5
def cone_outline(r, c, h, p, segments=16):
    base = _base_angle(h)
    cr, cc = r + 0.5, c + 0.5
    points = [] if p.fov >= 360 else [(cr, cc)]
    for k in range(segments + 1):
        ang = base + math.radians(-p.fov / 2 + p.fov * k / segments)
        points.append((cr + p.view_range * math.sin(ang), cc + p.view_range * math.cos(ang)))
    return points
