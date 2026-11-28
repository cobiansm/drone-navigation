# Test maps from text | '#' wall  '.' free  '?' unknown (known map only)
from drone.known_map import KnownMap
from drone.scenario import FREE, WALL, Scenario


def map_from_text(lines):
    m = KnownMap(len(lines), len(lines[0]))
    for r, row in enumerate(lines):
        for c, ch in enumerate(row):
            if ch == "#":
                m.cells[(r, c)] = WALL
            elif ch != "?":
                m.cells[(r, c)] = FREE
    return m


def scenario_from_text(lines, drones, goals):
    cells = [[WALL if ch == "#" else FREE for ch in row] for row in lines]
    return Scenario(cells, list(goals), list(drones))
