# Known map: hash table cell -> FREE | WALL | missing = unknown
from .scenario import FREE, WALL


class KnownMap:
    def __init__(self, rows, cols):
        self.rows = rows
        self.cols = cols
        self.cells = {}

    def inside(self, cell):
        return 0 <= cell[0] < self.rows and 0 <= cell[1] < self.cols

    # Returns: FREE | WALL | None (unknown) | outside = WALL
    def state(self, cell):
        if not self.inside(cell):
            return WALL
        return self.cells.get(cell)

    # Store observation | returns True if new or changed
    def mark(self, cell, value):
        if not self.inside(cell) or self.cells.get(cell, -1) == value:
            return False
        self.cells[cell] = value
        return True

    def percent(self):
        return 100.0 * len(self.cells) / (self.rows * self.cols)

    # Full map: everything known (optimal reference)
    @classmethod
    def full(cls, scenario):
        m = cls(scenario.rows, scenario.cols)
        for r in range(scenario.rows):
            for c in range(scenario.cols):
                m.cells[(r, c)] = WALL if scenario.is_wall(r, c) else FREE
        return m
