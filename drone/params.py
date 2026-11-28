# Simulation parameters | single source for GUI + benchmark
import math
from dataclasses import asdict, dataclass


@dataclass
class Params:
    # Sensor
    fov: float = 90.0            # field of view (deg)
    view_range: int = 5          # view distance (cells)

    # Motion | move time fixed: 1 s per cell (straight), √2 s (diagonal)
    t_rot: float = 0.5           # time per 45° turn (s)
    c_unknown: float = 0.0       # planning penalty: enter unknown cell (s)

    # Mission
    hidden_goal: bool = False    # goal unknown until seen

    # Scenario
    map_type: str = "random"     # random | maze | empty
    size: int = 25               # square grid: size x size cells
    density: float = 0.25        # obstacle ratio (random map only)
    seed: int = 0

    # Straight move time (s)
    @property
    def t_move(self):
        return 1.0

    # Diagonal move time (s)
    @property
    def t_diag(self):
        return math.sqrt(2)

    def to_dict(self):
        return asdict(self)

    # Unknown keys ignored (old JSON files)
    @classmethod
    def from_dict(cls, data):
        return cls(**{k: v for k, v in data.items() if k in cls.__dataclass_fields__})
