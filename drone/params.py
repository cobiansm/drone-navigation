# Simulation parameters | single source for GUI + benchmark
import math
from dataclasses import asdict, dataclass


@dataclass
class Params:
    # Sensor
    fov: float = 90.0            # field of view (deg)
    view_range: int = 5          # view distance (cells)

    # Motion | action times (s) | defaults: ideal model | calibrated: measured in Webots (drone/calibration.py)
    t_rot: float = 0.5           # time per 45° turn (s)
    t_move: float = 1.0          # time per straight move, 1 cell (s) | effective speed = cell size / t_move
    t_diag: float = math.sqrt(2)  # time per diagonal move (s)
    c_unknown: float = 0.0       # planning penalty: enter unknown cell (s)

    # Mission
    hidden_goal: bool = False    # goal unknown until seen

    # Scenario
    map_type: str = "random"     # random | maze | empty
    size: int = 25               # square grid: size x size cells
    density: float = 0.25        # obstacle ratio (random map only)
    seed: int = 0

    def to_dict(self):
        return asdict(self)

    # Unknown keys ignored (old JSON files)
    @classmethod
    def from_dict(cls, data):
        return cls(**{k: v for k, v in data.items() if k in cls.__dataclass_fields__})
