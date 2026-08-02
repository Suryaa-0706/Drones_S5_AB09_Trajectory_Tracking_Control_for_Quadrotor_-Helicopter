from dataclasses import dataclass, field
from typing import Dict, List
import numpy as np


def normalize(vec: np.ndarray, eps: float = 1e-9) -> np.ndarray:
    norm = np.linalg.norm(vec)
    if norm < eps:
        return vec.copy()
    return vec / norm


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def skew(v: np.ndarray) -> np.ndarray:
    return np.array(
        [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]],
        dtype=float,
    )


@dataclass
class History:
    time: List[float] = field(default_factory=list)
    data: Dict[str, List[np.ndarray]] = field(
        default_factory=lambda: {
            "position": [],
            "velocity": [],
            "attitude": [],
            "angular_velocity": [],
            "position_ref": [],
            "velocity_ref": [],
        }
    )

    def append(self, t: float, **signals: np.ndarray) -> None:
        self.time.append(t)
        for key, value in signals.items():
            if key in self.data:
                self.data[key].append(np.array(value, dtype=float))

    def as_array(self, key: str) -> np.ndarray:
        return np.array(self.data[key])
