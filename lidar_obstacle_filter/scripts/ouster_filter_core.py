from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class OusterConfig:
    marking_min_z: float = -0.70
    marking_max_z: float = 0.10
    min_range: float = 0.10
    marking_max_range: float = 8.0


def extract_obstacles(xyz, cfg):
    """Extract obstacle points using horizontal range and height limits."""
    pts = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    dist = np.hypot(pts[:, 0], pts[:, 1])

    valid = np.isfinite(pts).all(axis=1) & (dist >= cfg.min_range)
    marking_mask = (
        valid
        & (dist <= cfg.marking_max_range)
        & (pts[:, 2] >= cfg.marking_min_z)
        & (pts[:, 2] <= cfg.marking_max_z)
    )
    return pts[marking_mask]
