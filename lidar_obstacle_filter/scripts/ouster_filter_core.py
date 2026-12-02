from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class OusterConfig:
    marking_min_z: float = -0.70
    marking_max_z: float = 0.10
    min_range: float = 0.10
    marking_max_range: float = 8.0


def extract_obstacles(xyz, cfg):
    """Extract obstacles using squared horizontal range and height limits."""
    pts = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    x, y, z = pts.T
    dist_sq = x*x + y*y

    marking_mask = (
        np.isfinite(pts).all(axis=1)
        & (dist_sq >= cfg.min_range**2)
        & (dist_sq <= cfg.marking_max_range**2)
        & (z >= cfg.marking_min_z)
        & (z <= cfg.marking_max_z)
    )
    return pts[marking_mask]
