"""Pure bounded dead-reckoning budget; no ROS dependency.
Measured displacement and covariance are proxies, not certified error bounds.
"""
from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class BridgeLimits:
    max_age_sec: float
    max_distance_m: float
    max_rotation_rad: float
    max_xy_std_m: float
    max_yaw_std_rad: float

    def __post_init__(self):
        if not all(math.isfinite(x) and x > 0 for x in vars(self).values()):
            raise ValueError('All enabled bridge limits must be finite and positive')
        if self.max_age_sec > 60.0:
            raise ValueError('Bridge history supports at most 60 seconds')


@dataclass(frozen=True)
class OdomSample:
    stamp_ns: int
    received: float
    xyz: tuple
    quat: tuple
    xy_std: float
    yaw_std: float


class OdomHistory:
    def __init__(self, limits, max_gap=0.2):
        self.limits = limits
        self.max_gap = max_gap
        self.samples = deque(maxlen=5000)

    def clear(self):
        self.samples.clear()

    def add(self, sample):
        values = (*sample.xyz, *sample.quat, sample.received, sample.xy_std, sample.yaw_std)
        norm = math.hypot(*sample.quat)
        if (sample.stamp_ns <= 0 or not all(math.isfinite(v) for v in values)
                or abs(norm - 1.0) > 0.02 or min(sample.xy_std, sample.yaw_std) <= 0):
            self.clear()
            return False
        if self.samples:
            last = self.samples[-1]
            dt = (sample.stamp_ns - last.stamp_ns) * 1e-9
            dr = sample.received - last.received
            if not 0 < dt <= self.max_gap or not 0 <= dr <= self.max_gap:
                self.clear()
        self.samples.append(sample)
        cutoff = sample.stamp_ns - int((self.limits.max_age_sec + self.max_gap) * 1e9)
        while len(self.samples) > 1 and self.samples[1].stamp_ns < cutoff:
            self.samples.popleft()
        return True

    def check(self, anchor_ns, now_ns, now):
        """Use all segments from the sample preceding the anchor (conservative overlap)."""
        samples = list(self.samples)
        if not samples or not samples[0].stamp_ns <= anchor_ns <= samples[-1].stamp_ns:
            return ['bridge: no continuous odometry history covering last fresh match']
        latest = samples[-1]
        if (not 0 <= (now_ns - latest.stamp_ns) * 1e-9 <= self.max_gap
                or not 0 <= now - latest.received <= self.max_gap):
            return ['bridge: recent odometry sample unavailable']
        start = max(i for i, s in enumerate(samples) if s.stamp_ns <= anchor_ns)
        used = samples[start:]
        if any(s.xy_std > self.limits.max_xy_std_m or s.yaw_std > self.limits.max_yaw_std_rad for s in used):
            return ['bridge: odometry covariance budget exceeded']
        distance, rotation = 0.0, 0.0
        for a, b in zip(used, used[1:]):
            distance += math.dist(a.xyz, b.xyz)
            dot = abs(sum(x*y for x, y in zip(a.quat, b.quat))) / (math.hypot(*a.quat)*math.hypot(*b.quat))
            rotation += 2.0 * math.acos(min(1.0, dot))
        reasons = []
        if distance > self.limits.max_distance_m:
            reasons.append(f'bridge: accumulated distance {distance:.3f} m exceeds budget')
        if rotation > self.limits.max_rotation_rad:
            reasons.append(f'bridge: accumulated rotation {rotation:.3f} rad exceeds budget')
        return reasons


def age_reasons(anchor_ns, anchor_monotonic, anchor_age, now_ns, now, limits):
    source_age = (now_ns - anchor_ns) * 1e-9
    elapsed = now - anchor_monotonic
    if not 0 <= source_age <= limits.max_age_sec or not 0 <= elapsed or anchor_age + elapsed > limits.max_age_sec:
        return ['bridge: last fresh localization exceeds time budget or clock invalid']
    return []
