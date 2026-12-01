"""ROS-independent, bounded topic/TF telemetry; no control decisions."""
from collections import deque
from dataclasses import dataclass
import math
import time

METRICS = ('rate_hz', 'max_gap_ms', 'age_ms', 'delay_ms', 'max_delay_ms')
SHARED = {'whill': '/whill/states/model_cr2', 'ouster': '/ouster/points',
          'urg_front': '/urg_front/scan', 'urg_left': '/urg_left/scan',
          'urg_right': '/urg_right/scan', 'ouster_obstacles': '/ouster/obstacles',
          'ouster_clearing': '/ouster/clearing', 'alignment': '/alignment_status'}
TERMINAL = {'completed', 'aborted', 'safety_warning'}


def numeric(value, signed=False):
    try:
        return float(value) if type(value) in (int, float) and math.isfinite(value) and (signed or value >= 0) else None
    except (OverflowError, ValueError):
        return None


class TopicMetrics:
    def __init__(self, capacity=10000):
        self.samples = deque(maxlen=capacity)
        self.last = None
        self.last_stamp = None
        self.last_advance = None

    def receive(self, now=None, delay_ms=None, stamp_ns=None):
        now = time.monotonic() if now is None else now
        self.last = now
        if stamp_ns is not None and (self.last_stamp is None or stamp_ns > self.last_stamp):
            self.last_advance = now
        elif stamp_ns is not None and stamp_ns < self.last_stamp:
            # Clock reset: do not keep an epoch's samples.
            self.last_advance = None
        if stamp_ns is not None:
            self.last_stamp = stamp_ns
        self.samples.append((now, numeric(delay_ms, signed=True)))

    def snapshot(self, now, window):
        while self.samples and now - self.samples[0][0] > window:
            self.samples.popleft()
        times = [s[0] for s in self.samples]
        delays = [s[1] for s in self.samples if s[1] is not None]
        span = times[-1] - times[0] if len(times) > 1 else 0
        return {'rate_hz': round((len(times)-1)/span, 2) if span > 0 else None,
                'max_gap_ms': round(max(b-a for a,b in zip(times,times[1:]))*1000, 1) if len(times)>1 else None,
                'age_ms': round(max(0, now-self.last)*1000, 1) if self.last is not None else None,
                'delay_ms': round(self.samples[-1][1], 1) if self.samples and self.samples[-1][1] is not None else None,
                'max_delay_ms': round(max(delays), 1) if delays else None,
                'stamp_age_ms': round(max(0, now-self.last_advance)*1000, 1) if self.last_advance is not None else None}


def observe(node, metrics, msg, now=None):
    """header age in ROS clock domain; callback arrival uses monotonic clock."""
    delay, stamp_ns = None, None
    stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
    if stamp is not None:
        ns = int(stamp.sec)*1000000000 + int(stamp.nanosec)
        clock_ns = node.get_clock().now().nanoseconds
        if ns > 0 and clock_ns > 0:
            stamp_ns = ns
            delay = (clock_ns-ns)/1e6
    metrics.receive(now, delay, stamp_ns)


@dataclass(frozen=True)
class Spec:
    name: str
    msg_type: str
    group: str
    mode: str
    expected: float
    timeout: float
    delay: float
    activation: str
    source: str

    @classmethod
    def parse(cls, row):
        n,t,g,m,h,z,d,a,s = [v.strip() for v in row.split('|')]
        h,z,d = map(float,(h,z,d))
        if not n or m not in ('all','slam','ekf','ekf3d') or a not in ('always','moving','route','event','static') or s not in ('shared','direct','heavy','tf'):
            raise ValueError(f'Invalid topic spec: {row}')
        if not all(math.isfinite(x) and x >= 0 for x in (h,z,d)) or z <= 0:
            raise ValueError(f'Invalid thresholds: {row}')
        return cls(n,t,g,m,h,z,d,a,s)


def applies(spec, mode, ekf3d):
    return spec.mode == 'all' or spec.mode == mode or (spec.mode == 'ekf3d' and mode == 'ekf' and ekf3d)


def classify(spec, row, phase, route_seen, available=True):
    if not available:
        return 'unavailable'
    age, rate, delay = (row.get(k) for k in ('age_ms','rate_hz','delay_ms'))
    if spec.activation == 'static':
        return 'ok' if age is not None else 'waiting'
    if spec.activation == 'event':
        return 'event'  # No periodic failure criterion.
    if spec.activation in ('moving','route'):
        if not route_seen:
            return 'conditional'  # No route telemetry is not proof of idle.
        active = phase not in TERMINAL and phase != 'preflight' if spec.activation == 'route' else phase in ('navigating','aligning')
        if not active:
            return 'inactive'
    if age is None:
        return 'waiting'
    if age > spec.timeout*1000:
        return 'lost'
    if spec.activation == 'always' and row.get('stamp_age_ms') is not None and spec.msg_type == 'TF' and row['stamp_age_ms'] > spec.timeout*1000:
        return 'warning'
    if (spec.expected > 0 and rate is not None and rate < spec.expected*0.7) or (spec.delay > 0 and delay is not None and delay > spec.delay):
        return 'warning'
    if spec.expected > 0 and rate is None:
        return 'waiting'
    return 'ok'
