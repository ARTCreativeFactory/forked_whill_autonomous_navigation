import math

NSEC_PER_SEC = 1_000_000_000


def finite_values(*values):
    return all(math.isfinite(value) for value in values)


def timestamp_age_sec(stamp_ns, now_ns):
    return (now_ns - stamp_ns) / NSEC_PER_SEC


def timestamp_failure_reason(stamp_ns, now_ns, timeout, previous_stamp_ns=None):
    if stamp_ns <= 0:
        return f'invalid timestamp (stamp_ns={stamp_ns})'
    if previous_stamp_ns is not None and stamp_ns <= previous_stamp_ns:
        return (
            f'timestamp did not advance '
            f'(stamp_ns={stamp_ns}, previous_ns={previous_stamp_ns})'
        )
    age = timestamp_age_sec(stamp_ns, now_ns)
    if not 0.0 <= age <= timeout:
        return f'source timestamp outside freshness window (age={age:.3f}s, limit={timeout:.3f}s)'
    return None


def reception_failure_reason(last_received, now, timeout):
    if last_received is None:
        return 'not received'
    age = now - last_received
    if not 0.0 <= age <= timeout:
        return f'reception stale (age={age:.3f}s, limit={timeout:.3f}s)'
    return None


def pose_failure_reason(pose, stamp_ns, now_ns, timeout):
    if not finite_values(*pose):
        return f'nonfinite robot pose: {pose}'
    return timestamp_failure_reason(stamp_ns, now_ns, timeout)