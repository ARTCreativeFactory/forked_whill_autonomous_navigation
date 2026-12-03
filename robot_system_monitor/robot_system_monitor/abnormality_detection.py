import math

NSEC_PER_SEC = 1_000_000_000

def timestamp_age_sec(stamp_ns, now_ns):
    return (now_ns - stamp_ns) / NSEC_PER_SEC

def timestamp_failure_reason(stamp_ns, now_ns, timeout, previous_stamp_ns=None):
    if stamp_ns <= 0:
        return 'invalid timestamp'
    if previous_stamp_ns is not None and stamp_ns <= previous_stamp_ns:
        return 'timestamp did not advance'
    age = timestamp_age_sec(stamp_ns, now_ns)
    if not 0.0 <= age <= timeout:
        return (
            f'source timestamp outside freshness window '
            f'(age={age:.3f}s, limit={timeout:.3f}s)'
        )
    return None

def finite_values(*values):
    return all(math.isfinite(value) for value in values)