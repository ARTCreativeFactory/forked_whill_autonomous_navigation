from dataclasses import dataclass
from bisect import bisect_left, bisect_right
import math

from reference_path import reference_segment


def distance(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


def protected(w, mandatory_stop_waypoints=()):
    return (
        getattr(w, 'id', None) in mandatory_stop_waypoints
        or not w.skippable
        or w.orientation_required
        or w.wait_for_input
        or w.speed_limit_mps is not None
    )


def stop_boundary(w, final=False, mandatory_stop_waypoints=()):
    return (
        final
        or getattr(w, 'id', None) in mandatory_stop_waypoints
        or not w.skippable
        or w.wait_for_input
        or w.orientation_required
    )


def append_path(points, segment, seam=0.01):
    if not segment or any(len(p) != 3 or not all(math.isfinite(v) for v in p) for p in segment):
        raise ValueError('Invalid reference poses')
    if points and distance(points[-1], segment[0]) > seam:
        raise ValueError('Discontinuous reference seam')
    for p in segment:
        if not points or points[-1] != p:
            points.append(p)


@dataclass
class Section:
    points: list
    marks: list  # (waypoint, index in points)


def sections(waypoints, segments, mandatory_stop_waypoints=()):
    result, points, marks = [], [], []
    for i, w in enumerate(waypoints):
        append_path(points, segments[w.id])
        marks.append((w, len(points)-1))
        if stop_boundary(
                w, i == len(waypoints)-1, mandatory_stop_waypoints):
            result.append(Section(points, marks))
            points, marks = [points[-1]], []
    return result


def rebuild_section(current, waypoints, terminal_yaw, resolution=0.10):
    """Rebuild a reference section from the actual robot pose."""
    if not waypoints:
        raise ValueError('No remaining waypoints')
    segments = {}
    start = current
    for i, w in enumerate(waypoints):
        if i + 1 < len(waypoints):
            following = waypoints[i + 1]
            dx, dy = following.x - w.x, following.y - w.y
            yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-9 else start[2]
        else:
            yaw = terminal_yaw
        if w.orientation_required:
            yaw = w.yaw
        target = (w.x, w.y, yaw)
        segments[w.id] = reference_segment(
            start, target, resolution,
        )
        start = target
    rebuilt = sections(waypoints, segments)
    if len(rebuilt) != 1:
        raise RuntimeError('Unexpected stop boundary in rebuilt section')
    return rebuilt[0]


class MissedPoint(RuntimeError):
    def __init__(self, waypoint):
        self.waypoint = waypoint
        super().__init__(f'{waypoint.id}: passed reference without confirmed waypoint visit')


class Progress:
    """Monotonic arc progress, limited to the neighborhood of the last estimate.

    Reject jumps and excessive deviations; never search the whole route at a loop crossing.
    A waypoint requires both proximity and compatible ordered arc position.
    """
    def __init__(self, section, tolerance, max_offset=1.0, max_jump=0.5):
        self.section = section
        self.points = section.points
        self.arcs = [0.0]
        for a,b in zip(self.points,self.points[1:]):
            self.arcs.append(self.arcs[-1]+distance(a,b))
        self.tolerance, self.max_offset, self.max_jump = tolerance, max_offset, max_jump
        self.arc, self.previous, self.cursor = 0.0, None, 0

    def update(self, pose):
        if not all(math.isfinite(v) for v in pose):
            raise RuntimeError('Invalid progress pose')
        travel = 0.0 if self.previous is None else distance(pose,self.previous)
        if travel > self.max_jump:
            raise RuntimeError(f'Progress pose jump: {travel:.3f} m')
        self.previous = pose
        lo = max(0.0,self.arc-self.tolerance)
        hi = min(self.arcs[-1],self.arc+travel+min(0.10,self.tolerance))
        candidates = []
        first = max(0,bisect_left(self.arcs,lo)-1)
        last = min(len(self.points)-1,bisect_right(self.arcs,hi))
        for i in range(first,last):
            a,b = self.points[i:i+2]
            sa,sb = self.arcs[i:i+2]
            if sb < lo or sa > hi:
                continue
            length = sb-sa
            if length <= 1e-9:
                candidates.append((distance(pose,a),sa))
                continue
            t = ((pose[0]-a[0])*(b[0]-a[0])+(pose[1]-a[1])*(b[1]-a[1]))/(length*length)
            s = min(hi,sb,max(lo,sa,sa+t*length))
            t = (s-sa)/length
            candidates.append((distance(pose,(a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]))),s))
        if not candidates:
            candidates = [(distance(pose,self.points[0]),0.0)]
        error, arc = min(candidates)
        if error > self.max_offset:
            raise RuntimeError(f'Progress off reference: {error:.3f} m')
        # With a stationary sample, do not advance an unconfirmed projection.
        if travel > 1e-6 or self.arc == 0.0:
            self.arc = max(self.arc,arc)

    def next_visit(self, pose):
        if self.cursor >= len(self.section.marks)-1:
            return None  # terminal point is verified only after stopping
        w,index = self.section.marks[self.cursor]
        s = self.arcs[index]
        if abs(self.arc-s) <= self.tolerance and distance(pose,(w.x,w.y)) <= self.tolerance:
            # Speed increases must not be authorized merely by entering the approach circle.
            if w.speed_limit_mps is not None and self.arc+1e-8 < s:
                return None
            return w
        if self.arc > s+self.tolerance:
            raise MissedPoint(w)
        return None

    def advance(self, waypoint):
        if self.section.marks[self.cursor][0].id != waypoint.id:
            raise RuntimeError('Waypoint progress order violated')
        self.cursor += 1

    def suffix(self):
        # Keep the segment containing progress, including any in-place rotations at its start.
        index = max((i for i,s in enumerate(self.arcs) if s < self.arc-1e-8),default=0)
        while index > 0 and self.arcs[index-1] == self.arcs[index]:
            index -= 1
        return self.points[index:]


def effective_limit(nominal, pending):
    """Apply the next lower speed in advance; never raise before its waypoint."""
    next_limit = next((w.speed_limit_mps for w in pending if w.speed_limit_mps is not None),None)
    return nominal if next_limit is None else min(nominal,next_limit)
