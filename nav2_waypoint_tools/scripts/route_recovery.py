"""Saved-path retry/skip using the existing local costmap; no path search or motion commands."""
import math
from pathlib import Path
import time


def may_skip(waypoint, count, limit, blocked):
    return (blocked and count < limit and waypoint.skippable
            and not waypoint.orientation_required and waypoint.wait_time_sec == 0.0
            and waypoint.speed_limit_mps is None)


def distance(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


def angle_diff(a, b):
    return math.atan2(math.sin(a-b), math.cos(a-b))


def remaining_path(points, current, max_offset=0.50):
    """Trim only along the existing ordered reference. Reject ambiguous loop crossings.

    Never connect the actual pose to a path point with an invented straight line.
    Zero-length rotation samples remain in the untrimmed suffix.
    """
    if len(points) < 2 or not all(math.isfinite(v) for p in points for v in p):
        raise RuntimeError('Invalid saved reference')
    if not all(math.isfinite(v) for v in current):
        raise RuntimeError('Invalid live pose')
    arcs = [0.0]
    for a, b in zip(points, points[1:]):
        arcs.append(arcs[-1]+distance(a, b))
    offsets = [distance(current, p) for p in points]
    best = min(offsets)
    if best > max_offset:
        raise RuntimeError(f'Robot too far from remaining reference: {best:.3f} m')
    close = [i for i, d in enumerate(offsets) if d <= min(max_offset, best+0.05)]
    if arcs[close[-1]]-arcs[close[0]] > 0.50:
        raise RuntimeError('Ambiguous progress on saved reference')
    # Prefer earlier samples on a tie, preserving remaining in-place turns.
    index = min(close, key=lambda i: (offsets[i], i))
    return list(points[index:])


def join_paths(tail, following, seam_tolerance=0.01):
    if not tail or len(following) < 2 or distance(tail[-1], following[0]) > seam_tolerance:
        raise RuntimeError('Saved reference seam is discontinuous')
    # Preserve differing yaw even at the same position.
    return list(tail)+list(following[1:] if tail[-1] == following[0] else following)


def planar_transform(point, translation, yaw):
    x, y, heading = point
    c, s = math.cos(yaw), math.sin(yaw)
    return (translation[0]+c*x-s*y, translation[1]+s*x+c*y,
            angle_diff(heading+yaw, 0.0))


def grid_from_costmap(msg):
    from trajectory_waypoint_navigator import GridMap
    m = msg.metadata
    p, q = m.origin.position, m.origin.orientation
    w, h, r = m.size_x, m.size_y, float(m.resolution)
    if (msg.header.frame_id != 'odom' or not 0 < w*h <= 2_000_000
            or len(msg.data) != w*h or not math.isfinite(r) or r <= 0
            or not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w))
            or max(abs(q.x), abs(q.y), abs(q.z), abs(abs(q.w)-1)) > 1e-5):
        raise RuntimeError('Invalid local costmap geometry')
    # GridMap checks the entire padded footprint against lethal cells. Inflation
    # (1..253) is left to MPPI, not mistaken for positive obstacle evidence.
    lut = bytes(0 if i == 254 else 205 if i == 255 else 255 for i in range(256))
    raw = bytes(msg.data).translate(lut)
    pixels = b''.join(raw[j*w:(j+1)*w] for j in range(h-1, -1, -1))
    return GridMap(Path('.'), Path('.'), w, h, r, p.x, p.y, 0.0,
                   0.65, 0.196, False, pixels)


def observed_goal_blocked(static_grid, local_grid, target, local_target, footprint, clearance):
    if not static_grid.clearance_check(*target, footprint, clearance, True)[0]:
        return False
    safe, reason = local_grid.clearance_check(*local_target, footprint, clearance, False)
    # Positive lethal evidence only; out-of-window is not an obstacle result.
    return not safe and '障害物に接触' in reason


class RouteRecovery:
    def __init__(self, nav, tf_buffer, static_grid, footprint, clearance, args):
        from nav2_msgs.msg import Costmap
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from sensor_msgs.msg import PointCloud2
        from route_health_monitor import StampedInputGate
        self.nav, self.tf_buffer, self.static_grid = nav, tf_buffer, static_grid
        self.footprint, self.clearance, self.args = footprint, clearance, args
        self.latest = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.subscription = nav.create_subscription(Costmap, '/local_costmap/costmap_raw', self.callback, qos)
        self.sensor_gates = tuple(StampedInputGate(nav, PointCloud2, topic,
            lambda msg: None if msg.header.frame_id else 'empty frame', timeout=0.8)
            for topic in ('/ouster/obstacles', '/urg_front/obstacles', '/urg_left/obstacles', '/urg_right/obstacles'))

    def callback(self, msg):
        self.latest = (time.monotonic(), msg)

    def age(self, stamp):
        from rclpy.time import Time
        return (self.nav.get_clock().now()-Time.from_msg(stamp)).nanoseconds*1e-9

    def failure_reasons(self):
        if self.latest is None:
            return ['local costmap not received']
        received, msg = self.latest
        m = msg.metadata
        if msg.header.frame_id != 'odom' or not 0 < m.size_x*m.size_y <= 2_000_000 or len(msg.data) != m.size_x*m.size_y:
            return ['invalid local costmap geometry']
        if time.monotonic()-received > 0.8 or not 0 <= self.age(msg.header.stamp) <= 0.8:
            return ['local costmap stale']
        return []

    def check_hold(self, gate, motion, watchdog):
        from route_health_monitor import require_healthy
        require_healthy(gate, 'Saved route recovery health check failed')
        if not watchdog.hold or not motion.stopped():
            raise RuntimeError('Recovery requires confirmed stop and watchdog hold')

    def spin(self, gate, motion, watchdog):
        import rclpy
        if not rclpy.ok():
            raise RuntimeError('ROS shutdown during recovery')
        rclpy.spin_once(self.nav, timeout_sec=0.05)
        self.check_hold(gate, motion, watchdog)

    def wait(self, seconds, gate, motion, watchdog):
        self.check_hold(gate, motion, watchdog)
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            self.spin(gate, motion, watchdog)

    @staticmethod
    def yaw_of(q):
        values = (q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in values) or abs(sum(v*v for v in values)-1.0) > 0.02:
            raise RuntimeError('Invalid TF quaternion')
        return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def current_pose(self):
        from rclpy.time import Time
        tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        p, q = tf.transform.translation, tf.transform.rotation
        pose = (p.x, p.y, self.yaw_of(q))
        if not 0 <= self.age(tf.header.stamp) <= 0.5 or not all(math.isfinite(v) for v in pose):
            raise RuntimeError('Robot pose invalid or stale')
        return pose

    def snapshot(self, gate, motion, watchdog):
        from rclpy.time import Time
        from tf2_ros import TransformException
        started = time.monotonic()
        until = started+3.0
        while time.monotonic() < until:
            self.spin(gate, motion, watchdog)
            if self.latest is None or self.latest[0] < started:
                continue
            msg = self.latest[1]
            if not 0 <= self.age(msg.header.stamp) <= 0.8:
                continue
            try:
                tf = self.tf_buffer.lookup_transform('odom', 'map', Time.from_msg(msg.header.stamp))
            except TransformException:
                continue
            p, q = tf.transform.translation, tf.transform.rotation
            yaw = self.yaw_of(q)
            # The saved route and costmap are planar; do not silently flatten a
            # substantially tilted map/odom transform.
            if (not all(math.isfinite(v) for v in (p.x, p.y))
                    or abs(2*(q.w*q.x+q.y*q.z)) > math.sin(math.radians(5))
                    or abs(2*(q.w*q.y-q.z*q.x)) > math.sin(math.radians(5))):
                raise RuntimeError('Map-to-odom transform is not sufficiently planar')
            return grid_from_costmap(msg), (p.x, p.y), yaw
        raise RuntimeError('Fresh local costmap / matching TF unavailable')

    def target_blocked(self, target, gate, motion, watchdog):
        grid, translation, yaw = self.snapshot(gate, motion, watchdog)
        local_target = planar_transform(target, translation, yaw)
        return observed_goal_blocked(self.static_grid, grid, target, local_target, self.footprint, self.clearance)

    def remaining(self, points, gate, motion, watchdog):
        self.check_hold(gate, motion, watchdog)
        current = self.current_pose()
        grid, translation, yaw = self.snapshot(gate, motion, watchdog)
        local_current = planar_transform(current, translation, yaw)
        # Current footprint must be free of lethal/unknown cells. This is a
        # sampled start check, not a claim that the resulting reference is clear.
        if not grid.clearance_check(*local_current, self.footprint, 0.0, True)[0]:
            raise RuntimeError('Current footprint is unsafe in local costmap')
        self.check_hold(gate, motion, watchdog)
        return remaining_path(points, self.current_pose(), self.args.recovery_max_offset)
