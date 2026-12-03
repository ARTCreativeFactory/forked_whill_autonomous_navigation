import math
from pathlib import Path
import time
from map_geometry import GridMap
from mission_route import protected
from route_timing import timing
from robot_system_monitor.abnormality_detection import pose_failure_reason


def may_skip(waypoint, count, limit, blocked):
    return (blocked and count < limit and not protected(waypoint))


def angle_diff(a, b):
    return math.atan2(math.sin(a-b), math.cos(a-b))


def planar_transform(point, translation, yaw):
    x, y, heading = point
    c, s = math.cos(yaw), math.sin(yaw)
    return (translation[0]+c*x-s*y, translation[1]+s*x+c*y,
            angle_diff(heading+yaw, 0.0))


def grid_from_costmap(msg):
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
        self.nav, self.tf_buffer, self.static_grid = nav, tf_buffer, static_grid
        self.footprint, self.clearance, self.args = footprint, clearance, args
        self.latest = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.subscription = nav.create_subscription(Costmap, '/local_costmap/costmap_raw', self.callback, qos)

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
        timeout = timing(self.nav, 'recovery_costmap_timeout_sec')
        if time.monotonic()-received > timeout or not 0 <= self.age(msg.header.stamp) <= timeout:
            return ['local costmap stale']
        return []

    def check_hold(self, gate, motion, watchdog):
        from robot_system_monitor.health import require_healthy
        require_healthy(gate, 'Route recovery health check failed')
        if not watchdog.hold:
            raise RuntimeError('Watchdog hold is not active')
        if not motion.stopped():
            whill = getattr(motion, 'whill', None)
            if whill is None:
                raise RuntimeError('Robot stop not confirmed')
            raise RuntimeError(
                f'WHILL stop not confirmed: '
                f'left={whill.left_motor_speed:.4f} km/h, '
                f'right={whill.right_motor_speed:.4f} km/h, '
                f'limit={whill.motor_speed_threshold_kmh:.4f} km/h, '
                f'stable={whill.stable_elapsed():.3f}s/'
                f'{whill.stable_time:.3f}s, '
                f'whill_healthy={whill.healthy()}'
            )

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
        reason = pose_failure_reason(
            pose,
            Time.from_msg(tf.header.stamp).nanoseconds,
            self.nav.get_clock().now().nanoseconds,
            timing(self.nav, 'recovery_pose_tf_timeout_sec'),
        )
        if reason is not None:
            raise RuntimeError(f'Robot pose invalid or stale: {reason}')
        return pose

    def snapshot(self, gate, motion, watchdog):
        from rclpy.time import Time
        from tf2_ros import TransformException
        started = time.monotonic()
        until = started+timing(self.nav, 'recovery_snapshot_timeout_sec')
        while time.monotonic() < until:
            self.spin(gate, motion, watchdog)
            if self.latest is None or self.latest[0] < started:
                continue
            msg = self.latest[1]
            if not 0 <= self.age(msg.header.stamp) <= timing(self.nav, 'recovery_costmap_timeout_sec'):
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
