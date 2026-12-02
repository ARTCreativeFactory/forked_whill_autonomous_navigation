import math
import time
from types import SimpleNamespace

from mission_route import Progress, MissedPoint, sections, protected, effective_limit, distance
from saved_global_route import make_path, verify_static_path, send_path
from waypoint_route_core import route_heading
from route_timing import timing
from robot_system_monitor.health import require_healthy
from road_stop_client import RoadStopHold


def reference_segment(start, target, resolution=0.10):
    x,y,yaw = start
    tx,ty,tyaw = target
    if not math.isfinite(resolution) or resolution <= 0.0:
        raise ValueError('Invalid reference resolution')
    dx, dy = tx - x, ty - y
    length = math.hypot(dx, dy)
    if length <= 1e-9:
        return [start] if start == target else [start, target]
    count = max(1, math.ceil(length / resolution))
    if count > 20000:
        raise RuntimeError('Reference segment too long')
    heading = math.atan2(dy, dx)
    points = [start]
    for i in range(1, count):
        t = i / count
        points.append((x + dx*t, y + dy*t, heading))
    points.append(target)
    return points


def build_mission(nav, guard, gate, motion, manager, route, args,
                  mandatory_stop_waypoints=()):
    guard.check_hold(gate, motion, manager)
    current = guard.current_pose()
    segments = {}
    for i, waypoint in enumerate(route.waypoints):
        target = (
            waypoint.x,
            waypoint.y,
            route_heading(route, i),
        )
        segments[waypoint.id] = reference_segment(
            current, target, args.path_resolution,
        )
        current = target
        guard.spin(gate, motion, manager)
    last_spin = time.monotonic()

    def tick():
        nonlocal last_spin
        if time.monotonic() - last_spin >= 0.05:
            guard.spin(gate, motion, manager)
            last_spin = time.monotonic()

    verify_static_path(
        segments, guard.static_grid, guard.footprint,
        0.0, on_sample=tick,
    )
    guard.check_hold(gate, motion, manager)
    return sections(route.waypoints, segments, mandatory_stop_waypoints)


def execute_mission(nav, gate, motion, manager, speed_pub, events, guard, filtered,
                    args, controller_params, results, preflight_skips,
                    tf_buffer, helpers, road_stops=None):
    h = helpers
    checker = controller_params['goal_checker_plugins'][0]
    goal_tol = float(controller_params[checker]['xy_goal_tolerance'])
    mandatory_stop_waypoints = (
        road_stops.events.waypoint_ids if road_stops is not None else ()
    )
    mission = build_mission(
        nav, guard, gate, motion, manager, filtered, args,
        mandatory_stop_waypoints,
    )
    from nav_msgs.msg import Path as NavPath
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    route_pub = nav.create_publisher(NavPath,'/saved_global_route',qos)
    segment_pub = nav.create_publisher(NavPath,'/saved_global_segment',qos)
    route_pub.publish(make_path(nav,[p for section in mission for p in section.points]))
    print(f'Continuous mission: {len(mission)} FollowPath sections; waypoint reference path only', flush=True)
    events.send('started')
    for entry in preflight_skips.values():
        events.send('skipped',entry['id'],entry['reason'])
    nominal = args.initial_speed_limit
    consecutive_skips = 0

    def set_limit(limit):
        if manager.speed_limit != limit:
            manager.set_speed_limit(limit)
            speed_pub.set_limit(limit)
        events.progress.speed_limit = limit
        events.publish_status()
        require_healthy(gate,'Health check failed while setting speed')

    for section in mission:
        terminal = section.marks[-1][0]
        road_stop_event = (
            road_stops.event_for_waypoint(terminal.id)
            if road_stops is not None else None
        )
        progress = Progress(section,args.control_point_tolerance)
        pending = lambda: [w for w,_ in section.marks[progress.cursor:]]
        events.set_phase('planning',terminal.id)
        manager.set_hold(True)
        h.wait_stopped(nav,gate,motion)
        set_limit(effective_limit(nominal,pending()))
        retries, resumed = 0, False

        def record(w,status,reason=None):
            nonlocal consecutive_skips
            row = {'id':w.id,'status':status}
            if reason is not None:
                row['reason'] = reason
            results.append(row)
            events.send(status,w.id,reason)
            consecutive_skips = 0 if status == 'reached' else consecutive_skips+1

        def observe():
            nonlocal nominal
            pose = guard.current_pose()
            progress.update(pose)
            if road_stops is not None and road_stop_event is not None:
                remaining = max(0.0, progress.arcs[-1] - progress.arc)
                road_stops.activate_if_due(road_stop_event, remaining)
                stop_limit = road_stops.poll(nominal)
                if stop_limit is not None:
                    set_limit(stop_limit)
            while True:
                w = progress.next_visit(pose)
                if w is None:
                    break
                if w.speed_limit_mps is not None and motion.linear_speed > w.speed_limit_mps+motion.linear_threshold:
                    raise RuntimeError(f'{w.id}: actual speed exceeds waypoint limit')
                record(w,'reached')
                progress.advance(w)
                if w.speed_limit_mps is not None:
                    nominal = w.speed_limit_mps
                    set_limit(effective_limit(nominal,pending()))
                    events.send('speed_changed',w.id,str(manager.speed_limit))
                    # The speed service spins the executor; resample before any further visit.
                    break
            events.set_phase('navigating',pending()[0].id)

        def skip_missed(w):
            # Only positively observed persistent lethal occupancy permits a runtime skip.
            if (protected(w, mandatory_stop_waypoints)
                    or not args.enable_route_recovery
                    or consecutive_skips >= args.max_consecutive_skips):
                raise MissedPoint(w)
            target = (w.x,w.y,section.points[section.marks[progress.cursor][1]][2])
            if not guard.target_blocked(target,gate,motion,manager):
                raise MissedPoint(w)
            guard.wait(args.recovery_wait,gate,motion,manager)
            if not guard.target_blocked(target,gate,motion,manager):
                raise MissedPoint(w)
            record(w,'skipped','persistent_goal_obstacle')
            progress.advance(w)

        while True:
            current = h.check_current_pose(guard,gate,motion,manager)
            try:
                observe()
            except RoadStopHold:
                manager.set_hold(True)
                h.wait_stopped(nav,gate,motion)
                road_stops.wait_for_resume(
                    nav, gate, motion, manager, h.wait_stopped
                )
                observe()
            except MissedPoint as error:
                skip_missed(error.waypoint)
                continue
            reference = progress.suffix()
            endpoint = distance(current,section.points[-1]) <= goal_tol
            # Already at endpoint: no degenerate FollowPath, but still verify all intervening marks.
            if endpoint and progress.arc >= progress.arcs[-1]-goal_tol and len(pending()) == 1:
                outcome = 'succeeded'
            else:
                if len(reference) < 2 or progress.arcs[-1] <= 1e-9:
                    raise RuntimeError(f'{terminal.id}: degenerate reference and endpoint not verified')
                # Refuse to resume too far from the remaining reference.
                if (retries or resumed) and min(distance(current,p) for p in reference) > args.recovery_max_offset:
                    raise RuntimeError(f'{terminal.id}: recovery pose too far from remaining reference')
                path = make_path(nav,reference)
                segment_pub.publish(path)
                send_path(nav,path,checker)
                h.release_for_task(nav,gate,manager)
                try:
                    outcome = h.wait_nav_task(nav,gate,args.max_goal_time,manager,
                                              allow_safety_pause=True,on_progress=observe)
                except RoadStopHold:
                    manager.set_hold(True)
                    if not h.cancel_and_confirm(nav):
                        raise RuntimeError(
                            'Mandatory stop: cancellation not confirmed'
                        )
                    h.wait_stopped(nav,gate,motion)
                    road_stops.wait_for_resume(
                        nav, gate, motion, manager, h.wait_stopped
                    )
                    outcome = 'succeeded'
                except h.SafetyPause as error:
                    if resumed:
                        raise RuntimeError(f'{terminal.id}: repeated safety fault') from error
                    h.wait_for_safety_resume(nav,gate,motion,manager,events,error,args.safety_resume_timeout)
                    resumed = True
                    continue
                except MissedPoint as error:
                    manager.set_hold(True)
                    if not h.cancel_and_confirm(nav):
                        raise RuntimeError('Missed waypoint: cancellation not confirmed') from error
                    h.wait_stopped(nav,gate,motion)
                    skip_missed(error.waypoint)
                    continue
                h.wait_stopped(nav,gate,motion)
                if outcome == 'failed' and nav.getResult() != h.TaskResult.FAILED:
                    raise RuntimeError(f'{terminal.id}: unexpected terminal action status')
            if (outcome == 'succeeded' and road_stops is not None
                    and road_stops.active_event is not None):
                road_stops.wait_for_resume(
                    nav, gate, motion, manager, h.wait_stopped
                )
            if outcome != 'succeeded':
                if not args.enable_route_recovery or retries >= args.recovery_attempts:
                    raise RuntimeError(f'{terminal.id}: section {outcome}; stopped')
                retries += 1
                events.send('retrying',terminal.id,'mppi_reference_retry')
                guard.wait(args.recovery_wait,gate,motion,manager)
                continue
            # Terminal action success does not imply that intermediate points were visited.
            while len(pending()) > 1:
                w = pending()[0]
                try:
                    observe()
                except MissedPoint as error:
                    skip_missed(error.waypoint)
                    continue
                if pending()[0].id == w.id:
                    skip_missed(w)
            current = h.check_current_pose(guard,gate,motion,manager)
            h.verify_control_point(nav,tf_buffer,terminal,args.control_point_tolerance)
            if terminal.orientation_required:
                events.set_phase('aligning',terminal.id)
                if not h.ensure_heading(nav,tf_buffer,gate,terminal.yaw,math.radians(args.yaw_tolerance_deg),
                                        timing(nav,'yaw_alignment_timeout_sec'),manager):
                    raise RuntimeError(f'{terminal.id}: yaw alignment failed')
                h.wait_stopped(nav,gate,motion)
                h.verify_control_point(nav,tf_buffer,terminal,args.control_point_tolerance)
            record(terminal,'reached')
            progress.advance(terminal)
            if terminal.wait_time_sec > 0:
                events.send('waiting',terminal.id)
                h.wait_at_waypoint(nav,gate,motion,tf_buffer,terminal,args.control_point_tolerance,events=events)
                events.send('wait_completed',terminal.id)
            if terminal.speed_limit_mps is not None:
                nominal = terminal.speed_limit_mps
                set_limit(nominal)
                events.send('speed_changed',terminal.id,str(manager.speed_limit))
            break
