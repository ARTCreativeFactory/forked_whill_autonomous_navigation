import math
from mission_route import Progress, MissedPoint, sections, effective_limit, distance, rebuild_section, protected
from reference_path import reference_segment, make_path
from route_recovery import may_skip
from waypoint_route_core import route_heading
from route_timing import timing
from robot_system_monitor.health import require_healthy
from road_stop_client import RoadStopHold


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
    guard.check_hold(gate, motion, manager)
    return sections(
        route.waypoints, segments, mandatory_stop_waypoints
    )


def execute_mission(nav, gate, motion, manager, events, guard, filtered,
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
    route_pub = nav.create_publisher(NavPath,'/reference_path',qos)
    segment_pub = nav.create_publisher(NavPath,'/reference_segment',qos)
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
            if road_stop_event is not None:
                remaining = max(
                    0.0, progress.arcs[-1] - progress.arc
                )
                road_stops.activate_if_due(
                    road_stop_event, remaining
                )
                stop_limit = road_stops.poll(nominal)
                if stop_limit is not None:
                    set_limit(stop_limit)
            while True:
                try:
                    w = progress.next_visit(pose)
                except MissedPoint as error:
                    w = error.waypoint

                    if (not args.enable_route_recovery
                            or protected(w, mandatory_stop_waypoints)
                            or consecutive_skips >= args.max_consecutive_skips):
                        raise
                    nav.get_logger().warning(
                        f'{w.id}: skipped after passing reference; '
                        f'position error={distance(pose, (w.x, w.y)):.3f} m'
                    )
                    record(w, 'skipped', 'passed_without_visit')
                    progress.advance(w)
                    continue
                if w is None:
                    break
                if w.speed_limit_mps is not None and motion.linear_speed > w.speed_limit_mps+motion.linear_threshold:
                    raise RuntimeError(f'{w.id}: actual speed exceeds waypoint limit')
                record(w, 'reached')
                progress.advance(w)
                if w.speed_limit_mps is not None:
                    nominal = w.speed_limit_mps
                    set_limit(effective_limit(nominal, pending()))
                    events.send('speed_changed', w.id, str(manager.speed_limit))
                    break
            events.set_phase('navigating', pending()[0].id)

        def try_skip(w):
            nonlocal section, progress, retries
            if not args.enable_route_recovery:
                return False
            if protected(w, mandatory_stop_waypoints):
                return False
            if not may_skip(
                    w, consecutive_skips,
                    args.max_consecutive_skips, blocked=True):
                return False
            # Only the next unvisited intermediate waypoint may be skipped.
            remaining = pending()
            if len(remaining) <= 1 or remaining[0].id != w.id:
                return False
            guard.check_hold(gate, motion, manager)
            index = section.marks[progress.cursor][1]
            target = (w.x, w.y, section.points[index][2])
            if not guard.target_blocked(target, gate, motion, manager):
                return False
            guard.wait(args.recovery_wait, gate, motion, manager)
            if not guard.target_blocked(target, gate, motion, manager):
                return False
            current = h.check_current_pose(
                guard, gate, motion, manager,
            )
            candidate = rebuild_section(
                current,
                remaining[1:],
                section.points[-1][2],
                args.path_resolution,
            )
            guard.check_hold(gate, motion, manager)
            record(w, 'skipped', 'persistent_goal_obstacle')
            section = candidate
            progress = Progress(
                section, args.control_point_tolerance,
            )
            retries = 0
            set_limit(effective_limit(nominal, pending()))
            segment_pub.publish(make_path(nav, section.points))
            print(
                f'{w.id}: skipped; reference rebuilt '
                f'with {len(pending())} remaining waypoints',
                flush=True,
            )
            return True

        while True:
            current = h.check_current_pose(guard,gate,motion,manager)
            try:
                observe()
            except RoadStopHold:
                manager.set_hold(True)
                road_stops.wait_for_resume(
                    nav, gate, motion, manager, h.wait_stopped
                )
                observe()
            except MissedPoint as error:
                if not try_skip(error.waypoint):
                    raise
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
                nav.get_logger().info(
                    f'Start FollowPath: '
                    f'current=({current[0]:.3f}, {current[1]:.3f}), '
                    f'goal=({terminal.x:.3f}, {terminal.y:.3f}), '
                    f'goal_distance={distance(current, section.points[-1]):.3f} m, '
                    f'poses={len(reference)}, '
                    f'next_waypoint={pending()[0].id}'
                )
                nav.send_path(path,checker)
                h.release_for_task(nav,gate,manager)
                try:
                    outcome = h.wait_nav_task(nav,gate,args.max_goal_time,manager,
                                              allow_safety_pause=True,on_progress=observe)
                    nav.get_logger().info(
                        f'FollowPath result: {outcome}, '
                        f'progress={progress.arc:.3f}/{progress.arcs[-1]:.3f} m, '
                        f'next_waypoint={pending()[0].id}'
                    )
                except RoadStopHold:
                    manager.set_hold(True)
                    if not nav.cancel_and_confirm():
                        raise RuntimeError(
                            'Mandatory stop: cancellation not confirmed'
                        )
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
                    if not nav.cancel_and_confirm():
                        raise RuntimeError('Missed waypoint: cancellation not confirmed') from error
                    h.wait_stopped(nav,gate,motion)
                    if not try_skip(error.waypoint):
                        raise
                    continue
                h.wait_stopped(nav,gate,motion)
            if (outcome == 'succeeded' and road_stops is not None
                    and road_stops.active_event is not None):
                road_stops.wait_for_resume(
                    nav, gate, motion, manager, h.wait_stopped
                )
            if outcome != 'succeeded':
                if not args.enable_route_recovery:
                    raise RuntimeError(
                        f'{terminal.id}: section {outcome}; stopped'
                    )
                try:
                    observe()
                except MissedPoint as error:
                    if not try_skip(error.waypoint):
                        raise
                    continue
                # Also handle a failure before passing the next waypoint.
                if try_skip(pending()[0]):
                    continue
                if retries >= args.recovery_attempts:
                    raise RuntimeError(
                        f'{terminal.id}: recovery attempts exhausted'
                    )
                retries += 1
                events.send(
                    'retrying',
                    pending()[0].id,
                    'reference_retry',
                )
                guard.wait(
                    args.recovery_wait, gate, motion, manager,
                )
                continue
            # Confirm that intermediate waypoints were actually visited.
            rebuilt = False
            while len(pending()) > 1:
                w = pending()[0]
                try:
                    observe()
                except MissedPoint as error:
                    if not try_skip(error.waypoint):
                        raise
                    rebuilt = True
                    break
                if pending()[0].id == w.id:
                    if not try_skip(w):
                        raise RuntimeError(
                            f'FollowPath completed before confirming {w.id}: '
                            f'progress={progress.arc:.3f}/{progress.arcs[-1]:.3f} m'
                        )
                    rebuilt = True
                    break
            if rebuilt:
                continue
            current = h.check_current_pose(
                guard, gate, motion, manager,
            )
            h.verify_control_point(
                nav, tf_buffer, terminal,
                args.control_point_tolerance,
            )
            if terminal.orientation_required:
                events.set_phase('aligning',terminal.id)
                if not h.ensure_heading(nav,tf_buffer,gate,terminal.yaw,math.radians(args.yaw_tolerance_deg),
                                        timing(nav,'yaw_alignment_timeout_sec'),manager):
                    raise RuntimeError(f'{terminal.id}: yaw alignment failed')
                h.wait_stopped(nav,gate,motion)
                h.verify_control_point(nav,tf_buffer,terminal,args.control_point_tolerance)
            record(terminal,'reached')
            progress.advance(terminal)
            if terminal.wait_for_input:
                events.send('waiting',terminal.id)
                h.wait_at_waypoint(nav,gate,motion,tf_buffer,terminal,args.control_point_tolerance,events=events)
                events.send('wait_completed',terminal.id)
            if terminal.speed_limit_mps is not None:
                nominal = terminal.speed_limit_mps
                set_limit(nominal)
                events.send('speed_changed',terminal.id,str(manager.speed_limit))
            break
