"""Pure route evaluation: explicit starts, optional bypasses and diagnostic sections."""
from copy import deepcopy
import math

from waypoint_route_core import route_heading


def prepare_route(route, check):
    """Iteratively remove unsafe optional WPs, retaining unsafe required WPs for reporting."""
    filtered = deepcopy(route)
    removed = {}
    while True:
        unsafe = {}
        for i, wp in enumerate(filtered.waypoints):
            safe, reason = check(wp, route_heading(filtered, i))
            if not safe:
                unsafe[wp.id] = str(reason)
        drop = [wp.id for wp in filtered.waypoints if wp.skippable and wp.id in unsafe]
        if not drop:
            return filtered, removed, unsafe
        for wp_id in drop:
            removed[wp_id] = unsafe[wp_id]
            filtered.remove(wp_id)


def evaluate_route(route, check, plan, rows, segments):
    """Populate outputs incrementally; exceptions leave unprocessed points visible.

    plan(start_wp, start_yaw, goal_wp, goal_yaw) returns a dict with `poses` (list
    of (x,y,yaw) triples), timing and status. Empty poses means ordinary failure.
    Transport/timeout errors must raise, never masquerade as a no-path result.
    """
    filtered, removed, unsafe = prepare_route(route, check)
    by_id = {row['id']: row for row in rows}
    for wp_id, reason in removed.items():
        by_id[wp_id].update(status='static_skipped', reason=reason)
    anchor = None
    section = 0
    for i, wp in enumerate(filtered.waypoints):
        row = by_id[wp.id]
        yaw = route_heading(filtered, i)
        row['requested_yaw_rad'] = yaw
        if wp.id in unsafe:
            row.update(status='static_required_failed', reason=unsafe[wp.id])
            anchor = None
            continue
        if anchor is None:
            section += 1
            row.update(status='anchor' if section == 1 and not any(
                r['status'] == 'static_required_failed' for r in rows) else 'diagnostic_anchor', section=section)
            anchor = (wp, yaw)
            continue
        start, start_yaw = anchor
        row.update(from_id=start.id, section=section, status='planning')
        result = plan(start, start_yaw, wp, yaw)
        poses = result.pop('poses')
        row.update(result)
        if not poses:
            row.update(status='planner_skipped' if wp.skippable else 'planner_required_failed')
            if not wp.skippable:
                # The failed goal was statically safe; use its nominal pose only
                # as a separate diagnostic start, never imply it was reached.
                section += 1
                anchor = (wp, yaw)
            continue
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poses, poses[1:]))
        end = poses[-1]
        yaw_error = abs(math.atan2(math.sin(end[2] - yaw), math.cos(end[2] - yaw)))
        row.update(status='planned', length_m=length, pose_count=len(poses),
                   endpoint_error_m=math.hypot(end[0] - wp.x, end[1] - wp.y),
                   endpoint_yaw_error_deg=math.degrees(yaw_error))
        segments.append({'from_id': start.id, 'to_id': wp.id, 'section': section, 'poses': poses})
        anchor = (wp, yaw)


def initial_rows(route):
    return [dict(id=w.id, x=w.x, y=w.y, required=not w.skippable,
                 orientation_required=w.orientation_required, wait_time_sec=w.wait_time_sec,
                 speed_limit_mps=w.speed_limit_mps, description=w.description,
                 status='not_evaluated') for w in route.waypoints]


def summarize(rows, segments, seam_tolerance, error=None):
    planned = [r for r in rows if r['status'] == 'planned']
    failed_required = [r['id'] for r in rows if r['required'] and r['status'] not in ('planned', 'anchor')]
    skipped = [r['id'] for r in rows if r['status'] in ('static_skipped', 'planner_skipped')]
    attempted = [r for r in rows if 'wall_time_s' in r]
    seams = [math.hypot(b['poses'][0][0] - a['poses'][-1][0], b['poses'][0][1] - a['poses'][-1][1])
             for a, b in zip(segments, segments[1:]) if a['section'] == b['section']]
    complete = bool(not error and rows and segments and not failed_required
                    and rows[-1]['status'] == 'planned'
                    and all(r['status'] not in ('not_evaluated', 'planning') for r in rows)
                    and len({s['section'] for s in segments}) == 1)
    continuous = bool(complete and all(gap <= seam_tolerance for gap in seams))
    return dict(required_route_planned=complete, all_waypoints_included=complete and not skipped,
                continuous_path_available=continuous, waypoint_count=len(rows),
                attempted_segments=len(attempted), successful_segments=len(planned),
                failed_attempts=len(attempted)-len(planned), skipped_ids=skipped,
                failed_or_unreached_required_ids=failed_required,
                segment_length_sum_m=sum(r['length_m'] for r in planned),
                planner_time_sum_s=sum(r.get('planner_time_s') or 0.0 for r in planned),
                action_wall_time_sum_s=sum(r['wall_time_s'] for r in attempted),
                max_same_section_seam_m=max(seams, default=0.0), seam_tolerance_m=seam_tolerance)
