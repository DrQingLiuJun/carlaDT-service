"""Lane-centred global routes with footprint-checked rear-axle connectors."""
import itertools
import heapq
import math
import time
try:from backend.planning_cancel import check_cancelled
except ModuleNotFoundError:from planning_cancel import check_cancelled

try:
    from backend import kinematic_route as geometry
    from backend.hybrid_astar import forward_connections, plan as hybrid_plan
except ModuleNotFoundError:
    import kinematic_route as geometry
    from hybrid_astar import forward_connections, plan as hybrid_plan


def _pose(waypoint):
    location = waypoint.transform.location
    return location.x, location.y, waypoint.transform.rotation.yaw


def _angle(value):
    return (value + 180.0) % 360.0 - 180.0


def _center_pose(rear, offset):
    heading = math.radians(rear[2])
    return rear[0] + offset * math.cos(heading), rear[1] + offset * math.sin(heading), rear[2]


def _rear_pose(center, offset):
    heading = math.radians(center[2])
    return center[0] - offset * math.cos(heading), center[1] - offset * math.sin(heading), center[2]


def _body_rows(rear, offset):
    return [tuple(_center_pose(row, offset)) + (row[3], row[4]) for row in rear]


def _sample_quintic_profile(knots, origin, axis, heading, waypoint):
    rows = []
    for (a, ya, ma), (b, yb, mb) in zip(knots, knots[1:]):
        span = b - a
        if span < 1e-6:
            continue
        count = max(2, math.ceil(span / .12))
        for index in range(0 if not rows else 1, count + 1):
            point, tangent, accel = geometry._quintic(complex(a, ya), complex(b, yb), complex(1., ma), complex(1., mb), 0j, 0j, span, index / count)
            world = origin + point * axis
            yaw = heading + math.degrees(math.atan2(tangent.imag, tangent.real))
            curvature = (tangent.conjugate() * accel).imag / abs(tangent)**3
            rows.append((world.real, world.imag, yaw, curvature, waypoint))
    return rows


def _axle_backbone(center, offset):
    """Integrate the no-slip body heading while its centre follows the lane."""
    if offset < 1e-4:
        return center
    yaw = math.radians(center[0][2])
    rear = []
    for index, row in enumerate(center):
        tangent = math.radians(row[2])
        if index:
            previous = center[index - 1]
            ds = math.hypot(row[0] - previous[0], row[1] - previous[1])
            before = math.radians(previous[2])
            midpoint = before + math.radians(_angle(row[2] - previous[2])) / 2.0
            estimate = yaw + .5 * ds * math.sin(before - yaw) / offset
            yaw += ds * math.sin(midpoint - estimate) / offset
        beta = math.atan2(math.sin(tangent - yaw), math.cos(tangent - yaw))
        curvature = math.tan(beta) / offset
        rear.append((row[0] - offset * math.cos(yaw), row[1] - offset * math.sin(yaw), math.degrees(yaw), curvature, row[4]))
    return rear


def _validate(rear, start, goal, wheelbase, max_steer, width, length, offset, locate, body_free=None):
    """Validate bicycle motion at the axle and the actual body swept rectangle."""
    geometry._validate_route(rear, _rear_pose(start, offset), _rear_pose(goal, offset), wheelbase, max_steer, 0.0, 0.0, lambda *_: rear[0][4])
    center = _body_rows(rear, offset)
    free = body_free or geometry._footprint_drivable(locate, width, length, cached=False, margin=0.0)
    for a, b in zip(center, center[1:]):
        delta = _angle(b[2] - a[2])
        count = max(1, math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / .06), math.ceil(abs(delta) / 1.0))
        for index in range(count + 1):
            t = index / count
            if not free(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * delta):
                raise ValueError('轨迹车身扫掠越出可行驶区域')
    return center, rear


def resolve_goal(locate, goal, width, length, lane=None, max_shift=.15):
    """Keep feasible requested poses exact; move centimetre-level edge clicks inward."""
    free = geometry._footprint_drivable(locate, width, length, margin=0.0)
    if free(*goal):
        return goal
    free = geometry._footprint_drivable(locate, width, length, margin=.04)
    candidates = []
    if lane is not None:
        direction = complex(lane.transform.location.x - goal[0], lane.transform.location.y - goal[1])
        if abs(direction) > 1e-8:
            candidates.append(direction / abs(direction))
    candidates.extend(complex(math.cos(i * math.pi / 8), math.sin(i * math.pi / 8)) for i in range(16))
    for shift in (.02, .04, .06, .08, .10, .12, max_shift):
        for direction in candidates:
            corrected = goal[0] + shift * direction.real, goal[1] + shift * direction.imag, goal[2]
            if free(*corrected):
                return corrected
    raise ValueError('终点车身超出可行驶区域，请将终点向道路内侧移动或调整航向')


def _anchor_candidates(road_map, waypoint, rear, offset, entering, seed_only=False, transition_length=0.):
    """Sample several stations and adjacent lanes instead of only nearest projection."""
    seeds = []
    if waypoint is not None:
        seeds.append(waypoint)
        for side in (() if seed_only else ('get_left_lane', 'get_right_lane')):
            current = waypoint
            for _ in range(3):
                current = getattr(current, side)()
                if current is None:
                    break
                if str(current.lane_type).split('.')[-1] == 'Driving':
                    seeds.append(current)
    # A clicked pose can face a different direction from the nearest lane.
    # Also consider nearby lanes aligned with the requested body heading.
    if not seed_only and hasattr(road_map, 'generate_waypoints') and not any(abs(_angle(seed.transform.rotation.yaw - rear[2])) < 80.0 for seed in seeds):
        nearby = []
        for candidate in road_map.generate_waypoints(3.0):
            p = _pose(candidate)
            distance = math.hypot(p[0] - rear[0], p[1] - rear[1])
            if distance <= 10.0 and str(candidate.lane_type).split('.')[-1] == 'Driving' and abs(_angle(p[2] - rear[2])) < 80.0:
                nearby.append((distance, candidate))
        seeds.extend(wp for _, wp in sorted(nearby, key=lambda row: row[0])[:4])
    rows = {}
    for seed in seeds:
        for distance in ((0.,2.,4.,6.,8.,10.,12.) if seed_only else (0.0,2.0,4.0,6.0,8.0,12.0,18.0)):
            method = seed.next if entering else seed.previous
            for anchor in ([seed] if distance == 0.0 else method(distance)):
                p = _pose(anchor)
                heading = abs(_angle(p[2] - rear[2]))
                score = math.hypot(p[0] - rear[0], p[1] - rear[1]) + heading * .08
                if entering and seed_only and transition_length > 0.:
                    score += 4. * max(0., transition_length - distance)
                key = geometry._lane(anchor) + (round(anchor.s, 2),)
                if heading < 110.0:
                    rows[key] = score, anchor
    return [row[1] for row in sorted(rows.values(), key=lambda row: row[0])][:18]


def _connector(start, goal, base, wheelbase, max_steer, free, search=False, reverse_search=False, deadline=math.inf):
    if math.hypot(start[0] - goal[0], start[1] - goal[1]) < .001 and abs(_angle(start[2] - goal[2])) < .01:
        return [tuple(start) + (0.0, base)]
    if abs(_angle(goal[2] - start[2])) < 30.0:
        try:
            rows = geometry._direct_curve(start, goal, base, steps_per_metre=12.0, wheelbase=wheelbase, max_steer=max_steer)
            if all(free(row[0], row[1], row[2]) for row in rows):
                return rows
        except ValueError:
            pass
    for route in forward_connections(start, goal, wheelbase, max_steer, is_free=free, spacing=.06):
        return [tuple(row) + (base,) for row in route]
    if not search:
        return None
    source, target = start, goal
    checker = free
    if reverse_search:
        source, target = (goal[0], goal[1], goal[2] + 180.0), (start[0], start[1], start[2] + 180.0)
        checker = lambda x, y, yaw=None: free(x, y, None if yaw is None else yaw - 180.0)
    for step, xy, yaw, budget in ((.45, .18, 3.0, 1.0), (.25, .06, 1.0, 2.0)):
        budget = min(budget, deadline - time.monotonic())
        if budget <= 0.0:
            return None
        raw = hybrid_plan(source, target, wheelbase, max_steer, allow_reverse=False, step=step, xy_res=xy, yaw_res=math.radians(yaw), max_expand=50000, time_budget=budget, is_free=checker, collision_step=.08)
        if raw:
            if reverse_search:
                raw = [(x, y, yaw - 180.0, -curvature) for x, y, yaw, curvature in reversed(raw)]
            return [tuple(row) + (base,) for row in raw]
    return None


def quintic_lane_change(locate, start, goal, wheelbase, max_steer, width, length, offset, footprint, rules, closed_course=False):
    """Join the lane-change road first when the actual start is on an upstream link."""
    direct = _quintic_lane_change_on_segment(locate, start, goal, wheelbase, max_steer, width, length, offset, footprint, rules, closed_course)
    if direct:
        return direct
    source, target = rules.reference(*start[:2]), rules.reference(*goal[:2])
    if target is None:
        return None
    goal_lane = target['waypoint']
    if source and geometry._lane(source['waypoint']) == geometry._lane(goal_lane):
        return None
    opposed_goal = abs(_angle(goal[2] - target['yaw'])) > 150.
    if opposed_goal and (not closed_course or goal_lane.road_id not in rules.settings.get('closed_course_lane_change', {}).get('road_ids', [])):
        return None

    entry_lanes = {}
    start_position = complex(*start[:2])
    forward = geometry._direction(start[2])

    def add(waypoint):
        if waypoint is None or geometry._lane(waypoint)[:2] != geometry._lane(goal_lane)[:2] or waypoint.lane_id == goal_lane.lane_id:
            return
        anchor = _pose(waypoint)
        remaining = ((complex(*goal[:2]) - complex(*anchor[:2])) * geometry._direction(anchor[2]).conjugate()).real
        if remaining >= 7.:
            entry_lanes.setdefault((waypoint.lane_id, round(waypoint.s * 2)), waypoint)

    # Continue through nearby junction links before considering a longer lane route.
    for distance in range(2, 33, 2):
        point = start_position + distance * forward
        waypoint = locate(point.real, point.imag)
        if waypoint is not None and abs(_angle(_pose(waypoint)[2] - start[2])) <= 35.:
            add(waypoint)
    upstream = goal_lane.next if opposed_goal else goal_lane.previous
    for distance in (8., 11., 14., 18., 22., 26., 32., 40.):
        for waypoint in upstream(distance):
            add(waypoint.get_left_lane())
            add(waypoint.get_right_lane())
    if not entry_lanes:
        return None

    def approach_free(x, y, yaw):
        return footprint(x, y, yaw) and rules.allows_heading(x, y, yaw)

    def approach_rear_free(x, y, yaw=None):
        return locate(x, y) is not None if yaw is None else approach_free(*_center_pose((x, y, yaw), offset))

    def entry_cost(waypoint):
        x, y, yaw = _pose(waypoint)
        delta = (complex(x, y) - start_position) * forward.conjugate()
        return abs(delta) + 1.5 * abs(delta.imag) + max(0., -delta.real) + .08 * abs(_angle(yaw - start[2]))

    deadline = time.monotonic() + 6.
    rear_start = _rear_pose(start, offset)
    start_wp = source['waypoint'] if source else rules.base
    candidates = []
    for waypoint in sorted(entry_lanes.values(), key=entry_cost)[:10]:
        check_cancelled()
        if time.monotonic() >= deadline:
            break
        anchor = _pose(waypoint)
        change = _quintic_lane_change_on_segment(locate, anchor, goal, wheelbase, max_steer, width, length, offset, footprint, rules, closed_course)
        if change:
            candidates.append((waypoint, anchor, change))
    for method in ('direct', 'lane', 'hybrid'):
        for waypoint, anchor, (_, change_rear, opposing) in candidates:
            check_cancelled()
            remaining = deadline - time.monotonic()
            if remaining <= 0.:
                return None
            rear_anchor = _rear_pose(anchor, offset)
            try:
                if method == 'lane':
                    _, approach = plan_lane_route(rules.map, locate, start_wp, start, anchor, wheelbase, max_steer, width, length, offset, time_budget=min(remaining, 2.), body_free=approach_free, lane_rules=rules)
                elif method == 'direct':
                    travel = (complex(*rear_anchor[:2]) - complex(*rear_start[:2])) * forward.conjugate()
                    if travel.real <= 0. or abs(travel.imag) > .4 * travel.real or abs(_angle(anchor[2] - start[2])) > 35.:
                        continue
                    approach = geometry._direct_curve(rear_start, rear_anchor, waypoint, steps_per_metre=12., wheelbase=wheelbase, max_steer=max_steer)
                else:
                    approach = _connector(rear_start, rear_anchor, waypoint, wheelbase, max_steer, approach_rear_free, search=True, deadline=min(deadline, time.monotonic() + 1.))
                if not approach or abs(approach[-1][3]) > .01:
                    continue
                approach_center, approach = _validate(approach, start, anchor, wheelbase, max_steer, width, length, offset, locate, approach_free)
                rules.validate(approach_center)
                rows = approach + change_rear[1:]
                center, rear = _validate(rows, start, goal, wheelbase, max_steer, width, length, offset, locate, footprint)
                return center, rear, opposing
            except ValueError:
                continue
    return None


def _quintic_lane_change_on_segment(locate, start, goal, wheelbase, max_steer, width, length, offset, footprint, rules, closed_course):
    source, target = rules.reference(*start[:2]), rules.reference(*goal[:2])
    if source is None or target is None:
        return None
    entry, exit = source['waypoint'], target['waypoint']
    if entry.road_id != exit.road_id or entry.section_id != exit.section_id or entry.lane_id == exit.lane_id:
        return None
    opposing = abs(_angle(source['yaw'] - target['yaw'])) > 150.
    course = rules.settings.get('closed_course_lane_change', {})
    if opposing:
        map_name = rules.map.name.rsplit('/', 1)[-1]
        if not closed_course or map_name != rules.settings.get('map_name') or entry.road_id not in course.get('road_ids', []):
            return None
        if entry.lane_id != -exit.lane_id or abs(entry.lane_id) != 1:
            return None
    elif not rules.transition_allowed(source, target):
        return None

    heading = source['yaw']
    target_heading = target['yaw'] + (180. if opposing else 0.)
    if max(abs(_angle(start[2] - heading)), abs(_angle(goal[2] - target_heading)), abs(_angle(target_heading - heading))) > 18.:
        return None
    axis = geometry._direction(heading)
    origin = complex(*start[:2])

    def local(pose):
        point = (complex(*_rear_pose(pose, offset)[:2]) - origin) * axis.conjugate()
        return point.real, point.imag, math.tan(math.radians(_angle(pose[2] - heading)))

    s0, y0, slope0 = local(start)
    s1, y1, slope1 = local(goal)
    _, lane0, _ = local(_pose(entry))
    _, lane1, _ = local(_pose(exit)[:2] + (target_heading,))
    total = s1 - s0
    if total < 7. or abs(lane1 - lane0) < 1.5:
        return None
    lanes = {entry.lane_id, exit.lane_id}

    def free(x, y, yaw):
        if not footprint(x, y, yaw):
            return False
        reference = rules.reference(x, y)
        if reference is None:
            return False
        waypoint = reference['waypoint']
        return waypoint.road_id == entry.road_id and waypoint.section_id == entry.section_id and waypoint.lane_id in lanes

    for connector in (5., 7., 3.):
        approach = min(connector, total * .20)
        for fraction in (.60, .49, .70):
            shift_length = min(total - 2. * approach, total * fraction)
            for placement in (.50, .67, .33):
                check_cancelled()
                begin = approach + (total - 2. * approach - shift_length) * placement
                end = begin + shift_length
                knots = [(s0, y0, slope0), (s0 + approach, lane0, 0.), (s0 + begin, lane0, 0.),
                         (s0 + end, lane1, 0.), (s1 - approach, lane1, 0.), (s1, y1, slope1)]
                rear = _sample_quintic_profile(knots, origin, axis, heading, entry)
                try:
                    samples, rear = _validate(rear, start, goal, wheelbase, max_steer, width, length, offset, locate, free)
                    if not opposing:
                        rules.validate(samples)
                    return samples, rear, opposing
                except ValueError:
                    continue
    return None


def _min_quintic_span(lat_shift, curvature_limit):
    """Minimum longitudinal span for a zero-slope quintic within curvature_limit."""
    distance = abs(lat_shift)
    if distance < 1e-6 or curvature_limit <= 1e-9:
        return 4.0

    def peak_curvature(span):
        peak = 0.0
        for index in range(1, 50):
            u = index / 100.0
            dy = (distance / span) * (30. * u**2 - 60. * u**3 + 30. * u**4)
            ddy = (distance / (span * span)) * (60. * u - 180. * u**2 + 120. * u**3)
            curvature = abs(ddy) / ((1.0 + dy * dy) ** 1.5)
            if curvature > peak:
                peak = curvature
        return peak

    lo, hi = 3.0, max(6.0, math.sqrt(6.0 * distance / curvature_limit) * 1.2)
    while peak_curvature(hi) > curvature_limit * 0.995:
        hi *= 1.25
    for _ in range(28):
        mid = 0.5 * (lo + hi)
        if peak_curvature(mid) <= curvature_limit * 0.995:
            hi = mid
        else:
            lo = mid
    return max(4.0, math.ceil(hi * 10.0) / 10.0)


def overtake_window(s0, first, last, span, obs_speed=0.0, cruise_speed=None, pass_speed=None, leave_frac=0.78, after_static=-1.10, tau_out=0.25, tau_return=0.60, initial_speed=None):
    """Compute compact (leave_start, leave_end, return_start) adjusted for obstacle speed."""
    v_obs = max(0.0, float(obs_speed))
    v_cruise = max(0.2, float(cruise_speed)) if cruise_speed is not None and cruise_speed > 0.0 else 1.55
    v_pass = max(v_cruise, float(pass_speed)) if pass_speed is not None and pass_speed > 0.0 else 1.5 * v_cruise
    if v_obs > 0.0 and v_pass <= v_obs + 0.20:
        return None
    obs_len = max(0.5, last - first)
    leave_end_0 = first + leave_frac * obs_len
    leave_start_0 = leave_end_0 - span
    if v_obs <= 1e-6:
        leave_start = max(s0, leave_start_0)
        leave_end = leave_start + span
        return_start = max(leave_end, last + after_static)
        return leave_start, leave_end, return_start
    # Account for ego acceleration lag from initial_speed up to v_app (a_map ~= 2.17 m/s^2).
    v_app = v_cruise if v_cruise > v_obs + 0.15 else v_pass
    v_init = max(0.2, float(initial_speed)) if initial_speed is not None and initial_speed > 0.0 else v_app
    t_accel_lag = 0.5 * max(0.0, v_app - v_init) ** 2 / (2.17 * v_app)
    # Account for obstacle advance during approach and pull-out, then solve return_start in closed form.
    t_approach = (max(0.0, leave_start_0 - s0) + v_obs * t_accel_lag) / (v_app - v_obs)
    t_pull = 0.65 * span / v_pass
    shift_out = max(0.0, v_obs * (t_approach + t_accel_lag + t_pull) - tau_out * v_obs)
    leave_end = leave_end_0 + shift_out
    leave_start = max(s0, leave_end - span)
    leave_end = leave_start + span
    t_lead = t_accel_lag + max(0.0, leave_start - s0) / v_app
    dynamic_after = after_static + tau_return * v_obs
    return_start = (last + dynamic_after + v_obs * (t_lead - leave_start / v_pass)) / (1.0 - v_obs / v_pass)
    return_start = max(leave_end, return_start)
    return leave_start, leave_end, return_start


def _dynamic_obstacle_clear(centers, blocking, heading, width, length, leave_start, origin, axis, cruise_speed, pass_speed, extra_margin=0.0, boost_approach=False, initial_speed=None):
    """Verify spatio-temporal clearance against moving obstacles along their lane heading."""
    moving_obs = [(obs, poly.buffer(extra_margin) if extra_margin > 1e-6 else poly) for _, _, _, poly, obs in blocking if obs['v_lane'] > 1e-4]
    if not moving_obs:
        return True
    try:
        from backend.planning_map import body_polygon
    except ModuleNotFoundError:
        from planning_map import body_polygon
    from shapely.affinity import translate

    v_cruise = max(0.2, float(cruise_speed)) if cruise_speed is not None and cruise_speed > 0.0 else 1.55
    v_pass = max(v_cruise, float(pass_speed)) if pass_speed is not None and pass_speed > 0.0 else 1.5 * v_cruise
    v_init = max(0.2, float(initial_speed)) if initial_speed is not None and initial_speed > 0.0 else v_cruise
    s_cum = 0.0
    elapsed = 0.0
    for index, row in enumerate(centers):
        if index > 0:
            prev = centers[index - 1]
            ds = math.hypot(row[0] - prev[0], row[1] - prev[1])
            s_mid = s_cum + 0.5 * ds
            s_cum += ds
            station = ((complex(row[0], row[1]) - origin) * axis.conjugate()).real
            target_v = v_pass if (boost_approach or station >= leave_start) else v_cruise
            # Match overtake_speed_profile constant-accel launch envelope (2*a_map = 4.34 m/s^2).
            speed = min(target_v, math.sqrt(v_init * v_init + 4.34 * s_mid))
            elapsed += ds / max(0.25, speed)
        if index % 3 != 0 and index != len(centers) - 1:
            continue
        ego_body = body_polygon(row[0], row[1], row[2], width, length)
        dt_unc = min(0.25, 0.12 * elapsed)
        for obs, poly in moving_obs:
            obs_axis = obs['axis']
            for dt in (-dt_unc, 0.0, dt_unc):
                shift = obs['v_lane'] * max(0.0, elapsed + dt)
                shifted = translate(poly, xoff=shift * obs_axis.real, yoff=shift * obs_axis.imag)
                if ego_body.intersects(shifted):
                    return False
    return True


def quintic_parked_pass(locate, start, goal, wheelbase, max_steer, width, length, offset, footprint, rules, parked, closed_course, cruise_speed=None, pass_speed=None, boost_approach=False, time_budget=4.0, initial_speed=None):
    """Keep the original lane at both endpoints and borrow an adjacent lane around a blockage."""
    target = rules.reference(*goal[:2])
    if not parked or target is None or abs(_angle(goal[2] - target['yaw'])) > 20.:
        return None
    goal_wp = target['waypoint']
    heading = target['yaw']
    if abs(_angle(start[2] - heading)) > 22.:
        return None
    axis = geometry._direction(heading)
    origin = complex(*_pose(goal_wp)[:2])

    def local(pose):
        point = (complex(*_rear_pose(pose, offset)[:2]) - origin) * axis.conjugate()
        return point.real, point.imag, math.tan(math.radians(_angle(pose[2] - heading)))

    s0, y0, slope0 = local(start)
    s1, y1, slope1 = local(goal)
    if s1 - s0 < 12. or max(abs(y0), abs(y1)) > goal_wp.lane_width / 2.:
        return None

    start_ref = rules.reference(*start[:2])
    blocking = []
    for observed, polygon in parked:
        corners = [(complex(x, y) - origin) * axis.conjugate() for x, y in polygon.exterior.coords]
        near = min(point.real for point in corners) - offset
        far = max(point.real for point in corners) - offset
        lateral = [point.imag for point in corners]
        if near < s1 and far > s0 and min(lateral) <= width / 2. and max(lateral) >= -width / 2.:
            reference = rules.reference(observed['x'], observed['y'])
            same_lane = reference is not None and (
                reference['waypoint'].lane_id == goal_wp.lane_id
                or (start_ref is not None and reference['waypoint'].lane_id == start_ref['waypoint'].lane_id)
            )
            if same_lane and abs(_angle(reference['yaw'] - heading)) < 15.:
                obs_yaw = observed.get('yaw', math.radians(reference['yaw']))
                obs_raw_v = float(observed.get('v', observed.get('speed', 0.0)) or 0.0)
                obs_v_lane = max(0.0, obs_raw_v * math.cos(obs_yaw - math.radians(reference['yaw'])))
                obs_meta = dict(v_lane=obs_v_lane, axis=geometry._direction(reference['yaw']))
                blocking.append((near, far, reference, polygon, obs_meta))
    if not blocking:
        return None
    reference = blocking[0][2]
    original_lane = reference['waypoint']
    # Use the lane at the blockage as the straight reference. A downstream
    # junction waypoint can have a slightly different heading.
    heading = reference['yaw']
    axis = geometry._direction(heading)
    origin = complex(*_pose(original_lane)[:2])
    s0, y0, slope0 = local(start)
    s1, y1, slope1 = local(goal)
    blocker_stations = [((complex(x, y) - origin) * axis.conjugate()).real - offset for _, _, _, polygon, _ in blocking for x, y in polygon.exterior.coords]
    first, last = min(blocker_stations), max(blocker_stations)
    obs_speed = max(meta['v_lane'] for _, _, _, _, meta in blocking)
    road_lanes = geometry._lane(original_lane)[:2]
    course = rules.settings.get('closed_course_lane_change', {})
    curvature_limit = math.tan(math.radians(max_steer)) / wheelbase
    deadline = time.monotonic() + max(0.05, float(time_budget))
    realtime = time_budget <= 1.5

    for adjacent in (original_lane.get_left_lane(), original_lane.get_right_lane()):
        if adjacent is None or geometry._lane(adjacent)[:2] != road_lanes or str(adjacent.lane_type).split('.')[-1] != 'Driving':
            continue
        opposite = abs(_angle(_pose(adjacent)[2] - heading)) > 150.
        if opposite:
            same_course = rules.map.name.rsplit('/', 1)[-1] == rules.settings.get('map_name') and original_lane.road_id in course.get('road_ids', [])
            if not closed_course or not same_course or abs(original_lane.lane_id) != 1 or adjacent.lane_id != -original_lane.lane_id:
                continue
        elif not rules.transition_allowed(reference, {'waypoint': adjacent, 'yaw': _pose(adjacent)[2]}) or abs(_angle(_pose(adjacent)[2] - heading)) > 15.:
            continue
        lane_offset = ((complex(*_pose(adjacent)[:2]) - origin) * axis.conjugate()).imag

        adj_yaw = _pose(adjacent)[2]

        def free(x, y, yaw):
            if not footprint(x, y, yaw):
                return False
            current = rules.reference(x, y)
            if opposite and current:
                if geometry._lane(current['waypoint']) == geometry._lane(adjacent):
                    return True
                # Allow straight continuation of the same opposing lane across OpenDRIVE road seams during return.
                if current['waypoint'].lane_id == adjacent.lane_id and abs(_angle(current['yaw'] - adj_yaw)) < 15.0:
                    return True
            return rules.allows_heading(x, y, yaw)

        if first <= s0 or last >= s1:
            continue
        # Search shortest curvature-feasible span and tightest collision-free pull-out/return first
        # to minimize opposing-lane occupancy while adapting return_start to obstacle speed.
        # Keep 16% curvature reserve for dynamic overtakes so the physical car avoids steering saturation
        # while staying compact enough to minimize opposing-lane occupancy.
        curv_budget = 0.84 * curvature_limit if obs_speed > 0.01 else curvature_limit
        min_span = _min_quintic_span(max(abs(lane_offset), abs(lane_offset - y0)), curv_budget)
        if obs_speed > 0.01:
            min_span = max(11.5, min_span)
        span_deltas = (0.0, 1.0, 2.2) if realtime else (0.0, 0.5, 1.2, 2.5, 4.0)
        spans = sorted({max(4.0, round(min_span + delta, 1)) for delta in span_deltas})
        leave_fracs = (0.78, 0.58, 0.30) if realtime else (0.78, 0.68, 0.55, 0.35, 0.0, -0.38)
        if obs_speed > 0.01:
            after_statics = (-0.40, 0.20, 0.80, 1.50) if realtime else (-0.40, 0.10, 0.60, 1.20, 1.80)
        else:
            after_statics = (-1.10, -0.30, 0.80) if realtime else (-1.10, -0.60, 0.0, 0.60, 1.20, 2.00)
        # Two clearance tiers: prefer extra physical margin (>= 0.35 m beyond buffered polygon),
        # fall back to the exact buffered obstacle boundary if road space is tight.
        try:
            from backend.planning_map import body_polygon
        except ModuleNotFoundError:
            from planning_map import body_polygon
        extra_polys = [poly.buffer(0.35) for _, _, _, poly, _ in blocking]
        extra_tiers = (False,) if realtime else (True, False)
        for extra_clearance in extra_tiers:
            for span in spans:
                for leave_frac in leave_fracs:
                    for after_static in after_statics:
                        check_cancelled()
                        if time.monotonic() >= deadline:
                            return None
                        window = overtake_window(s0, first, last, span, obs_speed=obs_speed, cruise_speed=(pass_speed if boost_approach else cruise_speed), pass_speed=pass_speed, leave_frac=leave_frac, after_static=after_static, initial_speed=initial_speed)
                        if window is None:
                            continue
                        leave_start, leave_end, return_start = window
                        return_end = min(s1, return_start + span)
                        if leave_end - leave_start < 4. or return_end - return_start < 4. or return_start >= s1:
                            continue
                        lead_end = min(leave_start, s0 + min(6., max(0.5, (leave_start - s0) * .40)))
                        knots = [(s0, y0, slope0)]
                        if lead_end - s0 >= 2.5 and leave_start - lead_end >= 0.5:
                            knots.append((lead_end, 0., 0.))
                        if leave_start - knots[-1][0] >= 0.5:
                            knots.append((leave_start, 0., 0.))
                        knots.append((leave_end, lane_offset, 0.))
                        if return_start - leave_end >= 0.05:
                            knots.append((return_start, lane_offset, 0.))
                        if s1 - return_end >= 3.0:
                            knots.append((return_end, 0., 0.))
                        knots.append((s1, y1, slope1))
                        rear = _sample_quintic_profile(knots, origin, axis, heading, original_lane)
                        try:
                            centers, rear = _validate(rear, start, goal, wheelbase, max_steer, width, length, offset, locate, free)
                            if not opposite:
                                rules.validate(centers)
                            if extra_clearance and obs_speed <= 1e-6:
                                if any(body_polygon(row[0], row[1], row[2], width, length).intersects(ep) for row in centers for ep in extra_polys):
                                    continue
                            if not _dynamic_obstacle_clear(centers, blocking, heading, width, length, leave_start, origin, axis, cruise_speed, pass_speed, extra_margin=(0.25 if extra_clearance else 0.0), boost_approach=boost_approach, initial_speed=initial_speed):
                                continue
                            # End the pass once the body is back near the lane center.
                            lateral = [((complex(*row[:2]) - origin) * axis.conjugate()).imag for row in rear]
                            stations = [((complex(*row[:2]) - origin) * axis.conjugate()).real for row in rear]
                            depart, borrowed, returning = [min(range(len(stations)), key=lambda i: abs(stations[i] - station)) for station in (leave_start, leave_end, return_start)]
                            rejoined = next((i for i in range(returning, len(rear)) if abs(lateral[i]) < .15 * abs(lane_offset) and abs(_angle(rear[i][2] - heading)) < 10.), len(rear) - 1)
                            return centers, rear, opposite, (depart, borrowed, returning, rejoined)
                        except ValueError:
                            continue
    return None


def dynamic_path_clear(centers, obs_poly, obs_v_lane, obs_axis, width, length, speed_mps, start_index=0, extra_margin=0.0, time_unc=0.25):
    """Evaluate remaining trajectory clearance against a moving obstacle using actual ego speed."""
    try:
        from backend.planning_map import body_polygon
    except ModuleNotFoundError:
        from planning_map import body_polygon
    from shapely.affinity import translate

    if start_index >= len(centers):
        return True
    poly = obs_poly.buffer(extra_margin) if extra_margin > 1e-6 else obs_poly
    v_eff = max(0.35, float(speed_mps))
    elapsed = 0.0
    prev = centers[start_index]
    for index in range(start_index, len(centers)):
        row = centers[index]
        if index > start_index:
            ds = math.hypot(row[0] - prev[0], row[1] - prev[1])
            elapsed += ds / v_eff
            prev = row
        if (index - start_index) % 3 != 0 and index != len(centers) - 1:
            continue
        ego_body = body_polygon(row[0], row[1], row[2], width, length)
        dt_unc = min(time_unc, 0.12 * elapsed)
        for dt in (-dt_unc, 0.0, dt_unc):
            shift = max(0.0, float(obs_v_lane)) * max(0.0, elapsed + dt)
            shifted = translate(poly, xoff=shift * obs_axis.real, yoff=shift * obs_axis.imag)
            if ego_body.intersects(shifted):
                return False
    return True


def quintic_return_replan(locate, start, goal, wheelbase, max_steer, width, length, offset, footprint, rules, obs_pose, obs_poly, obs_v_lane, closed_course, pass_speed, actual_ego_speed=None, curvature_scale=0.84, time_budget=0.45):
    """Online closed-loop replanner for the remaining opposing-lane hold and return-to-lane S-curve."""
    obs_ref = rules.reference(obs_pose['x'], obs_pose['y'])
    target = rules.reference(*goal[:2])
    if obs_ref is None or target is None:
        return None
    original_lane = obs_ref['waypoint']
    heading = obs_ref['yaw']
    if abs(_angle(start[2] - heading)) > 35.0 or abs(_angle(goal[2] - heading)) > 20.0:
        return None
    axis = geometry._direction(heading)
    origin = complex(*_pose(original_lane)[:2])

    def local(pose):
        point = (complex(*_rear_pose(pose, offset)[:2]) - origin) * axis.conjugate()
        return point.real, point.imag, math.tan(math.radians(_angle(pose[2] - heading)))

    s0, y0, slope0 = local(start)
    s1, y1, slope1 = local(goal)
    if s1 - s0 < 6.0:
        return None
    obs_stations = [((complex(x, y) - origin) * axis.conjugate()).real - offset for x, y in obs_poly.exterior.coords]
    obs_front = max(obs_stations)
    obs_v = max(0.0, float(obs_v_lane))
    v_plan = max(0.50, float(pass_speed))
    v_actual = v_plan if actual_ego_speed is None else max(0.40, min(v_plan, float(actual_ego_speed)))
    if obs_v > 0.0 and v_actual <= obs_v + 0.10:
        v_actual = max(v_actual, min(v_plan, obs_v + 0.25))

    road_lanes = geometry._lane(original_lane)[:2]
    course = rules.settings.get('closed_course_lane_change', {})
    curvature_limit = math.tan(math.radians(max_steer)) / wheelbase
    deadline = time.monotonic() + max(0.05, float(time_budget))

    for adjacent in (original_lane.get_left_lane(), original_lane.get_right_lane()):
        if adjacent is None or geometry._lane(adjacent)[:2] != road_lanes or str(adjacent.lane_type).split('.')[-1] != 'Driving':
            continue
        opposite = abs(_angle(_pose(adjacent)[2] - heading)) > 150.0
        if opposite:
            same_course = rules.map.name.rsplit('/', 1)[-1] == rules.settings.get('map_name') and original_lane.road_id in course.get('road_ids', [])
            if not closed_course or not same_course or abs(original_lane.lane_id) != 1 or adjacent.lane_id != -original_lane.lane_id:
                continue
        elif not rules.transition_allowed(obs_ref, {'waypoint': adjacent, 'yaw': _pose(adjacent)[2]}) or abs(_angle(_pose(adjacent)[2] - heading)) > 15.0:
            continue
        lane_offset = ((complex(*_pose(adjacent)[:2]) - origin) * axis.conjugate()).imag
        # Ensure we pick the side ego is actually borrowing (same sign as y0 when already offset).
        if abs(y0) > 0.5 and y0 * lane_offset < 0.0:
            continue
        adj_yaw = _pose(adjacent)[2]

        def free(x, y, yaw):
            if not footprint(x, y, yaw):
                return False
            current = rules.reference(x, y)
            if opposite and current:
                if geometry._lane(current['waypoint']) == geometry._lane(adjacent):
                    return True
                if current['waypoint'].lane_id == adjacent.lane_id and abs(_angle(current['yaw'] - adj_yaw)) < 15.0:
                    return True
            return rules.allows_heading(x, y, yaw)

        min_span = max(11.5, _min_quintic_span(max(abs(lane_offset), abs(lane_offset - y0)), curvature_scale * curvature_limit))
        need_settle = abs(y0 - lane_offset) > 0.30 or abs(slope0) > 0.08
        if need_settle:
            settle_span = _min_quintic_span(max(0.4, abs(lane_offset - y0)), curvature_scale * curvature_limit) if abs(lane_offset - y0) > 0.35 else 4.0
            settle_dist = max(4.0, settle_span, 3.0 + 4.5 * abs(slope0))
        else:
            settle_dist = 0.0
        denom = max(0.15, 1.0 - obs_v / max(v_actual, obs_v + 0.15))

        for span in (min_span, round(min_span + 1.5, 1), round(min_span + 3.0, 1)):
            for after_offset in (-0.30, 0.30, 1.00, 1.80, 2.80, 4.00, 5.50):
                check_cancelled()
                if time.monotonic() >= deadline:
                    return None
                # Closed-form earliest safe return_start given live obs_front, obs_v, and actual ego speed.
                rs_dyn = (obs_front + after_offset + 0.45 * obs_v - obs_v * s0 / max(v_actual, 0.4)) / denom
                return_start = max(s0 + (settle_dist if need_settle else 0.35), rs_dyn)
                return_end = min(s1, return_start + span)
                if return_end - return_start < 4.0 or return_start >= s1 - 1.0:
                    continue
                knots = [(s0, y0, slope0)]
                if need_settle:
                    settle_s = min(return_start, s0 + settle_dist)
                    if settle_s - s0 >= 0.5:
                        knots.append((settle_s, lane_offset, 0.0))
                if return_start - knots[-1][0] >= 0.25:
                    knots.append((return_start, lane_offset, 0.0))
                if s1 - return_end >= 2.5:
                    knots.append((return_end, 0.0, 0.0))
                knots.append((s1, y1, slope1))
                rear = _sample_quintic_profile(knots, origin, axis, heading, original_lane)
                try:
                    centers, rear = _validate(rear, start, goal, wheelbase, max_steer, width, length, offset, locate, free)
                    if not opposite:
                        rules.validate(centers)
                    # Verify dynamic clearance at BOTH actual observed ego speed and planned pass speed.
                    if not dynamic_path_clear(centers, obs_poly, obs_v, axis, width, length, v_actual, start_index=0, time_unc=0.25):
                        continue
                    if v_plan > v_actual + 0.15:
                        if not dynamic_path_clear(centers, obs_poly, obs_v, axis, width, length, v_plan, start_index=0, time_unc=0.22):
                            continue
                    lateral = [((complex(*row[:2]) - origin) * axis.conjugate()).imag for row in rear]
                    stations = [((complex(*row[:2]) - origin) * axis.conjugate()).real for row in rear]
                    returning = min(range(len(stations)), key=lambda i: abs(stations[i] - return_start))
                    rejoined = next((i for i in range(returning, len(rear)) if abs(lateral[i]) < .15 * abs(lane_offset) and abs(_angle(rear[i][2] - heading)) < 10.), len(rear) - 1)
                    return centers, rear, opposite, (0, 0, returning, rejoined), return_start
                except ValueError:
                    continue
    return None


def smooth_lane_turn(locate, start, goal, wheelbase, max_steer, width, length, offset, body_free, rules):
    """Join two straight lane centerlines with one turn and continuous curvature."""
    heading_change = abs(_angle(goal[2] - start[2]))
    if not 35.0 <= heading_change <= 125.0 or not 6.0 <= math.hypot(goal[0] - start[0], goal[1] - start[1]) <= 36.0:
        return None

    def straight_seeds(pose, sign):
        direction = geometry._direction(pose[2])
        origin = complex(*pose[:2])
        seeds = {}
        for distance in (2., 4., 6., 8., 10., 12., 14.):
            point = origin + sign * distance * direction
            wp = locate(point.real, point.imag)
            if wp is None or abs(_angle(_pose(wp)[2] - pose[2])) > 13.0:
                continue
            x, y, yaw = _pose(wp)
            lane_direction = geometry._direction(yaw)
            lateral = ((complex(x, y) - origin) * lane_direction.conjugate()).imag
            key = wp.road_id, wp.lane_id, round(lateral, 1), round(_angle(yaw) / 2)
            seeds[key] = wp
        return list(seeds.values())

    def leg(a, b, waypoint):
        if math.hypot(b[0] - a[0], b[1] - a[1]) < .001 and abs(_angle(b[2] - a[2])) < .01:
            return [(*a, 0., waypoint)]
        if ((complex(*b[:2]) - complex(*a[:2])) * geometry._direction(a[2]).conjugate()).real <= 0.0:
            return None
        try:
            return geometry._direct_curve(a, b, waypoint, steps_per_metre=12., wheelbase=wheelbase, max_steer=max_steer)
        except ValueError:
            return None

    start_rear, goal_rear = _rear_pose(start, offset), _rear_pose(goal, offset)
    curvature_limit = math.tan(math.radians(max_steer)) / wheelbase
    ranked = []
    for entry, exit in itertools.product(straight_seeds(start, 1), straight_seeds(goal, -1)):
        first, last = _rear_pose(_pose(entry), offset), _rear_pose(_pose(exit), offset)
        h0, h1 = geometry._direction(first[2]), geometry._direction(last[2])
        angle = math.radians(_angle(last[2] - first[2]))
        if not math.radians(35.) <= abs(angle) <= math.radians(125.):
            continue
        o0, o1 = complex(*first[:2]), complex(*last[:2])
        projected_start = o0 + ((complex(*start_rear[:2]) - o0) * h0.conjugate()).real * h0
        projected_goal = o1 + ((complex(*goal_rear[:2]) - o1) * h1.conjugate()).real * h1
        for fraction in (.72, .84, .94, 1.0):
            for ramp in (1.1, 0.7, 1.6):
                peak = curvature_limit * fraction
                arc = abs(angle) / peak + ramp
                if arc <= 2.0 * ramp:
                    continue
                count = math.ceil(arc / .08)
                ds = arc / count
                turn, position, yaw = [(0j, first[2], 0.)], 0j, math.radians(first[2])
                sign = math.copysign(1., angle)
                for index in range(count):
                    phase = min(1., (index + .5) * ds / ramp, (arc - (index + .5) * ds) / ramp)
                    curvature = sign * peak * .5 * (1. - math.cos(math.pi * phase))
                    position += ds * geometry._direction(math.degrees(yaw + .5 * curvature * ds))
                    yaw += curvature * ds
                    edge = min(1., (index + 1) * ds / ramp, (arc - (index + 1) * ds) / ramp)
                    turn.append((position, math.degrees(yaw), sign * peak * .5 * (1. - math.cos(math.pi * edge))))
                shift = projected_goal - projected_start - position
                determinant = (h0.conjugate() * h1).imag
                incoming = (shift.conjugate() * h1).imag / determinant
                outgoing = (h0.conjugate() * shift).imag / determinant
                if min(incoming, outgoing) < .05:
                    continue
                turn_start = projected_start + incoming * h0
                turn_end = projected_goal - outgoing * h1
                for connection in (2.8, 4.2, 5.8, 7.5):
                    p0 = projected_start + min(connection, incoming) * h0
                    p1 = projected_goal - min(connection, outgoing) * h1
                    a, b = (p0.real, p0.imag, first[2]), (p1.real, p1.imag, last[2])
                    approach, finish = leg(start_rear, a, entry), leg(b, goal_rear, exit)
                    if not approach or not finish:
                        continue
                    before = leg(a, (turn_start.real, turn_start.imag, first[2]), entry)
                    after = leg((turn_end.real, turn_end.imag, last[2]), b, exit)
                    if not before or not after:
                        continue
                    middle = [(turn_start.real + p.real, turn_start.imag + p.imag, yaw, k, entry) for p, yaw, k in turn]
                    middle[-1] = (turn_end.real, turn_end.imag, last[2], 0., exit)
                    rows = approach + before[1:] + middle[1:] + after[1:] + finish[1:]
                    centers = _body_rows(rows, offset)
                    audit = rules.analyze(centers)
                    if audit['wrong_way_distance'] > .05:
                        continue
                    score = audit['centerline_cost'] + 6. * audit['lane_changes'] + 2. * fraction + .25 * connection
                    ranked.append((score, rows))
                    break
    for _, rows in sorted(ranked, key=lambda item: item[0]):
        try:
            return _validate(rows, start, goal, wheelbase, max_steer, width, length, offset, locate, body_free)
        except ValueError:
            continue
    return None


def _cosine_turn_arc(start_yaw_deg, angle_rad, peak, ramp):
    """Integrate a C1 cosine-ramped curvature turn starting from the origin."""
    arc = abs(angle_rad) / peak + ramp
    if arc <= 2.0 * ramp:
        ramp = 0.45 * arc
    count = max(4, math.ceil(arc / 0.08))
    ds = arc / count
    turn = [(0j, start_yaw_deg, 0.0)]
    position = 0j
    yaw = math.radians(start_yaw_deg)
    sign = math.copysign(1.0, angle_rad)
    for index in range(count):
        s_mid = (index + 0.5) * ds
        phase = min(1.0, s_mid / ramp, (arc - s_mid) / ramp)
        curvature = sign * peak * 0.5 * (1.0 - math.cos(math.pi * phase))
        position += ds * geometry._direction(math.degrees(yaw + 0.5 * curvature * ds))
        yaw += curvature * ds
        s_end = (index + 1) * ds
        edge = min(1.0, s_end / ramp, (arc - s_end) / ramp)
        turn.append((position, math.degrees(yaw), sign * peak * 0.5 * (1.0 - math.cos(math.pi * edge))))
    return turn, position


def _extract_straight_legs(waypoints):
    """Extract straight lane centerline legs from an OpenDRIVE waypoint chain."""
    points = [geometry._point(wp) for wp in waypoints]
    yaws = [wp.transform.rotation.yaw for wp in waypoints]
    count = len(waypoints)
    curvatures = []
    for i in range(count):
        i0, i1 = max(0, i - 1), min(count - 1, i + 1)
        ds = abs(points[i1] - points[i0])
        dy = math.radians(_angle(yaws[i1] - yaws[i0]))
        curvatures.append(abs(dy) / max(ds, 1e-6))
    legs = []
    i = 0
    while i < count:
        if curvatures[i] <= 0.014:
            j = i
            while j < count and curvatures[j] <= 0.014 and abs(_angle(yaws[j] - yaws[i])) <= 4.0:
                j += 1
            seg_len = abs(points[j - 1] - points[i])
            if seg_len >= 1.5:
                mid = (i + j - 1) // 2
                trim = (j - i) // 6
                a, b = i + trim, j - 1 - trim
                if b <= a:
                    a, b = i, j - 1
                chord = points[b] - points[a]
                if abs(chord) > 1e-6:
                    yaw_deg = math.degrees(math.atan2(chord.imag, chord.real))
                    origin = sum(points[a:b + 1]) / (b - a + 1)
                    legs.append((origin, yaw_deg, waypoints[mid], seg_len))
            i = j
        else:
            i += 1
    merged = []
    for leg in legs:
        if merged and abs(_angle(leg[1] - merged[-1][1])) < 8.0:
            prev = merged[-1]
            heading = geometry._direction(prev[1])
            lateral = abs(((leg[0] - prev[0]) * heading.conjugate()).imag)
            if lateral < 0.5:
                if leg[3] > prev[3]:
                    merged[-1] = leg
                continue
        merged.append(leg)
    return merged


_DRIVING_WP_CACHE = {}


def _cached_driving_waypoints(road_map):
    if road_map is None or not hasattr(road_map, 'generate_waypoints'):
        return []
    key = (id(road_map), getattr(road_map, 'name', ''))
    cached = _DRIVING_WP_CACHE.get(key)
    if cached is not None:
        return cached
    if len(_DRIVING_WP_CACHE) >= 4:
        _DRIVING_WP_CACHE.clear()
    wps = [wp for wp in road_map.generate_waypoints(1.5) if str(wp.lane_type).split('.')[-1] == 'Driving']
    _DRIVING_WP_CACHE[key] = wps
    return wps


def _candidate_lane_waypoints(road_map, pose, default_wp=None, radius=4.5, max_yaw=65.0):
    """Return distinct (road_id, lane_id) waypoints near pose aligned with its heading."""
    best = {}
    for wp in _cached_driving_waypoints(road_map):
        x, y, yaw = _pose(wp)
        dist = math.hypot(x - pose[0], y - pose[1])
        if dist > radius:
            continue
        dyaw = abs(_angle(yaw - pose[2]))
        if dyaw > max_yaw:
            continue
        lane_key = (wp.road_id, wp.lane_id)
        score = dist + 0.04 * dyaw
        if lane_key not in best or score < best[lane_key][0]:
            best[lane_key] = (score, wp)
    ordered = [wp for _, wp in sorted(best.values(), key=lambda item: item[0])]
    if default_wp is not None:
        def_key = (getattr(default_wp, 'road_id', None), getattr(default_wp, 'lane_id', None))
        if def_key not in best:
            ordered.append(default_wp)
    return ordered


def resolve_lane_waypoint(road_map, pose, default_wp=None):
    """Pick the nearby driving lane waypoint best aligned with pose heading."""
    candidates = _candidate_lane_waypoints(road_map, pose, default_wp=default_wp, radius=4.0, max_yaw=55.0)
    return candidates[0] if candidates else default_wp


def _find_lane_waypoint_chain(road_map, start, goal, default_start_wp, default_goal_wp, deadline):
    """Search candidate overlapping junction lanes for the best connected lane chain."""
    start_cands = _candidate_lane_waypoints(road_map, start, default_wp=default_start_wp)[:6]
    goal_cands = _candidate_lane_waypoints(road_map, goal, default_wp=default_goal_wp)[:4]
    if not start_cands or not goal_cands:
        return None, default_start_wp, default_goal_wp
    pairs = sorted(
        itertools.product(enumerate(start_cands), enumerate(goal_cands)),
        key=lambda item: item[0][0] + item[1][0],
    )
    best_chain = None
    for (si, swp), (gi, gwp) in pairs:
        check_cancelled()
        if time.monotonic() > deadline:
            break
        try:
            wps = geometry._forward_route(swp, gwp, step=0.6)
        except ValueError:
            continue
        if not wps or len(wps) < 4:
            continue
        if any(abs(geometry._point(b) - geometry._point(a)) > 2.5 for a, b in zip(wps, wps[1:])):
            continue
        pts = [geometry._point(wp) for wp in wps]
        length = sum(abs(b - a) for a, b in zip(pts, pts[1:]))
        s_pose, g_pose = _pose(swp), _pose(gwp)
        cost = length + 1.5 * (
            math.hypot(s_pose[0] - start[0], s_pose[1] - start[1])
            + math.hypot(g_pose[0] - goal[0], g_pose[1] - goal[1])
        )
        if best_chain is None or cost < best_chain[0]:
            best_chain = (cost, wps, swp, gwp)
        if si == 0 and gi == 0:
            break
    if best_chain is not None:
        return best_chain[1], best_chain[2], best_chain[3]
    for (_, swp), (_, gwp) in pairs[:4]:
        check_cancelled()
        if time.monotonic() > deadline:
            break
        wps = _global_lane_route(road_map, swp, gwp, min(deadline, time.monotonic() + 1.2))
        if wps and len(wps) >= 4 and not any(abs(geometry._point(b) - geometry._point(a)) > 2.5 for a, b in zip(wps, wps[1:])):
            return wps, swp, gwp
    return None, default_start_wp, default_goal_wp


def smooth_centerline_turns(road_map, locate, start_wp, start, goal, wheelbase, max_steer, width, length, offset, body_free, rules, time_budget=3.0):
    """Follow straight lane centerlines and fillet corners smoothly toward the inside apex."""
    if start_wp is None:
        return None
    deadline = time.monotonic() + time_budget
    location = start_wp.transform.location
    default_goal_wp = road_map.get_waypoint(type(location)(x=goal[0], y=goal[1], z=location.z))
    waypoints, matched_start_wp, matched_goal_wp = _find_lane_waypoint_chain(
        road_map, start, goal, start_wp, default_goal_wp, min(deadline, time.monotonic() + 2.0)
    )
    if not waypoints or len(waypoints) < 4:
        return None
    start_wp = matched_start_wp or start_wp
    goal_wp = matched_goal_wp or default_goal_wp
    if goal_wp is None:
        return None
    legs = _extract_straight_legs(waypoints)
    if not legs:
        return None

    start_rear, goal_rear = _rear_pose(start, offset), _rear_pose(goal, offset)
    wp_points = [geometry._point(wp) for wp in waypoints]
    wps_length = sum(abs(b - a) for a, b in zip(wp_points, wp_points[1:]))
    curvature_limit = math.tan(math.radians(max_steer)) / wheelbase

    def direct(a, b, wp):
        if math.hypot(b[0] - a[0], b[1] - a[1]) < 0.001 and abs(_angle(b[2] - a[2])) < 0.01:
            return [(*a, 0.0, wp)]
        if ((complex(*b[:2]) - complex(*a[:2])) * geometry._direction(a[2]).conjugate()).real <= 0.0:
            return None
        try:
            return geometry._direct_curve(a, b, wp, steps_per_metre=12.0, wheelbase=wheelbase, max_steer=max_steer)
        except ValueError:
            return None

    def solve_chain(chain, start_on_leg0, goal_on_last, target_goal_rear=None, tail_only=False, sub_deadline=None):
        local_deadline = deadline if sub_deadline is None else min(deadline, sub_deadline)
        n_turns = len(chain) - 1
        if not 1 <= n_turns <= 4:
            return None
        angles = []
        for k in range(n_turns):
            o0, y0, _ = chain[k]
            o1, y1, _ = chain[k + 1]
            h0, h1 = geometry._direction(y0), geometry._direction(y1)
            angle_deg = _angle(y1 - y0)
            det = (h0.conjugate() * h1).imag
            if not 12.0 <= abs(angle_deg) <= 150.0 or abs(det) < 1e-3:
                return None
            diff = o1 - o0
            vertex = o0 + ((diff.conjugate() * h1).imag / det) * h0
            if min(abs(vertex - p) for p in wp_points) > 14.0:
                return None
            angles.append(math.radians(angle_deg))

        g_target = goal_rear if target_goal_rear is None else target_goal_rear

        def build_candidates(tuck_choices, frac_combos, ramp_choices):
            ranked = []
            for tucks in tuck_choices:
                for fracs in frac_combos:
                    for ramp in ramp_choices:
                        check_cancelled()
                        if time.monotonic() > local_deadline:
                            return ranked
                        turns, ts_list, te_list = [], [], []
                        for k in range(n_turns):
                            o0, y0, _ = chain[k]
                            o1, y1, _ = chain[k + 1]
                            h0, h1 = geometry._direction(y0), geometry._direction(y1)
                            det = (h0.conjugate() * h1).imag
                            sign = math.copysign(1.0, angles[k])
                            t0_in, t1_out = tucks[k]
                            s0 = 0.0 if (k == 0 and not start_on_leg0) else t0_in
                            s1 = 0.0 if (k == n_turns - 1 and not goal_on_last) else t1_out
                            p0_line = o0 + s0 * (sign * 1j * h0)
                            p1_line = o1 + s1 * (sign * 1j * h1)
                            vk = p0_line + (((p1_line - p0_line).conjugate() * h1).imag / det) * h0
                            turn, disp = _cosine_turn_arc(y0, angles[k], curvature_limit * fracs[k], ramp)
                            a_k = (disp.conjugate() * h1).imag / det
                            b_k = (h0.conjugate() * disp).imag / det
                            ts_list.append(vk - a_k * h0)
                            te_list.append(vk + b_k * h1)
                            turns.append((turn, s0, s1))
                        mid_segs = []
                        feasible = True
                        for k in range(1, n_turns):
                            leg_o, leg_yaw, leg_wp = chain[k]
                            hk = geometry._direction(leg_yaw)
                            p_start, p_end = te_list[k - 1], ts_list[k]
                            gap = ((p_end - p_start) * hk.conjugate()).real
                            if gap < 0.05:
                                feasible = False
                                break
                            lat_s = abs(((p_start - leg_o) * hk.conjugate()).imag)
                            lat_e = abs(((p_end - leg_o) * hk.conjugate()).imag)
                            if gap >= 6.0 and (lat_s > 0.02 or lat_e > 0.02):
                                c_s = leg_o + ((p_start - leg_o) * hk.conjugate()).real * hk
                                c_e = leg_o + ((p_end - leg_o) * hk.conjugate()).real * hk
                                b1 = min(3.2, gap * 0.4) if lat_s > 0.02 else 0.0
                                b2 = min(3.2, gap * 0.4) if lat_e > 0.02 else 0.0
                                m1 = c_s + b1 * hk if b1 > 0.0 else p_start
                                m2 = c_e - b2 * hk if b2 > 0.0 else p_end
                                sa = direct((p_start.real, p_start.imag, leg_yaw), (m1.real, m1.imag, leg_yaw), leg_wp)
                                sm = direct((m1.real, m1.imag, leg_yaw), (m2.real, m2.imag, leg_yaw), leg_wp) if sa else None
                                sb = direct((m2.real, m2.imag, leg_yaw), (p_end.real, p_end.imag, leg_yaw), leg_wp) if sm else None
                                seg = (sa + sm[1:] + sb[1:]) if sb else direct((p_start.real, p_start.imag, leg_yaw), (p_end.real, p_end.imag, leg_yaw), leg_wp)
                            else:
                                seg = direct((p_start.real, p_start.imag, leg_yaw), (p_end.real, p_end.imag, leg_yaw), leg_wp)
                            if not seg:
                                feasible = False
                                break
                            mid_segs.append(seg)
                        if not feasible:
                            continue
                        o_first, y_first, wp_first = chain[0]
                        h_first = geometry._direction(y_first)
                        proj_s = o_first + ((complex(*start_rear[:2]) - o_first) * h_first.conjugate()).real * h_first
                        in_dist = ((ts_list[0] - proj_s) * h_first.conjugate()).real
                        if in_dist < 0.05:
                            continue
                        entry_seg = None
                        if not start_on_leg0:
                            entry_seg = direct(start_rear, (ts_list[0].real, ts_list[0].imag, y_first), wp_first)
                        else:
                            c_ts = o_first + ((ts_list[0] - o_first) * h_first.conjugate()).real * h_first
                            for cs in (2.8, 4.2, 5.8):
                                m1 = proj_s + min(cs, in_dist) * h_first
                                if abs(turns[0][1]) > 0.02:
                                    m2 = c_ts - 3.2 * h_first
                                    if ((m2 - m1) * h_first.conjugate()).real >= 0.1:
                                        sa = direct(start_rear, (m1.real, m1.imag, y_first), wp_first)
                                        sm = direct((m1.real, m1.imag, y_first), (m2.real, m2.imag, y_first), wp_first) if sa else None
                                        sb = direct((m2.real, m2.imag, y_first), (ts_list[0].real, ts_list[0].imag, y_first), wp_first) if sm else None
                                        if sb:
                                            entry_seg = sa + sm[1:] + sb[1:]
                                            break
                                sa = direct(start_rear, (m1.real, m1.imag, y_first), wp_first)
                                sb = direct((m1.real, m1.imag, y_first), (ts_list[0].real, ts_list[0].imag, y_first), wp_first) if sa else None
                                if sb:
                                    entry_seg = sa + sb[1:]
                                    break
                            if not entry_seg:
                                entry_seg = direct(start_rear, (ts_list[0].real, ts_list[0].imag, y_first), wp_first)
                        if not entry_seg:
                            continue
                        o_last, y_last, wp_last = chain[-1]
                        h_last = geometry._direction(y_last)
                        proj_g = o_last + ((complex(*g_target[:2]) - o_last) * h_last.conjugate()).real * h_last
                        out_dist = ((proj_g - te_list[-1]) * h_last.conjugate()).real
                        if out_dist < 0.05:
                            continue
                        exit_seg = None
                        if not goal_on_last:
                            exit_seg = direct((te_list[-1].real, te_list[-1].imag, y_last), g_target, wp_last)
                        else:
                            c_te = o_last + ((te_list[-1] - o_last) * h_last.conjugate()).real * h_last
                            for cg in (4.2, 5.8, 7.5, 2.8):
                                m2 = proj_g - min(cg, out_dist) * h_last
                                if abs(turns[-1][2]) > 0.02:
                                    m1 = c_te + 3.2 * h_last
                                    if ((m2 - m1) * h_last.conjugate()).real >= 0.1:
                                        sa = direct((te_list[-1].real, te_list[-1].imag, y_last), (m1.real, m1.imag, y_last), wp_last)
                                        sm = direct((m1.real, m1.imag, y_last), (m2.real, m2.imag, y_last), wp_last) if sa else None
                                        sb = direct((m2.real, m2.imag, y_last), g_target, wp_last) if sm else None
                                        if sb:
                                            exit_seg = sa + sm[1:] + sb[1:]
                                            break
                                sa = direct((te_list[-1].real, te_list[-1].imag, y_last), (m2.real, m2.imag, y_last), wp_last)
                                sb = direct((m2.real, m2.imag, y_last), g_target, wp_last) if sa else None
                                if sb:
                                    exit_seg = sa + sb[1:]
                                    break
                            if not exit_seg:
                                exit_seg = direct((te_list[-1].real, te_list[-1].imag, y_last), g_target, wp_last)
                        if not exit_seg:
                            continue
                        rows = list(entry_seg)
                        for k in range(n_turns):
                            ts, te = ts_list[k], te_list[k]
                            mid = [(ts.real + p.real, ts.imag + p.imag, yaw, kv, chain[k][2]) for p, yaw, kv in turns[k][0]]
                            mid[-1] = (te.real, te.imag, chain[k + 1][1], 0.0, chain[k + 1][2])
                            rows.extend(mid[1:])
                            if k < n_turns - 1:
                                rows.extend(mid_segs[k][1:])
                        rows.extend(exit_seg[1:])
                        if not tail_only:
                            path_len = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(rows, rows[1:]))
                            if not (0.68 * wps_length - 4.0 <= path_len <= 1.30 * wps_length + 8.0):
                                continue
                        centers = _body_rows(rows, offset)
                        if not all(body_free(row[0], row[1], row[2]) for row in centers[::5]):
                            continue
                        audit = rules.analyze(centers)
                        if audit['wrong_way_distance'] > 0.05:
                            continue
                        tuck_pen = sum(abs(v[0]) + abs(v[1]) for v in tucks)
                        score = (
                            audit['centerline_cost']
                            + 6.0 * audit['lane_changes']
                            + 3.5 * (sum(fracs) / len(fracs))
                            + 0.7 * tuck_pen
                        )
                        ranked.append((score, rows))
            return ranked

        single_corner_tucks = (
            (0.0, -0.45), (-0.45, 0.0), (0.0, -0.75), (-0.65, 0.0),
            (-0.45, -0.45), (0.35, 0.35), (-0.75, -0.45), (0.0, 0.35),
        )
        zero_tuck = (0.0, 0.0)
        if n_turns == 1:
            stage1_fracs = [(f,) for f in (0.74, 0.84, 0.92, 1.0)]
            stage2_fracs = [(f,) for f in (0.90, 0.96, 1.0)]
            stage2_tucks = [(t,) for t in single_corner_tucks]
        elif n_turns == 2:
            stage1_fracs = list(itertools.product((0.74, 0.84, 0.92, 1.0), repeat=2))
            stage2_fracs = [(1.0, 1.0), (0.94, 1.0), (1.0, 0.94), (0.92, 0.92)]
            stage2_tucks = []
            for t in single_corner_tucks:
                stage2_tucks.append((t, zero_tuck))
                stage2_tucks.append((zero_tuck, t))
            for t0 in ((0.0, -0.45), (-0.45, 0.0), (0.0, -0.75), (-0.45, -0.45)):
                for t1 in ((0.0, -0.45), (-0.55, 0.0), (0.35, 0.35)):
                    stage2_tucks.append((t0, t1))
        else:
            stage1_fracs = [(f,) * n_turns for f in (0.74, 0.84, 0.92, 1.0)] + list(itertools.product((0.82, 0.92, 1.0), repeat=n_turns))
            stage2_fracs = [(f,) * n_turns for f in (0.90, 0.96, 1.0)]
            stage2_tucks = []
            for k in range(n_turns):
                for t in ((0.0, -0.45), (-0.45, 0.0), (0.0, -0.75), (0.35, 0.35)):
                    item = [zero_tuck] * n_turns
                    item[k] = t
                    stage2_tucks.append(tuple(item))

        for tuck_choices, frac_combos, ramp_choices in (
            ([(zero_tuck,) * n_turns], stage1_fracs, (1.1, 0.7, 0.4)),
            (stage2_tucks, stage2_fracs, (0.7, 0.3)),
        ):
            ranked = build_candidates(tuck_choices, frac_combos, ramp_choices)
            for _, rows in sorted(ranked, key=lambda item: item[0]):
                if time.monotonic() > local_deadline:
                    break
                if tail_only:
                    if all(body_free(row[0], row[1], row[2]) for row in _body_rows(rows, offset)):
                        return rows
                else:
                    try:
                        return _validate(rows, start, goal, wheelbase, max_steer, width, length, offset, locate, body_free)
                    except ValueError:
                        continue
        return None

    chain = [(leg[0], leg[1], leg[2]) for leg in legs]
    start_on_leg0 = (
        abs(_angle(start_rear[2] - chain[0][1])) <= 15.0 and
        abs(((complex(*start_rear[:2]) - chain[0][0]) * geometry._direction(chain[0][1]).conjugate()).imag) <= 1.2
    )
    if not start_on_leg0:
        chain = [(complex(*start_rear[:2]), start_rear[2], start_wp)] + chain
    goal_on_last = (
        abs(_angle(goal_rear[2] - chain[-1][1])) <= 12.0 and
        abs(((complex(*goal_rear[:2]) - chain[-1][0]) * geometry._direction(chain[-1][1]).conjugate()).imag) <= 1.8
    )
    full_chain = chain if goal_on_last else chain + [(complex(*goal_rear[:2]), goal_rear[2], goal_wp)]

    # Stages 1 & 2: full analytic straight-centerline + smooth inward-apex turns.
    result = solve_chain(full_chain, start_on_leg0, goal_on_last, sub_deadline=min(deadline, time.monotonic() + 1.9))
    if result is not None:
        return result
    # If goal sits at a moderate angle near the threshold, also try the alternate exit form.
    if goal_on_last and abs(_angle(goal_rear[2] - chain[-1][1])) >= 8.0 and time.monotonic() < deadline:
        bend_chain = chain + [(complex(*goal_rear[:2]), goal_rear[2], goal_wp)]
        result = solve_chain(bend_chain, start_on_leg0, False, sub_deadline=min(deadline, time.monotonic() + 0.9))
        if result is not None:
            return result

    # Stage 3: smooth centerline backbone up to a straight handoff leg, plus bounded local
    # connector into curved or tight-exit goal poses.
    if time.monotonic() >= deadline:
        return None
    def free(x, y, yaw=None):
        return locate(x, y) is not None if yaw is None else body_free(*_center_pose((x, y, yaw), offset))

    # Try handing off on the last straight leg first; if goal sits tightly at the exit
    # of the final corner, also try handing off on the preceding straight leg.
    handoff_legs = [len(chain) - 1]
    if len(chain) >= 2:
        handoff_legs.append(len(chain) - 2)
    for leg_idx in handoff_legs:
        if time.monotonic() >= deadline:
            break
        sub_chain = chain[:leg_idx + 1]
        leg_o, leg_y, leg_wp = sub_chain[-1]
        h_leg = geometry._direction(leg_y)
        leg_wps = [wp for wp in waypoints if abs(_angle(wp.transform.rotation.yaw - leg_y)) <= 12.0]
        proj_stations = sorted(((geometry._point(wp) - leg_o) * h_leg.conjugate()).real for wp in leg_wps) if leg_wps else [0.0]
        s_min, s_max = proj_stations[0], proj_stations[-1]
        if leg_idx == len(chain) - 1:
            s_goal_proj = ((complex(*goal_rear[:2]) - leg_o) * h_leg.conjugate()).real
            turn_need = abs(math.radians(_angle(goal_rear[2] - leg_y))) / max(curvature_limit, 1e-4) + 1.5
            base_s = min(s_max + 0.5, s_goal_proj - max(2.2, turn_need))
            deltas = (0.0, -1.5, 1.5, -3.0)
        else:
            base_s = 0.5 * (s_min + s_max)
            deltas = (0.0, -1.5, 1.5)
        handoff_pairs = []
        for delta in deltas:
            s_cand = base_s + delta
            if s_cand < s_min - 1.0:
                continue
            p_cand = leg_o + s_cand * h_leg
            if not free(p_cand.real, p_cand.imag, leg_y):
                continue
            handoff = (p_cand.real, p_cand.imag, leg_y)
            prefix_rows = None
            if len(sub_chain) >= 2:
                prefix_rows = solve_chain(sub_chain, start_on_leg0, True, target_goal_rear=handoff, tail_only=True, sub_deadline=time.monotonic() + 1.2)
            elif start_on_leg0:
                prefix_rows = direct(start_rear, handoff, leg_wp)
            if prefix_rows:
                handoff_pairs.append(prefix_rows)
        for use_search in (False, True):
            for prefix_rows in handoff_pairs:
                if time.monotonic() >= deadline:
                    break
                tail = _connector(
                    prefix_rows[-1][:3], goal_rear, goal_wp, wheelbase, max_steer, free,
                    search=use_search, reverse_search=use_search, deadline=min(deadline, time.monotonic() + 1.5),
                )
                if not tail:
                    continue
                combined = prefix_rows + tail[1:]
                try:
                    centers, rear = _validate(combined, start, goal, wheelbase, max_steer, width, length, offset, locate, body_free)
                    if rules.analyze(centers)['wrong_way_distance'] <= 0.05:
                        return centers, rear
                except ValueError:
                    continue
    return None


def _global_lane_route(road_map, entry, exit_wp, deadline):
    """Search lane successors, lane changes and short geometric map seams."""
    samples = [wp for wp in road_map.generate_waypoints(2.0) if str(wp.lane_type).split('.')[-1] == 'Driving']
    bridges = []
    if road_map.name.rsplit('/', 1)[-1] == 'HAUT_Map':
        # These are the same surveyed missing lane links used by HAUT's native
        # route repair. They only propose graph edges; swept-body validation
        # below still decides whether the vehicle can actually traverse them.
        for first, last in (((24, -4, 7.0), (10, -3, 8.08)), ((203, -1, 16.202), (188, -1, 9.266))):
            source, target_wp = road_map.get_waypoint_xodr(*first), road_map.get_waypoint_xodr(*last)
            if source is not None and target_wp is not None and abs(geometry._point(source) - geometry._point(target_wp)) < 15.:
                bridges.append((source, target_wp))
    cells = {}
    for wp in samples:
        p = _pose(wp)
        cells.setdefault((math.floor(p[0] / 10), math.floor(p[1] / 10)), []).append(wp)
    def key(wp):
        return geometry._lane(wp) + (round(wp.s / .5),)
    target = complex(*_pose(exit_wp)[:2])
    initial = key(entry)
    costs, parents = {initial: 0.0}, {initial: (entry, None)}
    serial = itertools.count()
    queue = [(abs(target - geometry._point(entry)), next(serial), 0., initial)]
    while queue and time.monotonic() < deadline:
        check_cancelled()
        _, _, cost, current = heapq.heappop(queue)
        if cost != costs[current]:
            continue
        wp, _ = parents[current]
        p = geometry._point(wp)
        gap = target - p
        if geometry._lane(wp) == geometry._lane(exit_wp) and abs(gap) < 1.25 and (gap * geometry._direction(wp.transform.rotation.yaw).conjugate()).real >= -.05:
            route = [exit_wp]
            while current is not None:
                node, current = parents[current]
                route.append(node)
            return route[::-1]
        successors = [(child, 1.0) for child in wp.next(1.0)]
        for source, target_wp in bridges:
            if geometry._lane(wp) == geometry._lane(source) and abs(wp.s - source.s) < 1.:
                successors.append((target_wp, 1.4))
        # Adjacent lanes remain long centreline segments; the sampled diagonal
        # is later replaced by a curvature-checked smooth lane transition.
        forward_samples = wp.next(8.0)
        straight = forward_samples and all(abs(_angle(child.transform.rotation.yaw - wp.transform.rotation.yaw)) < 12.0 for child in forward_samples)
        for side in (('get_left_lane', 'get_right_lane') if straight else ()):
            adjacent = getattr(wp, side)()
            marking=getattr(wp,'left_lane_marking' if side=='get_left_lane' else 'right_lane_marking',None)
            boundary=str(marking.type).split('.')[-1] if marking else 'NONE'
            if adjacent is not None and 'Solid' not in boundary and str(adjacent.lane_type).split('.')[-1] == 'Driving' and abs(_angle(adjacent.transform.rotation.yaw - wp.transform.rotation.yaw)) < 25.:
                successors.extend((child, 1.6) for child in adjacent.next(8.0))
        if not wp.next(2.0):
            cx, cy = math.floor(p.real / 10), math.floor(p.imag / 10)
            nearby = itertools.chain.from_iterable(cells.get((cx + dx, cy + dy), []) for dx in (-1, 0, 1) for dy in (-1, 0, 1))
            candidates = []
            heading = geometry._direction(wp.transform.rotation.yaw)
            for child in nearby:
                delta = geometry._point(child) - p
                along = (delta * heading.conjugate()).real
                if geometry._lane(child) != geometry._lane(wp) and 1.0 < abs(delta) < 14.0 and along > .5 and abs(_angle(child.transform.rotation.yaw - wp.transform.rotation.yaw)) < 120.0:
                    candidates.append((abs(delta), child))
            successors.extend((child, 2.0) for _, child in sorted(candidates, key=lambda row: row[0])[:20])
        for child, penalty in successors:
            child_key = key(child)
            new_cost = cost + abs(geometry._point(child) - p) * penalty
            if new_cost >= costs.get(child_key, math.inf):
                continue
            costs[child_key] = new_cost
            parents[child_key] = child, current
            heapq.heappush(queue, (new_cost + abs(target - geometry._point(child)), next(serial), new_cost, child_key))
    return None


def _segmented_backbone(waypoints, wheelbase, max_steer, free, offset, search, deadline):
    """Replace graph lane changes and missing links with local vehicle motions."""
    chunks, current = [], [waypoints[0]]
    for previous, wp in zip(waypoints, waypoints[1:]):
        if abs(geometry._point(wp) - geometry._point(previous)) > 2.5:
            chunks.append(current)
            current = [wp]
        else:
            current.append(wp)
    chunks.append(current)
    result = []
    for chunk in chunks:
        if time.monotonic() >= deadline:
            return None
        if len(chunk) < 2 or abs(geometry._point(chunk[-1]) - geometry._point(chunk[0])) < .3:
            continue
        chosen = None
        for widening in (0.0, -.2, -.35, .2):
            try:
                centers, _, _ = geometry._smooth_route(chunk, _pose(chunk[0]), _pose(chunk[-1]), wheelbase, max_steer, 0.0, vehicle_length=0.0, widening=widening, end_buffer=.4, verify_lane=False, score=True)
                candidate = _axle_backbone(centers, offset)
                limit = math.tan(math.radians(max_steer)) / wheelbase
                if all(free(row[0], row[1], row[2]) and abs(row[3]) <= limit for row in candidate):
                    chosen = candidate
                    break
                if search:
                    repaired = _repair_backbone(candidate, wheelbase, max_steer, free, deadline)
                    if repaired:
                        chosen = repaired
                        break
            except ValueError:
                continue
        if chosen is None:
            return None
        if result:
            connector = _connector(result[-1][:3], chosen[0][:3], chunk[0], wheelbase, max_steer, free, search=search, deadline=deadline)
            if not connector:
                return None
            result.extend(connector[1:])
        result.extend(chosen[1:] if result else chosen)
    return result or None


def _repair_backbone(rows, wheelbase, max_steer, free, deadline):
    """Keep lane-centred sections and search only around obstructed tight turns."""
    limit = math.tan(math.radians(max_steer)) / wheelbase
    valid = [free(row[0], row[1], row[2]) and abs(row[3]) <= limit for row in rows]
    stations = [0.0]
    for a, b in zip(rows, rows[1:]):
        stations.append(stations[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    cursor, result = 0, []
    while cursor < len(rows):
        check_cancelled()
        bad = next((i for i in range(cursor, len(rows)) if not valid[i]), None)
        if bad is None:
            result.extend(rows[cursor:])
            return result
        end = next((i for i in range(bad + 1, len(rows)) if valid[i] and stations[i] - stations[bad] > 2.0), len(rows) - 1)
        replacement = None
        for padding in (3.0, 5.0, 8.0):
            if time.monotonic() >= deadline:
                return None
            left = max(cursor, bad - 1)
            while left > cursor and stations[bad] - stations[left] < padding:
                left -= 1
            right = end
            while right < len(rows) - 1 and stations[right] - stations[end] < padding:
                right += 1
            if not valid[left] or not valid[right]:
                continue
            replacement = _connector(rows[left][:3], rows[right][:3], rows[left][4], wheelbase, max_steer, free, search=True, deadline=deadline)
            if replacement:
                result.extend(rows[cursor:left])
                result.extend(replacement[:-1])
                cursor = right
                break
        if not replacement:
            return None
    return result


def plan_lane_route(road_map, locate, start_wp, start, goal, wheelbase, max_steer, width, length, offset, time_budget=24.0, body_free=None,lane_rules=None,planner='hybrid_astar'):
    """Use a directed lane backbone, with local Hybrid A* at both selected poses."""
    locate = geometry._seam_aware_locator(road_map, locate, start_wp)
    rear_start, rear_goal = _rear_pose(start, offset), _rear_pose(goal, offset)
    footprint = body_free or geometry._footprint_drivable(locate, width, length, margin=0.0)
    def free(x, y, yaw=None):
        return locate(x, y) is not None if yaw is None else footprint(*_center_pose((x, y, yaw), offset))
    if not footprint(*start):
        raise ValueError('起点车身超出可行驶区域，请先将车辆移回道路内')
    if not footprint(*goal):
        raise ValueError('终点车身超出可行驶区域，请向道路内侧移动终点')
    location = start_wp.transform.location
    query = type(location)(x=goal[0], y=goal[1], z=location.z)
    goal_wp = road_map.get_waypoint(query)
    def on_lane(pose):
        reference=lane_rules.reference(*pose[:2]) if lane_rules else None
        return reference is not None and reference['lateral']<.8 and abs(_angle(pose[2]-reference['yaw']))<30.
    transition_length = lane_rules.settings.get('start_transition_length', 8.) if lane_rules else 8.
    transition_length = min(transition_length, max(0., math.hypot(goal[0] - start[0], goal[1] - start[1]) - 4.))
    def collect_anchors(pose, default_wp, rear_pose, forward, **kwargs):
        cands = _candidate_lane_waypoints(road_map, pose, default_wp=default_wp, radius=2.5, max_yaw=45.0)[:2]
        if not cands:
            cands = [default_wp]
        anchors, seen = [], set()
        for cand_wp in cands:
            for anchor in _anchor_candidates(road_map, cand_wp, rear_pose, offset, forward, **kwargs):
                key = (getattr(anchor, 'road_id', None), getattr(anchor, 'section_id', None), getattr(anchor, 'lane_id', None), round(getattr(anchor, 's', 0.0), 1))
                if key not in seen:
                    seen.add(key)
                    anchors.append(anchor)
        return anchors
    entries = collect_anchors(start, start_wp, rear_start, True, seed_only=on_lane(start), transition_length=transition_length)
    exits = collect_anchors(goal, goal_wp, rear_goal, False, seed_only=on_lane(goal))
    combinations = sorted(itertools.product(enumerate(entries), enumerate(exits)), key=lambda pair: sum(value[0] for value in pair))
    deadline = time.monotonic() + time_budget
    incoming, networks, backbone_cache = {}, {}, {}
    errors = []
    # Analytic connections handle regular lane offsets quickly. Only the local
    # connectors get Hybrid A* retries, avoiding a whole-map free-space search.
    for search in ((False,) if planner=='astar' else (False,True)):
        for (_, entry), (_, exit_wp) in combinations:
            if time.monotonic() > deadline:
                break
            entry_key = entry.id, search
            if entry_key not in incoming:
                incoming[entry_key] = _connector(rear_start, _rear_pose(_pose(entry), offset), entry, wheelbase, max_steer, free, search=search, deadline=deadline)
            first = incoming[entry_key]
            if not first:
                continue
            network_key = entry.id, exit_wp.id
            if network_key not in networks:
                if planner=='astar':
                    networks[network_key] = _global_lane_route(road_map, entry, exit_wp, deadline)
                else:
                    try:
                        networks[network_key] = geometry._forward_route(entry, exit_wp, step=.6)
                    except ValueError:
                        networks[network_key] = _global_lane_route(road_map, entry, exit_wp, min(deadline, time.monotonic() + 3.0))
            waypoints = networks[network_key]
            if not waypoints:
                continue
            if any(abs(geometry._point(b) - geometry._point(a)) > 2.5 for a, b in zip(waypoints, waypoints[1:])):
                cache_key = network_key + (search,)
                if cache_key not in backbone_cache:
                    backbone_cache[cache_key] = _segmented_backbone(waypoints, wheelbase, max_steer, free, offset, search, deadline)
                middle = backbone_cache[cache_key]
                if middle:
                    first = _connector(rear_start, middle[0][:3], entry, wheelbase, max_steer, free, search=search, deadline=deadline)
                    last = _connector(middle[-1][:3], rear_goal, exit_wp, wheelbase, max_steer, free, search=search, reverse_search=True, deadline=deadline)
                    if first and last:
                        try:
                            return _validate(first + middle[1:] + last[1:], start, goal, wheelbase, max_steer, width, length, offset, locate, body_free=body_free)
                        except ValueError as error:
                            errors.append(str(error))
                continue
            for spacing, widening in ((1.4, 0.0), (1.4, -.2), (1.4, -.35), (2.5, -.2), (2.5, -.35), (4.0, -.2)):
                try:
                    middle = geometry._smooth_route(waypoints, _pose(entry), _pose(exit_wp), wheelbase, max_steer, 0.0, vehicle_length=0.0, spacing=spacing, widening=widening, end_buffer=.4, verify_lane=False)
                    middle = _axle_backbone(middle, offset)
                    # Entry/exit headings follow bicycle kinematics, not an
                    # instantaneous rotation to the centreline's tangent.
                    first = _connector(rear_start, middle[0][:3], entry, wheelbase, max_steer, free, search=search, deadline=deadline)
                    last = _connector(middle[-1][:3], rear_goal, exit_wp, wheelbase, max_steer, free, search=search, reverse_search=True, deadline=deadline)
                    if first and last:
                        return _validate(first + middle[1:] + last[1:], start, goal, wheelbase, max_steer, width, length, offset, locate, body_free=body_free)
                except ValueError as error:
                    errors.append(str(error))
    # Short manoeuvres and disconnected map seams still get a bounded local
    # search; a long direct search cannot replace a connected lane backbone.
    if planner!='astar' and not (on_lane(start) and on_lane(goal)) and math.hypot(goal[0]-start[0],goal[1]-start[1])<18.:
        rear = _connector(rear_start, rear_goal, start_wp, wheelbase, max_steer, free, search=True, deadline=deadline)
        if rear:
            return _validate(rear, start, goal, wheelbase, max_steer, width, length, offset, locate, body_free=body_free)
    detail = errors[-1] if errors else '起终点的车道衔接需要更大转弯空间'
    raise ValueError('车道路线及两端衔接暂不可行：' + detail)


def straight_lane_entry(start, goal, wheelbase, steer, width, length, offset, locate, free, rules):
    """Join a long straight lane locally instead of spreading entry yaw over the entire leg."""
    target = rules.reference(*goal[:2])
    if not target or abs(_angle(goal[2]-target['yaw'])) > 10:
        return None
    heading = target['yaw']
    axis = geometry._direction(heading)
    origin = complex(*_rear_pose(start, offset)[:2])
    end = (complex(*_rear_pose(goal, offset)[:2])-origin)*axis.conjugate()
    if end.real < 12 or abs(end.imag) > target['waypoint'].lane_width * 1.15 or abs(_angle(start[2]-heading)) > 45:
        return None
    anchors = []
    for distance in range(4, max(5, int(end.real)-3), 2):
        p = origin + axis*complex(distance+offset, end.imag)
        ref = rules.reference(p.real,p.imag)
        if not ref or abs(_angle(ref['yaw']-heading)) > 5 or ref['lateral'] > .35*ref['waypoint'].lane_width:
            continue
        pose = _pose(ref['waypoint'])
        delta = (complex(*_rear_pose(pose,offset)[:2])-origin)*axis.conjugate()
        if delta.real < 3.5 or delta.real > end.real - 3.5:
            continue
        anchors.append((delta.real,delta.imag,math.tan(math.radians(_angle(pose[2]-heading)))))
    for i, first in enumerate(anchors):
        if first[0] > min(24., end.real*.55) or len(anchors)-i < 2:
            break
        knots = [(0.,0.,math.tan(math.radians(_angle(start[2]-heading)))), first]
        for point in anchors[i+1:]:
            if point[0]-knots[-1][0] >= 4. and end.real-point[0] >= 4.5:
                knots.append(point)
        knots.append((end.real,end.imag,math.tan(math.radians(_angle(goal[2]-heading)))))
        rear = _sample_quintic_profile(knots,origin,axis,heading,target['waypoint'])
        try:
            result = _validate(rear,start,goal,wheelbase,steer,width,length,offset,locate,free)
            rules.validate(result[0])
            return result
        except ValueError:
            continue
    return None

def corridor_straight_entry(start, goal, wheelbase, steer, width, length, offset, locate, free, rules, scripted=False):
    """Robust goal-axis corridor merger for straight/gently-offset legs (both normal and scripted opposing-lane)."""
    rear_s = _rear_pose(start, offset)
    rear_g = _rear_pose(goal, offset)
    heading = goal[2]
    axis = geometry._direction(heading)
    origin = complex(rear_s[0], rear_s[1])
    end = (complex(rear_g[0], rear_g[1]) - origin) * axis.conjugate()
    start_delta = _angle(start[2] - heading)
    if end.real < 2.0 or abs(start_delta) > 45.0:
        return None
    max_lat = 4.5 if scripted else 2.8
    if abs(end.imag) > max_lat:
        return None
    slope0 = math.tan(math.radians(start_delta))
    start_wp = locate(start[0], start[1]) or rules.base
    merges = []
    if end.real <= 12.0:
        merges.append(end.real)
    else:
        for m in (8.0, 12.0, 16.0, 22.0, end.real * 0.5, end.real):
            if 4.0 <= m <= end.real + 1e-6:
                merges.append(min(m, end.real))
    seen = set()
    for m in merges:
        key = round(m, 2)
        if key in seen:
            continue
        seen.add(key)
        if abs(m - end.real) < 0.5:
            knots = [(0.0, 0.0, slope0), (end.real, end.imag, 0.0)]
        else:
            knots = [(0.0, 0.0, slope0), (m, end.imag, 0.0), (end.real, end.imag, 0.0)]
        rear = _sample_quintic_profile(knots, origin, axis, heading, start_wp)
        try:
            direct = _validate(rear, start, goal, wheelbase, steer, width, length, offset, locate, free)
            reverse_lane = scripted and any(not rules.allows_heading(*r[:3]) for r in direct[0])
            if not reverse_lane:
                rules.validate(direct[0])
            return (*direct, reverse_lane)
        except ValueError:
            continue
    # Second pass: follow actual road centerline waypoints along the corridor when road gently curves/shifts.
    anchors = []
    for dist in range(6, max(7, int(end.real) - 5), 4):
        p = origin + axis * complex(dist + offset, end.imag)
        ref = rules.reference(p.real, p.imag)
        if not ref:
            continue
        ryaw = ref['yaw']
        if abs(_angle(ryaw - heading)) > 15.0:
            if scripted and abs(_angle(ryaw + 180.0 - heading)) <= 15.0:
                ryaw = _angle(ryaw + 180.0)
            else:
                continue
        wp = ref['waypoint']
        pose = (wp.transform.location.x, wp.transform.location.y, ryaw)
        delta = (complex(*_rear_pose(pose, offset)[:2]) - origin) * axis.conjugate()
        if 4.0 <= delta.real <= end.real - 5.0 and abs(delta.imag - end.imag) <= 1.5:
            anchors.append((delta.real, delta.imag, math.tan(math.radians(_angle(ryaw - heading)))))
    for i, first in enumerate(anchors[:4]):
        knots = [(0.0, 0.0, slope0), first]
        for pt in anchors[i + 1:]:
            if pt[0] - knots[-1][0] >= 7.0 and end.real - pt[0] >= 6.0:
                knots.append(pt)
        knots.append((end.real, end.imag, 0.0))
        rear = _sample_quintic_profile(knots, origin, axis, heading, start_wp)
        try:
            direct = _validate(rear, start, goal, wheelbase, steer, width, length, offset, locate, free)
            reverse_lane = scripted and any(not rules.allows_heading(*r[:3]) for r in direct[0])
            if not reverse_lane:
                rules.validate(direct[0])
            return (*direct, reverse_lane)
        except ValueError:
            continue
    # Third pass: walk actual road centerline waypoints (next/previous) from start toward goal
    # to handle curved road entries (e.g. corner ramps merging into an opposing or forward straight).
    wp = start_wp
    walked = []
    for _ in range(45):
        if wp is None:
            break
        cur_proj = ((complex(wp.transform.location.x, wp.transform.location.y) - origin) * axis.conjugate()).real
        best_next = None
        for cand in list(wp.next(3.0)) + list(wp.previous(3.0)):
            if str(cand.lane_type).split('.')[-1] != 'Driving':
                continue
            cp = (complex(cand.transform.location.x, cand.transform.location.y) - origin) * axis.conjugate()
            if cp.real <= cur_proj + 1.0 or cp.real > end.real + 3.0:
                continue
            sc = abs(cp.imag - end.imag)
            if best_next is None or sc < best_next[0]:
                best_next = (sc, cand, cp)
        if best_next is None:
            break
        _, wp, cp = best_next
        wyaw = wp.transform.rotation.yaw
        if abs(_angle(wyaw - heading)) > 90.0:
            wyaw = _angle(wyaw + 180.0)
        if abs(_angle(wyaw - heading)) <= 40.0:
            pw = (wp.transform.location.x, wp.transform.location.y, wyaw)
            dl = (complex(*_rear_pose(pw, offset)[:2]) - origin) * axis.conjugate()
            if 3.0 <= dl.real <= end.real - 3.5:
                walked.append((dl.real, dl.imag, math.tan(math.radians(_angle(wyaw - heading)))))
        if cp.real >= end.real - 2.0:
            break
    if walked:
        for min_first in (5.0, 7.5, 10.5, 14.0):
            for min_gap in (5.0, 8.0):
                knots = [(0.0, 0.0, slope0)]
                for pt in walked:
                    if pt[0] < min_first:
                        continue
                    if len(knots) == 1 or pt[0] - knots[-1][0] >= min_gap:
                        if end.real - pt[0] >= 5.0:
                            knots.append(pt)
                if len(knots) < 2:
                    continue
                knots.append((end.real, end.imag, 0.0))
                rear = _sample_quintic_profile(knots, origin, axis, heading, start_wp)
                try:
                    direct = _validate(rear, start, goal, wheelbase, steer, width, length, offset, locate, free)
                    reverse_lane = scripted and any(not rules.allows_heading(*r[:3]) for r in direct[0])
                    if not reverse_lane:
                        rules.validate(direct[0])
                    return (*direct, reverse_lane)
                except ValueError:
                    continue
        # Fourth pass: Dubins / Reeds-Shepp analytic arc join onto a walked centerline waypoint,
        # then analytic straight to goal. Handles curb-grazing corner starts needing nonzero initial curvature.
        try:
            from backend.maneuver_route import analytic as _analytic
        except ModuleNotFoundError:
            from maneuver_route import analytic as _analytic
        def _rear_free(rx, ry, ryaw):
            rr = math.radians(ryaw)
            return free(rx + offset * math.cos(rr), ry + offset * math.sin(rr), ryaw)
        mid_cands = []
        for pt in walked:
            if 5.5 <= pt[0] <= min(26.0, end.real - 5.0):
                pos = origin + axis * complex(pt[0], pt[1])
                myaw = _angle(heading + math.degrees(math.atan(pt[2])))
                mid_cands.append((pos.real, pos.imag, myaw))
        for rev_flag in (False, True):
            for rmid in mid_cands:
                leg1 = _analytic(rear_s, rmid, start_wp, wheelbase, steer, _rear_free, reverse=rev_flag)
                if not leg1:
                    continue
                leg2 = _analytic(rmid, rear_g, start_wp, wheelbase, steer, _rear_free, reverse=False)
                if not leg2:
                    continue
                rear = list(leg1) + list(leg2[1:])
                try:
                    direct = _validate(rear, start, goal, wheelbase, steer, width, length, offset, locate, free)
                    reverse_lane = scripted and any(not rules.allows_heading(*r[:3]) for r in direct[0])
                    if not reverse_lane:
                        rules.validate(direct[0])
                    return (*direct, reverse_lane)
                except ValueError:
                    continue
    return None
