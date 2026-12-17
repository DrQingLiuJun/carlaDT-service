"""Forward-only routing on CARLA lane links, with curvature-checked C2 geometry."""

from bisect import bisect_left, bisect_right
import heapq
import itertools
import time
try:from backend.planning_cancel import check_cancelled
except ModuleNotFoundError:from planning_cancel import check_cancelled
import os
import math


def _lane(wp):
    return wp.road_id, wp.section_id, wp.lane_id


def _point(wp):
    location = wp.transform.location
    return complex(location.x, location.y)


def _direction(yaw):
    yaw = math.radians(yaw)
    return complex(math.cos(yaw), math.sin(yaw))


class NoLaneRoute(ValueError):
    pass


def _forward_route(start, goal, step=0.75, blocked=frozenset()):
    """Use only OpenDRIVE successors. Adjacent and opposing lanes are never jumps."""
    target = _point(goal)
    serial = itertools.count()

    def key(wp):
        return (*_lane(wp), round(wp.s / 0.25))

    start_key = key(start)
    parents = {start_key: (start, None)}
    costs = {start_key: 0.0}
    queue = [(abs(target - _point(start)), next(serial), 0.0, start_key)]
    while queue:
        check_cancelled()
        _, _, cost, current = heapq.heappop(queue)
        if cost != costs[current]:
            continue
        wp, _ = parents[current]
        point = _point(wp)
        gap = target - point
        if (_lane(wp) == _lane(goal) and abs(gap) <= step + 0.05
                and (gap * _direction(wp.transform.rotation.yaw).conjugate()).real >= -0.02):
            route = [goal]
            while current is not None:
                wp, current = parents[current]
                route.append(wp)
            return route[::-1]
        for child in wp.next(step):
            if (_lane(wp), _lane(child)) in blocked:
                continue
            child_key = key(child)
            position = _point(child)
            # A sample may step across a section boundary and past a goal near
            # its beginning. Test the traversed directed edge, not only nodes.
            edge = position - point
            if _lane(child) == _lane(goal) and abs(edge) > 1e-8:
                along = (gap * edge.conjugate()).real / abs(edge)**2
                lateral = abs((gap * edge.conjugate()).imag) / abs(edge)
                if (0 <= along <= 1 and lateral <= .06
                        and (edge * _direction(goal.transform.rotation.yaw).conjugate()).real > 0):
                    route = [goal]
                    while current is not None:
                        parent, current = parents[current]
                        route.append(parent)
                    return route[::-1]
            new_cost = cost + step
            if new_cost >= costs.get(child_key, math.inf):
                continue
            costs[child_key] = new_cost
            parents[child_key] = child, current
            heapq.heappush(queue, (new_cost + abs(target - position),
                                   next(serial), new_cost, child_key))
    raise NoLaneRoute('按车道行驶方向无法连接起终点，请调整选点')


def _quintic(a, b, va, vb, aa, ab, length, t):
    """Position and its first two derivatives in the normalized parameter."""
    c0, c1, c2 = a, va * length, aa * length**2 / 2
    dp = b - c0 - c1 - c2
    dv = vb * length - c1 - 2 * c2
    da = ab * length**2 - 2 * c2
    c3, c4, c5 = 10 * dp - 4 * dv + da / 2, -15 * dp + 7 * dv - da, 6 * dp - 3 * dv + da / 2
    return (c0 + t * (c1 + t * (c2 + t * (c3 + t * (c4 + t * c5)))),
            c1 + t * (2 * c2 + t * (3 * c3 + t * (4 * c4 + t * 5 * c5))),
            2 * c2 + t * (6 * c3 + t * (12 * c4 + t * 20 * c5)))


def plan(start_wp, goal_wp, start, goal, wheelbase, max_steer, width=0.0, vehicle_length=0.0):
    """Return (x, y, yaw in degrees, curvature in 1/m, source waypoint)."""
    # 放宽：只要求存在车道参考点。起点/终点可以在车道外或朝向不一致，
    # 由调用方的混合 A* 衔接负责把车带上车道。
    if start_wp is None or goal_wp is None:
        raise ValueError('起终点附近没有可用车道')
    options = start, goal, wheelbase, max_steer, width, vehicle_length
    pending = [frozenset()]
    seen = set()
    routes = set()
    first_error = None
    deadline = time.monotonic() + float(os.environ.get('CARLADT_PLAN_BUDGET', '1.5'))
    while pending and len(seen) < int(os.environ.get('CARLADT_PLAN_TRIES', '6')) and len(routes) < 5:
        check_cancelled()
        if time.monotonic() > deadline:
            break
        blocked = pending.pop(0)
        if blocked in seen:
            continue
        seen.add(blocked)
        try:
            route = _forward_route(start_wp, goal_wp, blocked=blocked)
        except NoLaneRoute:
            if first_error is None:
                raise
            continue
        lanes = tuple(lane for lane, _ in itertools.groupby(_lane(wp) for wp in route))
        if lanes in routes:
            continue
        routes.add(lanes)
        if time.monotonic() > deadline:
            break
        try:
            return _smooth_route(route, *options[:5], vehicle_length=vehicle_length)
        except ValueError as error:
            if first_error is None:
                first_error = error
        adjusted = _widen_turns(route, options, deadline=deadline)
        if adjusted is not None:
            return adjusted
        pending.extend(blocked | {edge} for edge in zip(lanes, lanes[1:]))
    raise first_error or NoLaneRoute('在规划时间内未找到可行车道轨迹')


def _smooth_route(route, start, goal, wheelbase, max_steer, width, spacing=1.4, offset=0.0, widening=0.0, chord_weight=0.0, tangent_scale=1.0, second_scale=1.0, adjustments=None, score=False, vehicle_length=0.0, end_buffer=5.0, verify_lane=True):
    centers = [_point(wp) for wp in route]
    lengths = [0.] + list(itertools.accumulate(abs(b - a) for a, b in zip(centers, centers[1:])))
    if lengths[-1] < 0.3:
        raise ValueError('起终点距离过短，请选择前方目标')
    # Retain lane geometry in the interior and allow gradual lateral alignment
    # at the two selected poses. Avoid tiny knots at a lane-section boundary.
    indices = [0]
    end_buffer = min(end_buffer, lengths[-1] / 3)
    for index in range(1, len(route) - 1):
        if (lengths[index] >= end_buffer and lengths[-1] - lengths[index] >= end_buffer
                and lengths[index] - lengths[indices[-1]] >= spacing):
            indices.append(index)
    indices.append(len(route) - 1)
    points = [centers[i] for i in indices]
    points[0], points[-1] = complex(*start[:2]), complex(*goal[:2])
    headings = [start[2]] + [route[i].transform.rotation.yaw for i in indices[1:-1]] + [goal[2]]
    tangents = [_direction(yaw) for yaw in headings]
    stations = [lengths[i] for i in indices]
    adjustments = adjustments or {}
    for j, i in enumerate(indices[1:-1], 1):
        clearance = max(0.0, (route[i].lane_width - width) / 2 - 0.06)
        rotation = tangents[j + 1] * tangents[j - 1].conjugate()
        rate = math.atan2(rotation.imag, rotation.real) / (stations[j + 1] - stations[j - 1])
        shift = offset - widening * math.tanh(rate / 0.12) + adjustments.get(j, (0., 0.))[0]
        points[j] += 1j * tangents[j] * max(-clearance, min(clearance, shift))
    for j in range(1, len(indices) - 1):
        if chord_weight:
            chord = points[j + 1] - points[j - 1]
            direction = (1 - chord_weight) * tangents[j] + chord_weight * chord / abs(chord)
            tangents[j] = direction / abs(direction)
        tangents[j] *= _direction(adjustments.get(j, (0., 0.))[1])
    second = []
    for i, tangent in enumerate(tangents):
        before, after = max(0, i - 1), min(len(tangents) - 1, i + 1)
        rotation = tangents[after] * tangents[before].conjugate()
        heading_rate = math.atan2(rotation.imag, rotation.real) / (stations[after] - stations[before])
        second.append(1j * tangent * heading_rate * second_scale)
    second[0] = second[-1] = 0j
    tangents[1:-1] = [tangent_scale * t for t in tangents[1:-1]]
    limit = math.tan(math.radians(max_steer)) / wheelbase
    result = []
    violations = {}
    for i, (left, right) in enumerate(zip(stations, stations[1:])):
        length = right - left
        count = math.ceil(length / 0.10)
        for j in range(count + 1):
            if i and not j:
                continue
            t = j / count
            point, tangent, accel = _quintic(points[i], points[i + 1], tangents[i], tangents[i + 1],
                                             second[i], second[i + 1], length, t)
            norm = abs(tangent)
            if norm < 1e-6:
                raise ValueError('轨迹存在停顿或折返')
            kappa = (tangent.conjugate() * accel).imag / norm**3
            station = stations[i] + t * length
            nearby = range(bisect_left(lengths, station - 2), bisect_right(lengths, station + 2))
            if not nearby:
                slot = bisect_left(lengths, station)
                nearby = range(max(0, slot - 1), min(len(route), slot + 1))
            n = min(nearby, key=lambda k: abs(point - centers[k]))
            wp = route[n]
            forward = _direction(wp.transform.rotation.yaw)
            lateral = abs(((point - centers[n]) * forward.conjugate()).imag)
            if (tangent * forward.conjugate()).real <= 0:
                raise ValueError('平滑轨迹与车道行驶方向相反')

            lanes = [wp]
            for direction in ('get_left_lane', 'get_right_lane'):
                adjacent = getattr(wp, direction, None)
                adjacent = adjacent() if adjacent else None
                if adjacent is not None and str(adjacent.lane_type).split('.')[-1] in ('Driving', 'Parking', 'Biking'):
                    lanes.append(adjacent)

            support_offsets = itertools.product(
                (-vehicle_length / 2, 0.0, vehicle_length / 2), (-width / 2, 0.0, width / 2))
            for longitudinal, lateral_offset in support_offsets:
                support_point = point + tangent / norm * longitudinal + 1j * tangent / norm * lateral_offset
                supported = False
                for candidate in lanes:
                    candidate_center = _point(candidate)
                    candidate_forward = _direction(candidate.transform.rotation.yaw)
                    delta = support_point - candidate_center
                    candidate_lateral = abs((delta * candidate_forward.conjugate()).imag)
                    candidate_longitudinal = abs((delta * candidate_forward.conjugate()).real)
                    aligned = (tangent * candidate_forward.conjugate()).real > 0.05
                    close = candidate_longitudinal <= vehicle_length / 2 + 1.0
                    within = candidate_lateral <= candidate.lane_width / 2 + 0.03
                    if aligned and close and within:
                        supported = True
                        break
                if not supported and verify_lane:
                    raise ValueError('平滑轨迹车身越出相邻可行驶车道')
            excess = abs(kappa) - limit
            if excess > 1e-5:
                if not score:
                    raise ValueError('道路或选点要求的转弯半径小于车辆允许值，请调整起终点')
                violations[i] = max(excess, violations.get(i, 0.0))
            result.append((point.real, point.imag, math.degrees(math.atan2(tangent.imag, tangent.real)),
                           kappa, wp))
    return (result, violations, len(indices)) if score else result


def _widen_turns(route, options, deadline=None):
    """Search bounded, local knot adjustments while preserving the lane and end poses."""
    profiles = ((2.42, .08, .065, .21, 1.045, 1.31),
                (2.8, .1, .2, 0., 1., 1.),
                (3.65, .135, .125, .025, 1.02, 1.07),
                (1.4, 0., .2, .15, 1., 1.))

    def objective(violations):
        return sum(excess**2 for excess in violations.values())

    for profile in profiles:
        if deadline is not None and time.monotonic() >= deadline:
            return None

        def evaluate(changes):
            try:
                return _smooth_route(route, *options[:5], *profile, adjustments=changes, score=True, vehicle_length=options[5])
            except ValueError:
                return None

        changes = {}
        value = evaluate(changes)
        if value is None:
            continue
        for step in (.18, .10, .05, .025):
            for _ in range(8):
                path, violations, knots = value
                if not violations:
                    return path
                best = objective(violations)
                candidate = None
                near_turns = {j for i in violations for j in (i - 1, i, i + 1, i + 2) if 0 < j < knots - 1}
                for j in sorted(near_turns):
                    if deadline is not None and time.monotonic() >= deadline:
                        return None
                    offset, yaw = changes.get(j, (0., 0.))
                    for dx, dyaw in ((step, 0.), (-step, 0.), (0., 18 * step), (0., -18 * step)):
                        if abs(yaw + dyaw) > 12:
                            continue
                        trial = changes.copy()
                        trial[j] = offset + dx, yaw + dyaw
                        result = evaluate(trial)
                        if result is not None and objective(result[1]) < best:
                            best = objective(result[1])
                            candidate = trial, result
                if candidate is None:
                    break
                changes, value = candidate
        if not value[1]:
            return value[0]
    return None


class _SurveyedReverseWaypoint:
    """Geometry of a HAUT lane whose painted direction opposes its XODR heading.

    This adapter is used only by the surveyed eastern return corridor. It does
    not permit reverse traversal on arbitrary roads or change CARLA actors.
    """

    def __init__(self, waypoint):
        self.waypoint = waypoint

    def __getattr__(self, name):
        return getattr(self.waypoint, name)

    @property
    def transform(self):
        from types import SimpleNamespace
        t = self.waypoint.transform
        return SimpleNamespace(location=t.location,
                               rotation=SimpleNamespace(yaw=t.rotation.yaw + 180))

    def next(self, distance):
        allowed = {(43, -3), (253, -2), (10, -3), (24, -3),
                   (55, -2), (22, -3), (17, 3)}
        return [type(self)(wp) for wp in self.waypoint.previous(distance)
                if (wp.road_id, wp.lane_id) in allowed]


def _haut_eastbound_return(road_map, locate_driving, start_wp, goal_wp,
                           start, goal, wheelbase, max_steer, width, vehicle_length):
    """Upper eastbound -> eastern curve -> lower westbound -> native return.

    The repaired corridor follows the arrows visible in the HAUT road surface.
    XODR incorrectly labels its upper eastbound continuation as westbound. Limit
    the correction to this surveyed movement, and retain curvature/width checks.
    """
    if (start_wp.road_id, start_wp.lane_id) != (3, 1):
        raise NoLaneRoute('起点不在已标定的东向归位入口')
    entry = road_map.get_waypoint_xodr(3, 1, 0.)
    first = road_map.get_waypoint_xodr(43, -3, 2.1)
    last = road_map.get_waypoint_xodr(17, 3, 9.)
    exit_wp = road_map.get_waypoint_xodr(188, -1, 0.)
    if any(wp is None for wp in (entry, first, last, exit_wp)):
        raise NoLaneRoute('HAUT 东侧归位回路与当前地图版本不匹配')
    first, last = _SurveyedReverseWaypoint(first), _SurveyedReverseWaypoint(last)

    def pose(wp):
        p = _point(wp)
        return p.real, p.imag, wp.transform.rotation.yaw

    # Verify the surveyed seams still meet; never bridge arbitrary map gaps.
    if abs(_point(entry) - _point(first)) > .25 or abs(_point(last) - _point(exit_wp)) > .25:
        raise NoLaneRoute('HAUT 东侧归位回路的连接坐标已变化')
    approach = plan(start_wp, entry, start, pose(entry), wheelbase, max_steer, width, vehicle_length)
    route = [entry] + _forward_route(first, last)
    turn = _smooth_route(route, pose(entry), pose(last), wheelbase, max_steer, width, vehicle_length=vehicle_length)
    for x, y, yaw, _, _ in turn:
        heading = _direction(yaw)
        for dx in (-vehicle_length / 2, 0., vehicle_length / 2):
            for dy in (-width / 2, width / 2):
                p = complex(x, y) + heading * complex(dx, dy)
                if locate_driving(p.real, p.imag) is None:
                    raise ValueError('东侧归位回路的车身空间不足')
    finish = plan(exit_wp, goal_wp, pose(last), goal, wheelbase, max_steer, width, vehicle_length)
    return approach + turn[1:] + finish[1:]


def _footprint_drivable(locate_driving, width, vehicle_length, cached=True, margin=0.04):
    cache = {}

    def point_is_drivable(x, y):
        key = (round(x, 4), round(y, 4)) if cached else (x, y)
        if key not in cache:
            lane = locate_driving(x, y)
            cache[key] = lane is not None and str(lane.lane_type).split('.')[-1] in ('Driving', 'Parking', 'Biking')
        return cache[key]

    def pose_is_drivable(x, y, yaw=None):
        if yaw is None:
            return point_is_drivable(x, y)
        heading = math.radians(yaw)
        forward = complex(math.cos(heading), math.sin(heading))
        left = complex(-math.sin(heading), math.cos(heading))
        center = complex(x, y)
        half_length = vehicle_length / 2 + margin
        half_width = width / 2 + margin
        for longitudinal in (-half_length, -half_length / 2, 0.0, half_length / 2, half_length):
            for lateral in (-half_width, -half_width / 2, 0.0, half_width / 2, half_width):
                support = center + forward * longitudinal + left * lateral
                if not point_is_drivable(support.real, support.imag):
                    return False
        return True

    return pose_is_drivable


def _haut_eastbound_join(road_map, locate_driving, start, goal_wp, goal, wheelbase, max_steer, width, vehicle_length):
    """Connect to the surveyed forward lane that links to HAUT's eastern turn."""
    if road_map.name.rsplit('/', 1)[-1] != 'HAUT_Map':
        return None

    def pose(wp):
        point = _point(wp)
        return point.real, point.imag, wp.transform.rotation.yaw

    drivable = _footprint_drivable(locate_driving, width, vehicle_length)
    if not drivable(*start) or not drivable(*goal):
        drivable = _footprint_drivable(locate_driving, width, vehicle_length, margin=0.0)
    errors = []
    # Favor a nearby station whose forward continuation turns onto the goal lane.
    for station in (2.0, 5.0, 9.0, 0.0):
        join = road_map.get_waypoint_xodr(17, 3, station)
        if join is None:
            continue
        connector = _hybrid_leg(start, pose(join), wheelbase, max_steer, join, drivable)
        if not connector:
            continue
        try:
            _forward_route(join, goal_wp)
            finish = plan(join, goal_wp, pose(join), goal, wheelbase, max_steer, width, vehicle_length)
            finish = _validate_route(finish, pose(join), goal, wheelbase, max_steer, width, vehicle_length, locate_driving)
        except ValueError as error:
            errors.append(str(error))
            finish = _hybrid_leg(pose(join), goal, wheelbase, max_steer, goal_wp, drivable)
        if finish:
            try:
                return _validate_route(connector + finish[1:], start, goal, wheelbase, max_steer, width, vehicle_length, locate_driving)
            except ValueError as error:
                errors.append(str(error))

    if errors:
        raise ValueError('HAUT东侧回转车道连接失败：' + errors[-1])
    return None


def _terminal_route(locate_driving, start, goal, wheelbase, max_steer, width, vehicle_length, base_wp):
    """Resolve a narrow goal corridor from its constrained end, then reverse time.

    Rotating both headings by 180 degrees and reversing the resulting samples
    produces an entirely forward route; this does not request vehicle reversing.
    """
    padded = _footprint_drivable(locate_driving, width, vehicle_length)
    if padded(*goal) or math.hypot(goal[0] - start[0], goal[1] - start[1]) < 1.0:
        return None
    drivable = _footprint_drivable(locate_driving, width, vehicle_length, margin=0.0)
    if not drivable(*start) or not drivable(*goal):
        return None
    try:
        from backend.hybrid_astar import plan as hybrid_plan
    except ModuleNotFoundError:
        from hybrid_astar import plan as hybrid_plan
    reverse_start = goal[0], goal[1], goal[2] + 180.0
    reverse_goal = start[0], start[1], start[2] + 180.0
    raw = hybrid_plan(reverse_start, reverse_goal, wheelbase, max_steer, allow_reverse=False, step=0.2, xy_res=0.04, yaw_res=math.radians(0.5), max_expand=100000, time_budget=12.0, is_free=drivable, collision_step=0.05)
    if not raw:
        return None
    route = [(x, y, yaw - 180.0, -curvature, base_wp) for x, y, yaw, curvature in reversed(raw)]
    try:
        return _validate_route(route, start, goal, wheelbase, max_steer, width, vehicle_length, locate_driving)
    except ValueError:
        return None


def _plan_native(road_map, locate_driving, start_wp, goal_wp, start, goal,
                 wheelbase, max_steer, width, vehicle_length):
    """Use the directed network first, then the mapped HAUT eastern turnaround."""
    try:
        native = plan(start_wp, goal_wp, start, goal, wheelbase, max_steer, width, vehicle_length)
        return _validate_route(native, start, goal, wheelbase, max_steer, width, vehicle_length, locate_driving)
    except ValueError as native_error:
        terminal = _terminal_route(locate_driving, start, goal, wheelbase, max_steer, width, vehicle_length, start_wp or goal_wp)
        if terminal:
            return terminal
        if road_map.name.rsplit('/', 1)[-1] != 'HAUT_Map':
            raise
        if (start_wp.road_id, start_wp.lane_id) == (3, 1):
            try:
                return _haut_eastbound_return(road_map, locate_driving, start_wp, goal_wp,
                                              start, goal, wheelbase, max_steer, width, vehicle_length)
            except ValueError:
                pass

        repaired = _haut_eastbound_join(road_map, locate_driving, start, goal_wp, goal,
                                        wheelbase, max_steer, width, vehicle_length)
        if repaired:
            return repaired

    # Surveyed movement for this OpenDRIVE layout. Road 10 has a broken
    # same-direction divider; 203 to 188 is the unlinked westbound exit.
    anchors = [road_map.get_waypoint_xodr(*location) for location in
               ((24, -4, 7.0), (10, -3, 8.08), (203, -1, 16.202), (188, -1, 9.266))]
    if any(wp is None for wp in anchors):
        raise NoLaneRoute('右侧环路的车道连接与 HAUT_Map 配置不匹配')
    entry, inner, turn, exit_wp = anchors

    def pose(wp, offset=0j):
        point = _point(wp) + offset
        return point.real, point.imag, wp.transform.rotation.yaw

    def maneuver(first, last, center_lanes, footprint_lanes, lane_change=False,
                 offsets=(0j, 0j), tangent_scales=(1.0, 1.0), outward=0j):
        a, b = _point(first) + offsets[0], _point(last) + offsets[1]
        length = abs(b - a)
        limit = math.tan(math.radians(max_steer)) / wheelbase
        steps = math.ceil(length / 0.08)
        result = []
        previous = first
        for i in range(steps + 1):
            t = i / steps
            point, tangent, accel = _quintic(
                a, b, _direction(first.transform.rotation.yaw) * tangent_scales[0],
                _direction(last.transform.rotation.yaw) * tangent_scales[1],
                0j, 0j, length, t)
            # The outward correction vanishes with its derivatives at both joins.
            u, slope = t * (1 - t), 1 - 2 * t
            point += 64 * outward * u**3
            tangent += 192 * outward * u * u * slope
            accel += 384 * outward * u * (slope * slope - u)
            norm = abs(tangent)
            if norm < 1e-6:
                raise ValueError('右侧环路连接存在折返')
            curvature = (tangent.conjugate() * accel).imag / norm**3
            wp = locate_driving(point.real, point.imag)
            if (wp is None or (wp.road_id, wp.lane_id) not in center_lanes
                    or (tangent * _direction(wp.transform.rotation.yaw).conjugate()).real <= 0):
                raise ValueError('右侧环路连接超出允许的顺向车道')
            if lane_change and wp.lane_id != previous.lane_id:
                marking = previous.left_lane_marking
                adjacent = previous.get_left_lane()
                if (marking is None or str(marking.type).split('.')[-1] != 'Broken'
                        or str(previous.lane_change).split('.')[-1] not in ('Left', 'Both')
                        or adjacent is None or _lane(adjacent) != _lane(wp)):
                    raise ValueError('右侧环路变道位置不允许跨越车道线')
            previous = wp
            for x in (-vehicle_length / 2, 0., vehicle_length / 2):
                for y in (-width / 2, width / 2):
                    corner = point + tangent / norm * complex(x, y)
                    lane = locate_driving(corner.real, corner.imag)
                    if lane is None or (lane.road_id, lane.lane_id) not in footprint_lanes:
                        raise ValueError('右侧环路车身横向空间不足')
            if abs(curvature) > limit + 1e-5:
                raise ValueError('右侧环路连接的转弯半径小于车辆允许值')
            result.append((point.real, point.imag, math.degrees(math.atan2(tangent.imag, tangent.real)),
                           curvature, wp))
        return result

    def leg(first, last, a, b):
        return plan(first, last, a, b, wheelbase, max_steer, width, vehicle_length)

    approach = leg(start_wp, entry, start, pose(entry))
    change_lanes = {(24, -4), (10, -4), (10, -3)}
    change = maneuver(entry, inner, change_lanes, change_lanes | {(203, -1), (253, -2)}, True)
    turn_offset, exit_offset = 0.211, 0.239j
    loop = leg(inner, turn, pose(inner), pose(turn, turn_offset))
    exit_lanes = {(203, -1), (188, -1)}
    merge = maneuver(turn, exit_wp, exit_lanes, exit_lanes,
                     offsets=(turn_offset, exit_offset), tangent_scales=(1.587, 0.954),
                     outward=0.008 + 0.122j)
    finish = leg(exit_wp, goal_wp, pose(exit_wp, exit_offset), goal)
    return approach + change[1:] + loop[1:] + merge[1:] + finish[1:]


def _hybrid_leg(a, b, wheelbase, max_steer, base_wp, is_free=None):
    """用混合 A* 规划一段从位姿 a 到位姿 b 的连续轨迹。"""
    try:
        from backend.hybrid_astar import plan as hybrid_plan, forward_connections
    except ModuleNotFoundError:
        from hybrid_astar import plan as hybrid_plan, forward_connections
    for connector in forward_connections(a, b, wheelbase, max_steer, is_free=is_free):
        return [(x, y, yaw, curvature, base_wp) for x, y, yaw, curvature in connector]
    attempts = ((0.65, 0.35, math.radians(5), 35000, 2.0),
                (0.50, 0.25, math.radians(4), 60000, 3.0),
                (0.40, 0.20, math.radians(3), 90000, 4.0))

    def exact_goal_is_free(path):
        if is_free is None or len(path) < 2:
            return True
        x0, y0, yaw0, _ = path[-2]
        x1, y1, yaw1, _ = path[-1]
        angle0, angle1 = math.radians(yaw0), math.radians(yaw1)
        delta = math.atan2(math.sin(angle1 - angle0), math.cos(angle1 - angle0))
        distance = math.hypot(x1 - x0, y1 - y0)
        count = max(1, math.ceil(distance / 0.08), math.ceil(abs(delta) / math.radians(2.0)))
        for index in range(1, count + 1):
            fraction = index / count
            yaw = math.degrees(angle0 + fraction * delta)
            if not is_free(x0 + (x1 - x0) * fraction, y0 + (y1 - y0) * fraction, yaw):
                return False
        return True

    for step, xy_res, yaw_res, max_expand, time_budget in attempts:
        raw = hybrid_plan((a[0], a[1], a[2]), (b[0], b[1], b[2]), wheelbase, max_steer,
                          step=step, xy_res=xy_res, yaw_res=yaw_res, max_expand=max_expand,
                          allow_reverse=False, time_budget=time_budget,
                          collision_step=min(0.16, step / 2), is_free=is_free)
        if raw and exact_goal_is_free(raw):
            return [(x, y, yaw, kappa, base_wp) for x, y, yaw, kappa in raw]
    return None


def _plan_hybrid(road_map, locate_driving, start_wp, goal_wp, start, goal,
                 wheelbase, max_steer, width, vehicle_length):
    """原生车道导航不可用时：混合 A* 从当前位姿接到最近车道，再续车道轨迹。"""
    def lane_pose(wp):
        loc = wp.transform.location
        return (loc.x, loc.y, wp.transform.rotation.yaw)

    drivable = _footprint_drivable(locate_driving, width, vehicle_length)
    if not drivable(*start) or not drivable(*goal):
        drivable = _footprint_drivable(locate_driving, width, vehicle_length, margin=0.0)

    entry = start_wp
    exit_wp = goal_wp
    if entry is None or exit_wp is None:
        return None

    conn_in = _hybrid_leg(start, lane_pose(entry), wheelbase, max_steer, entry, drivable)
    if conn_in is None:
        # The nearest lane waypoint may be a poor connection pose. Retry the
        # whole start-to-goal maneuver before falling back to a parametric curve.
        return _hybrid_leg(start, goal, wheelbase, max_steer, entry, drivable)

    middle = None
    try:
        middle = _plan_native(road_map, locate_driving, entry, exit_wp,
                              lane_pose(entry), lane_pose(exit_wp),
                              wheelbase, max_steer, width, vehicle_length)
    except (ValueError, NoLaneRoute):
        middle = None

    if middle is not None:
        conn_out = _hybrid_leg(lane_pose(exit_wp), goal, wheelbase, max_steer, exit_wp, drivable)
        if conn_out is None:
            return _hybrid_leg(start, goal, wheelbase, max_steer, entry, drivable)
        return conn_in + middle[1:] + conn_out[1:]

    # Retry a full forward maneuver when the lane graph is disconnected.
    direct = _hybrid_leg(start, goal, wheelbase, max_steer, entry, drivable)
    return direct


def _seam_aware_locator(road_map, raw_locate, reference_wp):
    def seam_aware_locate(x, y):
        exact = raw_locate(x, y)
        if exact is not None:
            return exact
        if road_map.name.rsplit('/', 1)[-1] != 'HAUT_Map':
            return None
        if reference_wp is None or not hasattr(road_map, 'get_waypoint'):
            return None
        location = reference_wp.transform.location
        try:
            query = type(location)(x=x, y=y, z=getattr(location, 'z', 0.0))
            nearest = road_map.get_waypoint(query, project_to_road=True)
        except (TypeError, AttributeError):
            return None
        if nearest is None or str(nearest.lane_type).split('.')[-1] not in ('Driving', 'Parking', 'Biking'):
            return None
        local = (complex(x, y) - _point(nearest)) * _direction(nearest.transform.rotation.yaw).conjugate()
        # CARLA's strict lookup can miss points inside a curved lane because
        # its station projection is sampled. Refine on this lane's OpenDRIVE
        # centreline and accept only points strictly inside its measured width.
        if abs(local.imag) <= nearest.lane_width / 2 + 0.05 and abs(local.real) <= 1.0 and hasattr(road_map, 'get_waypoint_xodr'):
            point = complex(x, y)
            refined = nearest
            for step in (0.25, 0.05, 0.01, 0.002):
                candidates = [road_map.get_waypoint_xodr(refined.road_id, refined.lane_id, max(0.0, refined.s + index * step)) for index in range(-4, 5)]
                candidates = [wp for wp in candidates if wp is not None and _lane(wp) == _lane(nearest)]
                refined = min(candidates + [refined], key=lambda wp: abs(point - _point(wp)))
            refined_local = (point - _point(refined)) * _direction(refined.transform.rotation.yaw).conjugate()
            if abs(refined_local.real) <= 0.025 and abs(refined_local.imag) <= refined.lane_width / 2 - 0.001:
                return refined
        # HAUT's measured adjacent lane seams have gaps up to 3.7 cm in map
        # units (2.4 mm physically). Cap tolerance at 5 cm, never project
        # across sidewalks, grass, or larger gaps. Also reject projection
        # past an endpoint beyond CARLA's 25 cm station sampling uncertainty.
        if abs(local) <= nearest.lane_width / 2 + 0.05 and abs(local.real) <= 0.25:
            outward = 1j * _direction(nearest.transform.rotation.yaw) * (0.12 if local.imag >= 0 else -0.12)
            adjacent = raw_locate(x + outward.real, y + outward.imag)
            if adjacent is not None and str(adjacent.lane_type).split('.')[-1] in ('Driving', 'Parking', 'Biking') and _lane(adjacent) != _lane(nearest):
                return nearest
        return None

    return seam_aware_locate


def _validate_route(route, start, goal, wheelbase, max_steer, width, vehicle_length, locate_driving):
    """Verify every returned route with uncached footprint checks, including joins."""
    if not route:
        raise ValueError('规划未返回轨迹')
    for row, expected in ((route[0], start), (route[-1], goal)):
        angle = math.radians(row[2] - expected[2])
        if math.hypot(row[0] - expected[0], row[1] - expected[1]) > 1e-4 or abs(math.atan2(math.sin(angle), math.cos(angle))) > 1e-4:
            raise ValueError('轨迹未精确连接起终点位姿')

    limit = math.tan(math.radians(max_steer)) / wheelbase
    dense = [route[0]]
    for previous, current in zip(route, route[1:]):
        dx, dy = current[0] - previous[0], current[1] - previous[1]
        distance = math.hypot(dx, dy)
        delta = math.radians(current[2] - previous[2])
        delta = math.atan2(math.sin(delta), math.cos(delta))
        if distance < 1e-8:
            if abs(delta) > 1e-5:
                raise ValueError('轨迹存在原地航向跳变')
            continue
        midpoint_heading = math.radians(previous[2]) + delta / 2
        if dx * math.cos(midpoint_heading) + dy * math.sin(midpoint_heading) <= 0:
            raise ValueError('前进轨迹包含倒车段')
        arc_length = distance if abs(delta) < 1e-6 else distance * abs(delta) / (2 * math.sin(abs(delta) / 2))
        if abs(delta) / arc_length > limit + 1e-4 or abs(current[3]) > limit + 1e-4:
            raise ValueError('轨迹连接处超过车辆曲率限制')
        count = max(1, math.ceil(distance / 0.08), math.ceil(abs(delta) / math.radians(1.5)))
        for index in range(1, count + 1):
            fraction = index / count
            dense.append((previous[0] + dx * fraction, previous[1] + dy * fraction,
                          previous[2] + math.degrees(delta) * fraction, current[3], current[4]))

    for x, y, yaw, _, _ in dense:
        heading = _direction(yaw)
        center = complex(x, y)
        for longitudinal in (-vehicle_length / 2, -vehicle_length / 4, 0.0, vehicle_length / 4, vehicle_length / 2):
            for lateral in (-width / 2, -width / 4, 0.0, width / 4, width / 2):
                support = center + heading * complex(longitudinal, lateral)
                lane = locate_driving(support.real, support.imag)
                if lane is None or str(lane.lane_type).split('.')[-1] not in ('Driving', 'Parking', 'Biking'):
                    raise ValueError('轨迹车身扫掠越出可行驶区域')
    return dense


def _plain_samples(route, start, goal, spacing=0.5):
    """A* 风格：直接把航点连线按固定间距采样，不做曲率平滑。"""
    pts=[]
    for wp in route:
        x,y=_point(wp)
        if not pts or math.hypot(x-pts[-1][0],y-pts[-1][1])>1e-3:pts.append((x,y,wp))
    if not pts:raise ValueError('A* 起终点之间没有可用航点')
    if math.hypot(start[0]-pts[0][0],start[1]-pts[0][1])>1e-3:pts.insert(0,(start[0],start[1],pts[0][2]))
    if math.hypot(goal[0]-pts[-1][0],goal[1]-pts[-1][1])>1e-3:pts.append((goal[0],goal[1],pts[-1][2]))
    out=[];prev_yaw=None;prev_pt=None;acc=0.0
    for (ax,ay,wp),(bx,by,_) in zip(pts,pts[1:]):
        dx,dy=bx-ax,by-ay;dist=math.hypot(dx,dy)
        if dist<1e-6:continue
        yaw=math.degrees(math.atan2(dy,dx))
        steps=max(1,int(dist/spacing))
        for i in range(steps):
            t=i/steps;x=ax+dx*t;y=ay+dy*t
            kappa=0.0
            if prev_yaw is not None and prev_pt is not None:
                ds=math.hypot(x-prev_pt[0],y-prev_pt[1])
                dyaw=math.radians(((yaw-prev_yaw+180)%360)-180)
                if ds>1e-4:kappa=dyaw/ds
            prev_yaw=yaw;prev_pt=(x,y);out.append((x,y,yaw,max(-0.5,min(0.5,kappa)),wp))
    out.append((goal[0],goal[1],goal[2],0.0,pts[-1][2]))
    return out

def plan_on_map(road_map, locate_driving, start_wp, goal_wp, start, goal,
                wheelbase, max_steer, width, vehicle_length, planner='hybrid_astar'):
    """Retry independent forward planners and validate each full swept footprint."""
    locate_driving = _seam_aware_locator(road_map, locate_driving, start_wp or goal_wp)

    def validated(route):
        return _validate_route(route, start, goal, wheelbase, max_steer, width, vehicle_length, locate_driving)
    if planner=='astar':
        route=_forward_route(start_wp, goal_wp)
        samples=_plain_samples(route, start, goal)
        if not validated(samples):
            raise ValueError('A* 路径未通过车身边界校验')
        return samples

    heading_delta = math.radians(goal[2] - start[2])
    heading_delta = abs(math.atan2(math.sin(heading_delta), math.cos(heading_delta)))
    if heading_delta <= math.radians(25.0):
        try:
            direct = _direct_curve(start, goal, start_wp or goal_wp, locate_driving=locate_driving,
                                   wheelbase=wheelbase, max_steer=max_steer, width=width, vehicle_length=vehicle_length)
            return validated(direct)
        except ValueError:
            pass

    try:
        native = _plan_native(road_map, locate_driving, start_wp, goal_wp, start, goal,
                              wheelbase, max_steer, width, vehicle_length)
        return validated(native)
    except (ValueError, NoLaneRoute) as native_error:
        hybrid = _plan_hybrid(road_map, locate_driving, start_wp, goal_wp, start, goal,
                              wheelbase, max_steer, width, vehicle_length)
        if hybrid:
            try:
                return validated(hybrid)
            except ValueError:
                pass
        # Retry bounded curve variants, still preserving the full footprint.
        event_note = '规划回退到直接曲线：' + str(native_error)[:60]
        try:
            from backend.carla_worker import event as _ev
            _ev(event_note, 'warning')
        except Exception:
            pass
        direct = _direct_curve(start, goal, start_wp or goal_wp, locate_driving=locate_driving, wheelbase=wheelbase, max_steer=max_steer, width=width, vehicle_length=vehicle_length)
        return validated(direct)


def _direct_curve(start, goal, base_wp, steps_per_metre=4.0, locate_driving=None,
                  wheelbase=None, max_steer=None, width=0.0, vehicle_length=0.0):
    """Try bounded quintic variants and accept only a full-footprint feasible curve."""
    a, b = complex(start[0], start[1]), complex(goal[0], goal[1])
    chord = abs(b - a)
    if chord < 1e-3:
        return [(start[0], start[1], start[2], 0.0, base_wp)]

    limit = math.tan(math.radians(max_steer)) / wheelbase if wheelbase and max_steer else math.inf
    chord_normal = 1j * (b - a) / chord
    max_bulge = min(max(width, vehicle_length) * 1.25, chord * 0.3, 3.0)
    scales = (1.0, 0.7, 1.3, 0.45, 1.7)
    bulges = (0.0, 0.25 * max_bulge, -0.25 * max_bulge, 0.5 * max_bulge,
              -0.5 * max_bulge, max_bulge, -max_bulge)
    candidates = [(1.0, 1.0, 0.0)]
    candidates.extend((s0, s1, 0.0) for s0, s1 in itertools.product(scales, repeat=2) if (s0, s1) != (1.0, 1.0))
    candidates.extend((1.0, 1.0, offset) for offset in bulges[1:])
    candidates.extend((s0, s1, offset) for offset in bulges[1:] for s0, s1 in ((0.7, 1.3), (1.3, 0.7), (0.45, 1.7), (1.7, 0.45)))

    errors = []
    for start_scale, goal_scale, offset in candidates:
        rows = []
        tangent_start = _direction(start[2]) * start_scale
        tangent_goal = _direction(goal[2]) * goal_scale
        steps = max(8, int(chord * steps_per_metre * (1.0 + abs(offset) / max(chord, 1e-6))))
        feasible = True
        for i in range(steps + 1):
            t = i / steps
            point, tangent, accel = _quintic(a, b, tangent_start, tangent_goal, 0j, 0j, chord, t)
            if offset:
                u = t * (1.0 - t)
                slope = 1.0 - 2.0 * t
                point += 64.0 * chord_normal * offset * u**3
                tangent += 192.0 * chord_normal * offset * u**2 * slope
                accel += 384.0 * chord_normal * offset * u * (slope**2 - u)

            norm = abs(tangent)
            if norm < 1e-6:
                feasible = False
                errors.append('兜底曲线存在停顿或折返')
                break

            curvature = (tangent.conjugate() * accel).imag / norm**3
            if abs(curvature) > limit + 1e-5:
                feasible = False
                errors.append('兜底曲线转弯半径小于车辆允许值')
                break

            yaw = math.degrees(math.atan2(tangent.imag, tangent.real))
            forward, left = _direction(yaw), 1j * _direction(yaw)
            if locate_driving:
                # Support the whole rectangle, including edge interior, instead of only its corners.
                longitudinal_samples = (-vehicle_length / 2, -vehicle_length / 4, 0.0, vehicle_length / 4, vehicle_length / 2)
                lateral_samples = (-width / 2, -width / 4, 0.0, width / 4, width / 2)
                for dx, dy in itertools.product(longitudinal_samples, lateral_samples):
                    support_point = point + forward * dx + left * dy
                    support = locate_driving(support_point.real, support_point.imag)
                    if support is None or str(support.lane_type).split('.')[-1] not in ('Driving', 'Parking', 'Biking'):
                        feasible = False
                        errors.append('兜底曲线车身越出可行驶区域')
                        break
                if not feasible:
                    break

            rows.append((point.real, point.imag, yaw, curvature, base_wp))

        if feasible:
            return rows

    detail = errors[-1] if errors else '没有有效候选曲线'
    raise ValueError('多组兜底曲线均不可行：' + detail)
