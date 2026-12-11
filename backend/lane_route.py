"""Lane-centred global routes with footprint-checked rear-axle connectors."""
import itertools
import heapq
import math
import time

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


def plan_lane_route(road_map, locate, start_wp, start, goal, wheelbase, max_steer, width, length, offset, time_budget=24.0, body_free=None,lane_rules=None):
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
    entries = _anchor_candidates(road_map, start_wp, rear_start, offset, True, seed_only=on_lane(start), transition_length=transition_length)
    exits = _anchor_candidates(road_map, goal_wp, rear_goal, offset, False,seed_only=on_lane(goal))
    combinations = sorted(itertools.product(enumerate(entries), enumerate(exits)), key=lambda pair: sum(value[0] for value in pair))
    deadline = time.monotonic() + time_budget
    incoming, networks, backbone_cache = {}, {}, {}
    errors = []
    # Analytic connections handle regular lane offsets quickly. Only the local
    # connectors get Hybrid A* retries, avoiding a whole-map free-space search.
    for search in (False, True):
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
    if not (on_lane(start) and on_lane(goal)) and math.hypot(goal[0] - start[0], goal[1] - start[1]) < 18.0:
        rear = _connector(rear_start, rear_goal, start_wp, wheelbase, max_steer, free, search=True, deadline=deadline)
        if rear:
            return _validate(rear, start, goal, wheelbase, max_steer, width, length, offset, locate, body_free=body_free)
    detail = errors[-1] if errors else '起终点的车道衔接需要更大转弯空间'
    raise ValueError('车道路线及两端衔接暂不可行：' + detail)
