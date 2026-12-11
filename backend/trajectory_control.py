"""Curvature feedforward and terminal stopping for CARLA trajectory execution."""
import math


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def steering_scale(speed_kmh, curve):
    if not curve:
        return 1.0
    for (slow, value), (fast, next_value) in zip(curve, curve[1:]):
        if speed_kmh <= fast:
            fraction = max(0.0, min(1.0, (speed_kmh - slow) / max(fast - slow, 1e-6)))
            return value + fraction * (next_value - value)
    return curve[-1][1]


def plan_body_route(road_map, locate, start_wp, start, goal, wheelbase, max_steer, width, length, rear_offset):
    """Follow a lane backbone before trying an independent local manoeuvre."""
    try:
        from backend.lane_route import plan_lane_route
    except ModuleNotFoundError:
        from lane_route import plan_lane_route
    if math.hypot(goal[0] - start[0], goal[1] - start[1]) >= 12.0 or abs(wrap(math.radians(goal[2] - start[2]))) >= math.radians(60.0):
        try:
            return plan_lane_route(road_map, locate, start_wp, start, goal, wheelbase, max_steer, width, length, rear_offset)
        except ValueError as lane_error:
            # Retain a second, independently checked option for broken lane
            # links and short endpoint manoeuvres in the surveyed map.
            fallback_error = lane_error
    try:
        from backend.kinematic_route import _footprint_drivable, _hybrid_leg, _validate_route, _seam_aware_locator, _direct_curve
    except ModuleNotFoundError:
        from kinematic_route import _footprint_drivable, _hybrid_leg, _validate_route, _seam_aware_locator, _direct_curve
    locate = _seam_aware_locator(road_map, locate, start_wp)
    footprint = _footprint_drivable(locate, width, length)
    if not footprint(*start) or not footprint(*goal):
        footprint = _footprint_drivable(locate, width, length, margin=0.0)
    def rear_pose(value):
        heading = math.radians(value[2])
        return value[0] - rear_offset * math.cos(heading), value[1] - rear_offset * math.sin(heading), value[2]
    def free(x, y, yaw=None):
        if yaw is None:
            return locate(x, y) is not None
        angle = math.radians(yaw)
        return footprint(x + rear_offset * math.cos(angle), y + rear_offset * math.sin(angle), yaw)
    rear_start, rear_goal = rear_pose(start), rear_pose(goal)
    try:
        from backend.hybrid_astar import forward_connections
    except ModuleNotFoundError:
        from hybrid_astar import forward_connections
    def validated(rear):
        center = [(x + rear_offset * math.cos(math.radians(yaw)), y + rear_offset * math.sin(math.radians(yaw)), yaw, curvature, wp) for x, y, yaw, curvature, wp in rear]
        _validate_route(center, start, goal, wheelbase, max_steer, width, length, locate)
        return center, rear
    if abs(wrap(math.radians(goal[2] - start[2]))) < math.radians(25.0):
        try:
            rear = _direct_curve(rear_start, rear_goal, start_wp, locate_driving=None, wheelbase=wheelbase, max_steer=max_steer)
            return validated(rear)
        except ValueError:
            pass
    for raw in forward_connections(rear_start, rear_goal, wheelbase, max_steer, is_free=free, spacing=0.05):
        try:
            return validated([tuple(row) + (start_wp,) for row in raw])
        except ValueError:
            continue
    rear = _hybrid_leg(rear_start, rear_goal, wheelbase, max_steer, start_wp, free)
    if rear:
        try:
            return validated(rear)
        except ValueError:
            rear = None
    if not rear:
        try:
            from backend.hybrid_astar import plan as hybrid_plan
        except ModuleNotFoundError:
            from hybrid_astar import plan as hybrid_plan
        def reverse_free(x, y, yaw=None):
            return free(x, y, None if yaw is None else yaw - 180.0)
        raw = hybrid_plan((rear_goal[0], rear_goal[1], rear_goal[2] + 180.0), (rear_start[0], rear_start[1], rear_start[2] + 180.0), wheelbase, max_steer, allow_reverse=False, step=0.25, xy_res=0.05, yaw_res=math.radians(0.75), max_expand=100000, time_budget=12.0, is_free=reverse_free, collision_step=0.06)
        if raw:
            rear = [(x, y, yaw - 180.0, -curvature, start_wp) for x, y, yaw, curvature in reversed(raw)]
    if not rear:
        if 'fallback_error' in locals():
            raise fallback_error
        raise ValueError('局部衔接未找到可行轨迹，请检查起终点车身空间和航向')
    return validated(rear)


def tracking_steer(x, y, yaw, speed, samples, index, wheelbase, max_steer_deg, curve, previous=0.0, dt=0.05, track_width=0.0, direction=1):
    """Use the full path pose and curvature instead of a single bearing-only PID."""
    target = samples[index]
    dx, dy = target[0] - x, target[1] - y
    tangent = math.radians(target[2])
    lateral = -dx * math.sin(tangent) + dy * math.cos(tangent)
    curvature = target[3]
    feedforward = math.atan(wheelbase * curvature)
    heading_error = wrap(tangent - yaw)
    feedback = direction * 1.1 * heading_error + math.atan2(0.65 * lateral, abs(speed) + 0.8)
    wheel_angle = feedforward + feedback
    # UE4's Ackermann steering uses the inner front wheel's limit. Convert
    # the bicycle's centre angle to that inner-wheel angle using measured track.
    requested_curvature = math.tan(max(-1.2, min(1.2, wheel_angle))) / wheelbase
    inner_angle = math.atan2(wheelbase * abs(requested_curvature), max(0.05, 1.0 - track_width * abs(requested_curvature) / 2.0))
    wheel_angle = math.copysign(inner_angle, requested_curvature)
    authority = math.radians(max_steer_deg) * max(0.1, steering_scale(abs(speed) * 3.6, curve))
    command = max(-1.0, min(1.0, wheel_angle / authority))
    rate = 2.5 * dt
    return max(previous - rate, min(previous + rate, command)), dict(lateral=lateral, heading_error=heading_error, wheel_angle=wheel_angle, feedforward=feedforward, authority=authority)


def terminal_state(x, y, yaw, speed, goal, samples, index, arrival_distance):
    """Brake along remaining path length and latch arrival before any new lap."""
    distance = math.hypot(x - goal[0], y - goal[1])
    terminal_yaw = math.radians(goal[2])
    along = (x - goal[0]) * math.cos(terminal_yaw) + (y - goal[1]) * math.sin(terminal_yaw)
    lateral = -(x - goal[0]) * math.sin(terminal_yaw) + (y - goal[1]) * math.cos(terminal_yaw)
    remaining = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(samples[index:], samples[index + 1:]))
    heading_error = abs(wrap(terminal_yaw - yaw))
    near_tail = remaining < max(4.0, 3.0 * abs(speed))
    stop_radius = min(0.12, max(0.06, arrival_distance * 0.15))
    reached = near_tail and distance <= stop_radius
    crossed = near_tail and along >= -stop_radius and abs(lateral) <= max(1.5, arrival_distance * 3.0)
    exhausted = near_tail and index >= len(samples) - 1 and along >= -stop_radius
    # A missed terminal pose must stop rather than accelerate away from it.
    stop = reached or crossed or exhausted
    stopping_distance = max(0.0, -along) if near_tail and heading_error < math.radians(20.0) else remaining
    speed_limit = 3.6 * math.sqrt(2.0 * 0.8 * max(0.0, stopping_distance - stop_radius * 0.5))
    return dict(stop=stop, speed_limit=speed_limit, distance=distance, remaining=remaining, heading_error=heading_error, crossed=crossed, accurate=distance <= arrival_distance and heading_error <= math.radians(10.0))
