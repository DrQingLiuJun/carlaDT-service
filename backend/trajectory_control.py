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


class LowSpeedSpeedController:
    """Smooth low-speed feedforward + PI longitudinal controller for CARLA scale vehicles."""

    def __init__(self, parameters=None):
        self.parameters = parameters or {}
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.v_cmd = 0.0
        self.prev_throttle = 0.0
        self.prev_brake = 0.0

    def step(self, speed_mps, target_mps, dt, scale=15.5):
        dt = max(0.01, min(0.15, float(dt)))
        speed = max(0.0, float(speed_mps))
        target = max(0.0, float(target_mps))
        if target < 0.04:
            self.v_cmd = 0.0
            self.integral *= math.exp(-6.0 * dt)
            self.prev_throttle = 0.0
            self.prev_brake = 1.0
            return 0.0, 1.0
        # Smoothly initialize or ramp target speed within physical vehicle acceleration bounds.
        if self.v_cmd < 0.05 and speed > 0.05:
            self.v_cmd = min(speed, target)
        p = self.parameters
        max_accel = p.get('acceleration',.15) * scale
        max_decel = p.get('deceleration',.24) * scale
        if target > self.v_cmd:
            self.v_cmd = min(target, self.v_cmd + max_accel * dt)
        else:
            self.v_cmd = max(target, self.v_cmd - max_decel * dt)
        err = self.v_cmd - speed
        # Gentle low-speed feedforward for Gear-1 CARLA vehicle (~2-13 km/h map).
        ff = (p.get('feedforward_offset',.142) + p.get('feedforward_gain',.042)*self.v_cmd)*min(1.,self.v_cmd/.25)
        kp,ki = p.get('kp',.14),p.get('ki',.18)
        throttle_limit = p.get('throttle_limit',.62)
        raw_pre = ff + kp * err + ki * self.integral
        cand_i = max(-0.18, min(0.28, self.integral + err * dt))
        if (0.0 < raw_pre < throttle_limit) or (raw_pre <= 0.0 and err > 0.0) or (raw_pre >= throttle_limit and err < 0.0):
            self.integral = cand_i
        raw_u = ff + kp * err + ki * self.integral
        # Pure throttle-only modulation for low-speed cruise: even tiny UE4 brake (0.01-0.03)
        # triggers low-speed wheel lock and plunges speed from 0.07 to 0.01 m/s.
        # Only engage brake on substantial overspeed (> 0.55 m/s map = 0.035 m/s phy) or stop.
        if err >= -0.55:
            throttle = max(0.0,min(throttle_limit,raw_u))
            brake = 0.0
        else:
            throttle = 0.0
            brake = max(0.0,min(p.get('brake_limit',.85),(-err-.50)*p.get('brake_gain',.45)))
        # Rate-limit throttle/brake transitions to eliminate stop-and-go jerks.
        dthr = p.get('throttle_rate',1.6)*dt
        dbrk = (4.5 if err < -0.90 else 2.4) * dt
        throttle = max(self.prev_throttle - dthr, min(self.prev_throttle + dthr, throttle))
        brake = max(self.prev_brake - dbrk, min(self.prev_brake + dbrk, brake))
        if brake > 0.01:
            throttle = 0.0
        self.prev_throttle, self.prev_brake = throttle, brake
        return throttle, brake


def tracking_steer(x, y, yaw, speed, samples, index, wheelbase, max_steer_deg, curve, previous=0.0, dt=0.05, track_width=0.0, direction=1, parameters=None):
    """Use the full path pose and curvature instead of a single bearing-only PID."""
    target = samples[index]
    dx, dy = target[0] - x, target[1] - y
    tangent = math.radians(target[2])
    lateral = -dx * math.sin(tangent) + dy * math.cos(tangent)
    curvature = target[3]
    if direction > 0 and index + 2 < len(samples):
        ahead_k = samples[index + 2][3]
        if abs(ahead_k - curvature) < 0.25:
            curvature = 0.5 * curvature + 0.5 * ahead_k
    feedforward = math.atan(wheelbase * curvature)
    heading_error = wrap(tangent - yaw)
    p=parameters or {}
    feedback=direction*p.get('heading_gain',1.45)*heading_error+math.atan2(p.get('lateral_gain',1.05)*lateral,abs(speed)+p.get('lateral_speed_floor',.55))
    wheel_angle = feedforward + feedback
    # UE4's Ackermann steering uses the inner front wheel's limit. Convert
    # the bicycle's centre angle to that inner-wheel angle using measured track.
    requested_curvature = math.tan(max(-1.2, min(1.2, wheel_angle))) / wheelbase
    inner_angle = math.atan2(wheelbase * abs(requested_curvature), max(0.05, 1.0 - track_width * abs(requested_curvature) / 2.0))
    wheel_angle = math.copysign(inner_angle, requested_curvature)
    authority = math.radians(max_steer_deg) * max(0.1, steering_scale(abs(speed) * 3.6, curve))
    command = max(-1.0, min(1.0, wheel_angle / authority))
    rate = p.get('steering_rate',3.5)*dt
    return max(previous - rate, min(previous + rate, command)), dict(lateral=lateral, heading_error=heading_error, wheel_angle=wheel_angle, feedforward=feedforward, authority=authority)


def terminal_state(x, y, yaw, speed, goal, samples, index, arrival_distance, parameters=None):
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
    p=parameters or {}
    speed_limit=3.6*math.sqrt(2.*p.get('terminal_deceleration',.8)*max(0.,stopping_distance-stop_radius*.5))
    return dict(stop=stop,speed_limit=speed_limit,distance=distance,remaining=remaining,heading_error=heading_error,crossed=crossed,accurate=distance<=arrival_distance and heading_error<=math.radians(p.get('final_heading_tolerance',10.)))
