"""Physical steering-speed limits and footprint-aware following on planned paths."""
import math


def physical_curvature_in_map(wheelbase_m, max_steer_deg, map_scale):
    return math.tan(math.radians(max_steer_deg)) / (wheelbase_m * abs(map_scale))


def virtual_actor_limits(key,map_scale=15.5):
    factor=0.74 if key=='ego' else 0.70 if key in ('obstacle-1','Rcar4') else 1.0
    return physical_curvature_in_map(.194,35.0,map_scale)*factor,1.0,.23


def steering_for_curvature(curvature, wheelbase, track_width):
    """Convert rear-axle curvature to the CARLA inner front-wheel angle."""
    peak = abs(curvature)
    return math.copysign(math.atan2(wheelbase * peak, max(.05, 1.0 - track_width * peak / 2.0)), curvature)


def curvature_for_steering(inner_angle, wheelbase, track_width):
    tangent = math.tan(abs(inner_angle))
    return math.copysign(tangent / (wheelbase + track_width * tangent / 2.0), inner_angle)


def actor_route_speed(config, spec):
    speed = config['speed_kmh'] if spec['role'] == 'ego' else spec['speed_kmh']
    return 0.0 if spec.get('behavior') == 'stationary' or spec.get('goals') == [] else speed


def start_delay_remaining(run_elapsed_s, start_delay_s):
    return max(0., float(start_delay_s or 0.) - max(0., float(run_elapsed_s or 0.)))


def lateral_borrow_phases(offsets):
    if len(offsets) < 5:
        return None
    peak_index = max(range(len(offsets)), key=lambda index: abs(offsets[index]))
    peak_offset = abs(offsets[peak_index])
    if peak_offset < .75:
        return None
    threshold = max(.18, .15 * peak_offset)
    depart = next((index for index in range(peak_index + 1) if abs(offsets[index]) >= threshold), None)
    borrowed = next((index for index in range(depart or 0, peak_index + 1) if abs(offsets[index]) >= .82 * peak_offset), None)
    returning = next((index for index in range(peak_index + 1, len(offsets)) if abs(offsets[index]) <= .82 * peak_offset), None)
    rejoined = next((index for index in range((returning or peak_index) + 1, len(offsets)) if abs(offsets[index]) <= threshold), None)
    phases = (depart, borrowed, returning, rejoined)
    return phases if all(index is not None for index in phases) and phases[0] < phases[1] <= phases[2] < phases[3] else None


def synchronized_corner_profile(rows, cruise_kmh, curvature_limit, scale, tight_turn_speed=.065, straight_boost=1.0, max_speed_phy=None):
    """Schedule speed by curvature (~80% in turns) and smoothly boost up to straight_boost*cruise on long straights."""
    cruise = cruise_kmh / (3.6 * scale)
    if cruise <= 0.0:
        return [0.0 for _ in rows]
    limit = max(abs(float(curvature_limit or 0.0)), 1e-6)
    custom_cap = tight_turn_speed is not None and abs(float(tight_turn_speed) - 0.065) > 1e-6
    min_corner_speed = min(cruise, max(0.04, float(tight_turn_speed))) if custom_cap else 0.80 * cruise
    speeds = []
    for row in rows:
        k_norm = abs(row[3]) / limit
        fraction = min(1.0, max(0.0, (k_norm - 0.10) / 0.75))
        blend = fraction * fraction * (3.0 - 2.0 * fraction)
        target = cruise + (min_corner_speed - cruise) * blend
        if not custom_cap and k_norm > 0.85:
            extra = min(1.0, (k_norm - 0.85) / 0.30)
            target = min(target, cruise * (0.80 - 0.04 * extra))
        speeds.append(max(0.03, target))
    distances = [math.hypot(b[0] - a[0], b[1] - a[1]) / scale for a, b in zip(rows, rows[1:])]
    if straight_boost and float(straight_boost) > 1.01 and len(rows) >= 5:
        stations = [0.0]
        for ds in distances:
            stations.append(stations[-1] + ds)
        boost_peak = float(straight_boost) * cruise
        if max_speed_phy is not None and float(max_speed_phy) > 0.0:
            boost_peak = min(boost_peak, float(max_speed_phy))
        if boost_peak > cruise + 1e-4:
            n = len(rows)
            is_straight = [abs(row[3]) <= 0.12 * limit for row in rows]
            idx = 0
            while idx < n:
                if not is_straight[idx]:
                    idx += 1
                    continue
                end = idx
                while end + 1 < n and is_straight[end + 1]:
                    end += 1
                seg_len = stations[end] - stations[idx]
                if seg_len >= 1.50:
                    s_a, s_b = stations[idx], stations[end]
                    in_buf = 0.25 if idx == 0 else 0.30
                    out_buf = 0.45
                    up_span = 0.45
                    dn_span = 0.50
                    s_up0 = s_a + in_buf
                    s_dn1 = s_b - out_buf
                    usable = s_dn1 - s_up0
                    if usable > 0.30:
                        if usable >= up_span + dn_span:
                            s_up1 = s_up0 + up_span
                            s_dn0 = s_dn1 - dn_span
                            seg_peak = boost_peak
                        else:
                            mid = 0.5 * (s_up0 + s_dn1)
                            s_up1 = s_dn0 = mid
                            scale_p = usable / (up_span + dn_span)
                            seg_peak = cruise + (boost_peak - cruise) * scale_p
                        for j in range(idx, end + 1):
                            sj = stations[j]
                            if sj <= s_up0 or sj >= s_dn1:
                                continue
                            if sj < s_up1:
                                f = smooth_fraction((sj - s_up0) / max(1e-4, s_up1 - s_up0))
                            elif sj > s_dn0:
                                f = smooth_fraction((s_dn1 - sj) / max(1e-4, s_dn1 - s_dn0))
                            else:
                                f = 1.0
                            boosted = cruise + (seg_peak - cruise) * f
                            if boosted > speeds[j]:
                                speeds[j] = boosted
                idx = end + 1
    for index in range(len(speeds) - 2, -1, -1):
        speeds[index] = min(speeds[index], math.sqrt(speeds[index + 1] ** 2 + 2.0 * .14 * distances[index]))
    for index in range(1, len(speeds)):
        speeds[index] = min(speeds[index], math.sqrt(speeds[index - 1] ** 2 + 2.0 * .16 * distances[index - 1]))
    return [value * 3.6 * scale for value in speeds]


def route_stations(rows, scale):
    stations = [0.]
    for a, b in zip(rows, rows[1:]):
        stations.append(stations[-1] + math.hypot(b[0] - a[0], b[1] - a[1]) / scale)
    return stations


def smooth_fraction(value):
    t = max(0., min(1., value))
    return t * t * (3. - 2. * t)


def adaptive_overtake_speed(cruise_phy, obstacle_speed_phy=0.0, max_speed=1.0):
    """Use the same cruise multiplier for overtaking and meeting traffic."""
    return min(max_speed, 1.5 * cruise_phy)


def gap_opening_speed_kmh(obstacle_speed_mps, along_gap_m, scale=15.5):
    """Active deceleration target (CARLA km/h) to open a safe overtaking gap behind a moving obstacle."""
    obs_phy = max(0.0, float(obstacle_speed_mps) / scale)
    if obs_phy <= 0.01:
        return 0.0
    # Slow down significantly below obstacle speed (creep at 0.015 m/s when very close) so gap opens briskly.
    if along_gap_m < 8.0:
        yield_phy = min(0.015, 0.30 * obs_phy)
    else:
        yield_phy = max(0.015, min(0.45 * obs_phy, obs_phy - 0.045))
    return max(0.0, yield_phy) * 3.6 * scale


def overtake_speed_profile(rows, phases, cruise_kmh, scale, max_speed, yaw_rate, wheelbase, max_steer, steering_curve, track_width, obstacle_speed_mps=0.0, initial_speed_mps=0.0, boost_approach=False):
    stations = route_stations(rows, scale)
    start, borrowed, return_start, rejoined = [stations[i] for i in phases]
    cruise = min(max_speed, cruise_kmh / (3.6 * scale))
    obs_phy = max(0.0, float(obstacle_speed_mps) / scale)
    v0_phy = max(0.0, float(initial_speed_mps) / scale)
    borrowed_curvature = max(abs(row[3]) for row in rows[phases[1]:phases[2] + 1]) * scale
    desired_peak = adaptive_overtake_speed(cruise, obs_phy, max_speed)
    peak = min(desired_peak, max_speed, math.sqrt(.24 / max(borrowed_curvature, 1e-6)), yaw_rate / max(borrowed_curvature, 1e-6))
    steering_speed = corner_speed_kmh(borrowed_curvature / scale, wheelbase, max_steer, steering_curve, track_width, lateral_acceleration=.24 * scale) / (3.6 * scale)
    stopping_peak = math.sqrt(2. * .23 * max(0., stations[-1] - rejoined))
    peak = min(peak, steering_speed, max(min(cruise, .05), stopping_peak))
    base = min(cruise, peak)
    # Taper speed cleanly during the return lane-change S-curve so physical tracking stays
    # well inside the lane even across brief mocap blind spots near the merge zone.
    return_entry = min(peak, max(base, min(0.245, 0.82 * peak)))
    return_span = max(0.05, rejoined - return_start)
    ramp_start = 0.0 if boost_approach else start
    ramp_end = min(borrowed, 0.30) if boost_approach else start + 0.45 * (borrowed - start)
    speeds_phy = []
    already_borrowed = borrowed <= 0.05
    for index, station in enumerate(stations):
        if station > return_start and station <= rejoined:
            frac = smooth_fraction((station - return_start) / return_span)
            v = return_entry + (base - return_entry) * frac
        elif already_borrowed and station <= return_start:
            v = peak
        elif station < ramp_start:
            v = max(base, min(peak, v0_phy))
        elif station < ramp_end:
            v_from = max(base, min(peak, v0_phy))
            v = v_from + (peak - v_from) * smooth_fraction((station - ramp_start) / max(.01, ramp_end - ramp_start))
        elif station <= return_start:
            v = peak
        else:
            settle = min(.16, (stations[-1] - rejoined) * .5)
            v = base + (base - base) * smooth_fraction((station - rejoined) / max(.01, settle))
        local_curvature = abs(rows[index][3])
        if local_curvature > 1e-6:
            physical_curvature = local_curvature * scale
            lat_a = .12 if (return_start - 0.08 <= station <= rejoined + 0.12) else .24
            local_curve_speed = math.sqrt(lat_a / physical_curvature)
            local_curve_speed = min(local_curve_speed, yaw_rate / physical_curvature)
            local_steering_speed = corner_speed_kmh(local_curvature, wheelbase, max_steer, steering_curve, track_width, lateral_acceleration=lat_a * scale) / (3.6 * scale)
            v = min(v, local_curve_speed, local_steering_speed)
        braking_limit = math.sqrt(2. * .23 * max(0., stations[-1] - station))
        launch_limit = math.sqrt(v0_phy * v0_phy + .28 * station)
        speeds_phy.append(min(v, launch_limit, braking_limit))
    acceleration = .14 if obs_phy > 1e-4 else .28
    deceleration = .16 if obs_phy > 1e-4 else .23
    for index in range(1, len(speeds_phy)):
        ds = max(0., stations[index] - stations[index - 1])
        speeds_phy[index] = min(speeds_phy[index], math.sqrt(speeds_phy[index - 1] ** 2 + 2. * acceleration * ds))
    for index in range(len(speeds_phy) - 2, -1, -1):
        ds = max(0., stations[index + 1] - stations[index])
        speeds_phy[index] = min(speeds_phy[index], math.sqrt(speeds_phy[index + 1] ** 2 + 2. * deceleration * ds))
    return stations, [value * 3.6 * scale for value in speeds_phy]


def synchronized_launch_limit(elapsed, speed_kmh, target_kmh, first_motion, throttle_limit):
    """Keep the low-speed throttle limit through breakaway, then release it smoothly."""
    if first_motion is None and target_kmh > 0 and speed_kmh >= min(1.0, target_kmh * .5):
        first_motion = elapsed
    progress = 0. if first_motion is None else max(0., min(1., (elapsed - first_motion - .5) / .5))
    return throttle_limit + (1. - throttle_limit) * progress, first_motion


def corner_speed_kmh(curvature, wheelbase, max_steer, steering_curve, track_width=0.0, lateral_acceleration=1.5):
    peak=abs(curvature)
    limit=3.6*math.sqrt(lateral_acceleration/max(peak,1e-6))
    required = math.degrees(steering_for_curvature(peak, wheelbase, track_width)) / max_steer
    if steering_curve and required > steering_curve[0][1] + 1e-6:
        return 0.0
    for (slow,scale),(fast,next_scale) in zip(steering_curve,steering_curve[1:]):
        if scale>=required>next_scale:
            # UE4 SteeringCurve keys are km/h (converted by KmHToCmS).
            limit=min(limit,slow+(fast-slow)*(scale-required)/(scale-next_scale))
            break
    return limit


def following_limit(own,path,index,others,cruise,min_gap):
    speed=cruise;emergency=False
    lookahead=max(12.,own['v']**2/3+8.)
    segments=[];station=0.
    for a,b in zip(path[index:],path[index+1:]):
        dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy)
        if length<1e-6:continue
        segments.append((a,dx/length,dy/length,length,station));station+=length
        if station>lookahead:break
    for other in others:
        best=None
        for a,tx,ty,length,s in segments:
            dx,dy=other['x']-a[0],other['y']-a[1]
            u=max(0.,min(length,dx*tx+dy*ty))
            distance=math.hypot(dx-u*tx,dy-u*ty)
            if best is None or distance<best[0]:best=(distance,s+u,tx,ty,dx*tx+dy*ty)
        if best is None:continue
        lateral,along,tx,ty,projection=best
        if along<.1 or (along<1. and projection<0):continue
        relative=other['yaw']-math.atan2(ty,tx)
        forward=(abs(math.cos(relative))*other['length']+abs(math.sin(relative))*other['width'])/2
        side=(abs(math.sin(relative))*other['length']+abs(math.cos(relative))*other['width'])/2
        if lateral>own['width']/2+side+.15:continue
        gap=along-own['length']/2-forward
        headway=min_gap+.5*own['v']
        leading_speed=max(0.,other['v']*math.cos(relative))
        target=min(math.sqrt(max(0.,3.*(gap-min_gap))),max(0.,leading_speed+1.2*(gap-headway)))
        speed=min(speed,3.6*target)
        if gap<=min_gap+.15 or gap<own['v']*.25+own['v']**2/8:
            emergency=True;speed=0.
    return speed,emergency
