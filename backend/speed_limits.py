"""Target speeds use physical m/s; CARLA retains scaled km/h at its boundary."""
import math
from .coords import X_SCALE

MAX_TARGET_SPEED_M_S = 1.0
SPEED_SCALE = 3.6 * abs(X_SCALE)
MAX_MAP_SPEED_KMH = MAX_TARGET_SPEED_M_S * SPEED_SCALE


def target_speed_m_s(car, config, actors):
    if car == 'Rcar1':
        speed = config['speed_kmh']
    else:
        actor_id = {'Rcar2': 'obstacle-1', 'Rcar3': 'obstacle-2', 'Rcar4': 'Rcar4'}[car]
        actor = next((item for item in actors if item['id'] == actor_id), None)
        if actor is None or actor.get('behavior') == 'stationary':
            return 0.0
        speed = actor['speed_kmh']
    value = speed / SPEED_SCALE
    if not math.isfinite(value) or not 0.0 <= value <= MAX_TARGET_SPEED_M_S + 1e-9:
        raise ValueError(car + ' 目标速度必须在 0～1 m/s 范围内')
    return value


def validate_controller_speed(car, status, config, actors):
    target = target_speed_m_s(car, config, actors)
    limits = [status[key] for key in ('max_reference_speed', 'max_speed') if isinstance(status.get(key), (int, float)) and not isinstance(status[key], bool)]
    limit = min(limits) if limits else 0.18
    if not math.isfinite(limit) or limit <= 0.0:
        raise ValueError(car + ' 控制器速度上限无效')
    if target > limit + 1e-6:
        raise ValueError('%s 目标速度 %.2f m/s 超过该车控制器上限 %.2f m/s，请检查车端速度参数' % (car, target, limit))
    return target
