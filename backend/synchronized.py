"""Build and align CARLA scene actors from fresh motion-capture poses."""
import math
import time

from scripts.vehicle_registry import CAR_ID

ACTOR_TO_RIGID_BODY = {'ego': 'Rcar1', 'obstacle-1': 'Rcar2', 'obstacle-2': 'Rcar3', 'Rcar4': 'Rcar4'}


def actor_for_car(car):
    return {'Rcar1': 'ego', 'Rcar2': 'obstacle-1', 'Rcar3': 'obstacle-2'}.get(car, car) if CAR_ID.fullmatch(car) else None


def fresh_poses(fleet, now):
    poses = {}
    for vehicle in fleet.get('vehicles', []):
        if not vehicle.get('pose_valid'):
            continue
        stamp = vehicle.get('pose_timestamp')
        x, y, yaw = (vehicle.get(key) for key in ('x', 'y', 'yaw'))
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in (stamp, x, y, yaw)) or not 0 <= now - stamp <= 2.0:
            continue
        actor_id = actor_for_car(vehicle['id'])
        if actor_id:
            poses[actor_id] = dict(x=x, y=y, yaw=(math.degrees(yaw) + 180) % 360 - 180)
    return poses


def mocap_actor_drafts(actors, fleet, now=None):
    poses = fresh_poses(fleet, time.time() if now is None else now)
    existing = {actor['id'] for actor in actors}
    ego = next((actor for actor in actors if actor['id'] == 'ego'), {})
    blueprint = ego.get('blueprint', 'vehicle.tesla.model3')
    for vehicle in fleet.get('vehicles', []):
        if vehicle.get('registered') and (actor_id := actor_for_car(vehicle['id'])):
            poses.setdefault(actor_id, {key: ego.get(key, 0.) for key in ('x', 'y', 'yaw')})
    return [dict(id=actor_id, role='ego' if actor_id == 'ego' else 'obstacle', blueprint=blueprint, **pose, z=.5, goal_x=pose['x'], goal_y=pose['y'], goal_yaw=pose['yaw'], speed_kmh=0., behavior='route')
            for actor_id, pose in poses.items() if actor_id not in existing]


def aligned_actor_specs(actors, fleet, now=None, keep_offline=False, include_detected=False, require_pose=True):
    now = time.time() if now is None else now
    poses = fresh_poses(fleet, now)
    full = [*actors, *mocap_actor_drafts(actors, fleet, now)] if include_detected else actors
    result = []
    for actor in full:
        if actor['id'] in poses:
            result.append({**actor, **poses[actor['id']]})
        elif keep_offline:
            result.append(dict(actor))
    if not result and require_pose:
        raise ValueError('没有车辆具备实时动捕位姿，请检查动捕服务与 /vrpn_mocap/*/pose')
    return result
