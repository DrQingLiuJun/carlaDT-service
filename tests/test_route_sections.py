import pytest
from types import SimpleNamespace as NS
from backend.kinematic_route import _forward_route


def test_goal_immediately_after_section_boundary_is_not_skipped_by_sampling():
    class Waypoint:
        road_id, lane_id, lane_width = 1, 1, 4

        def __init__(self, x):
            self.s = x
            self.section_id = 0 if x < 1 else 1
            self.transform = NS(location=NS(x=x, y=0), rotation=NS(yaw=0))

        def next(self, step): return [Waypoint(self.s + step)] if self.s < 2 else []
    route = _forward_route(Waypoint(0), Waypoint(1.1))
    assert route[-1].s == 1.1
    assert all(w.s <= 1.1 for w in route)


def test_haut_obstacle_two_can_return_via_eastern_loop():
    import subprocess
    from pathlib import Path
    import pytest
    native = Path('/home/liumeng/miniconda3/envs/carla/bin/python')
    root = Path('/home/liumeng/deepseek_workspace/carla-build/carla-runtime/CarlaUE4/Content')
    maps = list(root.glob('**/OpenDrive/HAUT_Map.xodr'))
    if not native.exists() or not maps:
        pytest.skip('Requires installed native CARLA map reader')
    script = '''
import carla,math,sys
from pathlib import Path
from backend.kinematic_route import plan_on_map,_forward_route,NoLaneRoute
m=carla.Map('HAUT_Map',Path(sys.argv[1]).read_text())
start=(17.7139186859,-8.3802394867,3.636)
goal=(-8.06,-8.79,.8)
def wp(x,y):return m.get_waypoint(carla.Location(x=x,y=y),project_to_road=False)
a,b=wp(*start[:2]),wp(*goal[:2])
try:_forward_route(a,b)
except NoLaneRoute:pass
else:raise AssertionError('Fixture must exercise broken native eastbound connection')
r=plan_on_map(m,wp,a,b,start,goal,2.875,70.,2.16345,4.79178)
assert math.dist(r[0][:2],start[:2])<1e-4
assert math.dist(r[-1][:2],goal[:2])<1e-4
assert max(p[0] for p in r)>50 and max(p[1] for p in r)>7
assert min(p[0] for p in r)<-20
assert max(abs(p[3]) for p in r)<=math.tan(math.radians(70))/2.875+1e-5
assert max(math.dist(a[:2],b[:2]) for a,b in zip(r,r[1:]))<.2
'''
    result = subprocess.run([str(native), '-c', script, str(maps[0])], capture_output=True, text=True, timeout=20)
    assert result.returncode == 0, result.stderr


import math
from types import SimpleNamespace as NS


def test_direct_fallback_keeps_pose_yaws_without_leaving_endpoint_neighborhood():
    from backend.kinematic_route import _direct_curve
    start = (-38.7, 7.08, 0.)
    goal = (41.99, 7.96, -2.1)
    rows = _direct_curve(start, goal, object(), wheelbase=3., max_steer=31.36, width=3.12, vehicle_length=4.31)
    assert math.dist(rows[0][:2], start[:2]) < 1e-8
    assert math.dist(rows[-1][:2], goal[:2]) < 1e-8
    assert max(row[0] for row in rows) < 43 and min(row[0] for row in rows) > -40
    assert max(row[1] for row in rows) < 10
    assert max(abs(row[3]) for row in rows) < .01
    assert rows[-1][2] == pytest.approx(goal[2])


def test_direct_fallback_rejects_a_curve_whose_vehicle_footprint_leaves_the_road():
    from backend.kinematic_route import _direct_curve

    def locate(x, y):
        if -1 <= y <= 1:
            return NS(lane_type='Driving', transform=NS(rotation=NS(yaw=0.)))
        return None
    with pytest.raises(ValueError, match='车身越出'):
        _direct_curve((0., 0., 0.), (10., 0., 0.), object(), locate_driving=locate,
                      wheelbase=2.5, max_steer=35., width=3., vehicle_length=4.)


def test_direct_fallback_retries_a_different_curve_inside_a_curved_driving_corridor():
    from backend.kinematic_route import _direct_curve

    def locate(x, y):
        t = max(0.0, min(1.0, x / 10.0))
        corridor_y = 64.0 * .125 * (t * (1 - t))**3
        inside = -.35 <= y <= .35 if x < .5 or x > 9.5 else abs(y - corridor_y) <= .13
        return NS(lane_type='Driving') if inside else None

    route = _direct_curve((0., 0., 0.), (10., 0., 0.), object(), locate_driving=locate,
                          wheelbase=2.5, max_steer=35., width=.2, vehicle_length=.4)
    assert route
    assert max(row[1] for row in route) > .1
    assert all(locate(row[0], row[1]) is not None for row in route)


def test_hybrid_leg_finds_full_footprint_feasible_l_turn():
    from backend.kinematic_route import _hybrid_leg

    class Lane:
        lane_type = 'Driving'

    def in_road(x, y):
        return (x <= 9.0 and -3.0 <= y <= 3.0) or (7.0 <= x <= 13.0 and y >= -2.0)

    def vehicle_free(x, y, yaw=None):
        if yaw is None:
            return in_road(x, y)
        heading = math.radians(yaw)
        forward = (math.cos(heading), math.sin(heading))
        left = (-math.sin(heading), math.cos(heading))
        return all(in_road(x + forward[0] * dx + left[0] * dy, y + forward[1] * dx + left[1] * dy)
                   for dx in (-0.75, 0.0, 0.75) for dy in (-0.5, 0.0, 0.5))

    route = _hybrid_leg((0.0, 0.0, 0.0), (10.0, 8.0, 90.0), 2.5, 40.0, Lane(), vehicle_free)
    assert route is not None
    assert math.dist(route[0][:2], (0.0, 0.0)) < 1e-8
    assert math.dist(route[-1][:2], (10.0, 8.0)) < 1e-8
    assert max(math.dist(a[:2], b[:2]) for a, b in zip(route, route[1:])) < 0.5
    assert all(vehicle_free(x, y, yaw) for x, y, yaw, _, _ in route)


def test_hybrid_leg_retries_with_finer_search_after_coarse_failures(monkeypatch):
    from backend import hybrid_astar
    from backend.kinematic_route import _hybrid_leg

    outputs = [None, None, [(0.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)]]
    calls = []

    def fail_then_succeed(*args, **kwargs):
        calls.append((kwargs['step'], kwargs['xy_res'], kwargs['yaw_res']))
        return outputs.pop(0)

    monkeypatch.setattr(hybrid_astar, 'plan', fail_then_succeed)
    monkeypatch.setattr(hybrid_astar, 'forward_connections', lambda *args, **kwargs: iter(()))
    route = _hybrid_leg((0., 0., 0.), (1., 0., 0.), 2.5, 35., object(), lambda *_: True)
    assert route is not None
    assert len(calls) == 3
    assert calls[0][0] > calls[-1][0]
    assert calls[0][1] > calls[-1][1]
    assert calls[0][2] > calls[-1][2]


def test_hybrid_leg_retries_if_exact_goal_footprint_is_not_supported(monkeypatch):
    from backend import hybrid_astar
    from backend.kinematic_route import _hybrid_leg

    calls = []
    outputs = [
        [(0.0, 0.0, 0.0, 0.0), (0.9, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)],
        [(0.0, 0.0, 0.0, 0.0), (0.96, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)]]

    def planned(*args, **kwargs):
        calls.append(1)
        return outputs.pop(0)

    def goal_support(x, y, yaw=None):
        return len(calls) > 1 or x < 0.98

    monkeypatch.setattr(hybrid_astar, 'plan', planned)
    monkeypatch.setattr(hybrid_astar, 'forward_connections', lambda *args, **kwargs: iter(()))
    route = _hybrid_leg((0., 0., 0.), (1., 0., 0.), 2.5, 35., object(), goal_support)
    assert route is not None
    assert len(calls) == 2


def test_haut_seam_repair_requires_a_second_driving_lane_and_small_gap():
    from backend.kinematic_route import _seam_aware_locator

    class Location:
        def __init__(self, x=0.0, y=0.0, z=0.0):
            self.x, self.y, self.z = x, y, z

    first = NS(road_id=1, section_id=0, lane_id=1, lane_type='Driving', lane_width=4.0,
               transform=NS(location=Location(), rotation=NS(yaw=0.0)))
    second = NS(road_id=1, section_id=0, lane_id=2, lane_type='Driving', lane_width=4.0,
                transform=NS(location=Location(y=4.08), rotation=NS(yaw=0.0)))
    road_map = NS(name='HAUT_Map', get_waypoint=lambda query, **kwargs: first)

    def raw(x, y):
        if y <= 2.0:
            return first
        if y >= 2.08:
            return second
        return None

    locate = _seam_aware_locator(road_map, raw, first)
    assert locate(0.0, 2.025) is first
    assert locate(0.0, 2.06) is None
    second.lane_type = 'Sidewalk'
    assert locate(0.0, 2.025) is None
    second.lane_type = 'Driving'
    road_map.name = 'Other_Map'
    assert locate(0.0, 2.025) is None


def test_complete_route_validator_rejects_backward_and_invalid_swept_body():
    from backend.kinematic_route import _validate_route

    lane = NS(lane_type='Driving')
    forward = [(0.0, 0.0, 0.0, 0.0, lane), (2.0, 0.0, 0.0, 0.0, lane)]
    route = _validate_route(forward, (0., 0., 0.), (2., 0., 0.), 2.5, 35., 1., 2., lambda *_: lane)
    assert max(math.dist(a[:2], b[:2]) for a, b in zip(route, route[1:])) <= .08 + 1e-8
    with pytest.raises(ValueError, match='扫掠'):
        _validate_route(forward, (0., 0., 0.), (2., 0., 0.), 2.5, 35., 1., 2., lambda x, y: lane if abs(y) < .4 else None)
    backward = [(0.0, 0.0, 0.0, 0.0, lane), (-2.0, 0.0, 0.0, 0.0, lane)]
    with pytest.raises(ValueError, match='倒车'):
        _validate_route(backward, (0., 0., 0.), (-2., 0., 0.), 2.5, 35., 1., 2., lambda *_: lane)


def test_forward_analytic_connections_preserve_endpoint_and_turning_radius():
    from backend.hybrid_astar import forward_connections

    for goal in ((10., 8., 90.), (10., -8., -90.), (-4., 3., 170.)):
        route = next(forward_connections((0., 0., 0.), goal, 2.5, 35., spacing=.08))
        assert route[-1][:3] == pytest.approx(goal)
        assert max(abs(row[3]) for row in route) <= math.tan(math.radians(35.)) / 2.5 + 1e-9
        for a, b in zip(route, route[1:]):
            heading = math.radians(a[2])
            assert (b[0] - a[0]) * math.cos(heading) + (b[1] - a[1]) * math.sin(heading) >= -1e-9


def test_terminal_search_reverses_headings_and_curvature_without_driving_backward(monkeypatch):
    import backend.hybrid_astar as hybrid
    import backend.kinematic_route as planner

    lane = NS(lane_type='Driving')
    calls = []
    def footprint(*args, **kwargs):
        return lambda *pose: kwargs.get('margin') == 0.0
    def search(start, goal, *args, **kwargs):
        calls.append((start, goal, kwargs))
        return [(2., 0., 180., .1), (1., 0., 180., .1), (0., 0., 180., 0.)]
    monkeypatch.setattr(planner, '_footprint_drivable', footprint)
    monkeypatch.setattr(hybrid, 'plan', search)
    rows = planner._terminal_route(lambda *_: lane, (0., 0., 0.), (2., 0., 0.), 2.5, 35., 1., 2., lane)
    assert rows[0][:3] == pytest.approx((0., 0., 0.))
    assert rows[-1][:3] == pytest.approx((2., 0., 0.))
    assert all(b[0] > a[0] for a, b in zip(rows, rows[1:]))
    assert rows[-1][3] == pytest.approx(-.1)
    assert calls[0][0] == (2., 0., 180.) and calls[0][1] == (0., 0., 180.)
    assert calls[0][2]['allow_reverse'] is False
    assert calls[0][2]['xy_res'] == .04


def test_refined_lane_projection_accepts_lane_interior_and_rejects_outer_boundary():
    from backend.kinematic_route import _seam_aware_locator

    class Location:
        def __init__(self, x=0., y=0., z=0.):
            self.x, self.y, self.z = x, y, z
    def waypoint(station):
        return NS(road_id=1, section_id=0, lane_id=1, lane_type='Driving', lane_width=4., s=station, transform=NS(location=Location(x=station), rotation=NS(yaw=0.)))
    reference = waypoint(0.)
    road_map = NS(name='HAUT_Map', get_waypoint=lambda *args, **kwargs: reference, get_waypoint_xodr=lambda road, lane, station: waypoint(station))
    locate = _seam_aware_locator(road_map, lambda *_: None, reference)
    assert locate(.2, 1.99) is not None
    assert locate(.2, 2.01) is None


def test_three_haut_vehicle_routes_with_actual_dimensions():
    import subprocess
    from pathlib import Path

    native = Path('/home/d223/carlaDT-service/.native/bin/python')
    xodr = Path('/home/d223/carla/Unreal/CarlaUE4/Content/HAUT_Map/Maps/HAUT_Map/OpenDrive/HAUT_Map.xodr')
    if not native.exists() or not xodr.exists():
        pytest.skip('Requires deployed HAUT native map reader')
    script = '''
import carla, math, sys
from pathlib import Path
from backend.kinematic_route import plan_on_map
m = carla.Map('HAUT_Map', Path(sys.argv[1]).read_text())
def locate(x, y):
    return m.get_waypoint(carla.Location(x=x, y=y, z=.5), project_to_road=False)
fixtures = [
    ('Rcar1', (8.16519, 7.59519, -2.25052), (51.94, 2.81, -88.7)),
    ('Rcar2', (-5.27997, 12.03306, -.75451), (12.24, 12.06, -2.5)),
    ('Rcar2-turn', (-5.27997, 12.03306, -.75451), (51.94, 2.81, -88.7)),
    ('Rcar3', (20.39526, 11.86597, 3.52686), (56., 3.87, -90.)),
    ('Rcar3-current', (20.10436, 11.93655, 6.87854), (54.93, -5.08, -87.))]
for name, start, goal in fixtures:
    a = m.get_waypoint(carla.Location(x=start[0], y=start[1], z=.5))
    b = m.get_waypoint(carla.Location(x=goal[0], y=goal[1], z=.5))
    rows = plan_on_map(m, locate, a, b, start, goal, 3.00263, 31.48213, 3.1217008, 4.3066612)
    assert math.hypot(rows[-1][0]-goal[0], rows[-1][1]-goal[1]) < 1e-4, name
    assert abs(math.atan2(math.sin(math.radians(rows[-1][2]-goal[2])), math.cos(math.radians(rows[-1][2]-goal[2])))) < 1e-4, name
    assert max(abs(row[3]) for row in rows) <= math.tan(math.radians(31.48213))/3.00263+1e-4, name
    print(name, len(rows), flush=True)
'''
    result = subprocess.run([str(native), '-u', '-c', script, str(xodr)], capture_output=True, text=True, timeout=110)
    assert result.returncode == 0, result.stdout + result.stderr
