import math
from types import SimpleNamespace as NS

import pytest
from backend.lane_route import _anchor_candidates, _axle_backbone, _center_pose, _connector, _min_quintic_span, _rear_pose, _validate, overtake_window, resolve_goal


def test_feasible_goal_is_preserved_exactly():
    goal = (10., .3, 12.)
    lane = NS(lane_type='Driving')
    assert resolve_goal(lambda *_: lane, goal, 1., 2.) == goal


def test_edge_goal_moves_only_a_small_distance_inward_and_keeps_yaw():
    lane = NS(lane_type='Driving', transform=NS(location=NS(x=0., y=0.)))
    def locate(x, y):
        return lane if abs(y) <= 2. else None
    goal = (0., 1.52, 0.)
    resolved = resolve_goal(locate, goal, 1., 2., lane)
    assert resolved[2] == goal[2]
    assert 0. < math.hypot(resolved[0]-goal[0], resolved[1]-goal[1]) <= .15
    assert resolved[1] < 1.47


def test_large_body_overhang_is_rejected_instead_of_projected_across_boundary():
    lane = NS(lane_type='Driving')
    with pytest.raises(ValueError, match='终点车身'):
        resolve_goal(lambda x,y: lane if abs(y) <= 2. else None, (0., 2., 0.), 2., 4.)


def test_center_axle_conversion_round_trip_is_exact():
    for yaw in (-179., -90., 0., 45., 180.):
        pose = (12., 8., yaw)
        assert _center_pose(_rear_pose(pose, 1.5), 1.5) == pytest.approx(pose)


def test_lane_backbone_keeps_body_center_on_curve_and_integrates_heading_lag():
    radius, offset = 10., 1.5
    centers = [(radius*math.sin(i*.001), radius*(1.-math.cos(i*.001)), math.degrees(i*.001), 1./radius, NS(lane_type='Driving')) for i in range(1001)]
    rear = _axle_backbone(centers, offset)
    for center, axle in zip(centers, rear):
        assert _center_pose(axle, offset)[:2] == pytest.approx(center[:2], abs=1e-8)
    assert 5. < centers[-1][2] - rear[-1][2] < 15.
    for a,b in zip(rear[200:],rear[201:]):
        distance = math.hypot(b[0]-a[0],b[1]-a[1])
        curvature = math.radians(b[2]-a[2])/distance
        assert abs(curvature - b[3]) < .001


def test_axle_path_validation_checks_offset_body_and_swept_gaps():
    lane = NS(lane_type='Driving')
    rows = [(0., 0., 0., 0., lane), (4., 0., 0., 0., lane)]
    with pytest.raises(ValueError, match='扫掠'):
        _validate(rows, (1.5,0.,0.), (5.5,0.,0.), 3., 43., 1., 2., 1.5, lambda x,y: None if 2.4 < x < 2.6 else lane)


def test_small_start_offset_uses_a_gentle_connector_and_retains_short_fallbacks():
    class Lane:
        lane_type, road_id, section_id, lane_id = 'Driving', 1, 0, -1
        def __init__(self, station):
            self.s = station
            self.transform = NS(location=NS(x=station, y=0.), rotation=NS(yaw=0.))
        def next(self, distance):
            return [Lane(self.s + distance)]
    start = (0., .3, .7)
    anchors = _anchor_candidates(NS(), Lane(0.), start, 1.5, True, seed_only=True, transition_length=12.)
    target = anchors[0].transform
    rows = _connector(start, (target.location.x, target.location.y, target.rotation.yaw), anchors[0], 3., 43., lambda *_: True)
    assert max(abs(row[3]) for row in rows) < .02
    assert max(abs(row[2] - start[2]) for row in rows) < 4.
    assert any(anchor.s == 0. for anchor in anchors)


def test_native_reported_goal_and_long_lane_centerlines():
    import subprocess
    from pathlib import Path

    native = Path('/home/d223/carlaDT-service/.native/bin/python')
    xodr = Path('/home/d223/carla/Unreal/CarlaUE4/Content/HAUT_Map/Maps/HAUT_Map/OpenDrive/HAUT_Map.xodr')
    if not native.exists() or not xodr.exists():
        pytest.skip('Requires native HAUT map reader')
    script = '''
import carla, math, sys
from pathlib import Path
from backend.lane_route import plan_lane_route, resolve_goal
from backend.kinematic_route import _seam_aware_locator
m = carla.Map('HAUT_Map', Path(sys.argv[1]).read_text())
def locate(x,y):
    return m.get_waypoint(carla.Location(x=x,y=y), project_to_road=False)
fixtures = [((18.879681,12.115011,.20156),(56.09,-5.34,-89.5)), ((-5.27,12.04,-.93),(55.5,-3.5,-90.)), ((40.,7.65,179.5),(-30.,7.7,-179.))]
for start, goal in fixtures:
    a=m.get_waypoint(carla.Location(x=start[0],y=start[1]))
    b=m.get_waypoint(carla.Location(x=goal[0],y=goal[1]))
    actual=resolve_goal(_seam_aware_locator(m,locate,a),goal,3.1217008,4.3066612,b)
    center,rear=plan_lane_route(m,locate,a,start,actual,3.00263,43.,3.1217008,4.3066612,1.5013)
    assert math.hypot(center[-1][0]-actual[0],center[-1][1]-actual[1])<1e-4
    assert abs((center[-1][2]-actual[2]+180)%360-180)<1e-4
    assert max(abs(r[3]) for r in rear)<math.tan(math.radians(43.))/3.00263+1e-4
    if start[0]>39:
        interior=[r for r in center if -15<r[0]<25]
        assert len(interior)>100
        for row in interior:
            lane=locate(row[0],row[1])
            assert lane is not None
            delta=math.radians(lane.transform.rotation.yaw)
            dx=row[0]-lane.transform.location.x
            dy=row[1]-lane.transform.location.y
            assert abs(-dx*math.sin(delta)+dy*math.cos(delta))<.12
    print('validated',start,actual,len(center),flush=True)
'''
    result = subprocess.run([str(native), '-u', '-c', script, str(xodr)], capture_output=True, text=True, timeout=65)
    assert result.returncode == 0, result.stdout + result.stderr


def test_min_quintic_span_respects_curvature_limit():
    span = _min_quintic_span(4.22, 0.15484)
    assert 11.5 <= span <= 12.2
    tighter = _min_quintic_span(4.22, 0.30)
    assert tighter < span


def test_overtake_window_adapts_return_start_to_obstacle_speed():
    w0 = overtake_window(-34.66, -4.13, 1.13, 12.0, obs_speed=0.0, cruise_speed=1.55, pass_speed=2.325)
    w1 = overtake_window(-34.66, -4.13, 1.13, 12.0, obs_speed=0.40, cruise_speed=1.55, pass_speed=2.325)
    w2 = overtake_window(-34.66, -4.13, 1.13, 12.0, obs_speed=0.80, cruise_speed=1.55, pass_speed=2.325)
    assert w0 is not None and w1 is not None and w2 is not None
    # Higher obstacle speed requires later pull-out completion and later return start with longer passing hold.
    assert w0[2] < w1[2] < w2[2]
    assert (w0[2] - w0[1]) < (w1[2] - w1[1]) < (w2[2] - w2[1])
    # Static overtake starts much closer to the obstacle than legacy -17.6m.
    assert w0[0] > -12.5
    # Unovertakeable fast obstacle returns None.
    assert overtake_window(-34.66, -4.13, 1.13, 12.0, obs_speed=2.25, cruise_speed=1.55, pass_speed=2.325) is None


def test_dynamic_path_clear_detects_slow_ego_return_collision():
    from backend.lane_route import dynamic_path_clear
    from backend.planning_map import body_polygon
    # Ego starts in opposing lane (y=-4.2) at x=0 and cuts back to y=0 between x=4..12.
    centers = []
    for i in range(60):
        x = i * 0.3
        if x <= 4.0:
            y, yaw = -4.2, 0.0
        elif x <= 12.0:
            t = (x - 4.0) / 8.0
            y = -4.2 * (1.0 - t)
            yaw = 28.0
        else:
            y, yaw = 0.0, 0.0
        centers.append((x, y, yaw, 0.0, None))
    obs_poly = body_polygon(-2.0, 0.0, 0.0, 3.1, 4.3).buffer(0.60)
    # At fast ego speed (3.2 m/s map) vs 0.8 m/s obs, return clears safely; at slow ego speed (1.5 m/s), it collides.
    assert dynamic_path_clear(centers, obs_poly, 0.8, 1+0j, 3.1, 4.3, speed_mps=3.2) is True
    assert dynamic_path_clear(centers, obs_poly, 0.9, 1+0j, 3.1, 4.3, speed_mps=1.1) is False


def test_smooth_centerline_turns_follows_straights_and_cuts_corner_inward():
    import subprocess
    from pathlib import Path

    native = Path('/home/d223/carlaDT-service/.native/bin/python')
    xodr = Path('/home/d223/carla/Unreal/CarlaUE4/Content/HAUT_Map/Maps/HAUT_Map/OpenDrive/HAUT_Map.xodr')
    if not native.exists() or not xodr.exists():
        pytest.skip('Requires native HAUT map reader')
    script = '''
import carla, math, sys
from pathlib import Path
from backend.lane_route import resolve_lane_waypoint, smooth_centerline_turns, _angle
from backend.maneuver_route import Roadmap
from backend.planning_map import load_region
from backend.traffic_rules import LaneRules, load_rules

root = Path('/home/d223/carlaDT-service')
m = carla.Map('HAUT_Map', Path(sys.argv[1]).read_text())
surface, rev = load_region(root / 'runtime', m)
tr = load_rules(root)
def locate(x, y):
    return m.get_waypoint(carla.Location(x=x, y=y), project_to_road=False)

wb, w, l, off = 3.00263, 3.1217, 4.3067, 1.62994
# Verify overlap-aware LaneRules accepts road 203 northbound over crossing road 188 at (34.93, 7.63),
# while still rejecting genuine wrong-way motion on single-direction roads.
probe_swp = m.get_waypoint(carla.Location(x=34.73, y=2.0))
probe_rules = LaneRules(m, probe_swp, tr, (38.11, -8.90, 157.2), (52.31, 10.48, -7.8))
assert probe_rules.allows_heading(34.93, 7.63, 70.0) is True
assert probe_rules.allows_heading(34.73, 2.0, -90.0) is False
assert probe_rules.allows_heading(0.0, 11.81, 180.0) is False

for steer, start, goal, max_cost, max_dx in [
    (32.11, (34.8, -5.0, 90.0), (52.31, 10.48, -7.8), 6.5, 0.05),
    (32.11, (36.3, -7.9, 141.0), (52.31, 10.48, -7.8), 6.5, 0.05),
    (32.11, (42.0, -8.9, 180.0), (52.31, 10.48, -7.8), 6.5, 0.05),
    (24.93, (36.3, -7.9, 141.0), (52.31, 10.48, -7.8), 6.5, 0.05),
    (24.93, (38.1088, -8.9012, 157.13), (52.31, 10.48, -7.8), 6.5, 0.15),
    (24.93, (36.73, -8.45, 147.7), (52.25, 10.46, -25.0), 6.5, 0.15),
    (24.93, (38.11, -8.90, 157.2), (46.00, 11.81, 0.0), 6.5, 0.15),
    (24.93, (38.11, -8.90, 157.2), (50.20, 11.35, -18.0), 6.5, 0.15),
    (24.93, (38.11, -8.90, 157.2), (54.80, 7.50, -55.0), 6.5, 0.15),
    (24.93, (38.11, -8.90, 157.2), (56.00, -2.00, -90.0), 6.5, 0.15),
    (24.93, (38.13, -8.28, 160.1), (52.31, 10.48, -7.8), 9.5, 0.75),
    (24.93, (42.00, -8.90, 180.0), (52.31, 10.48, -7.8), 9.5, 0.75),
]:
    raw_swp = m.get_waypoint(carla.Location(x=start[0], y=start[1]))
    swp = resolve_lane_waypoint(m, start, raw_swp)
    rules = LaneRules(m, swp, tr, start, goal)
    rm = Roadmap(m, locate, swp, wb, steer, w, l, off, planning_surface=surface, region_revision=rev, traffic_rules=rules)
    s_res, g_res = rm.resolve_pose(start), rm.resolve_pose(goal, align_heading=True)
    rules.start, rules.goal = s_res, g_res
    bf = lambda x, y, yaw: rm.exact(x, y, yaw) and rules.allows_heading(x, y, yaw)
    swp_res = resolve_lane_waypoint(m, s_res, m.get_waypoint(carla.Location(x=s_res[0], y=s_res[1])))
    res = smooth_centerline_turns(m, locate, swp_res, s_res, g_res, wb, steer, w, l, off, bf, rules)
    assert res is not None, f'failed for {steer} {start}'
    centers, rear = res
    audit = rules.validate(centers)
    assert audit['wrong_way_distance'] <= 0.05
    assert audit['lane_changes'] == 0
    assert audit['centerline_cost'] < max_cost
    # Verify straight vertical road 203 interior stays strictly on lane centerline (x ~ 34.73)
    straight_pts = [c for c in centers if 2.0 <= c[1] <= 4.5 and abs(c[0] - 34.73) < 1.5]
    assert len(straight_pts) > 10
    assert max(abs(c[0] - 34.73) for c in straight_pts) < max_dx
    # Verify smooth curvature with no angular spikes
    max_da = max(abs(_angle(centers[i + 1][2] - centers[i][2])) for i in range(len(centers) - 1))
    assert max_da < 1.2
    print('OK', steer, start, len(centers), round(audit['centerline_cost'], 2), round(max_da, 2), flush=True)
'''
    result = subprocess.run([str(native), '-u', '-c', script, str(xodr)], capture_output=True, text=True, timeout=65)
    assert result.returncode == 0, result.stdout + result.stderr
