import math
from types import SimpleNamespace as NS

import pytest
from backend.lane_route import _anchor_candidates, _axle_backbone, _center_pose, _connector, _rear_pose, _validate, resolve_goal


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
