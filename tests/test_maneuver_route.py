import math
from types import SimpleNamespace as NS

import pytest
from backend.maneuver_route import analytic,center_pose,gears,rear_pose,reeds_shepp,validate
from backend.trajectory_control import tracking_steer


def test_reeds_shepp_reaches_exact_pose_with_real_reverse_motion():
    base=NS(lane_type='Driving')
    start,goal=(0.,0.,0.),(-4.,1.,90.)
    rows=reeds_shepp(start,goal,base,3.,43.,lambda *_: True)
    assert rows and rows[-1][:3]==pytest.approx(goal)
    assert -1 in gears(rows)
    centers,dense=validate(rows,start,goal,3.,43.,lambda *_: True,1.5)
    assert centers[-1][:3]==pytest.approx(center_pose(goal,1.5))


def test_reeds_shepp_formula_singular_and_coincident_poses_do_not_crash():
    for goal in ((0.,0.,180.),(0.,0.,0.),(1e-9,0.,180.),(0.,2.,0.),(-1.,-1.,-180.)):
        rows=analytic((0.,0.,0.),goal,object(),3.,43.,lambda *_: True)
        assert rows is not None
        assert rows[-1][:3]==pytest.approx(goal)


def test_exact_bicycle_motion_preserves_signed_curvature_during_reverse():
    rows=reeds_shepp((0.,0.,0.),(-4.,1.,90.),object(),3.,43.,lambda *_: True)
    directions=gears(rows)
    for index,(a,b) in enumerate(zip(rows,rows[1:])):
        distance=math.hypot(b[0]-a[0],b[1]-a[1])
        delta=math.radians((b[2]-a[2]+180.)%360.-180.)
        if distance>1e-6:
            assert abs(delta/distance) <= math.tan(math.radians(43.))/3.+1e-3
            if abs(delta)>1e-5:
                assert delta*directions[index]*a[3]>0.


def test_swept_rectangle_checker_rejects_between_sparse_endpoints():
    base=NS(lane_type='Driving')
    rows=[(0.,0.,0.,0.,base),(2.,0.,0.,0.,base)]
    with pytest.raises(ValueError,match='扫掠'):
        validate(rows,(0.,0.,0.),(2.,0.,0.),3.,43.,lambda x,y,yaw: not .9<x<1.1,1.5)


def test_cusp_direction_is_assigned_to_outgoing_segment():
    rows=[(0.,0.,0.,0.,None),(1.,0.,0.,0.,None),(.5,0.,0.,0.,None),(.8,0.,0.,0.,None)]
    assert gears(rows)==[1,-1,1,1]


def test_reverse_heading_feedback_uses_opposite_front_wheel_angle():
    rows=[(0.,0.,0.,0.,None)]
    a,_=tracking_steer(0.,0.,.1,.5,rows,0,3.,65.,[(0.,1.)],dt=.15,direction=1)
    b,_=tracking_steer(0.,0.,.1,.5,rows,0,3.,65.,[(0.,1.)],dt=.15,direction=-1)
    assert a<0. and b>0.


def test_reverse_lateral_feedback_has_stable_kinematic_sign():
    for direction in (1,-1):
        steer,_=tracking_steer(0.,.1,0.,.5,[(0.,0.,0.,0.,None)],0,3.,65.,[(0.,1.)],dt=.15,direction=direction)
        assert steer<0.


def test_reverse_validation_does_not_require_forward_displacement():
    base=NS(lane_type='Driving')
    rows=[(0.,0.,0.,0.,base),(-2.,0.,0.,0.,base)]
    _,dense=validate(rows,(0.,0.,0.),(-2.,0.,0.),3.,43.,lambda *_: True,1.5)
    assert all(direction==-1 for direction in gears(dense))
