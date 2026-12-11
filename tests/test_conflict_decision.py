import math
import json

import pytest

from backend.conflict_decision import ConflictDecision


def line(start,goal,yaw,cruise=2.,stationary=False):
    count=max(1,math.ceil(math.hypot(goal[0]-start[0],goal[1]-start[1])/.25))
    rows=[(start[0]+(goal[0]-start[0])*i/count,start[1]+(goal[1]-start[1])*i/count,yaw,0.,None) for i in range(count+1)]
    return dict(rows=rows,cruise=cruise,length=2.,width=1.,stationary=stationary)


def crossing():
    return ConflictDecision(dict(ego=line((-12.,0.),(12.,0.),0.),side=line((0.,-25.),(0.,12.),90.)))


def observations(x,y,ego_speed=2.,side_speed=2.):
    return dict(ego=dict(x=x,y=0.,v=ego_speed),side=dict(x=0.,y=y,v=side_speed))


def test_safe_time_gap_allows_bounded_acceleration_after_confirmation():
    decision=crossing()
    for _ in range(6):
        command=decision.update(observations(-6.,-22.),7.2,12.)
    assert command['state']=='accelerate'
    assert 7.2<command['target_speed_kmh']<=12.
    assert command['ego_clearance_eta']+1.2<command['other_arrival_eta']


def test_earlier_side_vehicle_causes_stop_before_the_full_body_conflict():
    decision=crossing()
    first=decision.update(observations(-8.,-3.),7.2,12.)
    assert first['state']=='yield'
    gate=first['stop_station']
    x=decision.trajectories['ego']['rows'][0][0]+gate
    stopped=decision.update(observations(x,-2.,ego_speed=0.),7.2,12.)
    assert stopped['state']=='waiting' and stopped['target_speed_kmh']==0.


def test_expired_predictions_never_release_a_vehicle_still_occupying_conflict():
    decision=crossing()
    command=decision.update(observations(-8.,-1.),7.2,12.)
    assert command['state']=='yield'
    command=decision.update(observations(-8.,-1.,side_speed=0.),7.2,12.,dt=100.)
    assert command['state']=='yield'
    clear=decision.update(observations(-8.,8.),7.2,12.)
    assert clear['state']=='cruise' and clear['target_speed_kmh']==7.2


def test_stationary_vehicle_in_conflict_is_reported_as_blocked():
    decision=ConflictDecision(dict(ego=line((-12.,0.),(12.,0.),0.),side=line((0.,0.),(0.,0.),90.,cruise=0.,stationary=True)))
    command=decision.update(observations(-8.,0.),7.2,12.)
    assert command['state']=='blocked' and command['waiting_for']=='side'
    assert math.isfinite(command['target_speed_kmh'])


def test_passing_never_exceeds_corner_or_road_speed_limit():
    decision=crossing()
    for _ in range(8):
        command=decision.update(observations(-6.,-24.),7.2,4.5)
    assert command['target_speed_kmh']<=4.5


def test_another_conflict_with_priority_prevents_accelerating_into_it():
    trajectories=dict(ego=line((-12.,0.),(12.,0.),0.),early=line((0.,-25.),(0.,12.),90.),near=line((3.,-25.),(3.,12.),90.))
    decision=ConflictDecision(trajectories)
    observations=dict(ego=dict(x=-6.,y=0.,v=2.),early=dict(x=0.,y=-24.,v=2.),near=dict(x=3.,y=-1.,v=2.))
    for _ in range(6):
        command=decision.update(observations,7.2,12.)
    assert command['state']=='yield' and command['waiting_for']=='near'
    assert command['target_speed_kmh']<=7.2


def test_parallel_same_direction_vehicles_remain_under_following_control():
    decision=ConflictDecision(dict(ego=line((-12.,0.),(12.,0.),0.),side=line((-6.,0.),(18.,0.),0.)))
    assert decision.zones==[]


def test_departure_prediction_includes_the_virtual_car_startup_delay():
    decision=crossing()
    baseline=decision.ego_exit_time(0.,8.,0.,2.)
    decision.settings['startup_delay']=0.
    without_delay=decision.ego_exit_time(0.,8.,0.,2.)
    assert baseline-without_delay==pytest.approx(2.2)


def test_terminal_parking_dependency_is_reserved_before_the_merge_and_released_by_progress():
    turning=line((0.,-12.),(0.,0.),90.)
    turning['rows']+=line((0.,0.),(8.,0.),0.)['rows'][1:]
    decision=ConflictDecision(dict(ego=line((-12.,0.),(20.,0.),0.),side=turning))
    assert 'side' in decision.terminal_holds
    poses=observations(-8.,-6.,ego_speed=0.,side_speed=0.)
    assert decision.reservation_limit('side',poses) is not None
    decision.update(poses,7.2,12.)
    json.dumps(decision.snapshot(),allow_nan=False)
    for _ in range(6):
        command=decision.update(poses,7.2,12.)
    assert command['state']=='accelerate' and command['other_arrival_eta'] is None
    poses['ego']['x']=15.
    assert decision.reservation_limit('side',poses) is None
    assert decision.terminal_holds['side']['released']


def test_overlapping_final_parked_bodies_are_rejected_before_motion():
    with pytest.raises(ValueError,match='终点车身重叠'):
        ConflictDecision(dict(ego=line((-12.,0.),(12.,0.),0.),side=line((0.,-12.),(12.,0.),45.)))


def test_merging_follower_resumes_after_the_turn_without_waiting_for_the_leaders_goal():
    turning=line((0.,-12.),(0.,0.),90.)
    turning['rows']+=line((0.,0.),(30.,0.),0.)['rows'][1:]
    decision=ConflictDecision(dict(ego=turning,side=line((-12.,0.),(24.,0.),0.)))
    hold=decision.terminal_holds['side']
    assert hold['release_mode']=='merge_following'
    assert hold['release_station']<decision.trajectories['ego']['stations'][-1]/2.
    poses=dict(ego=dict(x=0.,y=-6.,v=1.),side=dict(x=-10.,y=0.,v=0.))
    assert decision.reservation_limit('side',poses) is not None
    for row in turning['rows']:
        poses['ego'].update(x=row[0],y=row[1])
        if decision.reservation_limit('side',poses) is None:
            break
    assert 0.<poses['ego']['x']<8. and poses['ego']['y']==0.
    assert hold['released']


def test_reversing_vehicle_is_not_mistaken_for_a_same_direction_follower():
    decision=ConflictDecision(dict(ego=line((-12.,0.),(12.,0.),0.),side=line((18.,0.),(-18.,0.),0.)))
    assert decision.zones


def test_reversing_into_a_goal_on_the_leaders_path_keeps_the_parking_reservation():
    decision=ConflictDecision(dict(ego=line((-12.,0.),(20.,0.),0.),side=line((18.,0.),(8.,0.),0.)))
    assert decision.terminal_holds['side']['release_mode']=='parking_clearance'
