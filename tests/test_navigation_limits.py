import math
from backend.navigation_limits import adaptive_overtake_speed,corner_speed_kmh,following_limit,gap_opening_speed_kmh,lateral_borrow_phases,overtake_speed_profile,start_delay_remaining,synchronized_launch_limit


def test_sync_launch_holds_throttle_during_delayed_breakaway_and_releases_after_motion():
    cap = .22
    assert synchronized_launch_limit(10., 0., 5.58, None, cap) == (cap, None)
    limited, moving_at = synchronized_launch_limit(12.2, 1.4, 5.58, None, cap)
    assert (limited, moving_at) == (cap, 12.2)
    assert synchronized_launch_limit(12.6, 5., 5.58, moving_at, cap)[0] == cap
    assert math.isclose(synchronized_launch_limit(12.95, 5., 5.58, moving_at, cap)[0], .61)
    assert synchronized_launch_limit(13.3, 5., 5.58, moving_at, cap)[0] == 1.


def test_slow_target_can_release_launch_limit():
    assert synchronized_launch_limit(10., .3, .5, None, .22) == (.22, 10.)


def test_actor_start_delay_is_a_minimum_run_elapsed_time():
    assert start_delay_remaining(0., 5.) == 5.
    assert start_delay_remaining(4.5, 5.) == .5
    assert start_delay_remaining(5., 5.) == 0.
    assert start_delay_remaining(7., 5.) == 0.


def test_parked_detour_speed_profile_finds_pullout_borrow_and_rejoin_sections():
    offsets = [0., .05, .3, .9, 1.4, 1.5, 1.48, 1.35, .95, .45, .1, 0.]
    assert lateral_borrow_phases(offsets) == (2, 4, 8, 10)


def test_overtake_runs_at_boost_through_return_and_stops_at_goal():
    rows = [(index * .1, 0., 0., .070 if 65 <= index <= 175 else 0.) for index in range(270)]
    _, speeds = overtake_speed_profile(rows, (65, 100, 140, 175), 11.16, 15.5, 1., 1., 3., 35., [(0., 1.), (20., 1.)], 2.5)
    assert speeds[0] == speeds[-1] == 0.
    assert math.isclose(speeds[95] / 55.8, .3, abs_tol=.01)
    assert all(b >= a for a, b in zip(speeds[65:175], speeds[66:176]))
    assert all(math.isclose(speeds[i] / 55.8, .3) for i in range(100, 176))
    assert all(b <= a for a, b in zip(speeds[175:], speeds[176:]))


def test_parked_overtake_boost_uses_borrowed_lane_curvature_not_pullout_curvature():
    rows = [(index * .1, 0., 0., .14 if 45 <= index < 70 or 120 <= index <= 145 else 0.) for index in range(260)]
    _, speeds = overtake_speed_profile(rows, (45, 70, 120, 145), 8.37, 15.5, .23, 1., 3., 35., [(0., 1.), (20., 1.)], 2.5)
    cruise = 8.37 / 55.8
    borrowed = [speed / 55.8 for speed in speeds[82:116]]
    transitions = [speed / 55.8 for speed in speeds[50:145]]
    assert max(borrowed) >= cruise * 1.49
    assert min(transitions) >= cruise - .005


def test_planned_steering_reserve_preserves_nonzero_corner_speed():
    curve=[(0,1),(20,.9),(60,.8),(120,.7)]
    wheelbase=3.4
    reserved=math.degrees(math.atan(.98*math.tan(math.radians(45))))
    k=math.tan(math.radians(reserved))/wheelbase
    assert corner_speed_kmh(k,wheelbase,45,curve)>2
    # At exact full lock, speed authority does go to zero; do not fake creep
    # through an untrackable trajectory by clamping its speed upwards.
    assert corner_speed_kmh(1/wheelbase,wheelbase,45,curve)==0


def test_leading_vehicle_causes_braking_but_rear_and_adjacent_do_not_block():
    own=dict(x=0,y=0,yaw=0,v=2,length=5,width=2)
    path=[(i/10,0) for i in range(201)]
    front=dict(x=5.6,y=0,yaw=0,v=0,length=5,width=2)
    speed,emergency=following_limit(own,path,0,[front],20,.8)
    assert speed==0 and emergency
    for other in [{**front,'x':-4},{**front,'y':4}]:
        speed,emergency=following_limit(own,path,0,[other],20,.8)
        assert speed==20 and not emergency


def test_pass_multiplier_and_moving_handoff():
    assert math.isclose(adaptive_overtake_speed(0.15, 0.0), 0.225)
    v05 = adaptive_overtake_speed(0.15, 0.05)
    v08 = adaptive_overtake_speed(0.15, 0.08)
    v10 = adaptive_overtake_speed(0.15, 0.10)
    assert all(math.isclose(v,.225) for v in (v05,v08,v10))
    assert adaptive_overtake_speed(.2,.05,.26)==.26
    rows = [(index * .1, 0., 0., .110 if (65 <= index < 100 or 140 <= index <= 175) else 0.) for index in range(270)]
    _, speeds = overtake_speed_profile(rows, (65, 100, 140, 175), 8.37, 15.5, 1., 1., 3., 35., [(0., 1.), (20., 1.)], 2.5, obstacle_speed_mps=0.05 * 15.5, initial_speed_mps=0.15 * 15.5, boost_approach=True)
    # Replanning while already moving must not dip to 0 m/s at station 0.
    assert math.isclose(speeds[0] / 55.8, 0.15, abs_tol=0.01)
    assert math.isclose(speeds[120]/55.8,.225,abs_tol=.002)
    assert all((speed/55.8)**2*abs(row[3])*15.5<=.24+1e-6 for speed,row in zip(speeds,rows))
    assert speeds[-1] == 0.


def test_gap_opening_speed_yields_below_obstacle_speed():
    for obs_phy in (0.05, 0.08, 0.10):
        close_phy = gap_opening_speed_kmh(obs_phy * 15.5, 6.5, 15.5) / 55.8
        mid_phy = gap_opening_speed_kmh(obs_phy * 15.5, 9.0, 15.5) / 55.8
        assert 0.0 < close_phy < obs_phy
        assert 0.0 < mid_phy < obs_phy - 0.02
    assert gap_opening_speed_kmh(0.0, 6.0, 15.5) == 0.0
