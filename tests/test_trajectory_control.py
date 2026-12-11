import math
import sys
from pathlib import Path

from backend.trajectory_control import terminal_state, tracking_steer


def test_curve_feedforward_commands_steering_with_no_bearing_error():
    rows = [(0., 0., 0., .2, None)]
    steer, info = tracking_steer(0., 0., 0., 1.5, rows, 0, 3., 40., [(0., 1.), (20., 1.)], dt=.15)
    assert steer > .2 and info['feedforward'] > math.radians(30.)
    assert info['heading_error'] == 0.


def test_terminal_crossing_latches_stop_despite_heading_error():
    samples = [(i * .1, 0., 0., 0., None) for i in range(101)]
    result = terminal_state(10.2, .3, .3, .2, (10., 0., 0.), samples, 99, .5)
    assert result['stop'] and result['crossed']
    assert result['speed_limit'] < 1.


def test_endpoint_proximity_on_an_earlier_loop_does_not_stop_the_route():
    samples = [(0., 0., 0., 0., None), (8., 0., 0., 0., None), (8., 8., 90., 0., None), (0., 8., 180., 0., None), (0., .1, -90., 0., None)]
    result = terminal_state(0., 0., 0., 1., (0., .1, -90.), samples, 0, .5)
    assert not result['stop']


def test_steering_feedback_reduces_left_and_right_lateral_departure():
    for y in (-.2, .2):
        steer, _ = tracking_steer(0., y, 0., 1., [(0., 0., 0., 0., None)], 0, 3., 40., [(0., 1.)], dt=.15)
        assert y * steer < 0.


def test_ackermann_conversion_uses_track_width_to_reach_requested_curvature():
    rows = [(0., 0., 0., .2, None)]
    _, info = tracking_steer(0., 0., 0., 1., rows, 0, 3., 65., [(0., 1.)], dt=.15, track_width=2.7)
    inner = math.tan(info['wheel_angle'])
    actual_curvature = inner / (3. + 2.7 * inner / 2.)
    assert abs(actual_curvature - .2) < 1e-9


if __name__ == '__main__':
    for name, test in list(globals().items()):
        if name.startswith('test_'):
            test()
            print(name, 'PASS')
