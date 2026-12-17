import math
from types import SimpleNamespace

import pytest
import backend.planning_map

from backend.navigation_limits import corner_speed_kmh, curvature_for_steering, steering_for_curvature
from test_native_clock import adapter


def test_all_zero_speed_skips_map_and_goal_access(monkeypatch):
    module = adapter(monkeypatch)
    worker = module.Worker()
    worker.config = dict(mode='virtual', speed_kmh=0.0)
    worker.actors = {key: SimpleNamespace(is_alive=True) for key in ('ego', 'obstacle-1', 'obstacle-2', 'Rcar4')}
    worker.specs = {key: dict(role='obstacle', speed_kmh=0.0, behavior='route') for key in worker.actors}
    worker.specs['ego'].update(role='ego', speed_kmh=21.6)
    worker.world = SimpleNamespace(get_map=lambda: pytest.fail('zero speed must skip map loading'))
    worker.prepare_agents()
    assert worker.parked == set(worker.actors)
    assert worker.routes == worker.planned_goals == {}


def test_corner_speed_accounts_for_inner_wheel_limit_in_both_directions():
    for curvature in (-.21, .21):
        inner = steering_for_curvature(curvature, 3.0, 2.5)
        assert curvature_for_steering(inner, 3.0, 2.5) == pytest.approx(curvature)
        assert corner_speed_kmh(curvature, 3.0, 35.0, [(0., 1.)], 2.5) == 0.0
        assert corner_speed_kmh(curvature, 3.0, math.degrees(abs(inner)) + 2., [(0., 1.)], 2.5) > 0.0
