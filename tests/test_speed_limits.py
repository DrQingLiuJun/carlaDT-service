import pytest
from pydantic import ValidationError
from backend.config import ActorConfig, ConsoleConfig
from backend.speed_limits import MAX_MAP_SPEED_KMH, SPEED_SCALE, target_speed_m_s, validate_controller_speed


@pytest.mark.parametrize('value', [0.0, 0.1, 0.5, 1.0])
def test_three_cars_accept_physical_target_range_and_scaled_units(value):
    config = ConsoleConfig(speed_kmh=value * SPEED_SCALE)
    actors = [ActorConfig(id=key, x=0., y=0., speed_kmh=value * SPEED_SCALE).model_dump() for key in ('obstacle-1', 'obstacle-2')]
    for car in ('Rcar1', 'Rcar2', 'Rcar3'):
        assert target_speed_m_s(car, config.model_dump(), actors) == pytest.approx(value)
        assert validate_controller_speed(car, dict(max_speed=1., max_reference_speed=1.), config.model_dump(), actors) == pytest.approx(value)


@pytest.mark.parametrize('speed', [-.01, MAX_MAP_SPEED_KMH + .01, float('nan'), float('inf')])
def test_api_models_reject_invalid_target_speeds(speed):
    with pytest.raises(ValidationError):
        ConsoleConfig(speed_kmh=speed)
    with pytest.raises(ValidationError):
        ActorConfig(id='obstacle-1', x=0., y=0., speed_kmh=speed)


def test_sync_checks_each_cars_own_target_and_both_controller_limits():
    config = dict(speed_kmh=.1 * SPEED_SCALE)
    actors = [dict(id='obstacle-1', speed_kmh=.8 * SPEED_SCALE), dict(id='obstacle-2', speed_kmh=.4 * SPEED_SCALE)]
    assert validate_controller_speed('Rcar1', dict(max_speed=.2, max_reference_speed=.1), config, actors) == pytest.approx(.1)
    with pytest.raises(ValueError, match='Rcar2'):
        validate_controller_speed('Rcar2', dict(max_speed=1., max_reference_speed=.5), config, actors)
    with pytest.raises(ValueError, match='Rcar3'):
        validate_controller_speed('Rcar3', dict(max_speed=.3, max_reference_speed=1.), config, actors)


def test_stationary_actor_does_not_require_moving_reference_capacity():
    actors = [dict(id='obstacle-1', speed_kmh=SPEED_SCALE, behavior='stationary')]
    assert validate_controller_speed('Rcar2', dict(max_speed=.1), dict(speed_kmh=0.), actors) == 0.


@pytest.mark.parametrize('speed', [0., 1.])
def test_sync_start_accepts_three_independent_targets_without_real_commands(tmp_path, monkeypatch, speed):
    from unittest.mock import Mock
    import time
    from fastapi.testclient import TestClient
    from backend import opendrive
    monkeypatch.setattr(opendrive, 'local_map', lambda name='ZUT_Map_Ramp': {'name': name})
    from backend.app import create_app
    session_app = create_app(tmp_path)
    session = session_app.state.session
    session.connection['connected'] = True
    session.config = ConsoleConfig(mode='synchronized', speed_kmh=speed * SPEED_SCALE)
    session.actors = [ActorConfig(id=key, role='ego' if key=='ego' else 'obstacle', x=i*10., y=0., goal_x=i*10.+5., speed_kmh=speed*SPEED_SCALE).model_dump() for i,key in enumerate(('ego', 'obstacle-1', 'obstacle-2'))]
    fleet = dict(online=True, vehicles=[dict(id='Rcar'+str(i+1), online=True, pose_valid=True, pose_timestamp=time.time(), x=i*10., y=0., yaw=0.) for i in range(3)])
    session.fleet.snapshot = Mock(return_value=fleet)
    session.bridge.snapshot = dict(status='ready', virtual=None, obstacles=[])
    session.bridge.call = Mock(return_value=dict(status='running'))
    for car, tracker in session.trackers.items():
        tracker.preflight = Mock(return_value=dict(max_speed=1., max_reference_speed=1.))
        tracker.activate = Mock()
        tracker.stop = Mock()
    response = TestClient(session_app).post('/api/command', json=dict(action='start', record_data=False))
    assert response.status_code == 200, response.text
    assert session.bridge.call.call_args.args == ('start',)
    for tracker in session.trackers.values():
        if speed == 0.:
            tracker.activate.assert_not_called()
            tracker.stop.assert_called_once_with('target_speed_zero')
        else:
            tracker.activate.assert_called_once()
            tracker.stop.assert_not_called()


def test_zero_speed_virtual_cars_apply_brakes_without_running_trackers(monkeypatch):
    from types import SimpleNamespace as NS
    from unittest.mock import Mock
    import backend.planning_map
    from test_native_clock import adapter
    module = adapter(monkeypatch)
    module.carla.VehicleControl = lambda **values: NS(**values)
    monkeypatch.setattr(module, 'pose', lambda actor: dict(x=0., y=0., yaw=0., v=0.))
    worker = module.Worker()
    worker.config = dict(speed_kmh=0., arrival_distance=.5)
    worker.arrival_latched = set()
    controls = []
    worker.actors = {key:NS(is_alive=True, get_location=lambda:NS(x=0., y=0.), get_transform=lambda:NS(rotation=NS(yaw=0.)), apply_control=controls.append) for key in ('ego','obstacle-1','obstacle-2')}
    worker.specs = {key:dict(speed_kmh=0., goal_x=10., goal_y=0., goal_yaw=0., behavior='route') for key in worker.actors}
    worker.agents = {key:Mock() for key in worker.actors}
    worker.navigation_step()
    assert controls and all(control.brake == 1. for control in controls)
    for agent in worker.agents.values():
        agent.run_step.assert_not_called()
