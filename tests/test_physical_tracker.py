import math
import time
from unittest.mock import Mock

import pytest

from backend.coords import X_OFFSET, X_SCALE, mocap_to_map, map_to_body_mocap, rigid_to_center
from backend.physical_tracker import PhysicalTracker


@pytest.mark.parametrize('yaw',[-3.,-1.,0.,1.,3.])
def test_rigid_body_centre_ignores_heading_and_round_trips(yaw):
    mapped = mocap_to_map(3., .4, yaw)
    assert mapped[0] == pytest.approx(X_OFFSET + 3. * X_SCALE)
    assert mapped[:2] == pytest.approx(mocap_to_map(3., .4, 0.)[:2])
    assert map_to_body_mocap(*mapped) == pytest.approx((3., .4, yaw))


@pytest.mark.parametrize('car, yaw, expected', [
    ('Rcar1', math.pi / 2, (1., 2.0393)),
    ('Rcar2', 0., (1.049, 2.)),
    ('Rcar3', math.pi, (.9587, 2.)),
])
def test_body_offset_follows_heading_and_controller_inverse(car, yaw, expected):
    center = rigid_to_center(car, 1., 2., yaw)
    assert center == pytest.approx(expected)
    mapped = mocap_to_map(*center, yaw)
    assert map_to_body_mocap(*mapped, car=car) == pytest.approx((1., 2., yaw))


def test_reverse_reference_is_actual_virtual_pose_history_not_old_forward_plan():
    tracker=PhysicalTracker();tracker.request=Mock(side_effect=lambda path,data=None:dict(active=True,run_id=data['run_id']) if data else {})
    tracker.activate('resetting')
    for frame,x in enumerate((3.,2.99,2.98)):
        mx,my,myaw=mocap_to_map(*rigid_to_center('Rcar1', x, .4, 0.), 0.)
        tracker.observe(dict(status='resetting',frame=frame,virtual=dict(x=mx,y=my,yaw=myaw,v=.775)))
    packet=tracker.packet()
    assert packet['valid'] and packet['direction']==-1
    assert [p[0] for p in packet['reference']]==pytest.approx([3.,2.99,2.98])
    assert packet['target']['speed']==pytest.approx(.05)


def test_stop_disables_target_before_blocking_network_stop_request():
    tracker=PhysicalTracker();tracker.enabled=True
    def stop(path,data):
        assert not tracker.packet()['enabled']
        assert path=='/stop'
        return dict(active=False,output=dict(linear=0.))
    tracker.request=stop
    tracker.stop()
    assert not tracker.enabled


def test_controller_fault_stops_the_session_and_does_not_autorearm():
    tracker=PhysicalTracker();tracker.enabled=True;tracker.started=time.monotonic();tracker.run_id='old';tracker.health_at=0.
    tracker.request=Mock(return_value=dict(run_id='old',active=False,fault=True,reason='mocap_timeout'))
    assert 'mocap_timeout' in tracker.check()


def test_frozen_virtual_stream_expires_even_when_server_endpoint_responds():
    tracker=PhysicalTracker();tracker.enabled=True;tracker.target=dict(x=3.,y=.4,yaw=0.,speed=.1)
    tracker.received=time.monotonic()-1.9
    assert tracker.packet()['valid']
    tracker.received=time.monotonic()-2.1
    assert not tracker.packet()['valid']


def test_stop_button_stops_physical_before_carla_rpc(tmp_path):
    from fastapi.testclient import TestClient
    from backend.app import create_app
    from backend.config import ConsoleConfig
    app=create_app(tmp_path);s=app.state.session;s.config=ConsoleConfig(mode='synchronized')
    order=[];s.physical_tracker.enabled=True
    s.physical_tracker.request=lambda path,data:order.append('physical_zero') or dict(active=False,output=dict(linear=0.))
    s.bridge.call=lambda action,**kwargs:order.append('virtual_'+action) or dict(status='stopped')
    client=TestClient(app)
    response=client.post('/api/command',json={'action':'stop'})
    assert response.status_code==200,response.text
    assert order==['physical_zero','virtual_stop']
    assert not s.physical_tracker.enabled


def test_no_local_mocap_rejects_start_before_any_virtual_vehicle_moves(tmp_path):
    from fastapi.testclient import TestClient
    from backend.app import create_app
    from backend.config import ConsoleConfig
    app=create_app(tmp_path);s=app.state.session;s.config=ConsoleConfig(mode='synchronized')
    s.fleet.snapshot=Mock(return_value=dict(online=True, vehicles=[dict(id='Rcar1', online=True)]))
    s.physical_tracker.request=Mock(return_value=dict(car='Rcar1',pose_valid=False))
    s.bridge.call=Mock()
    response=TestClient(app).post('/api/command',json={'action':'start'})
    assert response.status_code==409
    s.bridge.call.assert_not_called()


def test_stop_cancels_a_start_which_is_still_waiting_for_trajectory_planning():
    tracker=PhysicalTracker();ticket=tracker.reserve();tracker.disable('console_stop')
    tracker.request=Mock()
    with pytest.raises(ValueError,match='取消'):tracker.activate('running',ticket=ticket)
    tracker.request.assert_not_called()


@pytest.mark.parametrize('direction',[1,-1])
def test_feedforward_uses_signed_actor_speed_and_converts_angular_handedness(direction):
    tracker=PhysicalTracker();tracker.enabled=True;tracker.phase='running' if direction>0 else 'resetting'
    mx,my,myaw=mocap_to_map(3.,.4,.2)
    tracker.observe(dict(status=tracker.phase,frame=100,virtual=dict(x=mx,y=my,yaw=myaw,v=1.55,forward_speed=direction*1.55,yaw_rate=-.25)))
    packet=tracker.packet();target=packet['target']
    assert packet['feedforward_version']==1 and target['velocity_source']=='carla_actor'
    assert target['ref_vx']==pytest.approx(direction*.1)
    assert target['ref_vth']==pytest.approx(.25)


def test_final_target_zeroes_both_velocity_feedforwards():
    tracker=PhysicalTracker();tracker.enabled=True
    tracker.observe(dict(status='completed',frame=1,virtual=dict(x=0.,y=0.,yaw=0.,v=.1,forward_speed=.1,yaw_rate=.2)))
    packet=tracker.packet()
    assert packet['final'] and packet['target']['ref_vx']==0. and packet['target']['ref_vth']==0.


def test_missing_or_invalid_velocity_cannot_be_advertised_as_feedforward():
    for data in ({},dict(forward_speed=1.,yaw_rate=float('nan')),dict(forward_speed=True,yaw_rate=0.)):
        tracker=PhysicalTracker();tracker.enabled=True
        tracker.observe(dict(status='running',frame=1,virtual=dict(x=0.,y=0.,yaw=0.,v=1.,**data)))
        packet=tracker.packet()
        assert packet['feedforward_version']==0 and 'ref_vth' not in packet['target']
