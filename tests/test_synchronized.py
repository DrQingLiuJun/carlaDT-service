import json
import math
import time
from unittest.mock import Mock
from types import SimpleNamespace as NS

import pytest
from fastapi.testclient import TestClient

from backend.config import ConsoleConfig
from backend.synchronized import aligned_actor_specs, mocap_actor_drafts


def fixtures(now=None):
    now=time.time() if now is None else now
    actors=[dict(id=key,role='ego' if key=='ego' else 'obstacle',x=99.,y=88.,yaw=45.,z=.5,
                 goal_x=20.,goal_y=10.,goal_yaw=12.,blueprint='vehicle.haut.car2',speed_kmh=5.,behavior='route')
            for key in ('ego','obstacle-1','obstacle-2')]
    fleet={'online':True,'vehicles':[dict(id='Rcar'+str(i+1),online=True,pose_valid=True,pose_timestamp=now,
                           x=-10.+i*10.,y=5.+i,yaw=math.radians(30.+i*20.)) for i in range(3)]}
    return actors,fleet


def test_synchronized_config_accepts_the_mode():
    assert ConsoleConfig(mode='synchronized').mode=='synchronized'


def test_spawn_mapping_uses_mocap_and_keeps_goals_and_source_config():
    actors,fleet=fixtures(100.)
    aligned=aligned_actor_specs(list(reversed(actors)),fleet,now=100.)
    assert [(a['id'],a['x'],a['y'],round(a['yaw'])) for a in aligned]==[
        ('obstacle-2',10.,7.,70),('obstacle-1',0.,6.,50),('ego',-10.,5.,30)]
    assert all(a['goal_x']==20. and a['goal_yaw']==12. for a in aligned)
    assert actors[0]['x']==99.


@pytest.mark.parametrize('bad',[
    {'pose_valid':False},{'pose_timestamp':97.9},{'pose_timestamp':101.},
    {'x':None},{'y':float('nan')},{'yaw':True}
])
def test_all_mocap_data_is_validated_before_spawning(bad):
    actors,fleet=fixtures(100.)
    fleet['vehicles'][2].update(bad)
    assert [a['id'] for a in aligned_actor_specs(actors,fleet,now=100.)]==['ego','obstacle-1']
    assert actors[0]['x']==99.


def test_config_switch_rebuilds_before_publishing_synchronized_mode(tmp_path):
    from backend.app import create_app
    app=create_app(tmp_path);session=app.state.session;actors,fleet=fixtures()
    session.actors=actors;session.connection['connected']=True
    session.bridge.call=Mock(return_value={'status':'ready'});session.fleet.snapshot=Mock(return_value=fleet)
    with TestClient(app) as client:
        response=client.post('/api/config',json={'mode':'synchronized'})
        assert response.status_code==200,response.text
        kwargs=session.bridge.call.call_args.kwargs
        assert session.bridge.call.call_args.args==('rebuild',)
        assert kwargs['config']['mode']=='synchronized'
        assert kwargs['actors'][0]['x']==-10.
        assert session.config.mode=='synchronized'
        assert session.actors == kwargs['actors']
        assert session.actors[2]['yaw'] == pytest.approx(70.)
        assert json.loads((tmp_path/'scene.json').read_text()) == session.actors


def test_physical_mode_updates_starts_without_rebuilding_carla(tmp_path):
    from backend.app import create_app
    app = create_app(tmp_path)
    session = app.state.session
    session.actors, fleet = fixtures()
    authored = [dict(actor) for actor in session.actors]
    fleet['vehicles'][1]['pose_timestamp'] -= 5.
    session.fleet.snapshot = Mock(return_value=fleet)
    session.bridge.call = Mock()
    response = TestClient(app).post('/api/config', json={'mode': 'physical'})
    assert response.status_code == 200, response.text
    assert session.config.mode == 'physical'
    assert session.actors[0]['x'] == -10.
    assert session.actors[0]['yaw'] == pytest.approx(30.)
    assert session.actors[0]['goal_x'] == authored[0]['goal_x']
    assert session.actors[1] == authored[1]
    assert json.loads((tmp_path/'scene.json').read_text()) == session.actors
    session.bridge.call.assert_not_called()


def test_sync_spawn_all_saves_the_same_starts_used_for_spawning(tmp_path):
    from backend.app import create_app
    app = create_app(tmp_path)
    session = app.state.session
    actors, fleet = fixtures()
    fleet['vehicles'][1]['pose_valid'] = False
    session.config = ConsoleConfig(mode='synchronized')
    session.connection['connected'] = True
    session.fleet.snapshot = Mock(return_value=fleet)
    session.bridge.call = Mock(return_value={'status': 'ready'})
    actors[0].update(goal_x=32., goal_y=-4., goal_yaw=17., speed_kmh=4.)
    response = TestClient(app).post('/api/actors/spawn-all', json=actors)
    assert response.status_code == 200, response.text
    spawned = session.bridge.call.call_args.kwargs['actors']
    assert [actor['id'] for actor in spawned] == ['ego', 'obstacle-2']
    assert spawned[0]['x'] == -10.
    assert session.actors == [spawned[0], {**actors[1], 'start_delay_s': 0.0, 'goals': [dict(id='target-1', x=20., y=10., yaw=12.)]}, spawned[1]]
    assert (spawned[0]['goal_x'], spawned[0]['goal_y'], spawned[0]['goal_yaw'], spawned[0]['speed_kmh']) == (32., -4., 17., 4.)
    assert json.loads((tmp_path/'scene.json').read_text()) == session.actors


def test_missing_pose_leaves_existing_config_and_actors_untouched(tmp_path):
    from backend.app import create_app
    app=create_app(tmp_path);session=app.state.session;actors,fleet=fixtures()
    for vehicle in fleet['vehicles']:vehicle['pose_valid']=False
    session.actors=actors;session.connection['connected']=True
    session.bridge.call=Mock();session.fleet.snapshot=Mock(return_value=fleet)
    with TestClient(app) as client:
        response=client.post('/api/config',json={'mode':'synchronized'})
        assert response.status_code==409
        assert '实时动捕位姿' in response.text
        assert session.config.mode=='virtual' and session.actors==actors
        session.bridge.call.assert_not_called()


def test_new_mocap_vehicles_get_editable_scene_actors():
    actors, fleet = fixtures(100.)
    base = dict(fleet['vehicles'][0], online=False)
    fleet['vehicles'] += [dict(base, id='Rcar4'), dict(base, id='Rcar5', x=70.), dict(id='Rcar6', registered=True)]
    drafts = mocap_actor_drafts(actors, fleet, now=100.)
    assert [row['id'] for row in drafts] == ['Rcar4', 'Rcar5', 'Rcar6']
    assert all(row['speed_kmh'] == 0 for row in drafts)
    edit = dict(drafts[0], blueprint='vehicle.audi.tt', x=333., goal_x=123., speed_kmh=2.)
    generated = aligned_actor_specs([*actors, edit], fleet, now=100., include_detected=True)
    assert [row['id'] for row in generated[-2:]] == ['Rcar4', 'Rcar5']
    assert generated[-2]['x'] == base['x']
    assert generated[-2]['goal_x'] == 123.
    assert generated[-2]['blueprint'] == 'vehicle.audi.tt'
    assert generated[-2]['speed_kmh'] == 2.


def test_synchronized_snapshot_keeps_virtual_and_live_physical(tmp_path):
    from backend.app import create_app
    session=create_app(tmp_path).state.session
    session.config=ConsoleConfig(mode='synchronized');session.connection['connected']=True
    virtual=dict(x=8.,y=9.,yaw=.3);session.bridge.snapshot=dict(virtual=virtual,status='ready')
    _,fleet=fixtures();session.fleet.snapshot=Mock(return_value=fleet)
    result=session.snapshot()
    assert result['virtual']==virtual and result['physical']['id']=='Rcar1'
    assert len(result['physical_fleet'])==3


def test_no_physical_drive_command_is_sent_on_mode_selection(tmp_path):
    from backend.app import create_app
    app=create_app(tmp_path);s=app.state.session;s.actors,fleet=fixtures();s.connection['connected']=True
    s.bridge.call=Mock(return_value={'status':'ready'});s.fleet.snapshot=Mock(return_value=fleet);s.fleet.drive=Mock()
    with TestClient(app) as client:
        assert client.post('/api/config',json={'mode':'synchronized'}).status_code==200
        s.fleet.drive.assert_not_called()
