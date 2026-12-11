import math
import time
from unittest.mock import Mock
from types import SimpleNamespace as NS

import pytest
from fastapi.testclient import TestClient

from backend.config import ConsoleConfig
from backend.synchronized import aligned_actor_specs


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
    {'pose_valid':False},{'online':False},{'pose_timestamp':97.9},{'pose_timestamp':101.},
    {'x':None},{'y':float('nan')},{'yaw':True}
])
def test_all_mocap_data_is_validated_before_spawning(bad):
    actors,fleet=fixtures(100.)
    fleet['vehicles'][2].update(bad)
    with pytest.raises(ValueError,match='Rcar3'):aligned_actor_specs(actors,fleet,now=100.)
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
        assert session.actors[2]['yaw']==pytest.approx(70.)


def test_missing_pose_leaves_existing_config_and_actors_untouched(tmp_path):
    from backend.app import create_app
    app=create_app(tmp_path);session=app.state.session;actors,fleet=fixtures()
    fleet['vehicles'][1]['pose_valid']=False;session.actors=actors;session.connection['connected']=True
    session.bridge.call=Mock();session.fleet.snapshot=Mock(return_value=fleet)
    with TestClient(app) as client:
        response=client.post('/api/config',json={'mode':'synchronized'})
        assert response.status_code==409
        assert 'Rcar2' in response.text
        assert session.config.mode=='virtual' and session.actors==actors
        session.bridge.call.assert_not_called()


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
