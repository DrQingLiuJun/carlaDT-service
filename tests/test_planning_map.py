import copy
import hashlib

import pytest
from shapely.geometry import Point,box,mapping,shape
from shapely.prepared import prep

from backend.planning_map import PlanningMapStore,load_region,region,validate_swept_region
from backend.maneuver_route import Roadmap


def seed():
    return dict(map_name='test',map_hash=hashlib.sha256(b'test-map').hexdigest(),bounds=[0.,0.,20.,10.],surface=mapping(box(0.,2.,20.,8.)))


def obstacle(identifier,polygon):
    return dict(id=identifier,name=identifier,geometry=mapping(polygon))


def test_default_is_exact_complement_and_persists_across_store_restart(tmp_path):
    store=PlanningMapStore(tmp_path)
    document=store.initialize(seed())
    surface=shape(document['drivable'])
    assert surface.area==pytest.approx(120.)
    assert document['free_area']+document['obstacle_area']==pytest.approx(200.)
    assert surface.intersection(box(0.,0.,20.,2.)).area==0.
    assert PlanningMapStore(tmp_path).initialize(seed())==document


def test_replacing_obstacles_updates_complement_and_keeps_holes(tmp_path):
    store=PlanningMapStore(tmp_path)
    document=store.initialize(seed())
    polygon=box(1.,1.,8.,9.)
    polygon=polygon.difference(box(3.,3.,6.,7.))
    result=store.save(dict(map_hash=document['map_hash'],revision=0,obstacles=[obstacle('edited',polygon)]),document)
    assert region(result).covers(Point(4.,4.))
    assert not region(result).covers(Point(2.,2.))
    assert region(result).covers(Point(12.,1.))
    assert result['revision']==1


@pytest.mark.parametrize('polygon',[{'type':'Polygon','coordinates':[[[1,1],[5,5],[1,5],[5,1],[1,1]]]},{'type':'Polygon','coordinates':[[[1,1],[22,1],[22,2],[1,1]]]},{'type':'Polygon','coordinates':[[[1,1],[2,1],[2,2]]]}])
def test_invalid_edit_does_not_change_saved_map(tmp_path,polygon):
    store=PlanningMapStore(tmp_path)
    document=store.initialize(seed())
    before=store.path(document['map_hash']).read_bytes()
    with pytest.raises(ValueError):
        store.save(dict(map_hash=document['map_hash'],revision=0,obstacles=[dict(id='bad',name='bad',geometry=polygon)]),document)
    assert store.path(document['map_hash']).read_bytes()==before


def test_stale_editor_cannot_overwrite_newer_obstacle_map(tmp_path):
    store=PlanningMapStore(tmp_path)
    document=store.initialize(seed())
    payload=dict(map_hash=document['map_hash'],revision=0,obstacles=[])
    store.save(payload,document)
    with pytest.raises(ValueError,match='重新载入'):
        store.save(payload,document)


def test_full_body_and_swept_edges_use_the_edited_obstacle_map(tmp_path):
    store=PlanningMapStore(tmp_path)
    document=store.initialize(seed())
    saved=store.save(dict(map_hash=document['map_hash'],revision=0,obstacles=[obstacle('barrier',box(5.,4.,5.01,6.))]),document)
    roadmap=Roadmap.__new__(Roadmap)
    roadmap.width,roadmap.length,roadmap.offset=.2,.2,0.
    roadmap.surface=prep(region(saved))
    roadmap.locate=lambda *_:None
    assert roadmap.free(12.,1.,0.)
    assert not roadmap.free(5.,5.,0.)
    with pytest.raises(ValueError,match='扫掠'):
        validate_swept_region([(4.,5.,0.),(6.,5.,0.)],region(saved),.2,.2)


def test_runtime_loader_reads_same_geometry_and_reset_creates_new_revision(tmp_path):
    class Map:
        def to_opendrive(self):
            return 'test-map'
    store=PlanningMapStore(tmp_path)
    document=store.initialize(seed())
    saved=store.save(dict(map_hash=document['map_hash'],revision=0,obstacles=[]),document)
    actual,revision=load_region(tmp_path,Map())
    assert actual.equals(shape(saved['drivable'])) and revision==1
    restored=store.save(dict(map_hash=saved['map_hash'],revision=1),saved,reset=True)
    assert restored['revision']==2 and shape(restored['drivable']).area==pytest.approx(120.)


def test_api_rejects_running_edits_and_preserves_document_after_bad_polygon(tmp_path,monkeypatch):
    from fastapi.testclient import TestClient
    from backend.app import create_app
    app=create_app(tmp_path)
    session=app.state.session
    session.connection['connected']=True
    session.map={'name':'test'}
    monkeypatch.setattr(session.bridge,'call',lambda action,**kwargs:seed())
    with TestClient(app) as client:
        first=client.get('/api/planning-map')
        assert first.status_code==200
        document=first.json()
        payload=dict(map_hash=document['map_hash'],revision=document['revision'],obstacles=[])
        session.bridge.snapshot=dict(source='live',status='running',t=0,frame=0,virtual=None,physical=None,obstacles=[],error=None,control={})
        assert client.post('/api/planning-map',json=payload).status_code==409
        session.bridge.snapshot['status']='stopped'
        response=client.post('/api/planning-map',json=payload)
        assert response.status_code==200 and response.json()['free_area']==pytest.approx(200.)
        assert client.post('/api/planning-map',json=payload).status_code==422
