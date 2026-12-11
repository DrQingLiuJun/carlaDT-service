import csv
import json
import math
import time
import threading
from types import SimpleNamespace as NS

import pytest

from backend.coords import X_SCALE, mocap_to_map
from backend.run_records import RunRecords, FIELDS, tracking_error
from backend.record_figures import figure_bytes


@pytest.fixture(autouse=True)
def register_paper_fonts():
    from pathlib import Path
    from matplotlib import font_manager
    font_root = Path(__file__).resolve().parents[1] / 'frontend/public/fonts'
    for name in ('Arial.ttf', 'Arial-Bold.ttf'):
        path = font_root / name
        if path.is_file():
            font_manager.fontManager.addfont(str(path))


def observation():
    x, y, yaw = mocap_to_map(1., 2., .3)
    pose = dict(x=x, y=y, yaw=yaw, v=.1 * X_SCALE, forward_speed=.1 * X_SCALE, yaw_rate=.01)
    reference = dict(pose, x=x + .1 * X_SCALE)
    details = dict(reference=reference, desired_speed_m_s=.12 * X_SCALE, throttle=.2, brake=0., steer=.1, steering_command_rad=.15)
    snap = dict(frame=12, t=1., status='running', received_at=time.time(), virtual=pose, obstacles=[], vehicle_telemetry={'ego': details})
    physical = dict(id='Rcar1', online=True, pose_valid=True, pose_timestamp=time.time(), mocap_x=1.01, mocap_y=2., mocap_yaw=.31, v=.09)
    return snap, [physical]


def test_csv_fixed_schema_records_all_cars_in_common_frame_without_fabricating_missing_data(tmp_path):
    recorder = RunRecords(tmp_path)
    info = recorder.start(dict(mode='synchronized'), [])
    snapshot, fleet = observation()
    recorder.sample(snapshot, fleet, force=True)
    recorder.stop()
    with (tmp_path / info['id'] / 'telemetry.csv').open() as source:
        reader = csv.DictReader(source)
        rows = list(reader)
        assert reader.fieldnames == FIELDS
    assert len(rows) == 3 and [row['car'] for row in rows] == ['Rcar1', 'Rcar2', 'Rcar3']
    assert float(rows[0]['virtual_x_m']) == pytest.approx(1.)
    assert float(rows[0]['virtual_y_m']) == pytest.approx(2.)
    assert float(rows[0]['virtual_speed_m_s']) == pytest.approx(.1)
    assert float(rows[0]['virtual_desired_speed_m_s']) == pytest.approx(.12)
    assert float(rows[0]['physical_x_m']) == pytest.approx(1.01)
    assert rows[1]['physical_x_m'] == '' and rows[1]['virtual_throttle'] == ''
    assert rows[0]['physical_linear_command_m_s'] == ''
    assert float(rows[0]['physical_target_x_m']) == pytest.approx(1. - .0393 * math.cos(.3))
    assert float(rows[0]['physical_target_y_m']) == pytest.approx(2. - .0393 * math.sin(.3))
    assert float(rows[0]['physical_error_longitudinal_m']) == pytest.approx(.01 * math.cos(.3) + .0393)


def test_controller_commands_are_kept_separate_from_measured_speed(tmp_path):
    recorder = RunRecords(tmp_path)
    info = recorder.start(dict(mode='synchronized'), [])
    snapshot, fleet = observation()
    controller = dict(received_at=time.time(), status=dict(pose_valid=True, active=True, measured_speed=-.08, output=dict(linear=-.1, desired_linear=-.12, steer=.2, driver_steer=-.2, angular=.03)))
    recorder.sample(snapshot, fleet, {'Rcar1': controller}, force=True)
    recorder.stop()
    row = recorder.read(info['id'])[1][0]
    assert row['physical_speed_m_s'] == -.08
    assert row['physical_desired_speed_m_s'] == -.12
    assert row['physical_linear_command_m_s'] == -.1
    assert row['physical_steering_command_rad'] == .2


def test_stale_sources_and_previous_runs_are_blank_and_restarts_recover_csv(tmp_path):
    recorder = RunRecords(tmp_path)
    first = recorder.start(dict(mode='virtual'), [])
    snapshot, fleet = observation()
    snapshot['received_at'] -= 5.
    fleet[0]['pose_timestamp'] -= 5.
    recorder.sample(snapshot, fleet, force=True)
    recorder.stop()
    row = recorder.read(first['id'])[1][0]
    assert row['virtual_x_m'] is None and row['physical_x_m'] is None
    second = recorder.start(dict(mode='virtual'), [])
    recorder.sample(*observation(), force=True)
    recovered = RunRecords(tmp_path)
    assert recovered.read(second['id'])[0]['status'] == 'interrupted'
    assert recovered.read(first['id'])[0]['status'] == 'saved'
    recorder.stop()
    with pytest.raises(ValueError):
        recorder.folder('../../etc')


def test_error_heading_wraps_across_pi_and_signed_axes_are_correct():
    actual = dict(x_m=0., y_m=1., yaw_rad=-math.pi + .01)
    reference = dict(x_m=0., y_m=0., yaw_rad=math.pi - .01)
    error = tracking_error(actual, reference)
    assert abs(error['error_heading_rad'] - .02) < 1e-8
    assert error['error_lateral_m'] < -.99


def test_figures_are_vector_white_english_shared_axis_and_keep_missing_physical_blank(tmp_path):
    rows = [dict(time_s=index * .1, virtual_error_longitudinal_m=math.sin(index * .1) * .01, virtual_error_lateral_m=.02, virtual_error_heading_rad=.01) for index in range(30)]
    data = figure_bytes(rows, 'Rcar1', 'error', 'svg').decode()
    assert all(symbol in data for symbol in (r'$e_x\;(\mathrm{m})$', r'$e_y\;(\mathrm{m})$', r'$e_\theta\;(\mathrm{rad})$'))
    assert data.count(r'$t\;(\mathrm{s})$') == 1 and 'Arial' in data and '#ffffff' in data and '#1769b2' in data
    assert 'Cmmi10' in data or 'CMMI10' in data
    assert 'Missing: Physical' not in data
    assert figure_bytes(rows, 'Rcar1', 'error', 'pdf').startswith(b'%PDF-')
    assert figure_bytes(rows, 'Rcar1', 'speed', 'png').startswith(b'\x89PNG')


def test_trajectory_figure_contains_all_three_cars_and_three_data_categories():
    rows={}
    for index,car in enumerate(('Rcar1','Rcar2','Rcar3')):
        rows[car]=[dict(time_s=t*.1,**{prefix+'_'+key:value for prefix in ('reference','virtual','physical') for key,value in [('x_m',index+t*.01),('y_m',index+math.sin(t*.1))]}) for t in range(20)]
    svg=figure_bytes(rows,'all','pose','svg').decode()
    assert all(name in svg for name in ('Rcar1','Rcar2','Rcar3','Reference','Virtual','Physical',r'$X\;(\mathrm{m})$',r'$Y\;(\mathrm{m})$'))
    assert all(color in svg for color in ('#24833b','#1769b2','#dc7416'))
    assert r'$t\;(\mathrm{s})$' not in svg and svg.count('id="axes_')==1
    from xml.etree import ElementTree as ET
    element=ET.fromstring(svg)
    assert float(element.attrib['width'][:-2])/float(element.attrib['height'][:-2])==pytest.approx(4./3.)
    assert float(element.attrib['width'][:-2])/72.*2.54==pytest.approx(8.8)
    assert 'stroke-width: 1.1' in svg and 'stroke-width: 1.2' in svg


@pytest.mark.parametrize('source', ['virtual', 'physical'])
def test_speed_panels_plot_target_and_actual_from_selected_vehicle_only(source, monkeypatch):
    from matplotlib.figure import Figure
    rows = [dict(time_s=i * .1, virtual_desired_speed_m_s=.2, reference_yaw_rate_rad_s=.03, virtual_speed_m_s=.18, virtual_yaw_rate_rad_s=.025, physical_desired_speed_m_s=.17, physical_target_yaw_rate_rad_s=-.04, physical_speed_m_s=.15, physical_yaw_rate_rad_s=-.035, physical_angular_command_rad_s=99., physical_cmd_angular_z=88.) for i in range(10)]
    original = Figure.savefig
    def verify(figure, *args, **kwargs):
        assert len(figure.axes) == 2
        expected = ((.2, .18), (.03, .025)) if source == 'virtual' else ((.17, .15), (-.04, -.035))
        for axis, values in zip(figure.axes, expected):
            assert len(axis.lines) == 2
            for line, value in zip(axis.lines, values):
                assert list(line.get_ydata()) == pytest.approx([value] * len(rows))
            assert axis.yaxis.label.get_math_fontfamily() == 'cm'
        assert figure.axes[0].get_shared_x_axes().joined(*figure.axes)
        figure.canvas.draw()
        renderer = figure.canvas.get_renderer()
        for axis in figure.axes:
            bounds = axis.get_tightbbox(renderer)
            assert bounds.x0 >= 0 and bounds.y0 >= 0 and bounds.x1 <= figure.bbox.x1 and bounds.y1 <= figure.bbox.y1
        return original(figure, *args, **kwargs)
    monkeypatch.setattr(Figure, 'savefig', verify)
    svg = figure_bytes(rows, 'Rcar2', 'speed', speed_source=source).decode()
    assert all(label in svg for label in ('Desired linear speed', 'Actual linear speed', 'Desired angular speed', 'Actual angular speed'))


def test_missing_physical_speed_does_not_substitute_virtual_data():
    from backend.record_figures import speed_values
    rows = [dict(time_s=0., virtual_speed_m_s=.5, reference_yaw_rate_rad_s=.2, physical_cmd_angular_z=.8)]
    assert math.isnan(speed_values(rows, 'physical', 'speed_m_s')[1][0])
    assert math.isnan(speed_values(rows, 'physical', 'yaw_rate_rad_s', desired=True)[1][0])
    assert speed_values([dict(time_s=0., physical_target_speed_m_s=0.)], 'physical', 'speed_m_s', desired=True)[1] == [0.]


def test_all_car_csv_view_keeps_vehicle_identity_for_trajectory_overlays(tmp_path):
    recorder=RunRecords(tmp_path)
    info=recorder.start(dict(mode='virtual'),[])
    recorder.sample(*observation(),force=True)
    recorder.stop()
    _,rows=recorder.read(info['id'],'all')
    assert [row['car'] for row in rows]==['Rcar1','Rcar2','Rcar3']


def test_start_stop_command_creates_exactly_one_record_and_failed_start_is_marked(tmp_path, monkeypatch):
    from backend import opendrive
    monkeypatch.setattr(opendrive, 'local_map', lambda name='ZUT_Map_Ramp': {'name': name})
    from backend.app import create_app
    from fastapi.testclient import TestClient
    app = create_app(tmp_path)
    session = app.state.session
    session.connection['connected'] = True
    session.bridge.snapshot = dict(source='live', status='ready', t=0., frame=1, received_at=time.time(), virtual=None, physical=None, obstacles=[], control={})
    def call(action, **kwargs):
        if action == 'start':
            session.bridge.snapshot.update(status='running', received_at=time.time(), frame=2)
            return dict(status='running')
        if action == 'stop':
            session.bridge.snapshot.update(status='stopped')
            return dict(status='stopped')
        return {}
    monkeypatch.setattr(session.bridge, 'call', call)
    client = TestClient(app)
    assert client.post('/api/command', json=dict(action='start', record_data=False)).status_code == 200
    assert not session.run_records.active and session.run_records.listing() == []
    assert client.post('/api/command', json=dict(action='stop')).status_code == 200
    assert client.post('/api/command', json=dict(action='start')).status_code == 200
    assert session.run_records.active
    assert client.post('/api/command', json=dict(action='start')).status_code == 409
    assert session.run_records.active
    session.run_records.sample(session.snapshot(), [], force=True)
    assert client.post('/api/command', json=dict(action='stop')).status_code == 200
    listed = client.get('/api/run-records').json()['records']
    assert len(listed) == 1 and listed[0]['end_reason'] == 'user_stop'
    name = listed[0]['id']
    assert client.get('/api/run-records/' + name + '/csv').status_code == 200
    assert client.get('/api/run-records/' + name + '/data').json()['rows']
    assert client.get('/api/run-records/' + name + '/figure?group=error&format=svg').status_code == 200
    assert client.get('/api/run-records/' + name + '/figure?group=speed&speed_source=physical').status_code == 200
    assert client.get('/api/run-records/' + name + '/figure?group=speed&speed_source=invalid').status_code == 422
    import base64
    exported=client.get('/api/run-records/'+name+'/figure?group=error&format=pdf&download=true&encoded=true')
    assert exported.status_code==200 and base64.b64decode(exported.json()['data']).startswith(b'%PDF-')
    assert client.get('/api/run-records/' + name + '/figure?start=3&end=1').status_code == 422
    monkeypatch.setattr(session.bridge, 'call', lambda *_args, **_kwargs: (_ for _ in ()).throw(ValueError('planning failed')))
    assert client.post('/api/command', json=dict(action='start')).status_code == 409
    assert session.run_records.listing()[0]['status'] == 'failed'
