import math
import threading
import time
from collections import deque
from pathlib import Path
import importlib.util

import pytest

from backend.fleet import FleetSource, NAMES, resource_values, update_speed


def test_speed_uses_mocap_metres_over_time_and_suppresses_static_jitter():
    history = deque(maxlen=8)
    for index in range(6):
        speed = update_speed(history, dict(t=100. + index * .2, x=2. + .12 * index * .2, y=3.))
    assert speed == pytest.approx(.12)
    for index in range(10):
        speed = update_speed(history, dict(t=102. + index * .2, x=3. + index % 2 * .0001, y=4.))
    assert speed == 0.


def test_speed_resets_on_pose_loss_or_clock_reset_instead_of_emitting_a_spike():
    history = deque([(10., 0., 0.), (10.2, 1., 0.)], maxlen=8)
    assert update_speed(history, dict(t=2., x=100., y=0.)) is None
    assert len(history) == 1
    assert update_speed(history, dict(t=2.2, x=None, y=0.)) is None
    assert not history


def test_resource_values_reject_stale_samples_and_preserve_unknown_metrics():
    assert resource_values(dict(t=10., cpu=25.), 17.) is None
    values = resource_values(dict(t=10., cpu=128., gpu=float('nan'), disk_used=-1., memory_percent=True), 11.)
    assert values['cpu'] == 100.
    assert values['gpu'] is None and values['disk_used'] is None and values['memory_percent'] is None


def test_fleet_snapshot_joins_each_vehicles_resources_and_speed_without_changing_map_coordinates():
    now = time.time()
    fleet = FleetSource.__new__(FleetSource)
    fleet.lock = threading.Lock()
    fleet.vehicles = {name: dict(t=now, x=1., y=2., yaw=.2, battery=54.) for name in NAMES}
    fleet.online, fleet.error, fleet.url = True, None, 'test'
    fleet.ping = {name: now for name in NAMES}
    fleet.hosts = {name: 'test' for name in NAMES}
    fleet.resource_samples = {name: dict(t=now, cpu=index + 10., gpu=0.) for index, name in enumerate(NAMES)}
    fleet.speeds = {name: .1 * (index + 1) for index, name in enumerate(NAMES)}
    rows = fleet.snapshot()['vehicles']
    assert [row['resources']['cpu'] for row in rows] == [10., 11., 12.]
    assert [row['v'] for row in rows] == pytest.approx([.1, .2, .3])
    assert all(row['mocap_x'] == 1. and row['mocap_y'] == 2. for row in rows)
    assert [row['mocap_center_x'] for row in rows] == pytest.approx(
        [1. + offset * math.cos(.2) for offset in (.0393, .049, .0413)])
    assert [row['mocap_center_y'] for row in rows] == pytest.approx(
        [2. + offset * math.sin(.2) for offset in (.0393, .049, .0413)])
    fleet.ping['Rcar2'] = 0.
    assert fleet.snapshot()['vehicles'][1]['resources'] is None


def test_gc8000_reports_zero_load_and_keeps_missing_sample_unknown():
    path = Path(__file__).resolve().parents[1] / 'vehicle_agent/vehicle_resource_monitor.py'
    spec = importlib.util.spec_from_file_location('vehicle_resources', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.gpu_utilization('core : 0\nload : 0%\n') == 0.
    assert module.gpu_utilization('core : 0\nload : 30%\ncore : 1\nload : 50%') == 40.
    assert module.gpu_utilization('') is None
