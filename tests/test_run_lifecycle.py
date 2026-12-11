import asyncio
import time
from unittest.mock import Mock

from fastapi.testclient import TestClient

from backend.app import create_app
from backend.config import ConsoleConfig
from backend.physical_tracker import PhysicalTracker


def test_stop_recording_only_saves_selected_active_run(tmp_path):
    app = create_app(tmp_path)
    session = app.state.session
    session.status = 'running'
    session.config = ConsoleConfig(mode='physical')
    session.bridge.call = Mock()
    session.fleet.snapshot = Mock(return_value={'vehicles': [], 'online': False})
    active = session.run_records.start(session.config.model_dump(), [])
    client = TestClient(app)
    stale = client.post('/api/run-records/stop', json={'id': 'old-run'})
    assert stale.json()['active']['id'] == active['id']
    saved = client.post('/api/run-records/stop', json={'id': active['id']})
    assert saved.status_code == 200
    assert saved.json()['record']['end_reason'] == 'recording_stopped'
    assert saved.json()['active'] is None
    assert session.state()['status'] == 'running'
    assert session.run_records.listing()[0]['status'] == 'saved'
    session.bridge.call.assert_not_called()


def test_stop_command_finalizes_record_even_when_bridge_fails(tmp_path):
    app = create_app(tmp_path)
    session = app.state.session
    session.bridge.call = Mock(side_effect=ValueError('bridge failed'))
    session.fleet.snapshot = Mock(return_value={'vehicles': [], 'online': False})
    session.run_records.start(session.config.model_dump(), [])
    response = TestClient(app).post('/api/command', json={'action': 'stop'})
    assert response.status_code == 409
    assert not session.run_records.active
    assert session.run_records.listing()[0]['end_reason'] == 'user_stop'


def test_controller_safety_stop_finalizes_record(tmp_path):
    session = create_app(tmp_path).state.session
    session.config = ConsoleConfig(mode='synchronized')
    session.fleet.snapshot = Mock(return_value={'vehicles': [], 'online': False})
    session.bridge.call = Mock(return_value={})
    session.run_records.start(session.config.model_dump(), [])
    tracker = session.trackers['Rcar2']
    tracker.enabled = True
    tracker.check = Mock(return_value='Rcar2 target timeout')
    for participant in session.trackers.values():
        participant.request = Mock(return_value={'active': False, 'output': {}})

    async def run_watchdog():
        task = asyncio.create_task(session.watch_tracking())
        try:
            deadline = time.monotonic() + 2
            while not session.bridge.call.called and time.monotonic() < deadline:
                await asyncio.sleep(.02)
        finally:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)

    asyncio.run(run_watchdog())
    session.bridge.call.assert_called_once_with('stop', timeout=3)
    assert not session.run_records.active
    assert session.run_records.listing()[0]['end_detail'] == 'Rcar2 target timeout'
    tracker.request.assert_called_once()
    assert not tracker.enabled


def test_status_timeout_can_recover_but_repeated_failure_stops():
    tracker = PhysicalTracker(car='Rcar2')
    tracker.enabled, tracker.run_id, tracker.started = True, 'run-abc', time.monotonic()
    tracker.request = Mock(side_effect=[TimeoutError(), {'active': True, 'run_id': tracker.run_id}, TimeoutError(), TimeoutError(), TimeoutError()])
    for _ in range(4):
        tracker.health_at = tracker.status_sample_at = 0.0
        assert tracker.check() is None
    tracker.health_at = tracker.status_sample_at = 0.0
    assert '连续 3 次' in tracker.check()
