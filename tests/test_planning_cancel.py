import json
import threading
from concurrent.futures import ThreadPoolExecutor
from fastapi.testclient import TestClient
from backend.app import create_app
from backend.config import ConsoleConfig

def test_stop_interrupts_planning_without_recording(tmp_path):
    app = create_app(tmp_path)
    session = app.state.session
    session.config = ConsoleConfig(mode='virtual')
    session.connection['connected'] = True
    entered, interrupted = threading.Event(), threading.Event()
    token = []
    def call(action, **kwargs):
        if action == 'start':
            token.append(kwargs['config']['planning_id'])
            entered.set()
            assert interrupted.wait(3)
            return {'status':'stopped','planning_cancelled':True}
        assert action == 'stop' and kwargs['cancel_planning_id'] == token[0]
        interrupted.set()
        return {'status':'stopped'}
    session.bridge.call = call
    client = TestClient(app)
    with ThreadPoolExecutor() as threads:
        start = threads.submit(client.post, '/api/command', json={'action':'start','record_data':True})
        assert entered.wait(2)
        assert client.get('/api/bootstrap').json()['status'] == 'preparing'
        assert client.post('/api/command', json={'action':'stop'}).status_code == 200
        assert start.result(timeout=2).json()['planning_cancelled']
    assert session.start_request is None and not session.run_records.listing()

def test_worker_hybrid_search_reacts_to_stop_message(monkeypatch):
    import io
    import sys
    from test_native_clock import adapter
    from backend.hybrid_astar import plan
    from backend.planning_cancel import check_cancelled
    from unittest.mock import Mock
    import backend.planning_map
    worker_module = adapter(monkeypatch)
    worker = worker_module.Worker()
    worker.world = object()
    worker.brake_all = Mock()
    def delayed(config, actors):
        monkeypatch.setattr(sys, 'stdin', io.StringIO(json.dumps({'action':'stop','cancel_planning_id':'example'})+'\n'))
        worker_module.reader()
        plan((0.,0.,0.),(6.,6.,0.),2.,35.)
        check_cancelled()
        raise AssertionError('planning continued after stop')
    worker.start = delayed
    result = worker.action({'action':'start','config':{'planning_id':'example'},'actors':[]})
    assert result['planning_cancelled'] and result['status']=='stopped'
    worker.brake_all.assert_called_once()
