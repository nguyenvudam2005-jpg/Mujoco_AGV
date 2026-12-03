import importlib
import io
import json
from pathlib import Path
import sys
import zipfile


def test_five_cases_restart_and_check_run_evidence(monkeypatch, tmp_path):
    root = Path(__file__).resolve().parents[2]
    monkeypatch.syspath_prepend(str(root))
    monkeypatch.syspath_prepend(str(root / 'Tests/Automation'))
    suite = importlib.import_module('trajectory_suite')
    launcher = importlib.import_module('run_agv')
    monkeypatch.setattr(launcher, 'environment', lambda _: {})
    stopped = []
    monkeypatch.setattr(launcher, 'stop_group', lambda p: stopped.append(p))
    monkeypatch.setattr(suite, 'new_run', lambda _: tmp_path)
    class Process:
        def poll(self): return None
    monkeypatch.setattr(suite.subprocess, 'Popen', lambda *a, **k: Process())
    current = {'shape': None, 'step': 0}
    def request(path, body=None):
        if body and body.get('action') == 'start': current.update(shape=body['shape'], step=0)
        if 'export' in path:
            buffer = io.BytesIO()
            with zipfile.ZipFile(buffer, 'w') as archive:
                archive.writestr('summary.json', json.dumps({'run_id': current['shape'], 'entries': 2, 'dropped': 0}))
                archive.writestr('motor_pid.csv', 'error_rad_s,controller_encoder_gap_max_ms\n')
            return buffer.getvalue()
        return b'{}'
    def wait_state(predicate, duration, process):
        current['step'] += 1
        if current['step'] == 1:
            return {'connected': True, 'state': 'idle', 'pose': {'x': 0, 'y': 0, 'yaw': 0}}
        if current['step'] == 2: return {'state': 'running', 'run_id': current['shape']}
        return {'state': 'completed', 'run_id': current['shape'], 'results': {'sample_count': 1}}
    # Starting a new process resets the synthetic state before readiness is checked.
    def spawn(*args, **kwargs):
        current['step'] = 0
        return Process()
    def send(path, body=None):
        if body and body.get('action') == 'start': current['shape'] = body['shape']; return b'{}'
        return request(path, body)
    monkeypatch.setattr(suite.subprocess, 'Popen', spawn)
    monkeypatch.setattr(suite, 'request', send)
    monkeypatch.setattr(suite, 'wait_state', wait_state)
    assert suite.run_suite() == 0
    summary = json.loads((tmp_path / 'summary.json').read_text(encoding='utf-8'))
    assert [case['shape'] for case in summary['cases']] == ['line', 'square', 'rectangle', 'l', 'triangle']
    assert len(stopped) == 5


def test_cross_track_uses_geometry_not_distance_to_reference():
    root = Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(root / 'Tests/Automation'))
    suite = importlib.import_module('trajectory_suite')
    assert abs(suite.cross_track((0.5, 0.2), [(0, 0), (1, 0)]) - 0.2) < 1e-9
