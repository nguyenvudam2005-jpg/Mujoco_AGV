import importlib
import json
from pathlib import Path


def test_idle_connection_suite_runs_four_isolated_modes(monkeypatch, tmp_path):
    root = Path(__file__).resolve().parents[2]
    monkeypatch.syspath_prepend(str(root))
    monkeypatch.syspath_prepend(str(root / 'Tests/Automation'))
    suite = importlib.import_module('connection_test')
    launcher = importlib.import_module('run_agv')
    monkeypatch.setattr(launcher, 'environment', lambda _: {})
    stopped = []
    monkeypatch.setattr(launcher, 'stop_group', lambda process: stopped.append(process))
    monkeypatch.setattr(suite, 'new_run', lambda _: tmp_path)
    class Clock:
        value = 0.0
        def monotonic(self): return self.value
        def time(self): return self.value + 1000
        def sleep(self, seconds): self.value += seconds
    monkeypatch.setattr(suite, 'time', Clock())
    current = {'viewer': 'unknown'}
    class Process:
        def poll(self): return None
    def spawn(args, **_kwargs):
        current['viewer'] = 'headless' if '--headless' in args else 'ready'
        return Process()
    monkeypatch.setattr(suite.subprocess, 'Popen', spawn)
    def request(_path):
        return json.dumps({'connected': True, 'components': {'viewer': {'state': current['viewer']}},
                           'bridge_timing': {'physics_rate_hz': 500, 'real_time_factor': 1},
                           'motor_timing': {'controller_encoder_gap_max_ms': '10', 'controller_encoder_late_count': '0'},
                           'motor_state': 'stopped_zero_torque', 'encoder_rate_hz': 100, 'imu_age_s': 0.01}).encode()
    monkeypatch.setattr(suite, 'request', request)
    assert suite.run_connection_test() == 0
    result = json.loads((tmp_path / 'summary.json').read_text(encoding='utf-8'))
    assert [x['variant'] for x in result['variants']] == ['headless', 'viewer_5', 'viewer_10', 'viewer_20']
    assert all(x['samples'] >= 60 for x in result['variants'])
    assert len(stopped) == 4
