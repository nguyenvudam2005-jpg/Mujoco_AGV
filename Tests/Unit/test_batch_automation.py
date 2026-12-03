import csv
import json
import hashlib
import os
from pathlib import Path
import subprocess
import sys

import pytest

PROJECT = Path(__file__).resolve().parents[2]
AUTOMATION = PROJECT / 'Tests/Automation'
sys.path.insert(0, str(AUTOMATION))
from metrics import analyze_case
from run_motor_pid import assess_colcon_log
import run_motor_pid
from common import watchdog_observed


def write_rows(path, rows):
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)


def test_test_result_does_not_hide_failures_or_skips(tmp_path):
    log = tmp_path / 'result.log'
    for text, expected in [('12 tests, 0 errors, 2 failures, 0 skipped', 'FAIL'),
                           ('12 tests, 0 errors, 0 failures, 1 skipped', 'PARTIAL'),
                           ('0 tests, 0 errors, 0 failures, 0 skipped', 'FAIL'),
                           ('12 tests, 0 errors, 0 failures, 0 skipped', 'PASS'),
                           ('missing summary', 'FAIL')]:
        log.write_text(text, encoding='utf-8')
        assert assess_colcon_log(log)[0] == expected


def test_watchdog_requires_transition_then_zero_torque():
    states = [{'state': 'encoder_timeout', '_observer_wall_monotonic_s': 2.0}]
    assert not watchdog_observed(states, [(1.9, [0.0] * 4)], 'encoder_timeout')
    assert not watchdog_observed(states, [(2.1, [0.1] * 4)], 'encoder_timeout')
    assert not watchdog_observed(states, [(2.1, [0.0] * 4)], 'command_timeout')
    assert watchdog_observed(states, [(2.1, [0.0] * 4)], 'encoder_timeout')


def test_pid_metrics_and_sequence_validation(tmp_path):
    wheels = ('fl', 'fr', 'rl', 'rr')
    pid, physics, events = [], [], []
    for index in range(301):
        t = index * 0.01
        p = {'pid_encoder_stamp_ns': str(round(t * 1e9)), 'pid_update_sequence': str(index),
             'pid_dt_ms': '10', 'encoder_age_ms': '2'}
        f = {'sim_time_s': str(t), 'robot_x_m': str(t * 0.1), 'robot_y_m': '0', 'yaw_rad': '0'}
        for wheel in wheels:
            p.update({f'{wheel}.limited_setpoint_rad_s': '3', f'{wheel}.measurement_rad_s': '2.95',
                      f'{wheel}.error_rad_s': '0.05', f'{wheel}.saturated': 'false'})
            f.update({f'{wheel}_wheel_velocity_rad_s': '2.95', f'{wheel}_commanded_torque_nm': '0.02',
                      f'{wheel}_actual_joint_actuator_torque_nm': '0.02'})
        pid.append(p); physics.append(f)
        event = {'name': [f'wheel_{w}_joint' for w in wheels], 'velocity': [2.95] * 4,
                 'stamp_ns': round(t * 1e9)}
        events.append({'wall_s': str(t), 'topic': 'encoder', 'sim_s': str(t), 'payload_json': json.dumps(event)})
    write_rows(tmp_path / 'physics.csv.pid.csv', pid)
    write_rows(tmp_path / 'physics.csv', physics)
    write_rows(tmp_path / 'events.csv', events)
    worker = {'motion_start_sim_s': 0, 'motion_end_sim_s': 3, 'motion_start_wall_s': 0, 'motion_end_wall_s': 3}
    result = analyze_case(tmp_path, worker)
    assert result['wheels']['fl']['rmse_rad_s'] == pytest.approx(0.05)
    assert result['pid_sequence_gaps'] == 0
    assert result['observed_wall_rates']['encoder']['hz'] == pytest.approx(100)
    assert (tmp_path / 'Plots.png').exists()
    pid[200]['pid_update_sequence'] = '999'
    write_rows(tmp_path / 'physics.csv.pid.csv', pid)
    with pytest.raises(ValueError, match='sequence'):
        analyze_case(tmp_path, worker)


def test_non_linux_generates_blocked_report(tmp_path):
    env = dict(os.environ, AGV_DEBUG_ROOT=str(tmp_path))
    code = ('import platform,sys; platform.system=lambda:"Windows"; '
            f'sys.path.insert(0,{str(AUTOMATION)!r}); '
            'import run_motor_pid; sys.exit(run_motor_pid.main())')
    proc = subprocess.run([sys.executable, '-c', code], env=env, text=True, capture_output=True)
    assert proc.returncode == 2, proc.stdout + proc.stderr
    reports = list(tmp_path.rglob('REPORT.md'))
    assert len(reports) == 1
    result = json.loads((reports[0].parent / 'summary.json').read_text(encoding='utf-8'))
    assert result['status'] == 'BLOCKED' and result['not_run'] == 48
    assert (reports[0].parent / 'checks.csv').exists()


def test_existing_evidence_requires_matching_hash_and_schema(tmp_path, monkeypatch):
    monkeypatch.setattr(run_motor_pid, 'DATA_ROOT', tmp_path)
    physics = tmp_path / 'a_500_100.csv'
    pid = tmp_path / 'a_500_100.csv.pid.csv'
    write_rows(physics, [{'sim_time_s': str(i * 0.002)} for i in range(501)])
    rows = []
    for i in range(101):
        row = {'pid_encoder_stamp_ns': str(i * 10_000_000), 'pid_update_sequence': str(i),
               'encoder_timeout': 'false', 'state': 'active'}
        for w in ('fl', 'fr', 'rl', 'rr'):
            row.update({f'{w}.limited_setpoint_rad_s': '3', f'{w}.measurement_rad_s': '2.95',
                        f'{w}.error_rad_s': '0.05'})
        rows.append(row)
    write_rows(pid, rows)
    file_hash = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    manifest = {'schema': 'agv-b45-evidence-v1', 'source_sha256': 'abc',
                'physics_sha256': file_hash(physics), 'pid_sha256': file_hash(pid),
                'physics_hz': 500, 'control_hz': 100, 'gains': {'kp': 0.02, 'ki': 0.025, 'kd': 0.0},
                'window_sim_s': [0.1, 0.9], 'setpoint_rad_s': [3, 3, 3, 3],
                'started_utc': '2026-12-03T00:00:00Z', 'mujoco_version': '4.0.1', 'ros_distro': 'jazzy'}
    Path(str(physics) + '.manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
    evidence = run_motor_pid.existing_evidence('abc', '4.0.1')
    assert evidence[0]['status'] == 'VALID_STRAIGHT_ONLY'
    assert evidence[0]['rmse_rad_s']['fl'] == pytest.approx(0.05)
    physics.write_text(physics.read_text(encoding='utf-8') + '\n', encoding='utf-8')
    assert run_motor_pid.existing_evidence('abc', '4.0.1')[0]['status'] == 'UNVERIFIED'
