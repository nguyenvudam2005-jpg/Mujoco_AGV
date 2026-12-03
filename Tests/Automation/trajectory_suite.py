"""Five isolated headless smoke runs; completion is not physical acceptance."""
import csv
import json
import io
import math
import shutil
import subprocess
import time
import zipfile
from pathlib import Path

from common import ROOT, VENV_PYTHON, new_run
from master_tests import request, wait_state


def cross_track(point, polyline):
    distances = []
    for a, b in zip(polyline[:-1], polyline[1:]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        denom = dx*dx + dy*dy
        if denom == 0: continue
        t = max(0.0, min(1.0, ((point[0]-a[0])*dx + (point[1]-a[1])*dy) / denom))
        distances.append(math.hypot(point[0] - a[0] - t*dx, point[1] - a[1] - t*dy))
    return min(distances) if distances else None


def evidence_metrics(case_dir, points):
    result = {'physical_accuracy': 'NOT_EVALUATED', 'cross_track_rmse_m': None,
              'max_yaw_error_rad': None, 'wheel_pid_rmse_rad_s': None,
              'controller_encoder_gap_max_ms': None, 'waypoints_reached': None}
    path = case_dir / 'tracking.csv'
    if path.is_file():
        with path.open(encoding='utf-8', newline='') as stream: rows = list(csv.DictReader(stream))
        lateral = [cross_track((float(r['truth_x']), float(r['truth_y'])), points) for r in rows]
        lateral = [x for x in lateral if x is not None]
        yaw = [abs(float(r['yaw_error_rad'])) for r in rows]
        if lateral: result['cross_track_rmse_m'] = math.sqrt(sum(x*x for x in lateral)/len(lateral))
        if yaw: result['max_yaw_error_rad'] = max(yaw)
    with zipfile.ZipFile(case_dir / 'serial.zip') as archive:
        with archive.open('motor_pid.csv') as file:
            rows = list(csv.DictReader(io.TextIOWrapper(file, encoding='utf-8-sig', newline='')))
        errors = [float(r['error_rad_s']) for r in rows if r.get('error_rad_s')]
        if errors: result['wheel_pid_rmse_rad_s'] = math.sqrt(sum(x*x for x in errors)/len(errors))
        gaps = [float(r['controller_encoder_gap_max_ms']) for r in rows if r.get('controller_encoder_gap_max_ms')]
        if gaps: result['controller_encoder_gap_max_ms'] = max(gaps)
    return result


def run_suite(viewer=False, viewer_fps=20):
    from run_agv import environment, stop_group
    out = new_run('TrajectorySuite')
    cases = []
    shapes = ('line', 'square', 'rectangle', 'l', 'triangle')
    try:
        env = environment(True)
        for shape in shapes:
            case_dir = out / shape; case_dir.mkdir()
            case = {'shape': shape, 'status': 'FAIL', 'reason': None, 'run_id': None}
            process = None; reset_verified = False
            with (case_dir / 'demo.log').open('w', encoding='utf-8') as log:
                try:
                    demo_args = [str(VENV_PYTHON), str(ROOT / 'run_agv.py'), '--mode', 'demo']
                    demo_args.extend(['--viewer-fps', str(viewer_fps)] if viewer else ['--headless'])
                    process = subprocess.Popen(demo_args,
                                               env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                    initial = wait_state(lambda s: s.get('connected') is True and s.get('state') == 'idle', 80, process)
                    pose = initial.get('pose') or {}
                    if any(abs(float(pose.get(k, 999))) > 0.1 for k in ('x', 'y', 'yaw')):
                        raise RuntimeError('Reset verification failed: initial odometry is not near zero')
                    reset_verified = True
                    start_wall = time.monotonic()
                    request('/api/action', {'action': 'start', 'shape': shape, 'length': 0.2, 'width': 0.2,
                                            'speed': 0.1, 'yaw': 0.0, 'loops': 1, 'tolerance': 0.05})
                    state = wait_state(lambda s: s.get('run_id') and s.get('state') in ('running', 'fault', 'completed'), 20, process)
                    case['run_id'] = state.get('run_id')
                    if state.get('state') == 'running':
                        try:
                            state = wait_state(lambda s: s.get('state') in ('completed', 'fault'), 360, process)
                        except TimeoutError:
                            request('/api/action', {'action': 'stop'})
                            state = wait_state(lambda s: s.get('state') == 'stopped', 10, process)
                            case['reason'] = 'Suite wall-time guard exceeded (360 s); STOP requested'
                    metrics = state.get('results') or {}
                    case['wall_duration_s'] = time.monotonic() - start_wall
                    case['sim_duration_s'] = metrics.get('duration_s')
                    for key in ('end_error_m', 'end_yaw_error_rad', 'position_rmse_m', 'yaw_rmse_rad', 'max_error_m', 'sample_count'):
                        case[key] = metrics.get(key)
                    if state.get('state') == 'completed' and metrics.get('sample_count', 0) > 0:
                        case['status'] = 'PASS'
                    elif not case['reason']:
                        case['reason'] = state.get('error') or metrics.get('reason') or 'Missing synchronized ground-truth results'
                    if metrics.get('csv') and Path(metrics['csv']).is_file():
                        shutil.copyfile(metrics['csv'], case_dir / 'tracking.csv')
                    evidence = request('/api/serial/export?format=zip')
                    (case_dir / 'serial.zip').write_bytes(evidence)
                    with zipfile.ZipFile(io.BytesIO(evidence)) as archive:
                        recorded = json.loads(archive.read('summary.json'))
                    if recorded.get('run_id') != case['run_id'] or recorded.get('dropped') or recorded.get('write_error') or not recorded.get('entries'):
                        raise RuntimeError('Missing, incomplete, or mismatched run evidence')
                    case.update(evidence_metrics(case_dir, state.get('trajectory', {}).get('reference', [])))
                except Exception as error:
                    case['status'] = 'FAIL'
                    case['reason'] = f'{type(error).__name__}: {error}'
                    if process is not None and process.poll() is None:
                        try: request('/api/action', {'action': 'stop'})
                        except Exception: pass
                        try: (case_dir / 'serial.zip').write_bytes(request('/api/serial/export?format=zip'))
                        except Exception: pass
                finally:
                    if process is not None: stop_group(process)
            case['timeout_count_observed'] = 1 if 'timeout' in (case.get('reason') or '').lower() else 0
            (case_dir / 'result.json').write_text(json.dumps(case, ensure_ascii=False, indent=2), encoding='utf-8')
            cases.append(case)
            print(f"{shape}: {case['status']} {case['reason'] or ''}", flush=True)
            # If a fresh stack could not be initialized, do not start another actuator owner.
            if not reset_verified:
                break
    except Exception as error:
        print(f'Suite blocked: {error}')
    summary = {'status': 'PASS' if len(cases) == len(shapes) and all(c['status'] == 'PASS' for c in cases) else 'FAIL',
               'viewer': viewer, 'viewer_fps_limit': viewer_fps if viewer else None,
               'note': 'PASS means completed with ground-truth samples; no physical acceptance thresholds have been established.',
               'cases': cases}
    (out / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    keys = ('shape', 'status', 'physical_accuracy', 'run_id', 'end_error_m', 'end_yaw_error_rad', 'position_rmse_m',
            'yaw_rmse_rad', 'max_error_m', 'cross_track_rmse_m', 'max_yaw_error_rad', 'wheel_pid_rmse_rad_s', 'timeout_count_observed',
            'controller_encoder_gap_max_ms', 'waypoints_reached', 'sim_duration_s', 'wall_duration_s', 'sample_count', 'reason')
    with (out / 'summary.csv').open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=keys); writer.writeheader(); writer.writerows(cases)
    lines = ['# Trajectory suite', '', summary['note'], '']
    for case in cases:
        lines.append(f"- {case['shape']}: {case['status']}; accuracy={case.get('physical_accuracy', 'NOT_EVALUATED')}; "
                     f"end_m={case.get('end_error_m')}, yaw_rad={case.get('end_yaw_error_rad')}, "
                     f"tracking_rmse_m={case.get('position_rmse_m')}, cross_track_rmse_m={case.get('cross_track_rmse_m')}, "
                     f"max_error_m={case.get('max_error_m')}, yaw_rmse_rad={case.get('yaw_rmse_rad')}, "
                     f"max_yaw_rad={case.get('max_yaw_error_rad')}, sampled_pid_rmse_rad_s={case.get('wheel_pid_rmse_rad_s')}, "
                     f"controller_gap_max_ms={case.get('controller_encoder_gap_max_ms')}, "
                     f"sim_s={case.get('sim_duration_s')}, wall_s={case.get('wall_duration_s')}, "
                     f"waypoints_reached={case.get('waypoints_reached')}; {case.get('reason') or 'completed'}")
    (out / 'REPORT.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print(f'REPORT: {out / "REPORT.md"}')
    return 0 if summary['status'] == 'PASS' else 1
