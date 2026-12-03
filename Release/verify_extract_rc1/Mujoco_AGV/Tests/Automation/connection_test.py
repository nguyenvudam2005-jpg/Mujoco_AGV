"""TEST A: isolated idle-only connection/timing measurements, no motion commands."""
import json
import math
import os
import statistics
import subprocess
import time

from common import ROOT, VENV_PYTHON, new_run
from master_tests import request


def number(value):
    try: result = float(value)
    except (ValueError, TypeError): return None
    return result if math.isfinite(result) and result >= 0 else None


def run_connection_test():
    from run_agv import environment, stop_group
    output = new_run('ConnectionTest')
    results = []
    variants = [('headless', None), ('viewer_5', 5), ('viewer_10', 10), ('viewer_20', 20)]
    try:
        env = environment(True)
        for name, fps in variants:
            folder = output / name; folder.mkdir()
            started = time.monotonic(); process = None; samples = []; startup_samples = None
            result = {'variant': name, 'status': 'FAIL', 'reason': None, 'duration_target_wall_s': 60}
            with (folder / 'demo.log').open('w', encoding='utf-8') as log:
                try:
                    command = [str(VENV_PYTHON), str(ROOT / 'run_agv.py'), '--mode', 'demo']
                    command.extend(['--headless'] if fps is None else ['--viewer-fps', str(fps)])
                    process = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                    deadline = time.monotonic()+80; ready = False
                    while time.monotonic() < deadline and process.poll() is None:
                        try:
                            state = json.loads(request('/api/state'))
                            samples.append({'phase': 'startup', 'wall_s': time.time(), 'elapsed_wall_s': time.monotonic()-started, 'state': state})
                            if state.get('connected') is True: ready = True; break
                        except (OSError, ValueError) as error:
                            samples.append({'phase': 'startup', 'wall_s': time.time(), 'elapsed_wall_s': time.monotonic()-started, 'http_error': str(error)})
                        time.sleep(0.5)
                    if not ready: raise TimeoutError('Startup control readiness not reached; see startup samples and demo.log')
                    result['time_to_control_ready_wall_s'] = time.monotonic()-started
                    until = time.monotonic()+60
                    while time.monotonic() < until:
                        if process.poll() is not None: raise RuntimeError('Launcher exited during idle test')
                        try:
                            state = json.loads(request('/api/state'))
                            samples.append({'phase': 'idle', 'wall_s': time.time(), 'elapsed_wall_s': time.monotonic()-started, 'state': state})
                        except (OSError, ValueError) as error:
                            samples.append({'phase': 'idle', 'wall_s': time.time(), 'elapsed_wall_s': time.monotonic()-started, 'http_error': str(error)})
                        time.sleep(1.0)
                    samples_idle = [s for s in samples if s['phase'] == 'idle']
                    startup_samples = samples
                    samples = samples_idle
                    drops = sum(1 for s in samples if s.get('http_error') or not s.get('state', {}).get('connected'))
                    viewer_states = [s.get('state', {}).get('components', {}).get('viewer', {}).get('state', 'unknown') for s in samples]
                    expected_viewer = 'headless' if fps is None else 'ready'
                    viewer_bad = sum(1 for sample, value in zip(samples, viewer_states)
                                     if sample['elapsed_wall_s'] >= result['time_to_control_ready_wall_s'] + 10 and value != expected_viewer)
                    viewer_ready = next((s['elapsed_wall_s'] for s, value in zip(samples, viewer_states) if value == expected_viewer), None)
                    disconnected = [bool(s.get('http_error') or not s.get('state', {}).get('connected')) for s in samples]
                    drop_events = sum(value and (i == 0 or not disconnected[i-1]) for i, value in enumerate(disconnected))
                    physics = [number(s.get('state', {}).get('bridge_timing', {}).get('physics_rate_hz')) for s in samples if s.get('state', {}).get('bridge_timing')]
                    rtf = [number(s.get('state', {}).get('bridge_timing', {}).get('real_time_factor')) for s in samples if s.get('state', {}).get('bridge_timing')]
                    gaps = [number(s.get('state', {}).get('motor_timing', {}).get('controller_encoder_gap_max_ms')) for s in samples if s.get('state', {}).get('motor_timing')]
                    late = [number(s.get('state', {}).get('motor_timing', {}).get('controller_encoder_late_count')) for s in samples if s.get('state', {}).get('motor_timing')]
                    encoder = [number(s.get('state', {}).get('encoder_rate_hz')) for s in samples]
                    pid = [number(s.get('state', {}).get('pid_hz')) for s in samples]
                    imu_age = [number(s.get('state', {}).get('imu_age_s')) for s in samples]
                    bridge_cpu = [number(s.get('state', {}).get('bridge_timing', {}).get('bridge_cpu_percent_one_core')) for s in samples if s.get('state', {}).get('bridge_timing')]
                    viewer_cpu = [number(s.get('state', {}).get('components', {}).get('viewer', {}).get('cpu_percent_one_core')) for s in samples]
                    viewer_ipc = [number(s.get('state', {}).get('components', {}).get('viewer', {}).get('ipc_mean_ms')) for s in samples]
                    bridge_cpu = [x for x in bridge_cpu if x is not None]; viewer_cpu = [x for x in viewer_cpu if x is not None]; viewer_ipc = [x for x in viewer_ipc if x is not None]
                    encoder = [x for x in encoder if x is not None]; pid = [x for x in pid if x is not None]; imu_age = [x for x in imu_age if x is not None]
                    late = [x for x in late if x is not None]
                    physics = [x for x in physics if x is not None]; rtf = [x for x in rtf if x is not None]; gaps = [x for x in gaps if x is not None]
                    faults = [s.get('state', {}).get('motor_state') for s in samples if s.get('state', {}).get('motor_state') in ('encoder_timeout', 'command_timeout', 'pid_error', 'clock_error_reset_required', 'emergency_stop')]
                    result.update(samples=len(samples), connection_drop_samples=drops, connection_drop_events_observed=drop_events,
                                  viewer_states=sorted(set(viewer_states)), viewer_bad_samples_after_grace=viewer_bad,
                                  time_to_viewer_ready_wall_s=viewer_ready,
                                  physics_wall_mean_hz=statistics.mean(physics) if physics else None,
                                  rtf_mean=statistics.mean(rtf) if rtf else None,
                                  encoder_wall_mean_hz=statistics.mean(encoder) if encoder else None,
                                  pid_wall_mean_hz=statistics.mean(pid) if pid else None,
                                  imu_age_max_s=max(imu_age) if imu_age else None,
                                  bridge_cpu_one_core_mean_percent=statistics.mean(bridge_cpu) if bridge_cpu else None,
                                  viewer_cpu_one_core_mean_percent=statistics.mean(viewer_cpu) if viewer_cpu else None,
                                  viewer_ipc_mean_ms=statistics.mean(viewer_ipc) if viewer_ipc else None,
                                  controller_gap_max_ms=max(gaps) if gaps else None,
                                  controller_late_intervals=max(late) if late else None, motor_fault_samples=len(faults))
                    viewer_ok = expected_viewer in viewer_states and viewer_bad == 0 and viewer_states[-1] == expected_viewer
                    if samples and not drops and not faults and physics and gaps and late and max(late) == 0 and viewer_ok:
                        result['status'] = 'PASS'
                    else: result['reason'] = 'Readiness, feedback, timing or Viewer was not continuously verified'
                    samples = startup_samples
                except Exception as error:
                    if startup_samples is not None: samples = startup_samples
                    result['reason'] = f'{type(error).__name__}: {error}'
                finally:
                    if process is not None: stop_group(process)
            with (folder / 'samples.jsonl').open('w', encoding='utf-8') as stream:
                for sample in samples: stream.write(json.dumps(sample, ensure_ascii=False, allow_nan=False)+'\n')
            (folder / 'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
            results.append(result)
            print(f"{name}: {result['status']} {result['reason'] or ''}", flush=True)
    except Exception as error:
        print(f'Connection test blocked: {error}', flush=True)
    summary = {'status': 'PASS' if len(results)==4 and all(x['status']=='PASS' for x in results) else 'FAIL',
               'scope': 'IDLE sampled once per wall second; cannot exclude transient issues between samples. PID may have zero updates at zero command.',
               'available_cpu_count': os.cpu_count(),
               'variants': results}
    (output/'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    lines = ['# Connection test A', '', summary['scope'], '']
    for row in results:
        lines.append(f"- {row['variant']}: {row['status']}; RTF={row.get('rtf_mean')}, physics_wall_hz={row.get('physics_wall_mean_hz')}, motor_gap_max_ms={row.get('controller_gap_max_ms')}; {row.get('reason') or ''}")
    (output/'REPORT.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')
    print(f'REPORT: {output / "REPORT.md"}', flush=True)
    return 0 if summary['status']=='PASS' else 1
