"""Shared utilities for batch execution. Never overwrite experimental evidence."""
import json
import os
from pathlib import Path
import subprocess
import signal
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
WS = ROOT / 'Program/ROS2/ros2_ws'
HOME = Path.home()
BUILD_ROOT = Path(os.environ.get('AGV_BUILD_ROOT', HOME / 'AGV_Build')).expanduser()
DATA_ROOT = Path(os.environ.get('AGV_DEBUG_ROOT', HOME / 'AGV_Debug')).expanduser()
VENV_PYTHON = Path(os.environ.get('AGV_PYTHON', HOME / 'mujoco_ws/.venv/bin/python3')).expanduser()
COLCON = Path(os.environ.get('AGV_COLCON', '/usr/bin/colcon'))
ROS_SETUP = Path(os.environ.get('AGV_ROS_SETUP', '/opt/ros/jazzy/setup.bash'))
DOMAIN = int(os.environ.get('AGV_TEST_DOMAIN', '71'))


def new_run(batch):
    root = DATA_ROOT / 'Automation' / batch
    root.mkdir(parents=True, exist_ok=True)
    for _ in range(5):
        path = root / (time.strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:8])
        try:
            path.mkdir()
            return path
        except FileExistsError:
            continue
    raise RuntimeError('Cannot allocate unique result directory')


def save_json(path, data):
    with Path(path).open('x', encoding='utf-8') as stream:
        json.dump(data, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write('\n')


def run_logged(command, logfile, env=None, cwd=ROOT, timeout=1800):
    start = time.monotonic()
    with Path(logfile).open('x', encoding='utf-8') as stream:
        stream.write('COMMAND: ' + repr([str(x) for x in command]) + '\n')
        stream.flush()
        try:
            proc = subprocess.Popen([str(x) for x in command], cwd=cwd, env=env,
                                    stdout=stream, stderr=subprocess.STDOUT,
                                    start_new_session=(os.name != 'nt'))
            try:
                code = proc.wait(timeout=timeout)
            except (KeyboardInterrupt, subprocess.TimeoutExpired):
                if os.name != 'nt': os.killpg(proc.pid, signal.SIGINT)
                else: proc.terminate()
                try: proc.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    proc.kill(); proc.wait()
                raise
            return {'returncode': code, 'seconds': round(time.monotonic() - start, 3)}
        except (OSError, subprocess.TimeoutExpired) as exc:
            stream.write(f'\nFAILED TO RUN: {exc}\n')
            return {'returncode': None, 'error': str(exc), 'seconds': round(time.monotonic() - start, 3)}


def sourced_environment(base_env, setup):
    result = subprocess.run(['bash', '-c', 'set -e; source "$1" >&2; env -0', 'automation', str(setup)],
                            env=base_env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=True)
    return {k.decode(): v.decode(errors='surrogateescape') for k, v in
            (item.split(b'=', 1) for item in result.stdout.split(b'\0') if b'=' in item)}


def tail(path, lines=18):
    path = Path(path)
    if not path.exists():
        return ''
    return '\n'.join(path.read_text(encoding='utf-8', errors='replace').splitlines()[-lines:])


def watchdog_observed(states, torques, expected_state):
    """A zero command must be observed after the corresponding diagnostic transition."""
    times = [v['_observer_wall_monotonic_s'] for v in states if v.get('state') == expected_state]
    return bool(times) and any(stamp >= times[0] and len(values) == 4 and
                               all(abs(x) < 1e-9 for x in values) for stamp, values in torques)


def mark_missing_phase(name, reason):
    return {'batch': name, 'status': 'BLOCKED', 'checks': [{'name': 'module', 'status': 'BLOCKED', 'detail': reason}],
            'next_steps': ['Triển khai module và xác nhận tiêu chí nghiệm thu trước khi đánh giá.']}


def invoke_phase_stub(batch, reason):
    import csv
    from generate_report import write_report
    path = new_run(batch)
    result = mark_missing_phase(batch, reason)
    (path / 'Plots').mkdir()
    for name in ('build.log', 'test.log'):
        (path / name).write_text('NOT_RUN: ' + reason + '\n', encoding='utf-8')
    with (path / 'checks.csv').open('x', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=('name', 'status', 'detail'))
        writer.writeheader(); writer.writerows(result['checks'])
    save_json(path / 'summary.json', result)
    write_report(path, result)
    print(path / 'REPORT.md')
    return 2
