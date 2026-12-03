#!/usr/bin/env python3
"""Single project entrypoint; local ROS 2 system, no installation or network deployment."""
import argparse
import json
import os
from pathlib import Path
import platform
import signal
import subprocess
import sys
import time
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'Tests/Automation'))
from common import (BUILD_ROOT, COLCON, DATA_ROOT, DOMAIN, ROS_SETUP, VENV_PYTHON, WS,
                    new_run, run_logged, sourced_environment)
from run_motor_pid import prepare_pi9, without_current_workspace_overlay


def environment(require_install):
    if platform.system() != 'Linux': raise RuntimeError('Ubuntu ROS 2 Jazzy is required')
    if Path(sys.prefix).resolve() != VENV_PYTHON.parent.parent.resolve(): raise RuntimeError(f'Use {VENV_PYTHON}')
    if not ROS_SETUP.is_file() or not COLCON.is_file(): raise RuntimeError('ROS 2 setup or /usr/bin/colcon not found')
    env = sourced_environment(without_current_workspace_overlay(os.environ), ROS_SETUP)
    if env.get('ROS_DISTRO') != 'jazzy': raise RuntimeError('ROS_DISTRO must be jazzy')
    env['PATH'] = str(VENV_PYTHON.parent) + os.pathsep + env.get('PATH', '')
    env['ROS_DOMAIN_ID'] = str(DOMAIN)
    subprocess.run([str(VENV_PYTHON), '-c', 'import rclpy,mujoco,numpy,yaml'], env=env, check=True)
    if require_install:
        path = BUILD_ROOT / 'install/setup.bash'
        if not path.is_file(): raise RuntimeError('Build the workspace first')
        env = sourced_environment(env, path); env['ROS_DOMAIN_ID'] = str(DOMAIN)
    return env


def build():
    out = new_run('Build')
    try:
        env = environment(False)
        result = run_logged([VENV_PYTHON, COLCON, '--log-base', BUILD_ROOT/'log', 'build',
                             '--base-paths', WS/'src', '--build-base', BUILD_ROOT/'build',
                             '--install-base', BUILD_ROOT/'install'], out/'build.log', env, WS)
        print(f'Build log: {out / "build.log"}')
        return 0 if result['returncode'] == 0 else 1
    except Exception as error:
        print(f'Build BLOCKED: {error}', file=sys.stderr); return 2


def stop_group(process):
    if process.poll() is not None: return
    for sig, delay in ((signal.SIGINT, 8), (signal.SIGTERM, 5), (signal.SIGKILL, 3)):
        try:
            os.killpg(process.pid, sig); process.wait(timeout=delay); return
        except ProcessLookupError: return
        except subprocess.TimeoutExpired: continue


def demo(headless=False, viewer_fps=20):
    import fcntl
    env = environment(True)
    lock = (Path('/tmp') / f'agv_batch_ros_domain_{DOMAIN}.lock').open('a+')
    try: fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError: lock.close(); raise RuntimeError('ROS domain is already used by AGV automation/demo')
    runtime = new_run('Demo'); pid_config = prepare_pi9(runtime / 'pid_experiment.yaml')
    marker = runtime / 'reset_requested'; env['AGV_RESET_SIGNAL'] = str(marker)
    models = ROOT / 'Program/Simulation/MuJoCo/models'
    env['AGV_MONITOR_CONFIG'] = json.dumps({'pid': pid_config, 'simulation': {
        'model': 'world_torque.xml', 'actuator_mode': 'torque', 'physics_rate_hz': 500,
        'encoder_rate_hz': 100, 'imu_rate_hz': 100, 'viewer_fps_limit': viewer_fps,
        'headless': headless, 'serial_record_rate_hz': 5,
        'viewer_fps_measurement': 'viewer sync calls per wall second, not rendered frames',
        'cpu_usage_measurement': 'bridge process CPU as percent of one core'}})
    process = None; stream = None; restart_count = 0
    try:
        while True:
            preflight = subprocess.run([str(VENV_PYTHON), str(ROOT/'Tests/Automation/check_domain.py')], env=env)
            if preflight.returncode != 0: raise RuntimeError('ROS domain is not empty; refusing to start a second bridge')
            stream = (runtime / f'demo_{restart_count}.log').open('x', encoding='utf-8')
            command = ['ros2', 'launch', 'agv_bringup', 'master.launch.py',
                       f'model_path:={models / "world_torque.xml"}',
                       f'robot_torque_path:={models / "robot_torque.xml"}',
                       f'pid_config_path:={runtime / "pid_experiment.yaml"}',
                       f'viewer_fps:={viewer_fps}',
                       f'headless:={str(headless).lower()}']
            process = subprocess.Popen(command, env=env, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
            ready = subprocess.run([str(VENV_PYTHON), str(ROOT/'Tests/Automation/master_probe.py')], env=env, timeout=55)
            if ready.returncode != 0 or process.poll() is not None: raise RuntimeError(f'Stack not ready; inspect {stream.name}')
            print(f'AGV ready; dashboard http://127.0.0.1:8765/ ; logs {runtime}', flush=True)
            while process.poll() is None and not marker.exists(): time.sleep(0.2)
            if not marker.exists(): raise RuntimeError(f'Stack exited; inspect {stream.name}')
            stop_group(process); process = None; stream.close(); stream = None
            marker.unlink(); restart_count += 1
            # New launch owns a fresh MjData and fresh controller/odometry epochs.
    except KeyboardInterrupt:
        return 0
    finally:
        if process is not None: stop_group(process)
        if stream is not None: stream.close()
        fcntl.flock(lock, fcntl.LOCK_UN); lock.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', required=True, choices=('build', 'demo', 'test', 'trajectory-test', 'connection-test'))
    parser.add_argument('--level', choices=('quick', 'standard', 'full'), default='quick')
    parser.add_argument('--headless', action='store_true', help='disable MuJoCo viewer for demo')
    parser.add_argument('--viewer-fps', type=int, choices=(5, 10, 20, 30), default=20)
    parser.add_argument('--suite-viewer', action='store_true', help='run trajectory-test with the 3D viewer')
    args = parser.parse_args()
    try:
        if args.mode == 'build': return build()
        if args.mode == 'demo': return demo(args.headless, args.viewer_fps)
        if args.mode == 'trajectory-test':
            from trajectory_suite import run_suite
            if args.suite_viewer and args.headless: raise ValueError('choose either --suite-viewer or --headless')
            return run_suite(viewer=args.suite_viewer, viewer_fps=args.viewer_fps)
        if args.mode == 'connection-test':
            from connection_test import run_connection_test
            return run_connection_test()
        from master_tests import run_tests
        return run_tests(args.level)
    except Exception as error:
        print(f'AGV BLOCKED: {type(error).__name__}: {error}', file=sys.stderr)
        return 2


if __name__ == '__main__': raise SystemExit(main())
