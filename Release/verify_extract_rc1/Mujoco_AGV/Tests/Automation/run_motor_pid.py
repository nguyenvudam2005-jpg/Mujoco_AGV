"""Batch 01: build, test, then run three comparable motor configurations."""
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import sys
import time
from itertools import islice
from importlib.metadata import version

from common import (BUILD_ROOT, COLCON, DATA_ROOT, DOMAIN, ROOT, ROS_SETUP, VENV_PYTHON, WS,
                    new_run, run_logged, save_json, sourced_environment, tail)
from generate_report import write_report


CONFIGS = (('A_500_100', 500, 100), ('B_1000_100', 1000, 100), ('C_1000_200', 1000, 200))
MOTIONS = (('forward', 1, 0, 0), ('backward', -1, 0, 0), ('left', 0, 1, 0),
           ('right', 0, -1, 0), ('diagonal', 1, 1, 0), ('rotate_ccw', 0, 0, 1),
           ('rotate_cw', 0, 0, -1), ('saturation', 1, 0, 0))


def record(result, name, status, detail):
    result['checks'].append({'name': name, 'status': status, 'detail': detail})


def existing_evidence(fingerprint, mujoco_version):
    """Inspect known B45.40 files without claiming comparability from filenames."""
    found = []
    if not DATA_ROOT.exists(): return found
    for label, physics_hz, control_hz in (('a_500_100.csv', 500, 100),
                                          ('b_1000_100.csv', 1000, 100),
                                          ('c_1000_200.csv', 1000, 200)):
        paths = list(islice((path for path in DATA_ROOT.rglob(label)
                             if 'Automation' not in path.relative_to(DATA_ROOT).parts), 20))
        for path in paths[:20]:
            try:
                with path.open(encoding='utf-8', newline='') as stream:
                    reader = csv.DictReader(stream)
                    first = next(reader, None)
                item = {'path': str(path), 'bytes': path.stat().st_size,
                        'first_time_s': first.get('sim_time_s') if first else None,
                        'status': 'UNVERIFIED',
                        'reason': 'Thiếu manifest xác nhận revision, gain, điều kiện và cửa sổ; không dùng làm kết quả nghiệm thu.'}
                pid = Path(str(path) + '.pid.csv')
                manifest = Path(str(path) + '.manifest.json')
                item['pid_companion_exists'] = pid.is_file()
                if manifest.is_file() and pid.is_file():
                    meta = json.loads(manifest.read_text(encoding='utf-8'))
                    file_hash = lambda file: hashlib.sha256(file.read_bytes()).hexdigest()
                    valid = (meta.get('schema') == 'agv-b45-evidence-v1' and
                             meta.get('source_sha256') == fingerprint and
                             meta.get('physics_sha256') == file_hash(path) and
                             meta.get('pid_sha256') == file_hash(pid) and
                             meta.get('physics_hz') == physics_hz and meta.get('control_hz') == control_hz and
                             meta.get('gains') == {'kp': 0.02, 'ki': 0.025, 'kd': 0.0} and
                             bool(meta.get('started_utc')) and meta.get('mujoco_version') == mujoco_version and
                             meta.get('ros_distro') == 'jazzy' and
                             isinstance(meta.get('window_sim_s'), list) and len(meta['window_sim_s']) == 2 and
                             meta.get('setpoint_rad_s') == [3, 3, 3, 3])
                    if valid:
                        start, end = map(float, meta['window_sim_s'])
                        with pid.open(encoding='utf-8', newline='') as stream:
                            rows = [row for row in csv.DictReader(stream)
                                    if start <= int(row['pid_encoder_stamp_ns']) * 1e-9 <= end]
                        sequences = [int(row['pid_update_sequence']) for row in rows]
                        if end <= start or len(rows) < 10 or any(b != a + 1 for a, b in zip(sequences, sequences[1:])):
                            raise ValueError('Invalid evidence window or missing PID sequence')
                        stamps = [int(row['pid_encoder_stamp_ns']) for row in rows]
                        if any(b <= a for a, b in zip(stamps, stamps[1:])):
                            raise ValueError('Non-increasing encoder timestamps')
                        with path.open(encoding='utf-8', newline='') as stream:
                            times = [float(row['sim_time_s']) for row in csv.DictReader(stream)
                                     if start <= float(row['sim_time_s']) <= end]
                        if len(times) < 32 or any(abs((b - a) - 1 / physics_hz) > 0.01 / physics_hz
                                                   for a, b in zip(times, times[1:])):
                            raise ValueError('Physics samples missing or irregular in evidence window')
                        summary = {}
                        for w in ('fl', 'fr', 'rl', 'rr'):
                            errors = [float(row[f'{w}.error_rad_s']) for row in rows]
                            targets = [float(row[f'{w}.limited_setpoint_rad_s']) for row in rows]
                            measurements = [float(row[f'{w}.measurement_rad_s']) for row in rows]
                            if not all(math.isfinite(v) for v in errors + targets) or not all(abs(v - 3) < 1e-6 for v in targets):
                                raise ValueError('Non-finite errors or setpoint mismatch')
                            if not all(math.isfinite(m) and abs(e - (t - m)) < 3e-6 for e, t, m in zip(errors, targets, measurements)):
                                raise ValueError('PID snapshot is inconsistent')
                            if any(row['encoder_timeout'] == 'true' or row['state'] != 'active' for row in rows):
                                raise ValueError('Encoder timeout or non-active PID sample in evidence')
                            summary[w] = (sum(x * x for x in errors) / len(errors)) ** 0.5
                        item.update(status='VALID_STRAIGHT_ONLY', pid_samples=len(rows), rmse_rad_s=summary,
                                    window_sim_s=[start, end], reason='Hashes, gain, rates, setpoint và PID sequence khớp manifest; không thay thế các chuyển động còn thiếu.')
                found.append(item)
            except (OSError, csv.Error, UnicodeError, ValueError, KeyError, TypeError) as exc:
                found.append({'path': str(path), 'status': 'UNVERIFIED', 'reason': str(exc)})
    return found


def source_fingerprint():
    digest = hashlib.sha256()
    for root in (WS / 'src', ROOT / 'Program/Simulation/MuJoCo/models'):
        for path in sorted(root.rglob('*')):
            if path.is_file() and path.suffix in ('.py', '.cpp', '.hpp', '.xml', '.yaml', '.txt'):
                digest.update(str(path.relative_to(ROOT)).replace('\\', '/').encode())
                digest.update(path.read_bytes())
    return digest.hexdigest()


def without_current_workspace_overlay(environment):
    """Build against ROS underlay, not a previously sourced copy of this workspace."""
    env = dict(environment)
    roots = ((BUILD_ROOT / 'install').resolve(), (WS / 'install').resolve())
    for key in ('AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'PYTHONPATH', 'LD_LIBRARY_PATH', 'PATH'):
        entries = env.get(key, '').split(os.pathsep)
        keep = []
        for entry in entries:
            if not entry: continue
            absolute = Path(entry).resolve()
            if any(absolute == root or root in absolute.parents for root in roots): continue
            keep.append(entry)
        if keep: env[key] = os.pathsep.join(keep)
        else: env.pop(key, None)
    return env


def prepare_pi9(destination):
    import yaml
    source = WS / 'src/agv_controller/config/pid.yaml'
    data = yaml.safe_load(source.read_text(encoding='utf-8'))
    for name in ('FL', 'FR', 'RL', 'RR'):
        wheel = data['wheel_pid'][name]
        if (wheel['torque_min'], wheel['torque_max']) != (-0.2, 0.2):
            raise ValueError(f'{name} torque limits differ from authorized ±0.2 N m')
        wheel.update(kp=0.02, ki=0.025, kd=0.0)
    with destination.open('x', encoding='utf-8') as stream:
        yaml.safe_dump(data, stream, sort_keys=False)
    return data


def assess_colcon_log(path):
    import re
    content = Path(path).read_text(encoding='utf-8', errors='replace')
    matches = re.findall(r'(\d+) tests?,\s*(\d+) errors?,\s*(\d+) failures?,\s*(\d+) skipped', content)
    if not matches:
        return 'FAIL', 'Không tìm thấy tổng kết colcon test-result; không suy ra PASS.'
    count, errors, failures, skipped = map(int, matches[-1])
    if count == 0 or errors or failures: return 'FAIL', matches[-1]
    if skipped: return 'PARTIAL', matches[-1]
    return 'PASS', matches[-1]


def main():
    run = new_run('Batch01_MotorPID')
    result = {'schema': 'agv-batch-v1', 'batch': 'Batch01 — Phase 05 Motor PID', 'status': 'BLOCKED',
              'environment': {'python': sys.executable, 'python_version': sys.version, 'platform': platform.platform(),
                              'workspace': str(WS), 'ros_domain_id': DOMAIN, 'build_root': str(BUILD_ROOT),
                              'data_root': str(DATA_ROOT), 'source_sha256': source_fingerprint()},
              'checks': [], 'scenarios': [], 'errors': [], 'log_excerpts': {},
              'historical_user_report': {'PI9': {'kp': 0.02, 'ki': 0.025, 'kd': 0,
                                                  'mean_rmse_rad_s': 0.398847, 'mean_error_percent': 0.2609,
                                                  'source': 'Người dùng báo cáo B45.36–B45.39; chưa kiểm tra raw CSV'},
                                         'PI3': {'kp': 0.15, 'ki': 0.05, 'kd': 0,
                                                 'diagnostic_rmse_rad_s': 0.274,
                                                 'source': 'Người dùng báo cáo; phương pháp có thể khác physics CSV'}},
              'limitations': ['RMSE và STD 0,1 rad/s là mục tiêu người dùng đã nêu, chưa có tiêu chí nghiệm thu '
                              'chính thức cho tất cả chuyển động; không đánh dấu Batch PASS.',
                              'Nội dung gốc và tiêu chí của từng mã B46–B48 chưa được cung cấp; ma trận thử nghiệm '
                              'này không tự chứng minh toàn bộ B46–B48 đã hoàn thành.',
                              'PID samples và physics thu ở các node khác nhau; ROS timer là wall clock, '
                              'timestamp encoder là simulation time.',
                              'Diagnostic 10 Hz có thể bỏ sót lỗi thoáng qua; zero torque không chứng minh robot dừng.',
                              'Khóa domain chỉ ràng buộc các pipeline dùng cùng khóa; process bên ngoài không '
                              'tuân thủ có thể xuất hiện giữa hai lần DDS discovery.',
                              'Chưa kiểm chứng clock reset/pause và phát lại lệnh cũ '
                              'trong runtime Batch; integration test chỉ bao phủ phần đã cài đặt.'],
              'next_steps': ['Xác nhận tiêu chí nghiệm thu chính thức, xem chi tiết các lỗi và lặp bài dưới tải khác nhau.']}
    lock = None
    try:
        if platform.system() != 'Linux':
            raise RuntimeError('Batch runtime yêu cầu Ubuntu ROS 2 Jazzy; máy hiện tại không phải Linux.')
        if not 0 <= DOMAIN <= 232: raise RuntimeError('AGV_TEST_DOMAIN phải trong khoảng 0–232')
        if not ROS_SETUP.is_file() or not COLCON.is_file() or not VENV_PYTHON.is_file():
            raise RuntimeError(f'Thiếu ROS setup, colcon hoặc Python venv: {ROS_SETUP}, {COLCON}, {VENV_PYTHON}')
        if Path(sys.prefix).resolve() != VENV_PYTHON.parent.parent.resolve():
            raise RuntimeError(f'Phải dùng Python trong môi trường chỉ định: {VENV_PYTHON}; hiện là {sys.prefix}')
        import fcntl
        lock_path = Path('/tmp') / f'agv_batch_ros_domain_{DOMAIN}.lock'
        lock = lock_path.open('a+')
        try: fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError: raise RuntimeError(f'ROS domain {DOMAIN} đang được pipeline khác giữ khóa')
        env = sourced_environment(without_current_workspace_overlay(os.environ), ROS_SETUP)
        env['ROS_DOMAIN_ID'] = str(DOMAIN)
        env['PATH'] = str(VENV_PYTHON.parent) + os.pathsep + env.get('PATH', '')
        check = run_logged([VENV_PYTHON, '-c', 'import sys,rclpy,mujoco,numpy,matplotlib,yaml,pytest; '
                            'print(sys.executable); print("mujoco",mujoco.__version__); '
                            'print("numpy",numpy.__version__); print("dependencies OK")'], run / 'environment.log', env)
        result['log_excerpts']['Môi trường'] = tail(run / 'environment.log')
        if check['returncode'] != 0: raise RuntimeError('Dependency import thất bại; xem environment.log')
        result['environment']['ros_distro'] = env.get('ROS_DISTRO')
        if env.get('ROS_DISTRO') != 'jazzy': raise RuntimeError('ROS_DISTRO không phải jazzy')
        record(result, 'ENV', 'PASS', 'Python venv import rclpy, MuJoCo, numpy, matplotlib, yaml, pytest; ROS_DISTRO=jazzy.')
        domain_check = run_logged([VENV_PYTHON, Path(__file__).with_name('check_domain.py')], run / 'domain.log', env, timeout=15)
        result['log_excerpts']['ROS domain'] = tail(run / 'domain.log')
        if domain_check['returncode'] != 0:
            raise RuntimeError('ROS domain không trống hoặc không kiểm tra được; dừng trước integration test')
        record(result, 'ROS domain', 'PASS', 'Không thấy node khác sau thời gian DDS discovery; đã khóa pipeline domain.')
        result['environment']['mujoco_version'] = version('mujoco')
        result['existing_evidence'] = existing_evidence(result['environment']['source_sha256'],
                                                        result['environment']['mujoco_version'])
        record(result, 'B45.40 existing', 'PARTIAL' if result['existing_evidence'] else 'NOT_RUN',
               f"Đã đọc {len(result['existing_evidence'])} file ứng viên; không coi hợp lệ khi thiếu provenance đầy đủ.")
        build = run_logged([VENV_PYTHON, COLCON, '--log-base', BUILD_ROOT / 'log', 'build',
                            '--base-paths', WS / 'src', '--build-base', BUILD_ROOT / 'build',
                            '--install-base', BUILD_ROOT / 'install'], run / 'build.log', env, WS)
        result['log_excerpts']['Build'] = tail(run / 'build.log')
        if build['returncode'] != 0:
            record(result, 'build', 'FAIL', str(build)); result['status'] = 'FAIL'; raise RuntimeError('Colcon build thất bại')
        record(result, 'build', 'PASS', str(build))
        install_setup = BUILD_ROOT / 'install/setup.bash'
        if not install_setup.is_file(): raise RuntimeError('Không tìm thấy install/setup.bash sau build')
        env = sourced_environment(env, install_setup)
        env['ROS_DOMAIN_ID'] = str(DOMAIN)
        test_start = time.time()
        test_results = run / 'colcon_test_results'
        tests = run_logged([VENV_PYTHON, COLCON, '--log-base', BUILD_ROOT / 'log', 'test',
                            '--build-base', BUILD_ROOT / 'build', '--install-base', BUILD_ROOT / 'install',
                            '--test-result-base', test_results,
                            '--executor', 'sequential', '--event-handlers', 'console_direct+'], run / 'test.log', env, WS)
        test_result = run_logged([VENV_PYTHON, COLCON, 'test-result', '--verbose', '--test-result-base', test_results],
                                 run / 'test_result.log', env, WS)
        result['log_excerpts']['Test result'] = tail(run / 'test_result.log', 80)
        result['log_excerpts']['Test console'] = tail(run / 'test.log', 60)
        status, detail = assess_colcon_log(run / 'test_result.log')
        fresh_xml = list(test_results.rglob('*.xml'))
        if not any(path.stat().st_mtime >= test_start - 2 for path in fresh_xml):
            status, detail = 'FAIL', 'Không có XML kết quả mới từ lượt test này.'
        if tests['returncode'] != 0 or test_result['returncode'] != 0: status = 'FAIL'
        record(result, 'unit and integration', status, str(detail))
        units = run_logged([VENV_PYTHON, '-m', 'pytest', '-q', ROOT / 'Tests/Unit'], run / 'unit.log', env, ROOT)
        result['log_excerpts']['Unit Test'] = tail(run / 'unit.log', 30)
        if units['returncode'] != 0:
            record(result, 'workspace unit tests', 'FAIL', str(units)); result['status'] = 'FAIL'
            raise RuntimeError('Workspace unit test thất bại; không tiếp tục điều khiển')
        record(result, 'workspace unit tests', 'PASS', str(units))
        if status == 'FAIL':
            result['status'] = 'FAIL'; raise RuntimeError('Unit/Integration Test có lỗi; không tiếp tục điều khiển')
        if status != 'PASS':
            result['status'] = 'PARTIAL'; raise RuntimeError('Có test bị skip; không tiếp tục điều khiển')
        config = prepare_pi9(run / 'pi9.yaml')
        result['environment']['experimental_gain'] = {'kp': 0.02, 'ki': 0.025, 'kd': 0.0}
        result['environment']['timeouts_s'] = {k: config['motor_controller'][k] for k in ('command_timeout', 'encoder_timeout')}
        record(result, 'candidate gains', 'PARTIAL', 'PI9 là cấu hình đối chứng cố định; không quét gain và không tự chọn làm mặc định.')
        from metrics import analyze_case
        worker = Path(__file__).with_name('motor_worker.py')
        for config_name, physics, rate in CONFIGS:
            for motion, vx, vy, wz in MOTIONS:
                for level, linear, angular in (('low', 0.05, 0.15), ('high', 0.10, 0.30)):
                    if motion == 'saturation': linear = 0.25 if level == 'low' else 0.55
                    name = f'{config_name}_{motion}_{level}'
                    out = run / name
                    command = [VENV_PYTHON, worker, '--out', out, '--pid-config', run / 'pi9.yaml',
                               '--physics', physics, '--rate', rate, '--vx', vx * linear,
                               '--vy', vy * linear, '--wz', wz * angular]
                    if motion == 'forward' and level == 'low': command.append('--watchdog')
                    outcome = run_logged(command, run / f'{name}.log', env, timeout=100)
                    scenario = {'name': name, 'physics_hz': physics, 'encoder_control_hz': rate,
                                'body_command': [vx * linear, vy * linear, wz * angular],
                                'status': 'PARTIAL', 'worker': outcome}
                    worker_file = out / 'worker.json'
                    if outcome['returncode'] != 0 or not worker_file.exists():
                        scenario['status'] = 'FAIL'; scenario['detail'] = tail(run / f'{name}.log')
                        result['scenarios'].append(scenario)
                        result['status'] = 'FAIL'
                        raise RuntimeError(f'{name} thất bại; dừng các lượt sau để điều tra')
                    worker_result = json.loads(worker_file.read_text(encoding='utf-8'))
                    scenario['watchdog'] = worker_result.get('watchdog', 'NOT_RUN')
                    scenario['encoder_watchdog'] = worker_result.get('encoder_watchdog', 'NOT_RUN')
                    try:
                        metrics = analyze_case(out, worker_result)
                        scenario['metrics'] = metrics
                        scenario['observed_rate_fraction_of_configured'] = {
                            key: (metrics['observed_wall_rates'][key]['hz'] / rate
                                  if metrics['observed_wall_rates'][key]['hz'] is not None else None)
                            for key in ('encoder', 'torque', 'pid')}
                        displacement = metrics.get('ground_truth_displacement_initial_body_m')
                        yaw_delta = metrics.get('ground_truth_delta_yaw_rad_wrapped')
                        if displacement is not None and yaw_delta is not None:
                            def sign_evidence(commanded, observed):
                                if abs(commanded) < 1e-12: return 'NOT_APPLICABLE'
                                if abs(observed) < 1e-9: return 'INDETERMINATE'
                                return 'SAME_SIGN' if commanded * observed > 0 else 'OPPOSITE_SIGN'
                            scenario['direction_evidence'] = {
                                'x': sign_evidence(vx * linear, displacement[0]),
                                'y': sign_evidence(vy * linear, displacement[1]),
                                'yaw': sign_evidence(wz * angular, yaw_delta)}
                            if 'OPPOSITE_SIGN' in scenario['direction_evidence'].values():
                                scenario['status'] = 'FAIL'
                                scenario['detail'] = 'Ground truth chuyển động ngược dấu so với lệnh trong cửa sổ đo.'
                        scenario['target_0_1_rad_s'] = 'MEETS' if all(
                            w['rmse_rad_s'] <= 0.1 and w['std_velocity_rad_s'] <= 0.1 for w in metrics['wheels'].values()) else 'NOT_MET'
                        if metrics['observed_faults'] or metrics['pid_sequence_gaps'] or scenario['watchdog'] == 'FAIL' or scenario['encoder_watchdog'] == 'FAIL':
                            scenario['status'] = 'FAIL'
                        if any(metrics['observed_wall_rates'][key]['hz'] is None for key in ('encoder', 'torque', 'pid')):
                            scenario['status'] = 'FAIL'
                            scenario['detail'] = 'Thiếu mẫu để đo tần số encoder, torque hoặc PID.'
                        if motion == 'saturation':
                            scenario['saturation_exercised'] = ('OBSERVED' if metrics['saturation_observed_full_run'] else 'NOT_OBSERVED')
                    except Exception as exc:
                        scenario['status'] = 'FAIL'; scenario['detail'] = f'{type(exc).__name__}: {exc}'
                    result['scenarios'].append(scenario)
        saturated = [s for s in result['scenarios'] if '_saturation_' in s['name'] and s.get('metrics', {}).get('saturation_observed_full_run')]
        record(result, 'saturation', 'PARTIAL',
               f'Ghi nhận bão hòa trong {len(saturated)} lượt; kiểm tra giới hạn ±0.2 N·m, chưa có ngưỡng tỷ lệ bão hòa nghiệm thu.')
        if any(s['status'] == 'FAIL' for s in result['scenarios']): result['status'] = 'FAIL'
        else: result['status'] = 'PARTIAL'
        # Ranking is exploratory only, using identical metrics and complete scenarios.
        for config_name, _, _ in CONFIGS:
            cases = [s for s in result['scenarios'] if s['name'].startswith(config_name) and
                     'metrics' in s and s['status'] != 'FAIL']
            if len(cases) == len(MOTIONS) * 2:
                values = [w['rmse_rad_s'] for case in cases for w in case['metrics']['wheels'].values()]
                result.setdefault('comparison', {})[config_name] = {'mean_wheel_rmse_rad_s': sum(values) / len(values),
                                                                     'target_not_met_cases': sum(c['target_0_1_rad_s'] == 'NOT_MET' for c in cases),
                                                                     'both_watchdogs_observed': any(c['watchdog'] == 'PASS' and c['encoder_watchdog'] == 'PASS' for c in cases),
                                                                     'saturation_observed': any(c.get('saturation_exercised') == 'OBSERVED' for c in cases)}
        if len(result.get('comparison', {})) == 3:
            eligible = {key: value for key, value in result['comparison'].items()
                        if value['target_not_met_cases'] == 0 and value['both_watchdogs_observed'] and value['saturation_observed']}
            if eligible:
                candidate = min(eligible, key=lambda k: eligible[k]['mean_wheel_rmse_rad_s'])
                result['experimental_candidate'] = candidate
                record(result, 'exploratory comparison', 'PARTIAL', f'{candidate} đạt mục tiêu đã nêu trong bộ thử và có RMSE trung bình nhỏ nhất trong các ứng viên; chưa có tiêu chí nghiệm thu wall-rate nên không thay cấu hình mặc định.')
            else:
                record(result, 'exploratory comparison', 'PARTIAL', 'Không chọn cấu hình: chưa có ứng viên đạt mục tiêu RMSE/STD ở tất cả lượt đồng thời quan sát được hai watchdog và bão hòa.')
    except KeyboardInterrupt:
        result['status'] = 'PARTIAL'; result['errors'].append('Người dùng ngắt pipeline; các lượt còn lại NOT_RUN.')
    except Exception as exc:
        result['errors'].append(f'{type(exc).__name__}: {exc}')
    finally:
        if lock is not None:
            import fcntl
            fcntl.flock(lock, fcntl.LOCK_UN); lock.close()
        result['not_run'] = max(0, len(CONFIGS) * len(MOTIONS) * 2 - len(result['scenarios']))
        if result['not_run']:
            record(result, 'remaining scenarios', 'NOT_RUN', str(result['not_run']))
        for step in ('build', 'unit and integration', 'workspace unit tests'):
            if not any(item['name'] == step for item in result['checks']):
                record(result, step, 'NOT_RUN', 'Điều kiện đầu vào hoặc bước trước chưa đạt.')
        for name in ('build.log', 'test.log'):
            if not (run / name).exists():
                (run / name).write_text('NOT_RUN: điều kiện đầu vào hoặc bước trước chưa đạt.\n', encoding='utf-8')
        (run / 'Plots').mkdir(exist_ok=True)
        result['log_excerpts']['Worker errors'] = '\n'.join(s.get('detail', '') for s in result['scenarios'] if s['status'] == 'FAIL')[-6000:]
        with (run / 'checks.csv').open('x', encoding='utf-8', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=('name', 'status', 'detail'))
            writer.writeheader(); writer.writerows(result['checks'])
        with (run / 'scenarios.csv').open('x', encoding='utf-8', newline='') as stream:
            fields = ('name', 'status', 'physics_hz', 'encoder_control_hz', 'target_0_1_rad_s', 'watchdog', 'encoder_watchdog')
            writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore')
            writer.writeheader(); writer.writerows(result['scenarios'])
        save_json(run / 'summary.json', result)
        write_report(run, result)
        print(f'REPORT: {run / "REPORT.md"}', flush=True)
    return 0 if result['status'] == 'PASS' else (1 if result['status'] == 'FAIL' else 2)


if __name__ == '__main__':
    raise SystemExit(main())
