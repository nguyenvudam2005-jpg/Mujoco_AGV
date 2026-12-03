"""Automation levels for the master stack; reports do not imply physical acceptance."""
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import urllib.error
import urllib.request

from common import BUILD_ROOT, COLCON, ROOT, VENV_PYTHON, WS, new_run, run_logged, save_json, tail
from generate_report import write_report


def request(path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request('http://127.0.0.1:8765' + path, data=data,
                                 headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=10 if path.startswith('/api/serial/export') else 2) as response:
        return response.read()


def wait_state(predicate, duration, process):
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        if process.poll() is not None: raise RuntimeError('Demo process exited during test')
        try:
            state = json.loads(request('/api/state'))
            if predicate(state): return state
        except (OSError, ValueError, urllib.error.URLError): pass
        time.sleep(0.1)
    raise TimeoutError('System state did not reach expected condition')


def run_tests(level):
    from run_agv import environment, stop_group
    out = new_run('MasterTest_' + level)
    result = {'batch': f'Master {level.upper()}', 'status': 'BLOCKED', 'checks': [], 'errors': [],
              'limitations': ['Hiển thị HTML được kiểm tra qua HTTP; chưa xác minh trình duyệt đồ họa.',
                              'Tiêu chí nghiệm thu RMSE, sai số đích và an toàn chưa được xác nhận.',
                              'Không thay ground truth cho odometry trong điều khiển.'],
              'next_steps': ['Xem log và chạy trên Ubuntu/VMware trước khi đánh giá nghiệm thu.']}
    process = None; stream = None
    try:
        env = environment(True)
        if level in ('standard', 'full'):
            test_base = out / 'colcon_test_results'
            command = [VENV_PYTHON, COLCON, '--log-base', BUILD_ROOT/'log', 'test',
                       '--build-base', BUILD_ROOT/'build', '--install-base', BUILD_ROOT/'install',
                       '--test-result-base', test_base, '--executor', 'sequential', '--event-handlers', 'console_direct+']
            status = run_logged(command, out/'test.log', env, WS)
            report = run_logged([VENV_PYTHON, COLCON, 'test-result', '--verbose', '--test-result-base', test_base],
                                out/'test_result.log', env, WS)
            from run_motor_pid import assess_colcon_log
            test_status, detail = assess_colcon_log(out/'test_result.log')
            if status['returncode'] != 0 or report['returncode'] != 0 or not list(test_base.rglob('*.xml')): test_status = 'FAIL'
            result['checks'].append({'name': 'ROS unit/integration', 'status': test_status, 'detail': str(detail)})
            result['log_excerpts'] = {'Test result': tail(out/'test_result.log', 60)}
            if test_status != 'PASS':
                result['status'] = 'FAIL' if test_status == 'FAIL' else 'PARTIAL'
                raise RuntimeError('ROS tests failed or skipped; demo checks not started')
            unit = run_logged([VENV_PYTHON, '-m', 'pytest', '-q', ROOT/'Tests/Unit'], out/'unit.log', env, ROOT)
            result['checks'].append({'name': 'Workspace unit', 'status': 'PASS' if unit['returncode'] == 0 else 'FAIL', 'detail': str(unit)})
            if unit['returncode'] != 0: result['status'] = 'FAIL'; raise RuntimeError('Workspace tests failed')
        stream = (out/'demo.log').open('x', encoding='utf-8')
        process = subprocess.Popen([str(VENV_PYTHON), str(ROOT/'run_agv.py'), '--mode', 'demo', '--headless'],
                                   env=env, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        wait_state(lambda s: s.get('connected') is True, 70, process)
        html = request('/')
        if b'/api/state' not in html or b'/api/action' not in html: raise RuntimeError('Dashboard API wiring missing from HTML')
        result['checks'].append({'name': 'Dashboard HTTP/readiness', 'status': 'PARTIAL',
                                 'detail': 'HTML và state endpoint hoạt động; chưa có kiểm thử browser hiển thị.'})
        request('/api/action', {'action': 'configure', 'shape': 'line', 'length': 0.2, 'width': 0.2,
                                'speed': 0.1, 'yaw': 0.0, 'loops': 1, 'tolerance': 0.05})
        request('/api/action', {'action': 'start'})
        wait_state(lambda s: s.get('state') == 'running', 10, process)
        request('/api/action', {'action': 'stop'})
        wait_state(lambda s: s.get('state') == 'stopped', 10, process)
        result['checks'].append({'name': 'Start/Stop', 'status': 'PASS', 'detail': 'Đã quan sát chuyển trạng thái qua ROS/HTTP.'})
        request('/api/action', {'action': 'start'})
        state = wait_state(lambda s: s.get('state') in ('completed', 'fault'), 180, process)
        if state.get('state') != 'completed': raise RuntimeError('Straight path failed: ' + str(state.get('error')))
        result['checks'].append({'name': 'Straight smoke trajectory', 'status': 'PARTIAL',
                                 'detail': 'Đã quan sát completed; kết quả cần đối chiếu ground truth và tiêu chí.'})
        result['observed_results'] = state.get('results')
        if level == 'full':
            for shape in ('square', 'rectangle', 'l', 'triangle'):
                request('/api/action', {'action': 'configure', 'shape': shape, 'length': 0.2, 'width': 0.2,
                                        'speed': 0.1, 'yaw': 0.0, 'loops': 1, 'tolerance': 0.05})
                request('/api/action', {'action': 'start'})
                wait_state(lambda s: s.get('state') == 'running', 10, process)
                state = wait_state(lambda s: s.get('state') in ('completed', 'fault'), 180, process)
                if state.get('state') != 'completed': raise RuntimeError(shape + ' failed: ' + str(state.get('error')))
                result['checks'].append({'name': shape + ' smoke trajectory', 'status': 'PARTIAL',
                                         'detail': 'Đã quan sát completed; chưa có tiêu chí nghiệm thu vật lý.'})
        if level == 'standard':
            result['checks'].append({'name': 'Square, rectangle, L, triangle', 'status': 'NOT_RUN',
                                     'detail': 'Chạy với FULL để kiểm tra các hình còn lại.'})
        if level in ('standard', 'full'):
            result['checks'].append({'name': 'Odometry drift, pose, watchdog end-to-end', 'status': 'NOT_RUN',
                                     'detail': 'Cần kiểm thử tích hợp và tiêu chí nghiệm thu được xác nhận.'})
        result['status'] = 'PARTIAL'
    except KeyboardInterrupt:
        result['status'] = 'PARTIAL'; result['errors'].append('User interrupted test')
    except Exception as error:
        if process is not None and result['status'] != 'FAIL': result['status'] = 'FAIL'
        result['errors'].append(f'{type(error).__name__}: {error}')
    finally:
        if process is not None: stop_group(process)
        if stream is not None: stream.close()
        if (out/'demo.log').exists(): result.setdefault('log_excerpts', {})['Demo'] = tail(out/'demo.log', 60)
        if level == 'full':
            result['checks'].append({'name': 'Motor A/B/C', 'status': 'NOT_RUN',
                                     'detail': 'Không chạy lại 48 lượt; tham khảo bằng chứng Batch01 hiện có.'})
        save_json(out/'summary.json', result); write_report(out, result)
        print(f'REPORT: {out / "REPORT.md"}')
    return 1 if result['status'] == 'FAIL' else 2
