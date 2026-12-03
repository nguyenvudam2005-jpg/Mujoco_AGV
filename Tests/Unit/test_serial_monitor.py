import importlib.util
import io
import json
from pathlib import Path
import zipfile


def test_record_display_and_export_are_independent(tmp_path):
    path = Path(__file__).resolve().parents[2] / 'Program/ROS2/ros2_ws/src/agv_trajectory/agv_trajectory/serial_monitor.py'
    spec = importlib.util.spec_from_file_location('serial_monitor', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    monitor = module.SerialMonitor(tmp_path)
    try:
        monitor.metadata = {'pid': {'kp': 0.02}, 'simulation': {'viewer_fps_limit': 20}}
        monitor.add('PID', 'INFO', 'FL setpoint=1 actual=0.9', 1.0,
                    {'wheel': 'FL', 'setpoint_rad_s': 1.0, 'physics_rate_hz': 400.0})
        monitor.action('clear')
        assert not monitor.state(0)['entries']
        monitor.action('record_stop')
        monitor.add('SYSTEM', 'WARNING', 'display only', 2.0)
        assert len(monitor.state(0)['entries']) == 1
        monitor.action('record_start')
        monitor.add('SYSTEM', 'ERROR', 'fault', 3.0)
        _, _, payload = monitor.export('zip', set())
        with zipfile.ZipFile(io.BytesIO(payload)) as archive:
            assert set(archive.namelist()) == {'telemetry.csv', 'motor_pid.csv', 'trajectory.csv', 'debug.log', 'summary.json'}
            assert b'FL setpoint=1' in archive.read('motor_pid.csv')
            assert b'physics_rate_hz' in archive.read('motor_pid.csv')
            assert b'display only' not in archive.read('debug.log')
            summary = json.loads(archive.read('summary.json'))
            assert summary['entries'] == 2
            assert summary['configuration']['pid']['kp'] == 0.02
        _, _, selected = monitor.export('txt', {'SYSTEM'}, {'ERROR'})
        assert b'fault' in selected and b'FL setpoint' not in selected
    finally:
        monitor.close()


def test_first_fault_preserves_pre_fault_data_even_if_recording_stopped(tmp_path):
    path = Path(__file__).resolve().parents[2] / 'Program/ROS2/ros2_ws/src/agv_trajectory/agv_trajectory/serial_monitor.py'
    spec = importlib.util.spec_from_file_location('serial_monitor_fault', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    monitor = module.SerialMonitor(tmp_path)
    try:
        monitor.action('record_stop')
        monitor.add('ENCODER', 'INFO', 'before fault', 4.0)
        monitor.action('clear')
        monitor.capture_first_fault('encoder_timeout', 5.0, {'viewer': 'exited'})
        monitor.capture_first_fault('later fault', 6.0)
        monitor.pending.join()
        event = json.loads(monitor.fault_path.read_text(encoding='utf-8'))
        assert event['reason'] == 'encoder_timeout'
        assert event['context']['viewer'] == 'exited'
        assert event['has_five_seconds'] is False
        assert event['entries'][0]['message'] == 'before fault'
        _, _, payload = monitor.export('zip', set())
        with zipfile.ZipFile(io.BytesIO(payload)) as archive:
            assert json.loads(archive.read('first_fault.json'))['sim_time'] == 5.0
    finally:
        monitor.close()


def test_export_uses_latest_run_and_records_even_when_display_recording_is_off(tmp_path):
    path = Path(__file__).resolve().parents[2] / 'Program/ROS2/ros2_ws/src/agv_trajectory/agv_trajectory/serial_monitor.py'
    spec = importlib.util.spec_from_file_location('serial_monitor_runs', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    monitor = module.SerialMonitor(tmp_path)
    try:
        monitor.action('record_stop')
        first = monitor.start_run(); monitor.add('SYSTEM', 'INFO', 'first run'); monitor.end_run()
        second = monitor.start_run(); monitor.add('SYSTEM', 'INFO', 'second run'); monitor.end_run()
        assert first != second
        _, _, data = monitor.export('zip', set())
        with zipfile.ZipFile(io.BytesIO(data)) as archive:
            assert b'second run' in archive.read('debug.log')
            assert b'first run' not in archive.read('debug.log')
            assert json.loads(archive.read('summary.json'))['run_id'] == second
    finally:
        monitor.close()
