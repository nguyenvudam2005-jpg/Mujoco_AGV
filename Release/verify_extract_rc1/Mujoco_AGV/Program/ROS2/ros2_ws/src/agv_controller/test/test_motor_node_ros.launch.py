import atexit
import math
import tempfile
import time
import unittest
from pathlib import Path

import launch
import launch_testing.actions
import pytest
import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray
from launch_ros.actions import Node
from launch.actions import OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool, Trigger


@pytest.mark.launch_test
def generate_test_description():
    # Synthetic gains are test fixtures, not motor calibration.
    wheel_config = {'kp': 0.5, 'ki': 0.0, 'kd': 0.0, 'torque_min': -1.0,
                    'torque_max': 1.0, 'integral_min': -1.0, 'integral_max': 1.0,
                    'derivative_filter': 0.0, 'max_dt_s': 0.2}
    config = {
        'motor_controller': {'control_rate': 100.0, 'command_timeout': 0.5,
                             'encoder_timeout': 0.1, 'diagnostic_rate': 10.0,
                             'wheel_joint_names': [f'wheel_{wheel}_joint' for wheel in
                                                   ('fl', 'fr', 'rl', 'rr')]},
        'wheel_pid': {wheel: dict(wheel_config) for wheel in ('FL', 'FR', 'RL', 'RR')},
    }
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', suffix='.yaml',
                                     delete=False) as fixture:
        fixture_path = Path(fixture.name)
        try:
            yaml.safe_dump(config, fixture, sort_keys=False)
        except Exception:
            fixture.close()
            fixture_path.unlink(missing_ok=True)
            raise
    def cleanup_fixture(*_args, **_kwargs):
        fixture_path.unlink(missing_ok=True)
        return []

    atexit.register(cleanup_fixture)  # Fallback if the launch shutdown event is skipped.
    model = Path(__file__).resolve().parents[5] / 'Simulation/MuJoCo/models/robot_torque.xml'
    return launch.LaunchDescription([
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup_fixture)])),
        Node(package='agv_controller', executable='agv_motor_controller_node', output='screen',
             parameters=[{'pid_config_path': str(fixture_path), 'torque_model_path': str(model),
                          'use_sim_time': True, 'debug_pid_samples': True}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestMotorNode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_torque_watchdog_reset_and_diagnostics(self):
        node = rclpy.create_node('b42_test_client')
        outputs, diagnostics, samples = [], [], []
        node.create_subscription(Float64MultiArray, '/wheel/torque_command', outputs.append, 10)
        node.create_subscription(DiagnosticArray, '/diagnostics', diagnostics.append, 10)
        node.create_subscription(DiagnosticArray, '/motor_controller/pid_samples', samples.append, 1000)
        cmd = node.create_publisher(Float64MultiArray, '/wheel/command', 10)
        joints = node.create_publisher(JointState, '/joint_states', 10)
        clock = node.create_publisher(Clock, '/clock', 10)
        stop = node.create_client(SetBool, '/motor_controller/emergency_stop')
        reset = node.create_client(Trigger, '/motor_controller/reset')

        def spin(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.005)

        def call(client, request):
            self.assertTrue(client.wait_for_service(timeout_sec=5.0))
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            self.assertIsNotNone(future.result())
            return future.result()

        try:
            spin(1.0)
            self.assertTrue(outputs and all(v == 0.0 for v in outputs[-1].data))
            self.assertTrue(diagnostics)
            command = Float64MultiArray(data=[1.0, 2.0, -1.0, 4.0])
            sample = JointState()
            sample.name = ['wheel_rr_joint', 'wheel_fl_joint', 'wheel_rl_joint', 'wheel_fr_joint']
            sample.velocity = [0.5, 0.1, -0.2, 0.3]
            for step in range(1, 25):
                stamp = step * 10_000_000
                tick = Clock()
                tick.clock.nanosec = stamp
                sample.header.stamp = tick.clock
                clock.publish(tick)
                cmd.publish(command)
                joints.publish(sample)
                spin(0.012)
            expected = [0.45, 0.85, -0.4, 1.0]
            self.assertTrue(any(len(m.data) == 4 and all(abs(a - b) < 1e-8 for a, b in
                                zip(m.data, expected)) for m in outputs))
            self.assertTrue(all(abs(v) <= 1.0 for m in outputs for v in m.data))
            sample_values = [{v.key: v.value for v in s.values} for msg in samples for s in msg.status]
            self.assertTrue(sample_values)
            sequence = [int(v['pid_update_sequence']) for v in sample_values]
            self.assertTrue(all(b > a for a, b in zip(sequence, sequence[1:])))
            for message in samples:
                publish_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
                for status in message.status:
                    values = {v.key: v.value for v in status.values}
                    stamp_ns = int(values['pid_encoder_stamp_ns'])
                    self.assertGreaterEqual(stamp_ns, 10_000_000)
                    self.assertLessEqual(stamp_ns, 240_000_000)
                    self.assertEqual(stamp_ns % 10_000_000, 0)
                    self.assertGreaterEqual(publish_ns, stamp_ns)
                    self.assertGreater(float(values['pid_dt_ms']), 0.0)
                    self.assertLessEqual(float(values['pid_dt_ms']), 200.0)
                    self.assertEqual(values['pid_sample_valid'], 'true')
                    self.assertEqual(values['encoder_timeout'], 'false')
                    self.assertEqual(values['command_timeout'], 'false')
                    for wheel in ('fl', 'fr', 'rl', 'rr'):
                        self.assertAlmostEqual(float(values[f'{wheel}.error_rad_s']),
                            float(values[f'{wheel}.limited_setpoint_rad_s']) -
                            float(values[f'{wheel}.measurement_rad_s']), places=5)
            # Duplicate encoder stamps do not refresh the steady watchdog.
            for _ in range(15):
                joints.publish(sample)
                spin(0.015)
            self.assertEqual(list(outputs[-1].data), [0.0] * 4)
            self.assertTrue(any(any(s.message == 'encoder_timeout' for s in d.status)
                                for d in diagnostics))
            last_stamp = 250_000_000
            for step in range(1, 8):
                tick = Clock()
                tick.clock.nanosec = last_stamp + step * 10_000_000
                sample.header.stamp = tick.clock
                clock.publish(tick)
                joints.publish(sample)
                spin(0.012)
            self.assertEqual(list(outputs[-1].data), [0.0] * 4)
            self.assertTrue(any(
                s.message == 'encoder_timeout' and
                {'encoder_age_ms', 'encoder_dt_ms', 'encoder_samples_received',
                 'encoder_samples_rejected', 'encoder_reject_reason', 'pid_error_reason',
                 'controller_encoder_gap_p95_ms', 'encoder_fault_age_ms'} <=
                {v.key for v in s.values}
                for d in diagnostics for s in d.status))
            cmd.publish(command)
            spin(0.05)
            self.assertEqual(list(outputs[-1].data), [0.0] * 4)
            self.assertTrue(call(reset, Trigger.Request()).success)
            for step in range(8, 20):
                tick.clock.nanosec = last_stamp + step * 10_000_000
                sample.header.stamp = tick.clock
                clock.publish(tick)
                joints.publish(sample)
                cmd.publish(command)
                spin(0.012)
            self.assertTrue(any(any(abs(v) > 0.0 for v in m.data) for m in outputs[-15:]))
            command.data[0] = math.nan
            cmd.publish(command)
            spin(0.1)
            self.assertEqual(list(outputs[-1].data), [0.0] * 4)
            response = call(stop, SetBool.Request(data=True))
            self.assertTrue(response.success)
            self.assertFalse(call(reset, Trigger.Request()).success)
            self.assertTrue(call(stop, SetBool.Request(data=False)).success)
            self.assertTrue(call(reset, Trigger.Request()).success)
            spin(0.2)
            self.assertEqual(list(outputs[-1].data), [0.0] * 4)
        finally:
            node.destroy_node()
