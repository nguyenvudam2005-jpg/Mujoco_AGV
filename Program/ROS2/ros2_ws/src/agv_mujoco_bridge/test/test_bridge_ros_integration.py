"""ROS integration checks; run only in an isolated, sourced ROS 2 environment."""
import os
from pathlib import Path
import subprocess
import time
import unittest
from types import SimpleNamespace

try:
    import rclpy
    from std_msgs.msg import Float64MultiArray
    from rosgraph_msgs.msg import Clock
except ImportError:
    rclpy = None


MODELS = Path(__file__).resolve().parents[5] / 'Simulation/MuJoCo/models'


@unittest.skipIf(rclpy is None, 'ROS 2 Python environment unavailable')
class TestBridgeROS(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def check_mode(self, mode, world):
        process = subprocess.Popen([
            'ros2', 'run', 'agv_mujoco_bridge', 'bridge_node', '--ros-args',
            '-p', 'model_path:=' + str(MODELS / world), '-p', 'actuator_mode:=' + mode,
        ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=os.environ.copy())
        node = rclpy.create_node('b43_test_' + mode)
        speed = node.create_publisher(Float64MultiArray, '/wheel/command', 10)
        torque = node.create_publisher(Float64MultiArray, '/wheel/torque_command', 10)
        clocks = []
        node.create_subscription(Clock, '/clock', clocks.append, 10)
        try:
            end = time.monotonic() + 15
            while time.monotonic() < end and process.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.05)
                expected = speed if mode == 'velocity' else torque
                other = torque if mode == 'velocity' else speed
                if expected.get_subscription_count() and clocks:
                    self.assertEqual(other.get_subscription_count(), 0)
                    expected.publish(Float64MultiArray(data=[0.0, 0.1, -0.1, 0.0]))
                    rclpy.spin_once(node, timeout_sec=0.05)
                    self.assertIsNone(process.poll())
                    return
            self.fail('Bridge did not subscribe to expected topic and publish clock')
        finally:
            node.destroy_node()
            if process.poll() is None:
                process.terminate()
            process.wait(timeout=10)

    def test_velocity(self):
        self.check_mode('velocity', 'world.xml')

    def test_torque(self):
        self.check_mode('torque', 'world_torque.xml')

    def test_mismatched_model_fails_startup(self):
        for mode, world in [('velocity', 'world_torque.xml'), ('torque', 'world.xml')]:
            result = subprocess.run([
                'ros2', 'run', 'agv_mujoco_bridge', 'bridge_node', '--ros-args',
                '-p', 'model_path:=' + str(MODELS / world), '-p', 'actuator_mode:=' + mode,
            ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=15)
            self.assertNotEqual(result.returncode, 0, result.stdout)

    def test_invalid_command_and_watchdog_zero_controls(self):
        import mujoco
        import numpy as np
        from agv_mujoco_bridge.bridge_node import BridgeNode
        from agv_mujoco_bridge.actuator_contract import actuator_contract

        model = mujoco.MjModel.from_xml_path(str(MODELS / 'world_torque.xml'))
        wheels = ('fl', 'fr', 'rl', 'rr')
        ids = [model.actuator('motor_' + w).id for w in wheels]
        joints = [model.joint('wheel_' + w + '_joint').id for w in wheels]
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        fake = SimpleNamespace(model=model, data=data, actuators=ids, actuator_mode='torque',
                               contracts=actuator_contract(model, 'torque', mujoco, ids, joints),
                               command=np.zeros(4), last_command_time=None, last_invalid_log=0.0,
                               debug_csv=None,
                               timeout=0.5, dt=model.opt.timestep, steps=0, strides=[1000] * 3,
                               clock_pub=SimpleNamespace(publish=lambda msg: None),
                               get_logger=lambda: SimpleNamespace(warning=lambda msg: None))
        fake._check_state = lambda: BridgeNode._check_state(fake)
        BridgeNode.on_command(fake, Float64MultiArray(data=[0.25] * 4))
        fake.last_command_time = time.monotonic() - 1.0
        BridgeNode.step(fake)
        self.assertTrue(np.all(data.ctrl[ids] == 0.0))
        BridgeNode.on_command(fake, Float64MultiArray(data=[0.25] * 4))
        data.ctrl[ids] = fake.command
        BridgeNode.on_command(fake, Float64MultiArray(data=[float('nan')] * 4))
        self.assertTrue(np.all(data.ctrl[ids] == 0.0))
        self.assertIsNone(fake.last_command_time)


if __name__ == '__main__':
    unittest.main()
