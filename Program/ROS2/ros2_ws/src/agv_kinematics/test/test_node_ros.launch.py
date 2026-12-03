import math
import time
import unittest

import launch
import launch_testing.actions
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import pytest
import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


@pytest.mark.launch_test
def generate_test_description():
    geometry = PathJoinSubstitution([
        FindPackageShare('agv_description'), 'config', 'robot.yaml',
    ])
    return launch.LaunchDescription([
        Node(package='agv_kinematics', executable='agv_kinematics_node',
             parameters=[{'geometry_path': geometry, 'command_rate': 100.0,
                          'command_timeout': 0.5, 'use_sim_time': True}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestNodeROS(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('b33_test_client')
        self.commands = []
        self.twists = []
        self.node.create_subscription(Float64MultiArray, '/wheel/command', self.commands.append, 10)
        self.node.create_subscription(TwistStamped, '/kinematics/twist', self.twists.append, 10)
        self.cmd = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.joints = self.node.create_publisher(JointState, '/joint_states', 10)
        self.assertTrue(self.wait_until(
            lambda: self.cmd.get_subscription_count() > 0 and self.joints.get_subscription_count() > 0))

    def tearDown(self):
        self.node.destroy_node()

    def wait_until(self, predicate, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return True
            rclpy.spin_once(self.node, timeout_sec=0.02)
        return bool(predicate())

    def test_messages_timeout_and_invalid(self):
        # The timer uses wall time even though use_sim_time=true and /clock is absent.
        self.assertTrue(self.wait_until(lambda: any(list(x.data) == [0.0] * 4 for x in self.commands)))
        command = Twist()
        command.linear.x = 0.05
        self.cmd.publish(command)
        self.assertTrue(self.wait_until(lambda: any(
            len(x.data) == 4 and all(abs(v - 1.0) < 1e-9 for v in x.data)
            for x in self.commands)))

        joint = JointState()
        joint.header.stamp.sec = 42
        joint.header.stamp.nanosec = 123
        joint.name = ['wheel_rr_joint', 'wheel_fl_joint', 'wheel_rl_joint', 'wheel_fr_joint']
        joint.velocity = [1.0] * 4
        self.joints.publish(joint)
        self.assertTrue(self.wait_until(lambda: len(self.twists) > 0))
        estimate = self.twists[-1]
        self.assertEqual(estimate.header.frame_id, 'base_link')
        self.assertEqual((estimate.header.stamp.sec, estimate.header.stamp.nanosec), (42, 123))
        self.assertAlmostEqual(estimate.twist.linear.x, 0.05)
        self.assertAlmostEqual(estimate.twist.linear.y, 0.0)
        self.assertAlmostEqual(estimate.twist.angular.z, 0.0)

        count = len(self.twists)
        joint.velocity[0] = math.nan
        self.joints.publish(joint)
        # Allow the invalid message to be processed; no estimate should be emitted.
        end = time.monotonic() + 0.2
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        self.assertEqual(len(self.twists), count)

        self.commands.clear()
        command.linear.x = 0.05
        self.cmd.publish(command)
        self.assertTrue(self.wait_until(lambda: self.commands and len(self.commands[-1].data) == 4 and
                         all(abs(v - 1.0) < 1e-9 for v in self.commands[-1].data)))
        self.commands.clear()
        command.linear.x = math.nan
        self.cmd.publish(command)
        self.assertTrue(self.wait_until(lambda: self.commands and list(self.commands[-1].data) == [0.0] * 4))
        self.commands.clear()
        command.linear.x = 0.05
        self.cmd.publish(command)
        self.assertTrue(self.wait_until(lambda: self.commands and len(self.commands[-1].data) == 4 and
                         all(abs(v - 1.0) < 1e-9 for v in self.commands[-1].data)))
        self.assertTrue(self.wait_until(lambda: self.commands and list(self.commands[-1].data) == [0.0] * 4,
                                       timeout=2.0))
