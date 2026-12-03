"""Check the live stack and sensor topics without publishing control."""
import sys
import time
import json
import urllib.request
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, Imu
from rosgraph_msgs.msg import Clock
from diagnostic_msgs.msg import DiagnosticArray

rclpy.init()
node = rclpy.create_node('agv_master_readiness_probe')
seen = set()
for name, typ in (('/odom', Odometry), ('/joint_states', JointState), ('/imu/data', Imu),
                  ('/clock', Clock), ('/diagnostics', DiagnosticArray)):
    node.create_subscription(typ, name, lambda _msg, topic=name: seen.add(topic), 10)
required_nodes = {'agv_mujoco_bridge', 'agv_motor_controller_node', 'agv_kinematics_node',
                  'agv_odometry_node', 'agv_pose_controller', 'agv_control_center'}
required_topics = {'/odom', '/joint_states', '/imu/data', '/clock', '/diagnostics'}
deadline = time.monotonic() + 45
while rclpy.ok() and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.05)
    names = node.get_node_names()
    if required_nodes.issubset(set(names)) and all(names.count(n) == 1 for n in required_nodes) and required_topics <= seen:
        if (node.count_publishers('/clock') == 1 and node.count_publishers('/cmd_vel') == 1 and
                node.count_publishers('/wheel/torque_command') == 1 and node.count_publishers('/wheel/command') == 1):
            try:
                with urllib.request.urlopen('http://127.0.0.1:8765/api/state', timeout=0.5) as response:
                    state = json.load(response)
                if state.get('connected') is True:
                    print('Required nodes, live topics and control readiness observed; viewer and performance are independent.')
                    node.destroy_node(); rclpy.shutdown(); sys.exit(0)
            except (OSError, ValueError): pass
print('Readiness timeout; nodes:', node.get_node_names(), 'topics observed:', sorted(seen))
node.destroy_node(); rclpy.shutdown(); sys.exit(1)
