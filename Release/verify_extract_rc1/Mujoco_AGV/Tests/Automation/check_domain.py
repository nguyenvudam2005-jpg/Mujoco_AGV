"""Fail closed if the selected ROS domain already contains visible nodes."""
import sys
import time
import rclpy

rclpy.init()
node = rclpy.create_node('agv_batch_domain_preflight')
deadline = time.monotonic() + 3.0
while rclpy.ok() and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.05)
names = [name for name in node.get_node_names() if name != node.get_name()]
print('visible_other_nodes:', names)
node.destroy_node()
rclpy.shutdown()
sys.exit(1 if names else 0)
