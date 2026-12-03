#!/usr/bin/env python3
"""Experimental proportional pose controller; velocities are body-frame SI."""
import math
import time


def compute(pose, target, max_linear, max_yaw, kp_xy, kp_yaw):
    x, y, yaw = pose; tx, ty, tyaw = target
    ex, ey = tx - x, ty - y
    vx = kp_xy * (math.cos(yaw) * ex + math.sin(yaw) * ey)
    vy = kp_xy * (-math.sin(yaw) * ex + math.cos(yaw) * ey)
    norm = math.hypot(vx, vy)
    if norm > max_linear:
        vx *= max_linear / norm; vy *= max_linear / norm
    error_yaw = (tyaw - yaw + math.pi) % (2 * math.pi) - math.pi
    return vx, vy, max(-max_yaw, min(max_yaw, kp_yaw * error_yaw))


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry

    class PoseNode(Node):
        def __init__(self):
            super().__init__('agv_pose_controller')
            self.kp_xy = float(self.declare_parameter('kp_xy', 0.8).value)
            self.kp_yaw = float(self.declare_parameter('kp_yaw', 1.0).value)
            self.max_linear = float(self.declare_parameter('max_linear_m_s', 0.15).value)
            self.max_yaw = float(self.declare_parameter('max_yaw_rad_s', 0.5).value)
            self.max_accel = float(self.declare_parameter('max_accel_m_s2', 0.4).value)
            self.max_yaw_accel = float(self.declare_parameter('max_yaw_accel_rad_s2', 1.0).value)
            self.stale = float(self.declare_parameter('state_timeout_s', 0.3).value)
            params = (self.kp_xy, self.kp_yaw, self.max_linear, self.max_yaw, self.max_accel, self.max_yaw_accel, self.stale)
            if not all(math.isfinite(x) and x > 0 for x in params): raise ValueError('invalid pose controller parameter')
            self.pose = None; self.target = None; self.pose_time = self.target_time = 0.0
            self.previous = (0.0, 0.0, 0.0); self.previous_time = time.monotonic()
            self.pub = self.create_publisher(Twist, '/auto/cmd_vel', 10)
            self.create_subscription(Odometry, '/odom', self.on_odom, 10)
            self.create_subscription(PoseStamped, '/trajectory/target', self.on_target, 10)
            self.create_timer(0.02, self.tick)

        @staticmethod
        def extract(pose):
            q = pose.orientation
            norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
            if not math.isfinite(norm) or norm < 1e-9: raise ValueError('invalid quaternion')
            x, y, z, w = q.x/norm, q.y/norm, q.z/norm, q.w/norm
            yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
            result = (pose.position.x, pose.position.y, yaw)
            if not all(math.isfinite(v) for v in result): raise ValueError('invalid pose')
            return result

        def on_odom(self, msg):
            try:
                if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link': raise ValueError('invalid odometry frame')
                self.pose = self.extract(msg.pose.pose); self.pose_time = time.monotonic()
            except ValueError:
                self.pose = None

        def on_target(self, msg):
            try:
                if msg.header.frame_id != 'odom': raise ValueError('invalid target frame')
                self.target = self.extract(msg.pose); self.target_time = time.monotonic()
            except ValueError:
                self.target = None

        def tick(self):
            now = time.monotonic(); dt = max(0.0, min(now - self.previous_time, 0.1)); self.previous_time = now
            if self.pose is None or self.target is None or now - self.pose_time >= self.stale or now - self.target_time >= self.stale:
                output = (0.0, 0.0, 0.0)
            else:
                desired = compute(self.pose, self.target, self.max_linear, self.max_yaw, self.kp_xy, self.kp_yaw)
                dx = desired[0] - self.previous[0]; dy = desired[1] - self.previous[1]
                norm = math.hypot(dx, dy); bound = self.max_accel * dt
                if norm > bound and norm > 0: dx *= bound / norm; dy *= bound / norm
                dz = max(-self.max_yaw_accel * dt, min(self.max_yaw_accel * dt, desired[2] - self.previous[2]))
                output = (self.previous[0] + dx, self.previous[1] + dy, self.previous[2] + dz)
            self.previous = output
            msg = Twist(); msg.linear.x, msg.linear.y, msg.angular.z = output
            self.pub.publish(msg)

    rclpy.init(args=args); node = PoseNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.pub.publish(Twist()); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
