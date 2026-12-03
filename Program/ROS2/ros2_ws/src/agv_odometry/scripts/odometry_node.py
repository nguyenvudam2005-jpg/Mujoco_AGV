#!/usr/bin/env python3
"""Encoder body twist plus IMU yaw-rate odometry; ground truth is never input."""
import math
import time


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class OdometryCore:
    def __init__(self, max_dt=0.1):
        self.max_dt = max_dt
        self.reset()

    def reset(self):
        self.x = self.y = self.yaw = 0.0
        self.stamp = None

    def update(self, stamp, vx, vy, wz):
        if not all(math.isfinite(v) for v in (stamp, vx, vy, wz)) or stamp < 0:
            raise ValueError('invalid odometry input')
        if self.stamp is None:
            self.stamp = stamp
            return False
        dt = stamp - self.stamp
        if dt <= 0:
            raise ValueError('non-increasing timestamp')
        self.stamp = stamp
        if dt > self.max_dt:
            raise ValueError('odometry sample gap')
        heading = self.yaw + wz * dt / 2
        self.x += (math.cos(heading) * vx - math.sin(heading) * vy) * dt
        self.y += (math.sin(heading) * vx + math.cos(heading) * vy) * dt
        self.yaw = wrap(self.yaw + wz * dt)
        return True


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import TwistStamped, TransformStamped
    from sensor_msgs.msg import Imu
    from nav_msgs.msg import Odometry
    from std_srvs.srv import Trigger
    from tf2_ros import TransformBroadcaster

    class OdometryNode(Node):
        def __init__(self):
            super().__init__('agv_odometry_node')
            self.core = OdometryCore(float(self.declare_parameter('max_dt_s', 0.1).value))
            self.imu = None
            self.imu_wall = None
            self.pub = self.create_publisher(Odometry, '/odom', 10)
            self.tf = TransformBroadcaster(self)
            self.create_subscription(Imu, '/imu/data', self.on_imu, 10)
            self.create_subscription(TwistStamped, '/kinematics/twist', self.on_twist, 10)
            self.create_service(Trigger, '/odometry/reset', self.on_reset)

        @staticmethod
        def seconds(stamp):
            return stamp.sec + stamp.nanosec * 1e-9

        def on_reset(self, _request, response):
            self.core.reset(); self.imu = None; self.imu_wall = None
            response.success = True; response.message = 'Odometry reset; fresh encoder and IMU required'
            return response

        def on_imu(self, msg):
            stamp = self.seconds(msg.header.stamp)
            wz = msg.angular_velocity.z
            if math.isfinite(wz) and stamp >= 0 and (self.imu is None or stamp > self.imu[0]):
                self.imu = (stamp, wz); self.imu_wall = time.monotonic()

        def on_twist(self, msg):
            stamp = self.seconds(msg.header.stamp)
            if (self.imu is None or time.monotonic() - self.imu_wall > 0.2 or
                    abs(stamp - self.imu[0]) > 0.1):
                self.core.stamp = None
                return
            vx, vy, wz = msg.twist.linear.x, msg.twist.linear.y, self.imu[1]
            try:
                updated = self.core.update(stamp, vx, vy, wz)
            except ValueError as error:
                self.get_logger().warning(str(error), throttle_duration_sec=2.0)
                return
            if not updated: return
            yaw = self.core.yaw
            out = Odometry(); out.header = msg.header; out.header.frame_id = 'odom'; out.child_frame_id = 'base_link'
            out.pose.pose.position.x = self.core.x; out.pose.pose.position.y = self.core.y
            out.pose.pose.orientation.z = math.sin(yaw / 2); out.pose.pose.orientation.w = math.cos(yaw / 2)
            out.twist.twist.linear.x = vx; out.twist.twist.linear.y = vy; out.twist.twist.angular.z = wz
            self.pub.publish(out)
            transform = TransformStamped(); transform.header = out.header; transform.child_frame_id = 'base_link'
            transform.transform.translation.x = self.core.x; transform.transform.translation.y = self.core.y
            transform.transform.rotation = out.pose.pose.orientation
            self.tf.sendTransform(transform)

    rclpy.init(args=args); node = OdometryNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
