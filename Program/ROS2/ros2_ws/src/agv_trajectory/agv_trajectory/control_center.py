"""Local ROS command arbiter, reference generator and HTTP monitoring endpoint."""
import csv
import json
import math
import os
from pathlib import Path
import queue
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit, parse_qs

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from rosgraph_msgs.msg import Clock as ClockMsg
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool
from diagnostic_msgs.msg import DiagnosticArray

from agv_trajectory.planning import make_path, reference, slew, path_duration, settling_ready, settling_window
from agv_trajectory.serial_monitor import SerialMonitor, GROUPS


def yaw_of(q):
    norm = math.sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z)
    if not math.isfinite(norm) or norm < 1e-9: raise ValueError('invalid quaternion')
    w, x, y, z = q.w/norm, q.x/norm, q.y/norm, q.z/norm
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def limited(value, maximum):
    value = float(value)
    if not math.isfinite(value) or abs(value) > maximum: raise ValueError('command outside allowed range')
    return value


class ControlCenter(Node):
    def __init__(self):
        super().__init__('agv_control_center')
        self.queue = queue.Queue(maxsize=256); self.lock = threading.Lock(); self.snapshot = {}
        # Simulation-only provisional thresholds; acceptance needs measured validation.
        self.settle_linear = float(self.declare_parameter('settle_linear_m_s', 0.02).value)
        self.settle_yaw_rate = float(self.declare_parameter('settle_yaw_rate_rad_s', 0.03).value)
        self.settle_wheel = float(self.declare_parameter('settle_wheel_rad_s', 0.3).value)
        self.settle_dwell = float(self.declare_parameter('settle_dwell_sim_s', 0.5).value)
        if not all(math.isfinite(v) and v > 0 for v in (self.settle_linear, self.settle_yaw_rate, self.settle_wheel, self.settle_dwell)):
            raise ValueError('settling limits must be finite and positive')
        self.settle_since = None
        self.serial = SerialMonitor()
        try: self.serial.metadata = json.loads(os.environ.get('AGV_MONITOR_CONFIG', '{}'))
        except ValueError: self.get_logger().warning('Invalid AGV_MONITOR_CONFIG; configuration unavailable')
        self.serial.metadata['settling'] = {'linear_m_s': self.settle_linear, 'yaw_rate_rad_s': self.settle_yaw_rate,
                                           'wheel_rad_s': self.settle_wheel, 'dwell_sim_s': self.settle_dwell,
                                           'status': 'ASSUMED'}
        self.serial_imu = None; self.serial_diag = None; self.serial_torque_wall = None
        self.serial_performance = None; self.serial_perf_wall = None
        self.clock_wall = None; self.viewer_wall = None; self.viewer_status = None
        self.serial_encoder_stamp = self.serial_imu_stamp = None
        self.serial_encoder_receive = self.serial_imu_receive = None
        self.serial_motor_receive = None
        self.serial_encoder_count = 0; self.serial_encoder_time = time.monotonic(); self.serial_encoder_rate = None
        self.serial_encoder_max_gap = None
        self.serial_encoder_sim_start = None; self.serial_encoder_sim_count = 0; self.serial_encoder_sim_rate = None
        self.serial_diag_sim_stamp = None; self.serial_pid_sim_rate = None
        self.serial_logging_time = time.monotonic(); self.serial_logging_previous = 0.0
        self.mode = 'idle'; self.state = 'idle'; self.error = None; self.estop = False
        self.config = {'shape': 'square', 'length': 2.0, 'width': 2.0, 'speed': 0.1,
                       'yaw': 0.0, 'loops': 1, 'tolerance': 0.05}
        self.points = []; self.path_odom = []; self.path_truth = []; self.rows = []
        self.pose = self.truth = None; self.velocity = None; self.wheels = None; self.torque = None
        self.encoder_wall = self.imu_wall = self.odom_wall = self.auto_wall = None
        self.odom_stamp = None; self.auto = Twist(); self.manual = Twist(); self.manual_wall = 0.0
        self.elapsed = 0.0; self.last_sim = None; self.target_ref = None; self.target_stamp = None
        self.target_index = 0; self.end_elapsed = None; self.estop_confirmed = None; self.results = None
        self.truth_alignment = None; self.truth_wall = None
        self.motor_state = None; self.motor_wall = None; self.pid_sequence = None; self.pid_rate = None
        self.reset_signal = os.environ.get('AGV_RESET_SIGNAL')
        self.last_command = (0.0, 0.0, 0.0); self.last_command_wall = time.monotonic()
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.target_pub = self.create_publisher(PoseStamped, '/trajectory/target', 10)
        self.stop_client = self.create_client(SetBool, '/motor_controller/emergency_stop')
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 10)
        self.create_subscription(Twist, '/auto/cmd_vel', self.on_auto, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 10)
        self.create_subscription(Float64MultiArray, '/wheel/torque_command', self.on_torque, 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostic, 10)
        self.create_subscription(ClockMsg, '/clock', self.on_clock, 10)
        self.create_timer(0.02, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(0.2, self.serial_tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        host = self.declare_parameter('web_host', '127.0.0.1').value
        port = int(self.declare_parameter('web_port', 8765).value)
        if host != '127.0.0.1': raise ValueError('Control Center currently requires localhost; use SSH tunnel for remote access')
        self.html = (Path(get_package_share_directory('agv_trajectory')) / 'web/index.html').read_bytes()
        center = self
        class Handler(BaseHTTPRequestHandler):
            def reply(self, status, body, kind='application/json'):
                self.send_response(status); self.send_header('Content-Type', kind)
                self.send_header('Cache-Control', 'no-store'); self.end_headers(); self.wfile.write(body)
            def do_GET(self):
                parsed = urlsplit(self.path); params = parse_qs(parsed.query)
                if parsed.path == '/': return self.reply(200, center.html, 'text/html; charset=utf-8')
                if parsed.path == '/api/serial':
                    try: since = max(0, int(params.get('since', ['0'])[0]))
                    except ValueError: return self.reply(400, b'{}')
                    return self.reply(200, json.dumps(center.serial.state(since), allow_nan=False).encode())
                if parsed.path == '/api/serial/export':
                    groups = set(params.get('groups', [''])[0].split(',')) - {''}
                    levels = set(params.get('levels', [''])[0].split(',')) - {''}
                    if not groups.issubset(GROUPS) or not levels.issubset({'INFO', 'WARNING', 'ERROR'}): return self.reply(400, b'{}')
                    try: name, kind, body = center.serial.export(params.get('format', ['zip'])[0], groups, levels)
                    except (ValueError, OSError): return self.reply(500, b'{}')
                    self.send_response(200); self.send_header('Content-Type', kind)
                    self.send_header('Content-Disposition', f'attachment; filename="{name}"')
                    self.send_header('Cache-Control', 'no-store'); self.end_headers(); self.wfile.write(body); return
                if parsed.path == '/api/state':
                    with center.lock: body = json.dumps(center.snapshot, allow_nan=False).encode()
                    return self.reply(200, body)
                self.reply(404, b'{}')
            def do_POST(self):
                if self.path not in ('/api/action', '/api/serial'): return self.reply(404, b'{}')
                # Prevent websites hosted on other origins from issuing control requests.
                origin = self.headers.get('Origin')
                if origin not in (None, f'http://127.0.0.1:{port}', f'http://localhost:{port}'):
                    return self.reply(403, b'{"error":"origin rejected"}')
                try:
                    length = int(self.headers.get('Content-Length', '0'))
                    if not 0 < length <= 4096: raise ValueError('invalid request size')
                    obj = json.loads(self.rfile.read(length))
                    if not isinstance(obj, dict): raise ValueError('expected object')
                    if self.path == '/api/serial':
                        center.serial.action(obj.get('action'))
                        return self.reply(200, b'{"success":true}')
                    center.queue.put_nowait((time.monotonic(), obj))
                    self.reply(202, b'{"accepted":true}')
                except (ValueError, json.JSONDecodeError, queue.Full): self.reply(400, b'{"error":"invalid or busy"}')
            def log_message(self, *_args): pass
        self.server = ThreadingHTTPServer((host, port), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True); self.thread.start()

    def on_odom(self, msg):
        try:
            p = msg.pose.pose; yaw = yaw_of(p.orientation)
            values = (p.position.x, p.position.y, yaw, msg.twist.twist.linear.x,
                      msg.twist.twist.linear.y, msg.twist.twist.angular.z)
            if msg.header.frame_id != 'odom' or not all(math.isfinite(v) for v in values): raise ValueError('invalid odom')
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.odom_stamp is not None and stamp <= self.odom_stamp: raise ValueError('stale odom timestamp')
            self.odom_stamp = stamp; self.odom_wall = time.monotonic(); self.pose = values[:3]
            self.velocity = {'vx': values[3], 'vy': values[4], 'wz': values[5]}
            if self.state in ('running', 'paused'): self.path_odom.append(list(values[:2])); self.path_odom = self.path_odom[-20000:]
        except ValueError: self.pose = None

    def on_truth(self, msg):
        try:
            p = msg.pose.pose; values = (p.position.x, p.position.y, yaw_of(p.orientation))
            if not all(math.isfinite(v) for v in values): return
            self.truth = values
            self.truth_wall = time.monotonic()
            if self.truth_alignment is not None and self.state in ('running', 'paused'):
                ox, oy, angle, tx, ty = self.truth_alignment
                dx, dy = values[0] - tx, values[1] - ty
                x = ox + math.cos(angle)*dx - math.sin(angle)*dy
                y = oy + math.sin(angle)*dx + math.cos(angle)*dy
                self.path_truth.append([x, y]); self.path_truth = self.path_truth[-20000:]
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                if self.state == 'running' and self.target_ref is not None and abs(stamp - self.target_stamp) <= 0.05:
                    error = math.hypot(x-self.target_ref[0], y-self.target_ref[1])
                    yaw_error = (self.config['yaw'] - (values[2]+angle) + math.pi) % (2*math.pi) - math.pi
                    aligned = self.pose is not None and self.odom_stamp is not None and abs(stamp - self.odom_stamp) <= 0.05
                    odom = self.pose if aligned else (None, None, None)
                    velocity = self.velocity if aligned else None
                    self.rows.append((stamp, self.target_ref[0], self.target_ref[1], x, y, error, yaw_error,
                                      *odom, *(velocity[k] if velocity else None for k in ('vx', 'vy', 'wz'))))
        except ValueError: pass

    def on_auto(self, msg):
        v = (msg.linear.x, msg.linear.y, msg.angular.z)
        if all(math.isfinite(x) for x in v): self.auto = msg; self.auto_wall = time.monotonic()
        else: self.auto_wall = None

    def on_joints(self, msg):
        names = [f'wheel_{x}_joint' for x in ('fl','fr','rl','rr')]
        if len(msg.name) != len(msg.velocity) or any(msg.name.count(n) != 1 for n in names): return
        values = [msg.velocity[msg.name.index(n)] for n in names]
        if all(math.isfinite(x) for x in values):
            received = time.monotonic()
            if self.encoder_wall is not None:
                gap = received - self.encoder_wall
                self.serial_encoder_max_gap = max(self.serial_encoder_max_gap or 0.0, gap)
            self.wheels = values; self.encoder_wall = received; self.serial_encoder_count += 1
            self.serial_encoder_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.serial_encoder_receive = time.time()
            if self.serial_encoder_sim_start is None:
                self.serial_encoder_sim_start = self.serial_encoder_stamp
            else:
                self.serial_encoder_sim_count += 1
            dt = self.encoder_wall - self.serial_encoder_time
            if dt >= 1:
                self.serial_encoder_rate = self.serial_encoder_count / dt
                sim_dt = self.serial_encoder_stamp - self.serial_encoder_sim_start
                self.serial_encoder_sim_rate = self.serial_encoder_sim_count / sim_dt if sim_dt > 0 else None
                self.serial_encoder_sim_count = 0; self.serial_encoder_sim_start = self.serial_encoder_stamp
                self.serial_encoder_count = 0; self.serial_encoder_time = self.encoder_wall

    def on_imu(self, msg):
        if math.isfinite(msg.angular_velocity.z):
            self.imu_wall = time.monotonic()
            self.serial_imu_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.serial_imu_receive = time.time()
            vals = [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
                    msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]
            self.serial_imu = [v if math.isfinite(v) else None for v in vals]

    def on_torque(self, msg):
        if len(msg.data) == 4 and all(math.isfinite(x) for x in msg.data):
            self.torque = list(msg.data); self.serial_torque_wall = time.monotonic()

    def on_clock(self, _msg):
        self.clock_wall = time.monotonic()

    def on_diagnostic(self, msg):
        for status in msg.status:
            if status.name == 'agv_viewer':
                self.viewer_status = {x.key: x.value for x in status.values}
                self.viewer_wall = time.monotonic()
                continue
            if status.name == 'agv_mujoco_performance':
                try:
                    values = {x.key: float(x.value) for x in status.values}
                    if all(math.isfinite(v) for v in values.values()):
                        self.serial_performance = values; self.serial_perf_wall = time.monotonic()
                except ValueError: pass
                continue
            if status.name != 'agv_motor_controller': continue
            values = {x.key: x.value for x in status.values}; now = time.monotonic()
            self.serial_motor_receive = time.time()
            self.serial_diag = values
            try: sequence = int(values['pid_update_sequence'])
            except (KeyError, ValueError): sequence = None
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.motor_wall is not None and self.pid_sequence is not None and sequence is not None and sequence >= self.pid_sequence:
                self.pid_rate = (sequence - self.pid_sequence) / max(now - self.motor_wall, 1e-9)
                sim_dt = stamp - self.serial_diag_sim_stamp if self.serial_diag_sim_stamp is not None else 0.0
                self.serial_pid_sim_rate = (sequence - self.pid_sequence) / sim_dt if sim_dt > 0 else None
            else: self.serial_pid_sim_rate = None
            self.serial_diag_sim_stamp = stamp
            self.pid_sequence = sequence; self.motor_wall = now; self.motor_state = values.get('state')

    def healthy(self):
        return self.feedback_fault() is None

    def feedback_fault(self):
        now = time.monotonic()
        reasons = []
        if self.pose is None: reasons.append('Odometry unavailable or invalid')
        for name, stamp, limit in (('Odometry', self.odom_wall, 0.3), ('Encoder', self.encoder_wall, 0.3),
                                   ('IMU', self.imu_wall, 0.3), ('Motor diagnostic', self.motor_wall, 0.5)):
            if stamp is None: reasons.append(f'{name} has not arrived')
            else:
                age = now - stamp
                if age >= limit: reasons.append(f'{name} receive timeout: {age:.3f} s (limit {limit:.3f} s)')
        if self.motor_state in ('encoder_timeout', 'command_timeout', 'pid_error', 'invalid_encoder', 'clock_error_reset_required', 'emergency_stop'):
            reasons.append(f'Motor controller fault: {self.motor_state}')
        return '; '.join(reasons) if reasons else None

    def connection_status(self, now):
        def fresh(stamp, limit): return stamp is not None and 0 <= now-stamp < limit
        diag = self.serial_diag if fresh(self.motor_wall, 0.5) else None
        try:
            motor_encoder_age = float(diag.get('encoder_age_ms', '-1')) if diag else -1
            timeout_ms = float(diag.get('encoder_timeout_threshold_ms', 'nan')) if diag else float('nan')
        except (ValueError, TypeError): motor_encoder_age = -1; timeout_ms = float('nan')
        motor_ready = bool(diag and self.motor_state in ('waiting', 'active', 'stopped_zero_torque') and
                           math.isfinite(motor_encoder_age) and math.isfinite(timeout_ms) and timeout_ms > 0 and
                           0 <= motor_encoder_age < timeout_ms)
        return {'clock': fresh(self.clock_wall, 0.5), 'bridge': fresh(self.serial_perf_wall, 2.5),
                'encoder': fresh(self.encoder_wall, 0.3), 'imu': fresh(self.imu_wall, 0.3),
                'odometry': self.pose is not None and fresh(self.odom_wall, 0.3),
                'motor_diagnostic': fresh(self.motor_wall, 0.5), 'motor_ready': motor_ready,
                'viewer': (self.viewer_status if fresh(self.viewer_wall, 2.5) else {'state': 'unknown', 'reason': 'viewer diagnostic stale or unavailable'})}

    def control_ready(self, now):
        status = self.connection_status(now)
        return not self.estop and self.state != 'fault' and self.healthy() and all(status[k] for k in ('clock', 'bridge', 'encoder', 'imu', 'odometry', 'motor_diagnostic', 'motor_ready'))

    def serial_tick(self):
        now = time.monotonic()
        sim = self.get_clock().now().nanoseconds * 1e-9
        def fresh(stamp, limit=0.5): return stamp is not None and now - stamp < limit
        def fmt(value):
            if value is None: return 'N/A'
            if isinstance(value, (tuple, list)): return ', '.join(fmt(x) for x in value)
            if isinstance(value, float): return f'{value:.4f}' if math.isfinite(value) else 'N/A'
            return str(value)
        def finite_number(value):
            try: value = float(value)
            except (TypeError, ValueError): return None
            return value if math.isfinite(value) else None
        diag = self.serial_diag if fresh(self.motor_wall) else None
        perf = self.serial_performance if fresh(self.serial_perf_wall, 2.5) else None
        log_elapsed = max(now - self.serial_logging_time, 1e-9)
        logging_seconds = self.serial.logging_seconds
        logging_rate = max(0.0, logging_seconds - self.serial_logging_previous) * 1000 / log_elapsed
        self.serial_logging_time = now; self.serial_logging_previous = logging_seconds
        common = {'wall_time_s': time.time(), 'encoder_age_s': now-self.encoder_wall if self.encoder_wall else None,
                  'imu_age_s': now-self.imu_wall if self.imu_wall else None,
                  'pid_dt_ms': finite_number((diag or {}).get('pid_dt_ms')),
                  'physics_rate_hz': (perf or {}).get('physics_rate_hz'),
                  'encoder_rate_hz': self.serial_encoder_rate if fresh(self.encoder_wall, 0.3) else None,
                  'pid_rate_hz': self.pid_rate if fresh(self.motor_wall) and fresh(self.encoder_wall, 0.3) else None,
                  'real_time_factor': (perf or {}).get('real_time_factor'),
                  'viewer_fps': (perf or {}).get('viewer_fps'),
                  'cpu_usage_percent': (perf or {}).get('bridge_cpu_percent_one_core'),
                  'fault_reason': self.error if self.state == 'fault' else None,
                  'encoder_max_gap_s': self.serial_encoder_max_gap,
                  'encoder_rate_per_sim_s': self.serial_encoder_sim_rate if fresh(self.encoder_wall, 0.3) else None,
                  'pid_rate_per_sim_s': self.serial_pid_sim_rate if fresh(self.motor_wall) and fresh(self.encoder_wall, 0.3) else None,
                  'monitor_logging_ms_per_wall_s': logging_rate}
        waypoint = self.points[self.target_index] if 0 < self.target_index < len(self.points) else None
        pose = self.pose if fresh(self.odom_wall) else None
        ground = self.truth if fresh(self.truth_wall) else None
        common.update(waypoint_current=max(0, self.target_index-1) if waypoint else None,
                      waypoint_target=self.target_index if waypoint else None,
                      distance_to_waypoint_m=math.dist(pose[:2], waypoint) if pose and waypoint else None,
                      yaw_error_rad=(self.config['yaw']-pose[2]+math.pi) % (2*math.pi)-math.pi if pose and waypoint else None,
                      transition_condition='elapsed simulation reference time' if waypoint else None,
                      elapsed_sim_s=self.elapsed if self.serial.run_active else None,
                      reference_duration_sim_s=path_duration(self.points, self.config['speed']) if len(self.points)>1 else None,
                      settling_timeout_remaining_sim_s=max(0.0, 30-(self.elapsed-self.end_elapsed)) if self.end_elapsed is not None else None,
                      settle_start_elapsed_sim_s=self.settle_since,
                      settle_dwell_elapsed_sim_s=max(0.0, self.elapsed-self.settle_since) if self.settle_since is not None else None,
                      settle_dwell_required_sim_s=self.settle_dwell,
                      odom_x=pose[0] if pose else None, odom_y=pose[1] if pose else None, odom_yaw=pose[2] if pose else None,
                      truth_x=ground[0] if ground else None, truth_y=ground[1] if ground else None, truth_yaw=ground[2] if ground else None)
        for key in ('physics_steps_per_sim_s', 'mj_step_ms_per_wall_s', 'mj_forward_ms_per_wall_s',
                    'publish_ms_per_wall_s', 'data_logging_ms_per_wall_s', 'callbacks_ms_per_wall_s',
                    'executor_ms_per_wall_s', 'executor_wait_overhead_ms_per_wall_s',
                    'viewer_sync_ms_per_wall_s', 'viewer_lock_ms_per_wall_s', 'encoder_publish_gap_max_ms',
                    'encoder_publish_gap_mean_ms', 'encoder_publish_gap_p95_ms', 'encoder_publish_gap_p99_ms',
                    'encoder_publish_ms_per_wall_s', 'snapshot_ms_per_wall_s',
                    'encoder_publish_count', 'physics_deadline_misses', 'physics_lateness_max_ms', 'viewer_dropped_snapshots'):
            common[key] = (perf or {}).get(key)
        for key in ('command_age_ms', 'encoder_timeout_threshold_ms', 'command_timeout_threshold_ms',
                    'encoder_callback_mean_ms', 'control_tick_publish_mean_ms'):
            common[key] = finite_number((diag or {}).get(key))
        viewer = self.viewer_status if fresh(self.viewer_wall, 2.5) else {}
        common['viewer_state'] = viewer.get('state', 'unknown')
        common['viewer_ipc_mean_ms'] = finite_number(viewer.get('ipc_mean_ms'))
        common['viewer_cpu_percent_one_core'] = finite_number(viewer.get('cpu_percent_one_core'))
        common['viewer_sync_mean_ms'] = finite_number(viewer.get('sync_mean_ms'))
        for key in ('controller_encoder_gap_mean_ms', 'controller_encoder_gap_p95_ms',
                    'controller_encoder_gap_p99_ms', 'controller_encoder_gap_max_ms',
                    'controller_encoder_gap_count', 'controller_encoder_late_count',
                    'encoder_fault_steady_ns', 'encoder_fault_sim_ns', 'encoder_fault_wall_ns', 'encoder_fault_age_ms'):
            value = (diag or {}).get(key)
            if key.endswith('_ns') or key.endswith('_count'):
                try: common[key] = int(value)
                except (TypeError, ValueError): common[key] = None
            else: common[key] = finite_number(value)
        def row(group, message, level='INFO', extra=None):
            fields = dict(common)
            if extra: fields.update(extra)
            if group == 'ENCODER': fields.update(sensor_timestamp_s=self.serial_encoder_stamp, receive_timestamp_s=self.serial_encoder_receive)
            elif group == 'IMU': fields.update(sensor_timestamp_s=self.serial_imu_stamp, receive_timestamp_s=self.serial_imu_receive)
            elif group == 'PID':
                stamp_ns = finite_number((diag or {}).get('pid_encoder_stamp_ns'))
                fields.update(sensor_timestamp_s=stamp_ns / 1e9 if stamp_ns is not None else None,
                              receive_timestamp_s=self.serial_motor_receive if diag else None)
            self.serial.add(group, level, message, sim, fields)
        odom = self.pose if fresh(self.odom_wall) else None
        truth = self.truth if fresh(self.truth_wall) else None
        imu = self.serial_imu if fresh(self.imu_wall) else None
        wheels = self.wheels if fresh(self.encoder_wall) else None
        level = 'ERROR' if self.state in ('fault', 'emergency_stop') else ('WARNING' if not self.healthy() else 'INFO')
        components = self.connection_status(now)
        row('SYSTEM', f'state={self.state} mode={self.mode} ready={self.control_ready(now)} components={components} error={fmt(self.error)}', level)
        row('TRAJECTORY', f'shape={self.config["shape"]} waypoint={self.target_index}/{max(0, len(self.points)-1)} distance={fmt(common["distance_to_waypoint_m"])} yaw_error={fmt(common["yaw_error_rad"])} transition=elapsed_sim_time elapsed={fmt(common["elapsed_sim_s"])} reference_duration={fmt(common["reference_duration_sim_s"])} settling_remaining={fmt(common["settling_timeout_remaining_sim_s"])}')
        target = self.target_ref if self.state in ('running', 'paused') else None
        row('TARGET', f'xy={fmt(target)} yaw={fmt(self.config["yaw"] if target else None)}')
        row('CMD_VEL', f'vx,vy,wz={fmt(self.last_command)}')
        row('ENCODER', f'FL,FR,RL,RR rad/s={fmt(wheels)}')
        for wheel in ('fl', 'fr', 'rl', 'rr'):
            d = diag if diag and diag.get('pid_sample_valid') == 'true' else {}
            row('PID', f'{wheel.upper()} setpoint={fmt(d.get(wheel+".limited_setpoint_rad_s"))} actual={fmt(d.get(wheel+".measurement_rad_s"))} error={fmt(d.get(wheel+".error_rad_s"))} rad/s',
                extra={'wheel': wheel.upper(), 'setpoint_rad_s': finite_number(d.get(wheel+'.limited_setpoint_rad_s')),
                       'measurement_rad_s': finite_number(d.get(wheel+'.measurement_rad_s')),
                       'error_rad_s': finite_number(d.get(wheel+'.error_rad_s'))})
        row('TORQUE', f'FL,FR,RL,RR N.m={fmt(self.torque if fresh(self.serial_torque_wall) else None)}')
        row('IMU', f'orientation yaw=unavailable gyro xyz rad/s={fmt(imu[:3] if imu else None)} accel xyz m/s2={fmt(imu[3:] if imu else None)}')
        row('ODOMETRY', f'x,y,yaw={fmt(odom)}')
        row('GROUND_TRUTH', f'world x,y,yaw={fmt(truth)}')
        pos_error = math.hypot(target[0]-odom[0], target[1]-odom[1]) if target and odom else None
        yaw_error = (self.config['yaw']-odom[2]+math.pi) % (2*math.pi)-math.pi if target and odom else None
        row('ERROR', f'position m={fmt(pos_error)} yaw rad={fmt(yaw_error)} tracking=position error vs reference; estimated_yaw={fmt(odom[2] if odom else None)} encoder_yaw=N/A fused_yaw=N/A ground_truth_yaw={fmt(truth[2] if truth else None)} target_yaw={fmt(self.config["yaw"] if target else None)} yaw_cmd={fmt(self.last_command[2] if self.mode == "auto" else None)}')
        row('FREQUENCY', f'wall Hz: physics={fmt(common["physics_rate_hz"])} encoder={fmt(common["encoder_rate_hz"])} PID={fmt(common["pid_rate_hz"])}; per sim s: physics={fmt(common["physics_steps_per_sim_s"])} encoder={fmt(common["encoder_rate_per_sim_s"])} PID={fmt(common["pid_rate_per_sim_s"])}; RTF={fmt(common["real_time_factor"])} viewer sync Hz={fmt(common["viewer_fps"])} bridge CPU one core %={fmt(common["cpu_usage_percent"])} encoder max gap observer s={fmt(common["encoder_max_gap_s"])}')
        row('FREQUENCY', 'ms/wall_s: ' + ' '.join(f'{key}={fmt(common[key+"_ms_per_wall_s"])}' for key in ('mj_step', 'mj_forward', 'publish', 'data_logging', 'callbacks', 'executor_wait_overhead', 'viewer_sync', 'viewer_lock', 'monitor_logging')))
        d = diag or {}
        row('WATCHDOG', f'state={fmt(d.get("state"))} command_timeout={fmt(d.get("command_timeout"))} encoder_timeout={fmt(d.get("encoder_timeout"))} encoder_age_ms={fmt(d.get("encoder_age_ms"))} controller_gap_ms mean={fmt(common["controller_encoder_gap_mean_ms"])} p95={fmt(common["controller_encoder_gap_p95_ms"])} p99={fmt(common["controller_encoder_gap_p99_ms"])} max={fmt(common["controller_encoder_gap_max_ms"])} late={fmt(common["controller_encoder_late_count"])} fault_age_ms={fmt(common["encoder_fault_age_ms"])}', 'WARNING' if d.get('command_timeout') == 'true' or d.get('encoder_timeout') == 'true' else 'INFO')

    def save_results(self):
        if not self.rows: self.results = {'status': 'NOT_EVALUATED', 'reason': 'No synchronized ground-truth samples'}; return
        folder = Path.home() / 'AGV_Debug' / 'runs'; folder.mkdir(parents=True, exist_ok=True)
        path = folder / (time.strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:8] + '.csv')
        with path.open('x', encoding='utf-8', newline='') as file:
            writer = csv.writer(file); writer.writerow(('sim_time_s','reference_x','reference_y','truth_x','truth_y','position_error_m','yaw_error_rad','odom_x','odom_y','odom_yaw','body_vx','body_vy','body_wz')); writer.writerows(self.rows)
        errors = [r[5] for r in self.rows]; yaws = [r[6] for r in self.rows]
        reference_distance = sum(math.hypot(b[0]-a[0], b[1]-a[1]) for a,b in zip(self.points[:-1], self.points[1:]))
        actual_distance = sum(math.hypot(b[3]-a[3], b[4]-a[4]) for a,b in zip(self.rows[:-1], self.rows[1:]))
        self.results = {'status': 'NOT_EVALUATED', 'position_rmse_m': math.sqrt(sum(x*x for x in errors)/len(errors)),
                        'yaw_rmse_rad': math.sqrt(sum(x*x for x in yaws)/len(yaws)), 'max_error_m': max(errors),
                        'end_error_m': errors[-1], 'end_yaw_error_rad': yaws[-1], 'sample_count': len(errors), 'csv': str(path),
                        'reference_distance_m': reference_distance, 'actual_distance_m': actual_distance,
                        'duration_s': self.rows[-1][0]-self.rows[0][0],
                        'samples': [dict(zip(('sim_time_s','reference_x','reference_y','truth_x','truth_y','position_error_m','yaw_error_rad','odom_x','odom_y','odom_yaw','body_vx','body_vy','body_wz'), row)) for row in self.rows]}

    def finish_serial_run(self):
        if self.serial.run_active:
            self.serial_tick()
            self.serial.end_run(tail_s=2.0 if self.state == 'fault' else 0)

    def fault_context(self):
        now = time.monotonic()
        def age(stamp): return None if stamp is None else max(0.0, now-stamp)
        return {'shape': self.config.get('shape'), 'waypoint': self.target_index,
                'reference': self.target_ref, 'odometry': self.pose, 'ground_truth': self.truth,
                'motor_diagnostic': dict(self.serial_diag or {}),
                'bridge_performance': dict(self.serial_performance or {}),
                'viewer': dict(self.viewer_status or {}),
                'motor_diagnostic_age_s': age(self.motor_wall), 'bridge_diagnostic_age_s': age(self.serial_perf_wall),
                'encoder_observer_age_s': age(self.encoder_wall), 'imu_observer_age_s': age(self.imu_wall),
                'simulation_config': self.serial.metadata.get('simulation', {})}

    def action(self, received, obj):
        action = obj.get('action'); now = time.monotonic()
        if action == 'estop':
            self.estop = True; self.state = 'emergency_stop'; self.mode = 'idle'
            self.finish_serial_run()
            self.estop_confirmed = False
            if self.stop_client.service_is_ready():
                req = SetBool.Request(); req.data = True
                future = self.stop_client.call_async(req)
                def confirm(done):
                    try: self.estop_confirmed = bool(done.result().success)
                    except Exception: self.estop_confirmed = False
                future.add_done_callback(confirm)
            else: self.error = 'Motor emergency-stop service unavailable; zero command only'
            if self.rows:
                try: self.save_results()
                except OSError as error: self.error = f'Unable to save results: {error}'
        elif action == 'stop':
            self.state = 'stopped'; self.mode = 'idle'; self.manual = Twist()
            self.finish_serial_run()
            if self.rows: self.save_results()
        elif action == 'reset':
            self.mode = 'idle'; self.state = 'stopped'; self.manual = Twist()
            if not self.reset_signal:
                self.error = 'Coordinated reset requires the master launcher'
            else:
                with open(self.reset_signal, 'x', encoding='utf-8') as marker: marker.write('reset\n')
                self.error = 'Reset requested: restarting the simulation stack'
        elif action == 'manual':
            if self.estop: raise ValueError('emergency stop latched')
            if self.state == 'fault': raise ValueError('reset required after fault')
            if self.state in ('running', 'paused'): raise ValueError('stop auto mode before manual control')
            if not self.control_ready(now): raise ValueError('control not ready: check component status')
            if now - received > 0.25: raise ValueError('stale manual command')
            msg = Twist(); msg.linear.x = limited(obj.get('vx', 0), 0.15); msg.linear.y = limited(obj.get('vy', 0), 0.15); msg.angular.z = limited(obj.get('wz', 0), 0.5)
            if math.hypot(msg.linear.x, msg.linear.y) > 0.15 + 1e-9: raise ValueError('manual linear speed exceeds limit')
            if msg.linear.x == 0.0 and msg.linear.y == 0.0 and msg.angular.z == 0.0:
                self.last_command = (0.0, 0.0, 0.0)
            self.manual = msg; self.manual_wall = received; self.mode = 'manual'; self.state = 'manual'
        elif action == 'configure':
            if self.state == 'running': raise ValueError('stop before reconfiguration')
            cfg = dict(self.config)
            for k in ('shape', 'length', 'width', 'speed', 'yaw', 'loops', 'tolerance'):
                if k in obj: cfg[k] = obj[k]
            for k in ('length', 'width', 'speed', 'yaw', 'tolerance'): cfg[k] = float(cfg[k])
            if type(cfg['loops']) is not int: raise ValueError('loops must be an integer')
            if not 0 < cfg['speed'] <= 0.15 or not 0.005 <= cfg['tolerance'] <= 0.5 or not math.isfinite(cfg['yaw']): raise ValueError('invalid speed, yaw, or tolerance')
            make_path(cfg['shape'], cfg['length'], cfg['width'], cfg['loops'], (0, 0))
            self.config = cfg
            if self.state != 'fault': self.error = None
        elif action == 'start':
            if self.state == 'fault': raise ValueError('reset required after fault')
            if self.state in ('running', 'paused'): raise ValueError('stop the current run before starting another')
            if 'shape' in obj:
                self.action(received, dict(obj, action='configure'))
            if self.estop or not self.control_ready(now): raise ValueError('control not ready: check clock, bridge, feedback and motor')
            self.points = make_path(self.config['shape'], self.config['length'], self.config['width'], self.config['loops'], self.pose[:2])
            self.serial.start_run(self.config)
            self.path_odom = []; self.path_truth = []; self.rows = []; self.results = None; self.elapsed = 0; self.end_elapsed = None; self.settle_since = None
            self.target_index = 0; self.target_ref = None; self.target_stamp = None
            self.truth_alignment = None
            if self.truth and self.truth_wall is not None and now - self.truth_wall < 0.2:
                angle = self.pose[2] - self.truth[2]
                self.truth_alignment = (self.pose[0], self.pose[1], angle, self.truth[0], self.truth[1])
            self.last_sim = self.get_clock().now().nanoseconds * 1e-9; self.state = 'running'; self.mode = 'auto'; self.error = None
            self.auto_wall = None
            self.serial_tick()
        elif action == 'pause' and self.state == 'running': self.state = 'paused'; self.mode = 'idle'
        elif action == 'resume' and self.state == 'paused':
            if self.estop or not self.control_ready(now): raise ValueError('cannot resume without healthy feedback')
            self.last_sim = self.get_clock().now().nanoseconds * 1e-9; self.state = 'running'; self.mode = 'auto'
        else: raise ValueError('action not allowed in current state')

    def tick(self):
        for _ in range(32):
            try: received, obj = self.queue.get_nowait()
            except queue.Empty: break
            try: self.action(received, obj)
            except (ValueError, TypeError, OverflowError, OSError) as error: self.error = str(error)
        now = time.monotonic(); sim = self.get_clock().now().nanoseconds * 1e-9
        cmd = Twist()
        if self.state == 'running':
            faults = []
            feedback_fault = self.feedback_fault()
            if feedback_fault: faults.append(feedback_fault)
            if sim < self.last_sim:
                faults.append(f'Simulation clock moved backwards: {self.last_sim:.6f} -> {sim:.6f} s')
            elif sim - self.last_sim > 0.25:
                faults.append(f'Simulation clock jump: {sim - self.last_sim:.6f} s (limit 0.250 s)')
            if faults:
                self.state = 'fault'; self.mode = 'idle'; self.error = '; '.join(faults)
                self.pub.publish(Twist())
                self.serial.capture_first_fault(self.error, sim, self.fault_context())
                self.finish_serial_run()
                try: self.save_results()
                except OSError as error: self.error += f'; unable to save results: {error}'
            else:
                self.elapsed += sim - self.last_sim; self.last_sim = sim
                self.target_ref, self.target_index, ended = reference(self.points, self.config['speed'], self.elapsed)
                self.target_stamp = sim
                target = PoseStamped(); target.header.stamp = self.get_clock().now().to_msg(); target.header.frame_id = 'odom'
                target.pose.position.x, target.pose.position.y = self.target_ref
                target.pose.orientation.z = math.sin(self.config['yaw']/2); target.pose.orientation.w = math.cos(self.config['yaw']/2)
                self.target_pub.publish(target)
                if self.auto_wall is not None and now - self.auto_wall < 0.3:
                    cmd = self.auto
                    speed = math.hypot(cmd.linear.x, cmd.linear.y)
                    if speed > self.config['speed']:
                        cmd.linear.x *= self.config['speed']/speed; cmd.linear.y *= self.config['speed']/speed
                if ended:
                    if self.end_elapsed is None: self.end_elapsed = self.elapsed
                    error = math.hypot(self.pose[0]-self.points[-1][0], self.pose[1]-self.points[-1][1])
                    eyaw = abs((self.config['yaw']-self.pose[2]+math.pi) % (2*math.pi)-math.pi)
                    if error <= self.config['tolerance'] and eyaw <= 0.05:
                        cmd = Twist()
                    velocity = None if self.velocity is None else tuple(self.velocity[k] for k in ('vx', 'vy', 'wz'))
                    fresh_wheels = self.wheels if self.encoder_wall is not None and now - self.encoder_wall < 0.3 else None
                    ready = settling_ready(error, eyaw, velocity, fresh_wheels, self.config['tolerance'], 0.05,
                                           self.settle_linear, self.settle_yaw_rate, self.settle_wheel)
                    self.settle_since, settled = settling_window(self.settle_since, ready, self.elapsed, self.settle_dwell)
                    if settled:
                        self.state = 'completed'; self.mode = 'idle'; cmd = Twist()
                        self.finish_serial_run()
                        try: self.save_results()
                        except OSError as error: self.error = f'Unable to save results: {error}'
                    elif self.elapsed - self.end_elapsed > 30:
                        failure = 'position convergence' if error > self.config['tolerance'] else ('yaw convergence' if eyaw > 0.05 else 'velocity settling')
                        self.state = 'fault'; self.mode = 'idle'; self.error = f'{failure} timeout: 30 simulation seconds; position error={error:.4f} m, yaw error={eyaw:.4f} rad'; cmd = Twist()
                        self.pub.publish(Twist())
                        self.serial.capture_first_fault(self.error, sim, self.fault_context())
                        self.finish_serial_run()
                        try: self.save_results()
                        except OSError as error: self.error += f'; unable to save results: {error}'
        elif self.mode == 'manual' and now - self.manual_wall < 0.25 and self.healthy() and not self.estop:
            cmd = self.manual
        dt = max(0.0, min(now-self.last_command_wall, 0.1)); self.last_command_wall = now
        if (self.estop or self.state in ('fault', 'stopped', 'paused', 'completed', 'emergency_stop') or
                not self.healthy() or (self.mode == 'manual' and now - self.manual_wall >= 0.25) or
                (self.mode == 'auto' and (self.auto_wall is None or now - self.auto_wall >= 0.3))):
            self.last_command = (0.0, 0.0, 0.0)
        else:
            self.last_command = slew(self.last_command, (cmd.linear.x, cmd.linear.y, cmd.angular.z), dt)
        result = Twist(); result.linear.x, result.linear.y, result.angular.z = self.last_command
        self.pub.publish(result)
        def age(t): return None if t is None else max(0.0, now-t)
        components = self.connection_status(now)
        connection_state = ('EMERGENCY_STOP' if self.estop else 'FAULT' if self.state == 'fault' else
                            'RUNNING' if self.state == 'running' else 'READY' if self.control_ready(now) else
                            'INITIALIZING' if self.clock_wall is None else 'WAITING_FOR_FEEDBACK')
        snap = {'connected': self.control_ready(now), 'components': components,
                'connection_state': connection_state, 'connection_reason': self.feedback_fault(), 'mode': self.mode, 'state': self.state, 'run_id': self.serial.run_id,
                'bridge_timing': self.serial_performance if age(self.serial_perf_wall) is not None and age(self.serial_perf_wall) < 2.5 else None,
                'motor_timing': self.serial_diag if age(self.motor_wall) is not None and age(self.motor_wall) < 0.5 else None,
                'pose': None if self.pose is None or age(self.odom_wall) is None or age(self.odom_wall) >= 0.3 else dict(zip(('x','y','yaw'), self.pose)),
                'velocity': self.velocity if age(self.odom_wall) is not None and age(self.odom_wall) < 0.3 else None,
                'wheels': self.wheels if age(self.encoder_wall) is not None and age(self.encoder_wall) < 0.3 else None,
                'torque': self.torque if age(self.serial_torque_wall) is not None and age(self.serial_torque_wall) < 0.5 else None, 'encoder_age_s': age(self.encoder_wall),
                'imu_age_s': age(self.imu_wall), 'clock': sim, 'error': self.error, 'emergency': self.estop,
                'motor_state': self.motor_state if age(self.motor_wall) is not None and age(self.motor_wall) < 0.5 else None,
                'encoder_rate_hz': self.serial_encoder_rate if age(self.encoder_wall) is not None and age(self.encoder_wall) < 0.3 else None,
                'pid_hz': self.pid_rate if age(self.motor_wall) is not None and age(self.motor_wall) < 0.5 and age(self.encoder_wall) is not None and age(self.encoder_wall) < 0.3 else None,
                'position_error_m': (math.hypot(self.target_ref[0]-self.pose[0], self.target_ref[1]-self.pose[1])
                                     if self.target_ref is not None and self.pose is not None and self.state == 'running' else None),
                'yaw_error_rad': ((self.config['yaw']-self.pose[2]+math.pi) % (2*math.pi)-math.pi
                                  if self.pose is not None and self.state == 'running' else None),
                'emergency_confirmed': self.estop_confirmed, 'results': self.results,
                'trajectory': {'reference': self.points, 'odom': self.path_odom[-3000:], 'truth': self.path_truth[-3000:],
                               'waypoint_index': self.target_index, 'progress': (self.target_index / (len(self.points)-1) if len(self.points)>1 else None)}}
        with self.lock: self.snapshot = snap

    def close(self):
        self.pub.publish(Twist()); self.server.shutdown(); self.server.server_close(); self.thread.join(timeout=2); self.serial.close()


def main(args=None):
    rclpy.init(args=args); node = ControlCenter()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
