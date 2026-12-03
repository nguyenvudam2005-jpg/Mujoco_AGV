"""Single-threaded ROS 2 bridge for the existing MuJoCo model."""

import math
import multiprocessing
import queue
import time
from collections import deque
from functools import wraps
from pathlib import Path

import mujoco
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray
from rcl_interfaces.msg import ParameterDescriptor

from agv_mujoco_bridge.actuator_contract import actuator_contract, command_to_ctrl
from agv_mujoco_bridge.viewer_process import run_viewer, snapshot


WHEELS = ('fl', 'fr', 'rl', 'rr')
JOINT_NAMES = tuple(f'wheel_{wheel}_joint' for wheel in WHEELS)


def timed_callback(fn):
    @wraps(fn)
    def wrapped(self, *args):
        start = time.perf_counter()
        try: return fn(self, *args)
        finally: self.perf_totals['callbacks'] += time.perf_counter() - start
    return wrapped


def simulation_stamp(seconds):
    nanoseconds = int(round(seconds * 1_000_000_000))
    return Time(sec=nanoseconds // 1_000_000_000, nanosec=nanoseconds % 1_000_000_000)


def finite_positive(value, name):
    value = float(value)
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f'{name} must be finite and positive')
    return value


class BridgeNode(Node):
    def __init__(self):
        super().__init__('agv_mujoco_bridge')
        self.declare_parameter('model_path', '')
        self.declare_parameter('actuator_mode', 'velocity', ParameterDescriptor(read_only=True))
        self.declare_parameter('headless', True)
        self.declare_parameter('viewer_fps', 20)
        self.declare_parameter('physics_rate', 500.0)
        self.declare_parameter('encoder_rate', 100.0)
        self.declare_parameter('imu_rate', 100.0)
        self.declare_parameter('ground_truth_rate', 50.0)
        self.declare_parameter('command_timeout', 0.5)
        self.declare_parameter('debug_csv_path', '')
        self.perf_totals = {name: 0.0 for name in ('mj_step', 'mj_forward', 'publish', 'encoder_publish', 'snapshot', 'data_logging', 'callbacks', 'executor', 'viewer_sync', 'viewer_lock')}
        self.encoder_publish_previous = None; self.encoder_publish_gap_max_ms = 0.0
        self.encoder_publish_gaps_ms = deque(maxlen=512)
        self.encoder_publish_count = 0; self.physics_deadline_misses = 0; self.physics_lateness_max_ms = 0.0
        # Bounded samples; publish-call time includes rclpy/RMW and is not DDS transport time.
        self.topic_perf = {name: {'construct': deque(maxlen=512), 'publish': deque(maxlen=512), 'count': 0}
                           for name in ('clock', 'joint_states', 'imu', 'ground_truth')}

        model_path = self.get_parameter('model_path').value
        if not isinstance(model_path, str) or not model_path.strip():
            raise ValueError('model_path must point to world.xml; see package README')
        path = Path(model_path).expanduser()
        if not path.is_file():
            raise ValueError(f'Model file does not exist: {path}')
        self.model_path = str(path.resolve())
        self.headless = self.get_parameter('headless').value
        if not isinstance(self.headless, bool):
            raise ValueError('headless must be a boolean')
        self.viewer_fps = int(self.get_parameter('viewer_fps').value)
        if self.viewer_fps not in (5, 10, 20, 30):
            raise ValueError('viewer_fps must be 5, 10, 20 or 30')
        self.viewer_state = 'headless' if self.headless else 'initializing'
        self.viewer_reason = ''; self.viewer_drop_count = 0; self.viewer_telemetry = {}
        self.physics_rate = finite_positive(self.get_parameter('physics_rate').value, 'physics_rate')
        self.timeout = finite_positive(self.get_parameter('command_timeout').value, 'command_timeout')
        rates = [finite_positive(self.get_parameter(name).value, name) for name in
                 ('encoder_rate', 'imu_rate', 'ground_truth_rate')]

        self.model = mujoco.MjModel.from_xml_path(str(path.resolve()))
        self.data = mujoco.MjData(self.model)
        self.actuator_mode = self.get_parameter('actuator_mode').value
        self.dt = float(self.model.opt.timestep)
        if not math.isclose(self.dt * self.physics_rate, 1.0, rel_tol=1e-9, abs_tol=1e-12):
            raise ValueError(f'physics_rate {self.physics_rate} does not match model timestep {self.dt}')
        self.strides = []
        for name, rate in zip(('encoder_rate', 'imu_rate', 'ground_truth_rate'), rates):
            ratio = self.physics_rate / rate
            stride = round(ratio)
            if stride < 1 or not math.isclose(ratio, stride, rel_tol=1e-9, abs_tol=1e-9):
                raise ValueError(f'{name} must divide physics_rate exactly')
            self.strides.append(stride)

        self.actuators = [self.model.actuator(f'motor_{w}').id for w in WHEELS]
        self.body_id = self.model.body('base_link').id
        joint_ids = [self.model.joint(name).id for name in JOINT_NAMES]
        self.sensor_names = [f'wheel_{w}_{kind}' for w in WHEELS for kind in ('position', 'velocity')]
        self.sensor_names += ['imu_accelerometer', 'imu_gyroscope']
        for name in self.sensor_names:
            self.model.sensor(name)
        self.contracts = actuator_contract(self.model, self.actuator_mode, mujoco, self.actuators, joint_ids)

        self.debug_csv = None
        debug_path = self.get_parameter('debug_csv_path').value
        if not isinstance(debug_path, str):
            raise ValueError('debug_csv_path must be a string')
        if debug_path:
            if self.actuator_mode != 'torque':
                raise ValueError('debug CSV requires torque actuator mode')
            from agv_mujoco_bridge.debug_csv import DebugCSV
            self.debug_csv = DebugCSV(Path(debug_path).expanduser(), self.model)
            self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostic, 10)
            self.create_subscription(DiagnosticArray, '/motor_controller/pid_samples', self.on_pid_sample, 1000)

        self.command = np.zeros(4)
        self.last_command_time = None
        self.last_invalid_log = 0.0
        self.steps = 0
        topic = '/wheel/command' if self.actuator_mode == 'velocity' else '/wheel/torque_command'
        self.create_subscription(Float64MultiArray, topic, self.on_command, 10)
        self.joints_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.truth_pub = self.create_publisher(Odometry, '/ground_truth/odom', 10)
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.performance_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.perf_wall = time.monotonic(); self.perf_cpu = time.process_time()
        self.perf_steps = 0; self.perf_sim = 0.0; self.perf_frames = 0
        mujoco.mj_forward(self.model, self.data)
        self._check_state()

    @timed_callback
    def on_diagnostic(self, message):
        for status in message.status:
            if status.name == 'agv_motor_controller':
                stamp = message.header.stamp
                self.debug_csv.set_diagnostic({item.key: item.value for item in status.values},
                                              stamp.sec * 1_000_000_000 + stamp.nanosec)

    @timed_callback
    def on_pid_sample(self, message):
        for status in message.status:
            if status.name == 'agv_motor_controller':
                stamp = message.header.stamp
                self.debug_csv.write_pid_sample({item.key: item.value for item in status.values},
                                                stamp.sec * 1_000_000_000 + stamp.nanosec,
                                                float(self.data.time))

    @timed_callback
    def on_command(self, message):
        values = message.data
        try:
            converted = command_to_ctrl(values, self.actuator_mode, self.contracts)
        except (ValueError, TypeError, OverflowError):
            self.command.fill(0.0)
            self.last_command_time = None
            self.data.ctrl[self.actuators] = 0.0
            now = time.monotonic()
            if now - self.last_invalid_log >= 1.0:
                self.get_logger().warning('Rejected wheel command: expected four finite values')
                self.last_invalid_log = now
            return
        self.command[:] = converted
        self.last_command_time = time.monotonic()

    def _check_state(self):
        if (not math.isfinite(self.data.time) or
                not np.isfinite(self.data.qpos).all() or
                not np.isfinite(self.data.qvel).all() or
                not np.isfinite(self.data.qacc).all() or
                not np.isfinite(self.data.sensordata).all()):
            raise RuntimeError('Non-finite MuJoCo state or sensor data; stopping simulation')

    def step(self):
        bridge_timeout = (self.last_command_time is None or
                          time.monotonic() - self.last_command_time >= self.timeout)
        if bridge_timeout:
            self.command.fill(0.0)
        self.data.ctrl[self.actuators] = self.command
        previous_time = self.data.time
        warnings_before = [self.data.warning[i].number for i in range(len(self.data.warning))]
        start = time.perf_counter(); mujoco.mj_step(self.model, self.data)
        self.perf_totals['mj_step'] += time.perf_counter() - start
        if self.data.time <= previous_time or not math.isclose(
                self.data.time - previous_time, self.dt, rel_tol=1e-8, abs_tol=1e-10):
            raise RuntimeError('MuJoCo time did not advance by one timestep')
        for warning in (mujoco.mjtWarning.mjWARN_BADQPOS, mujoco.mjtWarning.mjWARN_BADQVEL,
                        mujoco.mjtWarning.mjWARN_BADQACC, mujoco.mjtWarning.mjWARN_BADCTRL):
            index = int(warning)
            if self.data.warning[index].number > warnings_before[index]:
                raise RuntimeError(f'MuJoCo reported invalid simulation state: {warning}')
        self.steps += 1
        # mj_step advances qpos after computing derived fields; refresh before publishing.
        if self.debug_csv is not None or any(self.steps % stride == 0 for stride in self.strides):
            start = time.perf_counter(); mujoco.mj_forward(self.model, self.data)
            self.perf_totals['mj_forward'] += time.perf_counter() - start
        self._check_state()
        if self.debug_csv is not None:
            start = time.perf_counter(); self.debug_csv.write(self.data, bridge_timeout)
            self.perf_totals['data_logging'] += time.perf_counter() - start
        start = time.perf_counter()
        stamp = simulation_stamp(self.data.time)
        topic_start = time.perf_counter(); message = Clock(clock=stamp)
        self.measured_publish('clock', self.clock_pub, message, topic_start)
        if self.steps % self.strides[0] == 0:
            self.publish_joints(stamp)
        if self.steps % self.strides[1] == 0:
            self.publish_imu(stamp)
        if self.steps % self.strides[2] == 0:
            self.publish_truth(stamp)
        self.perf_totals['publish'] += time.perf_counter() - start

    def publish_joints(self, stamp):
        start = time.perf_counter(); now = time.monotonic()
        if self.encoder_publish_previous is not None:
            gap = (now-self.encoder_publish_previous)*1000
            self.encoder_publish_gap_max_ms = max(self.encoder_publish_gap_max_ms, gap)
            self.encoder_publish_gaps_ms.append(gap)
        self.encoder_publish_previous = now; self.encoder_publish_count += 1
        topic_start = time.perf_counter(); message = JointState()
        message.header.stamp = stamp
        message.name = list(JOINT_NAMES)
        message.position = [float(self.data.sensor(f'wheel_{w}_position').data[0]) for w in WHEELS]
        message.velocity = [float(self.data.sensor(f'wheel_{w}_velocity').data[0]) for w in WHEELS]
        self.measured_publish('joint_states', self.joints_pub, message, topic_start)
        self.perf_totals['encoder_publish'] += time.perf_counter()-start

    def publish_imu(self, stamp):
        topic_start = time.perf_counter(); message = Imu()
        message.header.stamp = stamp
        message.header.frame_id = 'imu_link'
        message.orientation_covariance[0] = -1.0
        accel = self.data.sensor('imu_accelerometer').data
        gyro = self.data.sensor('imu_gyroscope').data
        message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z = map(float, accel)
        message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = map(float, gyro)
        self.measured_publish('imu', self.imu_pub, message, topic_start)

    def publish_truth(self, stamp):
        topic_start = time.perf_counter(); message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = 'world'
        message.child_frame_id = 'base_link'
        position = self.data.xpos[self.body_id]
        quat = self.data.xquat[self.body_id]  # MuJoCo uses w, x, y, z.
        message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z = map(float, position)
        message.pose.pose.orientation.w, message.pose.pose.orientation.x, message.pose.pose.orientation.y, message.pose.pose.orientation.z = map(float, quat)
        velocity = np.zeros(6)
        # Object-centred velocity, expressed in local coordinates; angular precedes linear.
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY, self.body_id, velocity, 1)
        if not np.isfinite(velocity).all():
            raise RuntimeError('Non-finite ground-truth velocity')
        message.twist.twist.angular.x, message.twist.twist.angular.y, message.twist.twist.angular.z = map(float, velocity[:3])
        message.twist.twist.linear.x, message.twist.twist.linear.y, message.twist.twist.linear.z = map(float, velocity[3:])
        self.measured_publish('ground_truth', self.truth_pub, message, topic_start)

    def measured_publish(self, name, publisher, message, started):
        before = time.perf_counter()
        publisher.publish(message)
        after = time.perf_counter()
        stats = self.topic_perf[name]
        stats['construct'].append((before-started)*1000.0)
        stats['publish'].append((after-before)*1000.0)
        stats['count'] += 1

    def stop(self):
        self.command.fill(0.0)
        self.data.ctrl[self.actuators] = 0.0

    def publish_performance(self, frames):
        now = time.monotonic(); elapsed = now - self.perf_wall
        if elapsed < 1.0: return frames
        steps = self.steps - self.perf_steps
        cpu = time.process_time()
        values = {'physics_rate_hz': steps / elapsed, 'real_time_factor': (self.data.time-self.perf_sim) / elapsed,
                  'bridge_cpu_percent_one_core': 100.0 * (cpu-self.perf_cpu) / elapsed,
                  'encoder_publish_gap_max_ms': self.encoder_publish_gap_max_ms,
                  'encoder_publish_count': self.encoder_publish_count,
                  'physics_deadline_misses': self.physics_deadline_misses,
                  'physics_lateness_max_ms': self.physics_lateness_max_ms,
                  'viewer_dropped_snapshots': self.viewer_drop_count}
        for name, stats in self.topic_perf.items():
            values[name + '_publish_hz'] = stats['count'] / elapsed
            stats['count'] = 0
            for phase in ('construct', 'publish'):
                samples = sorted(stats[phase])
                if samples:
                    values[f'{name}_{phase}_mean_ms'] = sum(samples) / len(samples)
                    values[f'{name}_{phase}_p95_ms'] = samples[math.ceil(.95*len(samples))-1]
                    values[f'{name}_{phase}_p99_ms'] = samples[math.ceil(.99*len(samples))-1]
        if self.encoder_publish_gaps_ms:
            gaps = sorted(self.encoder_publish_gaps_ms)
            values['encoder_publish_gap_mean_ms'] = sum(gaps)/len(gaps)
            values['encoder_publish_gap_p95_ms'] = gaps[math.ceil(0.95*len(gaps))-1]
            values['encoder_publish_gap_p99_ms'] = gaps[math.ceil(0.99*len(gaps))-1]
        if self.headless: values['viewer_fps'] = 0.0
        elif frames: values['viewer_fps'] = frames / elapsed
        for name, seconds in self.perf_totals.items():
            if name == 'viewer_sync' and not self.headless and not frames: continue
            values[name + '_ms_per_wall_s'] = 1000.0 * seconds / elapsed
        values['executor_wait_overhead_ms_per_wall_s'] = 1000.0 * max(0.0, self.perf_totals['executor'] - self.perf_totals['callbacks']) / elapsed
        values['physics_steps_per_sim_s'] = steps / (self.data.time-self.perf_sim) if self.data.time > self.perf_sim else 0.0
        status = DiagnosticStatus(); status.name = 'agv_mujoco_performance'; status.level = DiagnosticStatus.OK
        status.message = 'wall-time measurements'; status.values = [KeyValue(key=k, value=str(v)) for k, v in values.items()]
        msg = DiagnosticArray(); msg.header.stamp = simulation_stamp(self.data.time); msg.status = [status]
        viewer_status = DiagnosticStatus(); viewer_status.name = 'agv_viewer'
        viewer_status.level = DiagnosticStatus.OK if self.viewer_state in ('ready', 'headless') else DiagnosticStatus.WARN
        viewer_status.message = self.viewer_state
        viewer_values = {'state': self.viewer_state, 'reason': self.viewer_reason,
                         'dropped_snapshots': self.viewer_drop_count, **self.viewer_telemetry}
        viewer_status.values = [KeyValue(key=k, value=str(v)) for k, v in viewer_values.items()]
        msg.status.append(viewer_status)
        self.performance_pub.publish(msg)
        self.perf_wall = now; self.perf_steps = self.steps; self.perf_sim = self.data.time; self.perf_cpu = cpu
        for key in self.perf_totals: self.perf_totals[key] = 0.0
        return 0


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = SingleThreadedExecutor()
    try:
        node = BridgeNode()
        executor.add_node(node)
        viewer_process = None; frames = status = stop_viewer = None
        viewer_started = time.monotonic(); viewer_heartbeat = None
        if not node.headless:
            try:
                ctx = multiprocessing.get_context('spawn')
                frames = ctx.Queue(maxsize=1); status = ctx.Queue(maxsize=1); stop_viewer = ctx.Event()
                viewer_process = ctx.Process(target=run_viewer, args=(node.model_path, node.viewer_fps, frames, status, stop_viewer))
                viewer_process.start()
            except (OSError, RuntimeError) as error:
                node.viewer_state = 'failed'; node.viewer_reason = f'Viewer startup failed: {error}'
                node.get_logger().error(node.viewer_reason); viewer_process = None
        try:
            try:
                deadline = time.monotonic() + node.dt
                next_render = time.monotonic()
                rendered_frames = 0
                while rclpy.ok():
                    start = time.perf_counter()
                    executor.spin_once(timeout_sec=max(0.0, deadline - time.monotonic()))
                    node.perf_totals['executor'] += time.perf_counter() - start
                    now = time.monotonic()
                    if now < deadline:
                        continue
                    lateness = max(0.0, now-deadline)
                    if lateness > node.dt: node.physics_deadline_misses += 1
                    node.physics_lateness_max_ms = max(node.physics_lateness_max_ms, lateness*1000)
                    node.step()
                    if viewer_process is not None and not viewer_process.is_alive():
                        if node.viewer_state != 'exited':
                            node.viewer_state = 'exited'; node.viewer_reason = f'Viewer exited with code {viewer_process.exitcode}'
                            node.get_logger().warning(node.viewer_reason + '; physics continues')
                    if viewer_process is not None and viewer_process.is_alive() and time.monotonic() >= next_render:
                        snapshot_start = time.perf_counter()
                        frame = (snapshot(node.data), time.monotonic())
                        try: frames.put_nowait(frame)
                        except queue.Full:
                            try:
                                frames.get_nowait(); node.viewer_drop_count += 1
                            except queue.Empty: pass
                            try: frames.put_nowait(frame)
                            except queue.Full: node.viewer_drop_count += 1  # Never block physics.
                        node.perf_totals['snapshot'] += time.perf_counter()-snapshot_start
                        next_render = time.monotonic() + 1.0 / node.viewer_fps
                    if status is not None and viewer_process is not None and viewer_process.is_alive():
                        try:
                            report = status.get_nowait()
                            node.viewer_state = report['state']; node.viewer_reason = ''
                            viewer_heartbeat = time.monotonic()
                            if 'frames' in report:
                                rendered_frames += report['frames']; node.perf_totals['viewer_sync'] += report['sync_seconds']
                                node.viewer_telemetry = {k: report[k] for k in ('ipc_mean_ms', 'cpu_percent_one_core')}
                                node.viewer_telemetry['sync_mean_ms'] = 1000*report['sync_seconds']/report['frames']
                        except queue.Empty: pass
                    if viewer_process is not None and viewer_process.is_alive():
                        age = time.monotonic() - (viewer_heartbeat if viewer_heartbeat is not None else viewer_started)
                        if age > 5.0:
                            node.viewer_state = 'unresponsive'; node.viewer_reason = f'Viewer heartbeat stale {age:.1f} s'
                    rendered_frames = node.publish_performance(rendered_frames)
                    deadline = max(deadline + node.dt, time.monotonic())
            finally:
                # Clear controls before closing the optional viewer as well as on shutdown.
                node.stop()
        finally:
            if viewer_process is not None:
                stop_viewer.set(); viewer_process.join(timeout=5)
                if viewer_process.is_alive(): viewer_process.terminate(); viewer_process.join(timeout=2)
            for channel in (frames, status):
                if channel is not None:
                    channel.cancel_join_thread(); channel.close()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop()
            if node.debug_csv is not None:
                node.debug_csv.close()
            executor.remove_node(node)
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
