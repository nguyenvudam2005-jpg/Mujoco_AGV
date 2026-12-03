"""One isolated-domain ROS/MuJoCo scenario; all child processes stopped on exit."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

from common import ROOT, watchdog_observed


def stop_process(process):
    if process.poll() is not None:
        return
    for sig, wait in ((signal.SIGINT, 4), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=wait)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


class Observer(Node):
    def __init__(self):
        super().__init__('agv_batch_observer')
        self.start = time.monotonic()
        self.events = []
        self.sim_time = None
        self.pid = []
        self.torque = []
        self.states = []
        self.fault = None
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Clock, '/clock', self.on_clock, 1000)
        self.create_subscription(JointState, '/joint_states', self.on_encoder, 1000)
        self.create_subscription(Float64MultiArray, '/wheel/torque_command', self.on_torque, 1000)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostic, 1000)
        self.create_subscription(DiagnosticArray, '/motor_controller/pid_samples', self.on_pid, 1000)

    def add(self, topic, payload):
        self.events.append({'wall_s': time.monotonic() - self.start, 'topic': topic,
                            'sim_s': self.sim_time if self.sim_time is not None else '',
                            'payload_json': json.dumps(payload, separators=(',', ':'))})

    def on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9
        self.add('clock', {'stamp_s': self.sim_time})

    def on_encoder(self, msg):
        expected = [f'wheel_{wheel}_joint' for wheel in ('fl', 'fr', 'rl', 'rr')]
        if (len(msg.name) != len(msg.velocity) or any(msg.name.count(name) != 1 for name in expected) or
                any(not math.isfinite(value) for value in msg.velocity)):
            self.fault = 'Invalid encoder data'
        self.add('encoder', {'stamp_ns': msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec,
                             'name': list(msg.name), 'velocity': list(msg.velocity)})

    def on_torque(self, msg):
        value = list(msg.data)
        if len(value) != 4 or any(not math.isfinite(x) or abs(x) > 0.2 + 1e-8 for x in value):
            self.fault = 'Invalid or out-of-limit torque command'
        self.torque.append((time.monotonic(), value))
        self.add('torque', value)

    def handle_diagnostic(self, msg, sample):
        for status in msg.status:
            if status.name != 'agv_motor_controller':
                continue
            data = {v.key: v.value for v in status.values}
            data['header_stamp_ns'] = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
            data['_observer_wall_monotonic_s'] = time.monotonic()
            if (data.get('encoder_timeout') == 'true' or data.get('state') in
                    ('pid_error', 'clock_error_reset_required', 'invalid_encoder', 'emergency_stop')):
                self.fault = 'Controller fault observed: ' + data.get('state', '')
            if sample:
                self.pid.append(data)
            else:
                self.states.append(data)
            self.add('pid' if sample else 'diagnostics', data)

    def on_diagnostic(self, msg): self.handle_diagnostic(msg, False)
    def on_pid(self, msg): self.handle_diagnostic(msg, True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--pid-config', type=Path, required=True)
    parser.add_argument('--physics', type=int, choices=(500, 1000), required=True)
    parser.add_argument('--rate', type=int, choices=(100, 200), required=True)
    parser.add_argument('--vx', type=float, required=True)
    parser.add_argument('--vy', type=float, required=True)
    parser.add_argument('--wz', type=float, required=True)
    parser.add_argument('--watchdog', action='store_true')
    parser.add_argument('--sim-seconds', type=float, default=3.0)
    parser.add_argument('--wall-timeout', type=float, default=35.0)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    models = ROOT / 'Program/Simulation/MuJoCo/models'
    world = models / ('world_torque.xml' if args.physics == 500 else 'world_torque_1ms.xml')
    processes, logs = [], []
    result = {'status': 'PARTIAL', 'error': None, 'watchdog': 'NOT_RUN'}
    rclpy.init()
    node = Observer()
    def start(name, cmd):
        stream = (args.out / f'{name}.log').open('x', encoding='utf-8')
        logs.append(stream)
        proc = subprocess.Popen(cmd, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((name, proc))
        return proc
    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
    def wait_ready(predicate, timeout, check_processes=True):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            pump(0.05)
            if check_processes:
                dead = [name for name, p in processes if p.poll() is not None]
                if dead:
                    raise RuntimeError('Required processes exited: ' + ', '.join(dead))
            if predicate():
                return
        raise RuntimeError('Readiness timeout')
    try:
        # Allow DDS discovery before checking domain. Other non-cooperating starters
        # cannot be locked out; monitor counts again before and during motion.
        pump(2.0)
        if any(name in node.get_node_names() for name in ('agv_mujoco_bridge', 'agv_motor_controller_node', 'agv_kinematics_node')) or node.count_publishers('/wheel/command'):
            raise RuntimeError('A bridge, controller, kinematics node or wheel-command publisher already exists in this ROS domain')
        start('bridge', ['ros2', 'run', 'agv_mujoco_bridge', 'bridge_node', '--ros-args',
              '-p', f'model_path:={world}', '-p', 'actuator_mode:=torque', '-p', 'headless:=true',
              '-p', f'physics_rate:={float(args.physics)}', '-p', f'encoder_rate:={float(args.rate)}',
              '-p', f'debug_csv_path:={args.out / "physics.csv"}'])
        wait_ready(lambda: node.get_node_names().count('agv_mujoco_bridge') == 1 and
                   node.count_publishers('/joint_states') == 1 and node.sim_time is not None, 20)
        start('controller', ['ros2', 'run', 'agv_controller', 'agv_motor_controller_node', '--ros-args',
              '-p', 'use_sim_time:=true', '-p', f'torque_model_path:={models / "robot_torque.xml"}',
              '-p', f'pid_config_path:={args.pid_config}', '-p', f'control_rate:={float(args.rate)}',
              '-p', 'debug_pid_samples:=true'])
        start('kinematics', ['ros2', 'run', 'agv_kinematics', 'agv_kinematics_node', '--ros-args',
              '-p', 'use_sim_time:=true', '-p', f'command_rate:={float(args.rate)}'])
        wait_ready(lambda: node.get_node_names().count('agv_motor_controller_node') == 1 and
                   node.get_node_names().count('agv_kinematics_node') == 1 and
                   node.count_publishers('/wheel/torque_command') == 1 and
                   node.count_publishers('/wheel/command') == 1 and
                   node.cmd.get_subscription_count() == 1, 20)
        twist = Twist(); twist.linear.x = args.vx; twist.linear.y = args.vy; twist.angular.z = args.wz
        first_sim = node.sim_time
        result['motion_start_sim_s'] = first_sim
        start_wall = time.monotonic()
        result['motion_start_wall_s'] = start_wall - node.start
        node.fault = None
        next_send = start_wall
        next_graph_check = start_wall
        while node.sim_time - first_sim < args.sim_seconds:
            if time.monotonic() - start_wall > args.wall_timeout:
                raise RuntimeError('Simulation did not advance enough before wall timeout')
            if any(p.poll() is not None for _, p in processes):
                raise RuntimeError('Required process exited during motion')
            if node.fault:
                raise RuntimeError(node.fault)
            now = time.monotonic()
            if now >= next_graph_check:
                names = node.get_node_names()
                if names.count('agv_mujoco_bridge') != 1 or node.count_publishers('/wheel/command') != 1:
                    raise RuntimeError('Duplicate/missing bridge or wheel command publisher')
                next_graph_check = now + 0.25
            if now >= next_send:
                node.cmd.publish(twist); next_send = now + 0.02
            rclpy.spin_once(node, timeout_sec=0.005)
        result['motion_end_sim_s'] = node.sim_time
        result['motion_end_wall_s'] = time.monotonic() - node.start
        node.cmd.publish(Twist())
        pump(0.2)
        if args.watchdog:
            kin = next(p for name, p in processes if name == 'kinematics')
            command_state_index = len(node.states)
            stop_process(kin)
            processes = [(n, p) for n, p in processes if n != 'kinematics']
            pump(1.5)
            command_ok = watchdog_observed(node.states[command_state_index:], node.torque, 'command_timeout')
            result['watchdog'] = 'PASS' if command_ok else 'FAIL'
            result['watchdog_detail'] = 'Controller command timeout observed with zero torque' if command_ok else 'Timeout state or zero torque not observed after command source exit'
            # A latched fault requires explicit reset and fresh inputs before rearming.
            reset_client = node.create_client(Trigger, '/motor_controller/reset')
            if not reset_client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError('Motor reset service unavailable after command timeout')
            future = reset_client.call_async(Trigger.Request())
            wait_ready(lambda: future.done(), 5.0)
            if not future.result().success:
                raise RuntimeError('Motor reset was rejected after command timeout')
            start('kinematics_rearm', ['ros2', 'run', 'agv_kinematics', 'agv_kinematics_node', '--ros-args',
                  '-p', 'use_sim_time:=true', '-p', f'command_rate:={float(args.rate)}'])
            wait_ready(lambda: node.count_publishers('/wheel/command') == 1 and node.cmd.get_subscription_count() == 1, 20)
            start_index = len(node.pid)
            limit = time.monotonic() + 5.0
            while len(node.pid) == start_index and time.monotonic() < limit:
                node.cmd.publish(twist)
                pump(0.03)
            if len(node.pid) == start_index:
                raise RuntimeError('Could not rearm PID with a fresh encoder and command for encoder watchdog test')
            bridge = next(p for name, p in processes if name == 'bridge')
            stop_process(bridge)
            processes = [(n, p) for n, p in processes if n != 'bridge']
            state_index, stop_wall = len(node.states), time.monotonic()
            limit = stop_wall + 1.5
            while time.monotonic() < limit:
                node.cmd.publish(twist)
                pump(0.03)
            encoder_ok = watchdog_observed(node.states[state_index:], node.torque, 'encoder_timeout')
            result['encoder_watchdog'] = 'PASS' if encoder_ok else 'FAIL'
            result['encoder_watchdog_detail'] = ('Encoder timeout and zero torque observed after bridge exit' if
                                                  encoder_ok else
                                                  'Encoder timeout or zero torque not observed after bridge exit')
        result['sim_duration_s'] = node.sim_time - first_sim
        result['wall_duration_s'] = time.monotonic() - start_wall
    except Exception as exc:
        result['error'] = f'{type(exc).__name__}: {exc}'
        result['status'] = 'FAIL'
    finally:
        for _, process in reversed(processes):
            stop_process(process)
        for stream in logs:
            stream.close()
        with (args.out / 'events.csv').open('x', encoding='utf-8', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=('wall_s', 'topic', 'sim_s', 'payload_json'))
            writer.writeheader(); writer.writerows(node.events)
        with (args.out / 'worker.json').open('x', encoding='utf-8') as stream:
            json.dump(result, stream, indent=2)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    return 1 if result['error'] else 0


if __name__ == '__main__':
    raise SystemExit(main())
