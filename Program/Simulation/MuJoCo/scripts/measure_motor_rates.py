"""Record ROS callback wall intervals; never command the robot or change watchdogs."""
import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class RateRecorder(Node):
    def __init__(self):
        super().__init__('b45_40_rate_recorder')
        self.start = time.monotonic()
        self.rows = []
        self.create_subscription(JointState, '/joint_states', self.joints, 1000)
        self.create_subscription(Float64MultiArray, '/wheel/torque_command', self.torque, 1000)
        self.create_subscription(Clock, '/clock', self.clock, 1000)
        self.create_subscription(DiagnosticArray, '/motor_controller/pid_samples', self.pid, 1000)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.diagnostics, 1000)

    def record(self, topic, **extra):
        self.rows.append({'wall_elapsed_s': time.monotonic() - self.start, 'topic': topic, **extra})

    def joints(self, msg):
        self.record('encoder', sim_stamp_ns=msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)

    def torque(self, _msg):
        self.record('torque')

    def clock(self, msg):
        self.record('clock', sim_stamp_ns=msg.clock.sec * 1_000_000_000 + msg.clock.nanosec)

    def diagnostic_event(self, topic, msg):
        for status in msg.status:
            if status.name != 'agv_motor_controller':
                continue
            values = {entry.key: entry.value for entry in status.values}
            self.record(topic, sim_stamp_ns=msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec,
                        state=values.get('state', ''), sequence=values.get('pid_update_sequence', ''),
                        pid_encoder_stamp_ns=values.get('pid_encoder_stamp_ns', ''),
                        pid_dt_ms=values.get('pid_dt_ms', ''), encoder_age_ms=values.get('encoder_age_ms', ''),
                        encoder_timeout=values.get('encoder_timeout', ''),
                        command_timeout=values.get('command_timeout', ''),
                        pid_error_reason=values.get('pid_error_reason', ''))

    def pid(self, msg):
        self.diagnostic_event('pid_update', msg)

    def diagnostics(self, msg):
        self.diagnostic_event('diagnostics', msg)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=30.0)
    parser.add_argument('--output', type=Path, required=True, help='new CSV path')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('seconds must be finite and positive')
    if args.output.exists() or Path(str(args.output) + '.json').exists():
        parser.error('CSV and companion JSON must not already exist')
    rclpy.init()
    node = RateRecorder()
    try:
        while rclpy.ok() and time.monotonic() - node.start < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.01)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    fields = ('wall_elapsed_s', 'topic', 'sim_stamp_ns', 'sequence', 'pid_encoder_stamp_ns',
              'pid_dt_ms', 'encoder_age_ms', 'encoder_timeout', 'command_timeout', 'state', 'pid_error_reason')
    with args.output.open('x', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader(); writer.writerows(node.rows)
    groups = defaultdict(list)
    for row in node.rows:
        groups[row['topic']].append(row)
    result = {'warning': 'Rates and gaps are observer callback wall times, including executor/transport delays; '
                         '10 Hz diagnostics can miss transient faults; torque message is unstamped.', 'topics': {}}
    for name in ('encoder', 'torque', 'clock', 'pid_update', 'diagnostics'):
        rows = groups[name]
        gaps = [b['wall_elapsed_s'] - a['wall_elapsed_s'] for a, b in zip(rows, rows[1:])]
        entry = {'messages': len(rows), 'rate_hz': (len(gaps) / sum(gaps)) if gaps and sum(gaps) else None,
                 'max_gap_ms': max(gaps) * 1000 if gaps else None,
                 'p95_gap_ms': sorted(gaps)[math.ceil(0.95 * len(gaps)) - 1] * 1000 if gaps else None}
        if name == 'pid_update':
            seq = [int(row['sequence']) for row in rows if row.get('sequence', '').isdigit()]
            entry['missing_sequence_numbers_within_observation'] = sum(max(0, b - a - 1) for a, b in zip(seq, seq[1:]))
            entry['nonincreasing_sequence_count'] = sum(b <= a for a, b in zip(seq, seq[1:]))
            for key in ('pid_dt_ms', 'encoder_age_ms'):
                numbers = [float(row[key]) for row in rows if row.get(key)]
                finite = [value for value in numbers if math.isfinite(value) and value >= 0]
                entry[f'{key}_mean'] = sum(finite) / len(finite) if finite else None
                entry[f'{key}_max'] = max(finite) if finite else None
        if name == 'clock' and len(rows) > 1:
            elapsed = rows[-1]['wall_elapsed_s'] - rows[0]['wall_elapsed_s']
            entry['sim_seconds_per_wall_second'] = ((rows[-1]['sim_stamp_ns'] - rows[0]['sim_stamp_ns']) * 1e-9 / elapsed
                                                     if elapsed > 0 else None)
        result['topics'][name] = entry
    result['observed_encoder_timeout_count'] = sum(r.get('encoder_timeout') == 'true' for r in node.rows)
    result['observed_pid_error_count'] = sum(r.get('state') == 'pid_error' for r in node.rows)
    with Path(str(args.output) + '.json').open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
