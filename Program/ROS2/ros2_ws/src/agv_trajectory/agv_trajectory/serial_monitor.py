"""Bounded live monitor and asynchronous, append-only session recording."""
from collections import deque
import csv
import io
import json
from pathlib import Path
import queue
import threading
import time
import uuid
import zipfile
from datetime import datetime, timezone


GROUPS = ('SYSTEM', 'TRAJECTORY', 'TARGET', 'CMD_VEL', 'ENCODER', 'PID', 'TORQUE',
          'IMU', 'ODOMETRY', 'GROUND_TRUTH', 'ERROR', 'FREQUENCY', 'WATCHDOG')
FIELDS = ('run_id', 'seq', 'time', 'wall_time_s', 'receive_timestamp_s', 'sensor_timestamp_s', 'sim_time', 'group', 'level', 'message',
          'encoder_age_s', 'imu_age_s', 'pid_dt_ms', 'physics_rate_hz', 'encoder_rate_hz', 'pid_rate_hz',
          'real_time_factor', 'viewer_fps', 'cpu_usage_percent', 'fault_reason',
          'wheel', 'setpoint_rad_s', 'measurement_rad_s', 'error_rad_s',
          'encoder_max_gap_s', 'encoder_rate_per_sim_s', 'pid_rate_per_sim_s', 'physics_steps_per_sim_s', 'mj_step_ms_per_wall_s',
          'mj_forward_ms_per_wall_s', 'publish_ms_per_wall_s', 'data_logging_ms_per_wall_s',
          'callbacks_ms_per_wall_s', 'executor_ms_per_wall_s', 'executor_wait_overhead_ms_per_wall_s',
          'viewer_sync_ms_per_wall_s', 'viewer_lock_ms_per_wall_s', 'monitor_logging_ms_per_wall_s',
          'waypoint_current', 'waypoint_target', 'distance_to_waypoint_m', 'yaw_error_rad',
          'transition_condition', 'elapsed_sim_s', 'reference_duration_sim_s', 'settling_timeout_remaining_sim_s',
          'odom_x', 'odom_y', 'odom_yaw', 'truth_x', 'truth_y', 'truth_yaw')
FIELDS += ('controller_encoder_gap_mean_ms', 'controller_encoder_gap_p95_ms',
           'controller_encoder_gap_p99_ms', 'controller_encoder_gap_max_ms',
           'controller_encoder_gap_count', 'controller_encoder_late_count',
           'encoder_fault_steady_ns', 'encoder_fault_sim_ns', 'encoder_fault_wall_ns', 'encoder_fault_age_ms')
FIELDS += ('settle_start_elapsed_sim_s', 'settle_dwell_elapsed_sim_s', 'settle_dwell_required_sim_s')
FIELDS += ('command_age_ms', 'encoder_timeout_threshold_ms', 'command_timeout_threshold_ms',
           'encoder_callback_mean_ms', 'control_tick_publish_mean_ms', 'encoder_publish_gap_max_ms',
           'encoder_publish_count', 'physics_deadline_misses', 'physics_lateness_max_ms',
           'viewer_dropped_snapshots', 'viewer_ipc_mean_ms', 'viewer_cpu_percent_one_core', 'viewer_state')
FIELDS += ('viewer_sync_mean_ms', 'encoder_publish_gap_mean_ms', 'encoder_publish_gap_p95_ms', 'encoder_publish_gap_p99_ms',
           'encoder_publish_ms_per_wall_s', 'snapshot_ms_per_wall_s')


class SerialMonitor:
    def __init__(self, root=None):
        root = Path(root or Path.home() / 'AGV_Debug' / 'serial_monitor')
        root.mkdir(parents=True, exist_ok=True)
        self.path = root / (time.strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:8] + '.jsonl')
        self.path.touch(exist_ok=False)
        self.fault_path = self.path.with_name(self.path.stem + '_first_fault.json')
        self.entries = deque(maxlen=10000)
        self.pre_fault = deque()
        self.first_fault = None
        self.run_id = None; self.run_active = False
        self.run_end_steady = None
        self.run_config = None
        self.lock = threading.Lock()
        self.file_lock = threading.Lock()
        self.pending = queue.Queue(maxsize=10000)
        self.recording = True
        self.sequence = 0
        self.dropped = 0
        self.write_error = None
        self.logging_seconds = 0.0
        self.metadata = {}
        self.thread = threading.Thread(target=self._write, daemon=True)
        self.thread.start()

    def _write(self):
        with self.path.open('a', encoding='utf-8') as stream:
            while True:
                item = self.pending.get()
                batch = [item]
                try:
                    if item is None:
                        return
                    while len(batch) < 128:
                        try: next_item = self.pending.get_nowait()
                        except queue.Empty: break
                        batch.append(next_item)
                        if next_item is None: break
                    try:
                        with self.file_lock:
                            start = time.perf_counter()
                            for entry in batch:
                                if entry is None: continue
                                if '_fault_capture' in entry:
                                    Path(entry['_fault_path']).write_text(json.dumps(entry['_fault_capture'], ensure_ascii=False, allow_nan=False), encoding='utf-8')
                                else:
                                    stream.write(json.dumps(entry, ensure_ascii=False, allow_nan=False) + '\n')
                            stream.flush()
                            self.logging_seconds += time.perf_counter() - start
                    except OSError as error:
                        self.write_error = str(error)
                        self.dropped += sum(x is not None for x in batch)
                    if batch[-1] is None: return
                finally:
                    for _ in batch: self.pending.task_done()

    def add(self, group, level, message, sim_time=None, fields=None):
        with self.lock:
            if self.run_end_steady is not None and time.monotonic() >= self.run_end_steady:
                self.run_active = False; self.run_end_steady = None
            self.sequence += 1
            entry = {'seq': self.sequence, 'time': datetime.now(timezone.utc).isoformat(timespec='milliseconds'),
                     'sim_time': sim_time, 'group': group, 'level': level, 'message': message, 'run_id': self.run_id if self.run_active else None}
            if fields: entry.update({key: value for key, value in fields.items() if key in FIELDS})
            self.entries.append(entry)
            now = time.monotonic()
            self.pre_fault.append((now, entry))
            while self.pre_fault and self.pre_fault[0][0] < now - 6.0: self.pre_fault.popleft()
            if self.recording or self.run_active:
                try: self.pending.put_nowait(entry)
                except queue.Full: self.dropped += 1

    def start_run(self, config=None):
        with self.lock:
            self.run_id = uuid.uuid4().hex
            self.run_active = True
            self.run_end_steady = None
            self.run_config = dict(config) if config else None
            self.first_fault = None
            self.pre_fault.clear()
            return self.run_id

    def end_run(self, tail_s=0):
        with self.lock:
            if tail_s > 0: self.run_end_steady = time.monotonic() + tail_s
            else: self.run_active = False; self.run_end_steady = None

    def capture_first_fault(self, reason, sim_time, context=None):
        now = time.monotonic()
        with self.lock:
            if self.first_fault is not None: return
            window = [(stamp, entry) for stamp, entry in self.pre_fault if stamp >= now - 6.0]
            samples = [entry for _, entry in window]
            span = now - window[0][0] if window else 0.0
            self.first_fault = {'reason': reason, 'sim_time': sim_time,
                                'wall_time_s': time.time(), 'pre_fault_window_s': 6.0,
                                'pre_fault_span_s': span, 'has_five_seconds': span >= 5.0,
                                'run_id': self.run_id, 'context': context or {}, 'entries': samples}
            if self.run_id: self.fault_path = self.path.with_name(self.path.stem + '_' + self.run_id + '_fault.json')
            item = {'_fault_capture': self.first_fault, '_fault_path': str(self.fault_path)}
            try: self.pending.put_nowait(item)
            except queue.Full:
                try:
                    self.pending.get_nowait(); self.pending.task_done(); self.dropped += 1
                    self.pending.put_nowait(item)
                except (queue.Full, queue.Empty):
                    self.write_error = 'first fault capture queue full; event retained in memory'

    def state(self, since):
        with self.lock:
            entries = []
            for entry in reversed(self.entries):
                if entry['seq'] <= since: break
                entries.append(entry)
            entries.reverse()
            return {'entries': entries,
                    'recording': self.recording, 'dropped': self.dropped, 'write_error': self.write_error}

    def action(self, action):
        with self.lock:
            if action == 'record_start': self.recording = True
            elif action == 'record_stop': self.recording = False
            elif action == 'clear': self.entries.clear()
            else: raise ValueError('invalid monitor action')

    def export(self, fmt, groups, levels=()):
        # A fault run retains a short post-fault tail; wait only in the HTTP thread.
        while True:
            with self.lock: deadline = self.run_end_steady
            if deadline is None or time.monotonic() >= deadline: break
            time.sleep(min(0.05, max(0.0, deadline-time.monotonic())))
        # Flush accepted entries before taking a consistent disk snapshot.
        with self.lock:
            run_id = self.run_id
            first_fault = self.first_fault
            run_config = self.run_config
        self.pending.join()
        with self.file_lock:
            rows = [json.loads(line) for line in self.path.read_text(encoding='utf-8').splitlines()]
        selected = [row for row in rows if (run_id is None or row.get('run_id') == run_id)
                    and (not groups or row['group'] in groups) and (not levels or row['level'] in levels)]
        def csv_data(items):
            out = io.StringIO(newline='')
            writer = csv.DictWriter(out, fieldnames=FIELDS)
            writer.writeheader(); writer.writerows(items)
            return out.getvalue().encode('utf-8-sig')
        def text_data(items):
            return ''.join(f"[{r['time']}] [{r['level']}] [{r['group']}] {r['message']}\n" for r in items).encode('utf-8')
        if fmt == 'txt': return 'debug.log', 'text/plain; charset=utf-8', text_data(selected)
        if fmt == 'csv': return 'telemetry.csv', 'text/csv; charset=utf-8', csv_data(selected)
        if fmt != 'zip': raise ValueError('invalid format')
        out = io.BytesIO()
        with zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED) as archive:
            archive.writestr('telemetry.csv', csv_data(selected))
            archive.writestr('motor_pid.csv', csv_data([x for x in selected if x['group'] == 'PID']))
            archive.writestr('trajectory.csv', csv_data([x for x in selected if x['group'] in ('TRAJECTORY', 'TARGET', 'ODOMETRY', 'GROUND_TRUTH', 'ERROR')]))
            archive.writestr('debug.log', text_data(selected))
            if first_fault is not None:
                archive.writestr('first_fault.json', json.dumps(first_fault, ensure_ascii=False, allow_nan=False))
            archive.writestr('summary.json', json.dumps({'run_id': run_id, 'run_config': run_config, 'entries': len(selected), 'dropped': self.dropped,
                                                          'recording': self.recording, 'groups': sorted(groups),
                                                          'levels': sorted(levels), 'write_error': self.write_error,
                                                          'configuration': self.metadata}, ensure_ascii=False, indent=2))
        return 'agv_session.zip', 'application/zip', out.getvalue()

    def close(self):
        self.pending.put(None)
        self.thread.join(timeout=5)
