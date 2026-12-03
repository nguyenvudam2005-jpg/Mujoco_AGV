"""Evidence checks and unfiltered motor metrics with explicitly aligned PID samples."""
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

WHEELS = ('fl', 'fr', 'rl', 'rr')


def read_csv(path):
    with Path(path).open(encoding='utf-8', newline='') as stream:
        return list(csv.DictReader(stream))


def finite_float(value):
    x = float(value)
    if not math.isfinite(x):
        raise ValueError('Non-finite data in evidence')
    return x


def analyze_case(directory, worker):
    directory = Path(directory)
    physics = read_csv(directory / 'physics.csv')
    pid = read_csv(directory / 'physics.csv.pid.csv')
    events = read_csv(directory / 'events.csv')
    start = finite_float(worker['motion_start_sim_s'])
    end = finite_float(worker['motion_end_sim_s'])
    window_start = (start + end) / 2
    samples = [row for row in pid if window_start <= int(row['pid_encoder_stamp_ns']) * 1e-9 <= end]
    points = [row for row in physics if window_start <= finite_float(row['sim_time_s']) <= end]
    if len(samples) < 10 or len(points) < 32:
        raise ValueError('Not enough PID/physics samples in the analysis window')
    timestamps = np.array([int(x['pid_encoder_stamp_ns']) for x in samples], dtype=np.int64)
    sequence = np.array([int(x['pid_update_sequence']) for x in samples], dtype=np.int64)
    if np.any(np.diff(timestamps) <= 0) or np.any(np.diff(sequence) <= 0):
        raise ValueError('PID timestamps or sequence are not strictly increasing')
    gaps = int(sum(max(0, int(x) - 1) for x in np.diff(sequence)))
    t = np.array([finite_float(p['sim_time_s']) for p in points]); diff = np.diff(t)
    if np.any(diff <= 0): raise ValueError('Physics timestamps not increasing')
    dt = float(np.median(diff))
    if np.max(np.abs(diff - dt)) > 0.01 * dt:
        raise ValueError('Physics time gaps too large for FFT')
    frequencies = np.fft.rfftfreq(len(t), dt)
    labels = np.array([int(x['pid_encoder_stamp_ns']) for x in samples]) * 1e-9
    metrics = {'window_sim_s': [window_start, end], 'pid_samples': len(samples),
               'pid_sequence_gaps': gaps, 'physics_samples': len(points),
               'physics_dt_s': dt, 'wheels': {}}
    fig, axes = plt.subplots(4, 3, figsize=(16, 11), constrained_layout=True)
    any_command = False
    for i, wheel in enumerate(WHEELS):
        target = np.array([finite_float(x[f'{wheel}.limited_setpoint_rad_s']) for x in samples])
        any_command |= bool(np.any(np.abs(target) > 1e-6))
        measurement = np.array([finite_float(x[f'{wheel}.measurement_rad_s']) for x in samples])
        error = np.array([finite_float(x[f'{wheel}.error_rad_s']) for x in samples])
        if not np.allclose(error, target - measurement, atol=3e-6, rtol=0):
            raise ValueError(f'{wheel} PID snapshot is not internally coherent')
        velocity = np.array([finite_float(x[f'{wheel}_wheel_velocity_rad_s']) for x in points])
        torque = np.array([finite_float(x[f'{wheel}_commanded_torque_nm']) for x in points])
        if np.any(np.abs(torque) > 0.2 + 1e-8):
            raise ValueError(f'{wheel} physics command exceeds torque limit')
        spectrum = np.abs(np.fft.rfft((velocity - np.mean(velocity)) * np.hanning(len(t))))
        peak = float(frequencies[np.argmax(spectrum[1:]) + 1]) if max(spectrum[1:]) > 1e-10 else None
        overshoot = None
        if np.allclose(target, target[0], atol=1e-6, rtol=0) and abs(target[0]) > 1e-6:
            overshoot = float(max(0.0, (np.max(np.sign(target[0]) * measurement) / abs(target[0]) - 1.0) * 100))
        stats = {'rmse_rad_s': float(np.sqrt(np.mean(error ** 2))), 'mean_error_rad_s': float(np.mean(error)),
                 'std_velocity_rad_s': float(np.std(measurement)),
                 'std_error_rad_s': float(np.std(error)), 'overshoot_percent_window': overshoot,
                 'mean_error_percent_abs_reference': (float(100 * np.mean(error) / np.mean(np.abs(target)))
                                                      if np.mean(np.abs(target)) > 1e-9 else None),
                 'saturation_fraction': float(np.mean([x[f'{wheel}.saturated'] == 'true' for x in samples])),
                 'peak_fft_hz': peak, 'max_abs_command_torque_nm': float(np.max(np.abs(torque)))}
        metrics['wheels'][wheel] = stats
        axes[i, 0].plot(labels, measurement, label='encoder'); axes[i, 0].plot(labels, target, label='setpoint')
        axes[i, 0].set_title(wheel.upper()); axes[i, 0].grid(True); axes[i, 0].legend(fontsize=7)
        axes[i, 1].plot(frequencies[1:], spectrum[1:]); axes[i, 1].set_xlim(0, min(150, 0.5 / dt))
        axes[i, 1].set_xlabel('Hz'); axes[i, 1].grid(True)
        actual_torque = np.array([finite_float(x[f'{wheel}_actual_joint_actuator_torque_nm']) for x in points])
        axes[i, 2].plot(t, torque, label='command'); axes[i, 2].plot(t, actual_torque, label='actuator', alpha=0.7)
        axes[i, 2].set_ylabel('N m'); axes[i, 2].grid(True); axes[i, 2].legend(fontsize=7)
    fig.savefig(directory / 'Plots.png', dpi=120); plt.close(fig)
    if not any_command:
        raise ValueError('No nonzero PID setpoint in the analysis window')
    rates = {}
    observed_encoder_stamps = []
    for row in events:
        wall = finite_float(row['wall_s'])
        if not worker['motion_start_wall_s'] <= wall <= worker['motion_end_wall_s']:
            continue
        if row['topic'] == 'torque':
            values = json.loads(row['payload_json'])
            if len(values) != 4 or any(not math.isfinite(float(v)) or abs(float(v)) > 0.2 + 1e-8 for v in values):
                raise ValueError('Invalid or out-of-limit torque message observed')
        elif row['topic'] == 'encoder':
            sample = json.loads(row['payload_json'])
            names, values = sample['name'], sample['velocity']
            if len(names) != len(values) or any(names.count(f'wheel_{w}_joint') != 1 for w in WHEELS):
                raise ValueError('Invalid encoder joint mapping observed')
            if not all(math.isfinite(float(v)) for v in values):
                raise ValueError('Non-finite encoder velocity observed')
            observed_encoder_stamps.append(int(sample['stamp_ns']))
    if any(b <= a for a, b in zip(observed_encoder_stamps, observed_encoder_stamps[1:])):
        raise ValueError('Duplicate or backward encoder timestamp observed')
    for topic in ('encoder', 'torque', 'pid', 'clock'):
        observed = [finite_float(row['wall_s']) for row in events if row['topic'] == topic and
                    worker['motion_start_wall_s'] <= finite_float(row['wall_s']) <= worker['motion_end_wall_s']]
        delta = np.diff(observed)
        rates[topic] = {'count': len(observed), 'hz': float(len(delta) / np.sum(delta)) if len(delta) and np.sum(delta) > 0 else None,
                        'max_gap_ms': float(np.max(delta) * 1000) if len(delta) else None}
    metrics['observed_wall_rates'] = rates
    metrics['real_time_factor'] = ((worker['motion_end_sim_s'] - worker['motion_start_sim_s']) /
                                   (worker['motion_end_wall_s'] - worker['motion_start_wall_s']))
    pid_dts = [finite_float(x['pid_dt_ms']) for x in samples]
    encoder_ages = [finite_float(x['encoder_age_ms']) for x in samples]
    if any(value <= 0 for value in pid_dts) or any(value < 0 for value in encoder_ages):
        raise ValueError('Invalid PID dt or encoder age')
    metrics['pid_dt_ms_range'] = [min(pid_dts), max(pid_dts)]
    metrics['encoder_age_ms_max'] = max(encoder_ages)
    metrics['saturation_observed_full_run'] = any(
        row.get(f'{wheel}.saturated') == 'true' for row in pid for wheel in WHEELS)
    faults = []
    for event in events:
        if event['topic'] in ('pid', 'diagnostics') and worker['motion_start_wall_s'] <= finite_float(event['wall_s']) <= worker['motion_end_wall_s']:
            state = json.loads(event['payload_json'])
            if state.get('encoder_timeout') == 'true' or state.get('state') in ('pid_error', 'clock_error_reset_required', 'invalid_encoder'):
                faults.append(state.get('state', 'unknown'))
    metrics['observed_faults'] = faults
    # Pose is ground truth, reported as evidence, not as odometry.
    all_motion = [p for p in physics if start <= finite_float(p['sim_time_s']) <= end]
    if len(all_motion) >= 2:
        a, z = all_motion[0], all_motion[-1]
        dx = finite_float(z['robot_x_m']) - finite_float(a['robot_x_m'])
        dy = finite_float(z['robot_y_m']) - finite_float(a['robot_y_m'])
        yaw = finite_float(a['yaw_rad'])
        metrics['ground_truth_displacement_initial_body_m'] = [dx * math.cos(yaw) + dy * math.sin(yaw),
                                                                 -dx * math.sin(yaw) + dy * math.cos(yaw)]
        delta_yaw = finite_float(z['yaw_rad']) - yaw
        metrics['ground_truth_delta_yaw_rad_wrapped'] = math.atan2(math.sin(delta_yaw), math.cos(delta_yaw))
    return metrics
