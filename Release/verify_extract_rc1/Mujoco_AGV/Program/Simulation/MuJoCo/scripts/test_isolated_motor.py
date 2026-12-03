"""Run a fixed-chassis, no-contact FL experiment using the production C++ PID."""
import argparse
import copy
import csv
import ctypes
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from collections import deque

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import mujoco
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT = SCRIPT_DIR.parents[3]
MODELS = SCRIPT_DIR.parent / 'models'
CONTROLLER = PROJECT / 'Program/ROS2/ros2_ws/src/agv_controller'
CASES = (('P1', 0.05, 0.0), ('P2', 0.10, 0.0), ('P3', 0.15, 0.0), ('PI', 0.15, 0.05))
SETPOINT = 3.0
PID_DT = 0.01
TORQUE_LIMIT = 0.2


def make_isolated_model(world_path, robot_path, physics_dt=None):
    world = ET.parse(world_path).getroot()
    option = world.find('option')
    if option is None or float(option.get('timestep', '0')) <= 0:
        raise ValueError('World must explicitly specify a positive physics timestep')
    robot = ET.parse(robot_path).getroot()
    wheel = robot.find(".//body[@name='wheel_fl']")
    actuator = robot.find("./actuator/motor[@name='motor_fl']")
    if wheel is None or actuator is None:
        raise ValueError('Source robot must contain wheel_fl and motor_fl')
    root = ET.Element('mujoco', model='isolated_fl_motor')
    if world.find('compiler') is not None:
        root.append(copy.deepcopy(world.find('compiler')))
    isolated_option = copy.deepcopy(option)
    if physics_dt is not None:
        if not math.isfinite(physics_dt) or physics_dt <= 0:
            raise ValueError('physics dt must be finite and positive')
        isolated_option.set('timestep', str(physics_dt))
    root.append(isolated_option)
    isolated = copy.deepcopy(wheel)
    isolated.set('pos', '0 0 0')  # Fixed support at origin; joint and descendants are unmodified.
    for geom in isolated.iter('geom'):
        geom.set('contype', '0')
        geom.set('conaffinity', '0')
    ET.SubElement(root, 'worldbody').append(isolated)
    ET.SubElement(root, 'actuator').append(copy.deepcopy(actuator))
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))


def mass_matrix(model):
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    matrix = np.zeros((model.nv, model.nv))
    mujoco.mj_fullM(model, data, matrix)
    return matrix


def verify_copy(original, isolated):
    names = ['wheel_fl_joint'] + [f'roller_fl_{i}_joint' for i in range(8)]
    original_indices = [int(original.jnt_dofadr[original.joint(name).id]) for name in names]
    isolated_indices = [int(isolated.jnt_dofadr[isolated.joint(name).id]) for name in names]
    old, new = mass_matrix(original), mass_matrix(isolated)
    np.testing.assert_allclose(old[np.ix_(original_indices, original_indices)],
                               new[np.ix_(isolated_indices, isolated_indices)], rtol=1e-10, atol=1e-12)
    for name in names:
        a, b = original.joint(name).id, isolated.joint(name).id
        da, db = int(original.jnt_dofadr[a]), int(isolated.jnt_dofadr[b])
        np.testing.assert_allclose(original.jnt_axis[a], isolated.jnt_axis[b], rtol=0, atol=1e-12)
        for field in ('dof_damping', 'dof_armature', 'dof_frictionloss'):
            np.testing.assert_allclose(getattr(original, field)[da], getattr(isolated, field)[db], rtol=0, atol=1e-12)
    for body in ['wheel_fl'] + [f'roller_fl_{i}' for i in range(8)]:
        a, b = original.body(body).id, isolated.body(body).id
        for field in ('body_mass', 'body_inertia', 'body_iquat', 'body_ipos'):
            np.testing.assert_allclose(getattr(original, field)[a], getattr(isolated, field)[b], rtol=0, atol=1e-12)
    old_a, new_a = original.actuator('motor_fl').id, isolated.actuator('motor_fl').id
    for field in ('actuator_gear', 'actuator_gainprm', 'actuator_biasprm', 'actuator_ctrlrange', 'actuator_forcerange'):
        np.testing.assert_allclose(getattr(original, field)[old_a], getattr(isolated, field)[new_a], rtol=0, atol=1e-12)
    return float(1.0 / np.linalg.inv(new)[isolated_indices[0], isolated_indices[0]])


class ProductionPID:
    def __init__(self, lib, kp, ki):
        self.lib = lib
        self.ptr = lib.pid_create(kp, ki, 0.0)
        if not self.ptr:
            raise RuntimeError('Production PID rejected fixture configuration')

    def update(self, velocity, dt=PID_DT):
        values = [ctypes.c_double() for _ in range(4)]
        status = self.lib.pid_update(self.ptr, SETPOINT, velocity, dt, *(ctypes.byref(v) for v in values))
        if status != 0:
            raise RuntimeError(f'Production PID update failed: status {status}')
        return [v.value for v in values]

    def close(self):
        self.lib.pid_destroy(self.ptr)


def compile_pid(compiler, directory):
    library = Path(directory) / ('pid.dll' if os.name == 'nt' else 'libpid.so')
    command = [compiler, '-std=c++17', '-O2', '-shared']
    if os.name == 'nt':
        command.extend(['-static', '-static-libgcc', '-static-libstdc++'])
    else:
        command.append('-fPIC')
    command += ['-I', str(CONTROLLER / 'include'), str(CONTROLLER / 'src/pid_controller.cpp'),
                str(SCRIPT_DIR / 'isolated_pid_shim.cpp'), '-o', str(library)]
    subprocess.run(command, check=True)
    lib = ctypes.CDLL(str(library))
    lib.pid_create.argtypes = [ctypes.c_double] * 3
    lib.pid_create.restype = ctypes.c_void_p
    lib.pid_update.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double] + [ctypes.POINTER(ctypes.c_double)] * 4
    lib.pid_update.restype = ctypes.c_int
    lib.pid_destroy.argtypes = [ctypes.c_void_p]
    return lib


def run_case(model, lib, kp, ki, duration, output, delay_samples=0, pid_dt=PID_DT):
    data = mujoco.MjData(model)
    dof = int(model.jnt_dofadr[model.joint('wheel_fl_joint').id])
    actuator = model.actuator('motor_fl').id
    dt = float(model.opt.timestep)
    ratio = round(pid_dt / dt)
    if ratio < 1 or not math.isclose(ratio * dt, pid_dt, rel_tol=0, abs_tol=1e-12):
        raise ValueError('PID timestep must be an integer multiple of physics timestep')
    steps = round(duration / dt)
    if steps < ratio * 10 or not math.isclose(steps * dt, duration, abs_tol=1e-9):
        raise ValueError('Duration must be >= 0.1 s and an exact multiple of physics timestep')
    pid = ProductionPID(lib, kp, ki)
    rows, torque, pid_command, p, integral, derivative = [], 0.0, 0.0, 0.0, 0.0, 0.0
    pending = deque([0.0] * delay_samples)
    encoder_time = 0.0
    observed_pid_dt = 0.0
    try:
        # First encoder sample primes the motor-control logic; first PID update at 10 ms.
        for step in range(steps + 1):
            if step and step % ratio == 0:
                stamp = float(data.time)
                observed_pid_dt = stamp - encoder_time
                if observed_pid_dt <= 0:
                    raise RuntimeError('Encoder sample timestamp must strictly increase')
                encoder_time = stamp
                pid_command, p, integral, derivative = pid.update(float(data.qvel[dof]), observed_pid_dt)
                if delay_samples:
                    torque = pending.popleft()
                    pending.append(pid_command)
                else:
                    torque = pid_command
            data.ctrl[actuator] = torque
            mujoco.mj_forward(model, data)
            rows.append((float(data.time), SETPOINT, float(data.qvel[dof]), torque, p, integral, derivative,
                         int(bool(step and step % ratio == 0)), int(abs(pid_command) >= TORQUE_LIMIT - 1e-12),
                         float(data.qfrc_actuator[dof]), float(data.qacc[dof]), pid_command,
                         encoder_time, (float(data.time) - encoder_time) * 1000, observed_pid_dt * 1000))
            if step < steps:
                mujoco.mj_step(model, data)
                if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
                    raise RuntimeError('Nonfinite state during isolated simulation')
    finally:
        pid.close()
    with output.open('x', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('sim_time_s', 'setpoint_rad_s', 'velocity_rad_s', 'command_torque_nm', 'p_nm', 'i_nm',
                         'd_nm', 'pid_updated', 'saturated', 'actuator_joint_torque_nm', 'joint_accel_rad_s2',
                         'pid_output_torque_nm', 'encoder_timestamp_s', 'encoder_age_sim_ms',
                         'pid_dt_ms', 'encoder_timeout'))
        writer.writerows((*row, 'not_simulated') for row in rows)
    return np.asarray(rows)


def summarize(rows):
    time, speed = rows[:, 0], rows[:, 2]
    tail = time >= time[-1] / 2
    error = speed[tail] - SETPOINT
    # 2% band is an analysis convention; settling requires remaining inside until end.
    out = np.flatnonzero(np.abs(speed - SETPOINT) > 0.02 * SETPOINT)
    settled = None if len(out) and out[-1] >= len(time) - 1 else float(time[out[-1] + 1] if len(out) else time[0])
    pid = rows[:, 7] == 1
    dt = float(np.median(np.diff(time[tail])))
    sig = speed[tail] - np.mean(speed[tail])
    spectrum = np.abs(np.fft.rfft(sig * np.hanning(len(sig))))
    freq = np.fft.rfftfreq(len(sig), dt)
    peak = float(freq[np.argmax(spectrum[1:]) + 1]) if len(freq) > 1 and np.max(spectrum[1:]) > 1e-12 else None
    return {'mean_speed_rad_s': float(np.mean(speed[tail])), 'rmse_rad_s': float(np.sqrt(np.mean(error**2))),
            'mean_error_rad_s': float(np.mean(-error)),
            'std_rad_s': float(np.std(speed[tail])), 'overshoot_percent_full_run': float(max(0.0, (np.max(speed) / SETPOINT - 1) * 100)),
            'settling_time_s_2pct_through_end': settled, 'saturated_fraction_pid_updates': float(np.mean(rows[pid, 8])),
            'fft_peak_hz_last_half': peak, 'metric_window_s': [float(time[tail][0]), float(time[-1])]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True, help='new directory; existing data is not overwritten')
    parser.add_argument('--world', type=Path, default=MODELS / 'world_torque.xml')
    parser.add_argument('--robot', type=Path, default=MODELS / 'robot_torque.xml')
    parser.add_argument('--compiler', default='g++')
    parser.add_argument('--duration', type=float, default=10.0)
    parser.add_argument('--pid-dt', type=float, default=PID_DT)
    parser.add_argument('--physics-dt', type=float, default=None, help='override only the in-memory isolated model')
    parser.add_argument('--delay-samples', type=int, choices=(0, 1, 2), default=0,
                        help='artificial extra actuator delay in PID periods')
    parser.add_argument('--case', action='append', default=[], metavar='NAME:KP:KI',
                        help='repeat to replace the default gain matrix; Kd remains zero')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or not math.isfinite(args.pid_dt) or not 0 < args.pid_dt <= 0.05:
        parser.error('duration and PID dt must be finite; PID dt must be in (0, 0.05] s')
    cases = []
    for spec in args.case:
        parts = spec.split(':')
        if len(parts) != 3 or not parts[0].isascii() or not parts[0].isalnum():
            parser.error('case must be NAME:KP:KI with an alphanumeric name')
        try:
            kp, ki = float(parts[1]), float(parts[2])
        except ValueError:
            parser.error('case gains must be numbers')
        if not math.isfinite(kp) or not math.isfinite(ki) or kp < 0 or ki < 0:
            parser.error('case gains must be finite and nonnegative')
        cases.append((parts[0], kp, ki))
    if len({case[0] for case in cases}) != len(cases):
        parser.error('case names must be unique')
    if not cases:
        cases = CASES
    original = mujoco.MjModel.from_xml_path(str(args.world.resolve()))
    isolated = make_isolated_model(args.world, args.robot, args.physics_dt)
    inertia = verify_copy(original, isolated)
    args.output_dir.mkdir(parents=True, exist_ok=False)
    fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True, constrained_layout=True)
    fft_fig, fft_ax = plt.subplots(figsize=(10, 5), constrained_layout=True)
    summary = {'mujoco_version': mujoco.__version__, 'world': str(args.world.resolve()),
               'robot': str(args.robot.resolve()), 'isolated_effective_inertia_kg_m2': inertia,
               'model': 'FL hub and eight passive rollers; chassis fixed; no contacts; original gravity and integration options',
               'pid': 'Production PIDController C++ linked through C ABI; first encoder sample primes; no ROS transport jitter',
               'artificial_actuator_delay_samples': args.delay_samples,
               'setpoint_rad_s': SETPOINT, 'pid_dt_s': args.pid_dt, 'physics_dt_s': isolated.opt.timestep,
               'encoder_and_pid_timing': 'ideal simulated timestamps; watchdog and wall-clock encoder age not simulated',
               'torque_limit_nm': TORQUE_LIMIT, 'cases': {}}
    with tempfile.TemporaryDirectory(prefix='isolated_pid_') as directory:
        lib = compile_pid(args.compiler, directory)
        try:
            for name, kp, ki in cases:
                rows = run_case(isolated, lib, kp, ki, args.duration, args.output_dir / f'{name}.csv', args.delay_samples, args.pid_dt)
                result = summarize(rows)
                result.update(kp=kp, ki=ki, kd=0.0)
                summary['cases'][name] = result
                axes[0].plot(rows[:, 0], rows[:, 2], label=name)
                axes[1].plot(rows[:, 0], rows[:, 3], label=name, alpha=0.8)
                tail = rows[rows[:, 0] >= rows[-1, 0] / 2]
                signal = tail[:, 2] - np.mean(tail[:, 2])
                frequencies = np.fft.rfftfreq(len(signal), float(np.median(np.diff(tail[:, 0]))))
                magnitude = np.abs(np.fft.rfft(signal * np.hanning(len(signal))))
                fft_ax.plot(frequencies[1:], magnitude[1:], label=name)
        finally:
            if os.name == 'nt':
                import _ctypes
                _ctypes.FreeLibrary(lib._handle)
    axes[0].axhline(SETPOINT, color='black', linestyle='--', label='setpoint')
    axes[0].set_ylabel('wheel velocity (rad/s)'); axes[1].set_ylabel('command torque (N m)')
    axes[1].set_xlabel('simulation time (s)')
    for ax in axes:
        ax.grid(True); ax.legend()
    fig.savefig(args.output_dir / 'response.png', dpi=150)
    plt.close(fig)
    fft_ax.set(xlabel='frequency (Hz)', ylabel='FFT magnitude (Hann)', xlim=(0, 100))
    fft_ax.grid(True); fft_ax.legend()
    fft_fig.savefig(args.output_dir / 'spectrum.png', dpi=150)
    plt.close(fft_fig)
    with (args.output_dir / 'summary.json').open('x', encoding='utf-8') as stream:
        json.dump(summary, stream, indent=2, allow_nan=False)
    print(json.dumps(summary, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
