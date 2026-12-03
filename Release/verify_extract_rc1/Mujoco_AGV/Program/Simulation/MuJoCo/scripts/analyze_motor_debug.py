"""Analyze B45 bridge CSV without filtering; FFT uses uniformly spaced simulation time."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

WHEELS = ('fl', 'fr', 'rl', 'rr')


def read_rows(path):
    with open(path, newline='', encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('physics_csv', type=Path)
    parser.add_argument('--pid-csv', type=Path)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--start', type=float, default=0.0, help='inclusive simulation seconds')
    parser.add_argument('--end', type=float, default=float('inf'), help='inclusive simulation seconds')
    args = parser.parse_args()
    if args.end <= args.start:
        parser.error('--end must exceed --start')
    rows = [r for r in read_rows(args.physics_csv) if args.start <= float(r['sim_time_s']) <= args.end]
    if len(rows) < 16:
        raise ValueError('At least 16 physics samples are required')
    t = np.array([float(r['sim_time_s']) for r in rows])
    diffs = np.diff(t)
    if np.any(diffs <= 0):
        raise ValueError('Physics timestamps must be strictly increasing')
    dt = float(np.median(diffs))
    if np.max(np.abs(diffs - dt)) > dt * 0.01:
        raise ValueError('Physics samples have gaps or irregular timing; FFT refused')
    args.output_dir.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(4, 2, figsize=(15, 12), constrained_layout=True)
    print(f'physics n={len(t)}, dt={dt:.6g} s, sample rate={1/dt:.3f} Hz, duration={t[-1]-t[0]:.3f} s')
    for i, wheel in enumerate(WHEELS):
        velocity = np.array([float(r[f'{wheel}_wheel_velocity_rad_s']) for r in rows])
        command = np.array([float(r[f'{wheel}_commanded_torque_nm']) for r in rows])
        actual = np.array([float(r[f'{wheel}_actual_joint_actuator_torque_nm']) for r in rows])
        contact_torque = np.array([float(r[f'{wheel}_contact_joint_torque_nm']) for r in rows])
        contacts = [r[f'{wheel}_contact_pairs'] for r in rows]
        change = np.r_[0, [int(a != b) for a, b in zip(contacts[:-1], contacts[1:])]]
        freq = np.fft.rfftfreq(len(t), dt)
        spectrum = np.abs(np.fft.rfft((velocity - velocity.mean()) * np.hanning(len(t))))
        peak = int(np.argmax(spectrum[1:]) + 1)
        corr = np.corrcoef(velocity, contact_torque)[0, 1] if np.std(contact_torque) > 0 and np.std(velocity) > 0 else np.nan
        torque_corr = np.corrcoef(velocity, command)[0, 1] if np.std(command) > 0 and np.std(velocity) > 0 else np.nan
        accel = np.array([float(r[f'{wheel}_joint_accel_rad_s2']) for r in rows])
        changed = np.array(change, dtype=bool)
        accel_changed = np.mean(np.abs(accel[changed])) if np.any(changed) else np.nan
        accel_unchanged = np.mean(np.abs(accel[~changed])) if np.any(~changed) else np.nan
        print(f'{wheel}: dominant_hz={freq[peak]:.4f}, corr_speed_contact_torque={corr:.4f}, '
              f'corr_speed_command={torque_corr:.4f}, contact_changes={sum(change)}, '
              f'mean_abs_accel_at_change={accel_changed:.4f}, otherwise={accel_unchanged:.4f}')
        ax = axes[i, 0]
        ax.plot(t, velocity, label='wheel velocity rad/s', linewidth=0.8)
        ax.plot(t, command, label='ctrl N m', linewidth=0.7)
        ax.plot(t, actual, label='actual actuator N m', linewidth=0.7)
        ax.plot(t, contact_torque, label='contact torque N m', linewidth=0.7, alpha=0.7)
        ax.scatter(t[np.array(change, dtype=bool)], velocity[np.array(change, dtype=bool)], s=3, color='red', label='contact pair change')
        ax.set_title(wheel.upper()); ax.grid(True); ax.legend(fontsize=7)
        axes[i, 1].plot(freq[1:], spectrum[1:]); axes[i, 1].set_xlim(0, min(50, 0.5/dt))
        axes[i, 1].set_xlabel('frequency Hz'); axes[i, 1].set_ylabel('FFT magnitude (Hann)'); axes[i, 1].grid(True)
    fig.savefig(args.output_dir / 'physics_speed_torque_fft.png', dpi=150)
    plt.close(fig)
    if args.pid_csv:
        samples = [r for r in read_rows(args.pid_csv)
                   if args.start <= int(r['pid_encoder_stamp_ns']) * 1e-9 <= args.end]
        if not samples:
            raise ValueError('No PID samples in selected interval')
        seq = np.array([int(r['pid_update_sequence']) for r in samples])
        stamps = np.array([int(r['pid_encoder_stamp_ns']) for r in samples], dtype=np.int64)
        if np.any(np.diff(stamps) <= 0) or np.any(np.diff(seq) <= 0):
            raise ValueError('PID timestamp or sequence is not strictly increasing; split reset epochs')
        print(f'PID n={len(seq)}, missing sequence numbers={int(np.sum(np.diff(seq)-1))}, '
              f'median encoder dt={np.median(np.diff(stamps))*1e-6 if len(seq)>1 else float("nan"):.3f} ms')
        tp = stamps.astype(np.float64) * 1e-9
        fig, axes = plt.subplots(4, 2, figsize=(15, 12), constrained_layout=True)
        for i, wheel in enumerate(WHEELS):
            def field(name):
                return np.array([float(r[f'{wheel}.{name}']) for r in samples])
            sp, measured, error = field('limited_setpoint_rad_s'), field('measurement_rad_s'), field('error_rad_s')
            saturated = [r[f'{wheel}.saturated'].lower() == 'true' for r in samples]
            overshoot = max(0.0, 100.0 * (float(np.max(measured)) / sp[0] - 1.0)) if np.all(sp == sp[0]) and sp[0] > 0 else float('nan')
            print(f'{wheel}: pid_rmse={np.sqrt(np.mean(error**2)):.6f} rad/s, '
                  f'mean_error={np.mean(error):.6f} rad/s, std_velocity={np.std(measured):.6f} rad/s, '
                  f'pid_saturation_fraction={np.mean(saturated):.6f}, '
                  f'overshoot_percent_selected_window={overshoot:.3f}')
            axes[i, 0].plot(tp, sp, label='setpoint'); axes[i, 0].plot(tp, measured, label='encoder'); axes[i, 0].plot(tp, error, label='error')
            axes[i, 1].plot(tp, field('torque_nm'), label='PID torque')
            for name in ('p', 'i', 'd'):
                axes[i, 1].plot(tp, field(name), label=name.upper(), alpha=0.8)
            for ax in axes[i]:
                ax.grid(True); ax.legend(fontsize=7)
            axes[i, 0].set_title(wheel.upper()); axes[i, 1].set_ylabel('N m')
        fig.savefig(args.output_dir / 'pid_samples.png', dpi=150)
        plt.close(fig)


if __name__ == '__main__':
    main()
