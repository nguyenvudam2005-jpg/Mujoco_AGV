"""Linearize the isolated MuJoCo discrete step and study sampled PI with/without delay."""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from test_isolated_motor import MODELS, PID_DT, make_isolated_model, verify_copy


def transition(model, pid_dt=PID_DT):
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    if np.max(np.abs(data.qacc)) > 1e-9 or data.ncon:
        raise ValueError('Expected a stationary, contact-free initial equilibrium')
    n = 2 * model.nv + model.na
    a, b = np.zeros((n, n)), np.zeros((n, model.nu))
    mujoco.mjd_transitionFD(model, data, 1e-6, True, a, b, None, None)
    steps = round(pid_dt / model.opt.timestep)
    if steps < 1 or not np.isclose(steps * model.opt.timestep, pid_dt, rtol=0, atol=1e-12):
        raise ValueError('PID dt must be divisible by physics dt')
    hold = sum((np.linalg.matrix_power(a, i) @ b for i in range(steps)), np.zeros_like(b))
    selector = np.zeros((1, n))
    selector[0, model.nv + model.jnt_dofadr[model.joint('wheel_fl_joint').id]] = 1
    return np.linalg.matrix_power(a, steps), hold, selector


def closed_loop(a, b, c, kp, ki, delay, pid_dt=PID_DT):
    n = a.shape[0]
    delay = int(delay)
    integral_gain = ki * pid_dt
    integral_count = int(ki != 0)
    matrix = np.zeros((n + delay + integral_count, n + delay + integral_count))
    matrix[:n, :n] = a
    if delay:
        matrix[:n, n:n + 1] = b
        for index in range(delay - 1):
            matrix[n + index, n + index + 1] = 1
        matrix[n + delay - 1, :n] = -(kp + integral_gain) * c[0]
        if integral_count:
            matrix[n + delay - 1, -1] = 1
    else:
        matrix[:n, :n] -= b @ c * (kp + integral_gain)
        if integral_count:
            matrix[:n, -1:] = b
    if integral_count:
        matrix[-1, :n] = -integral_gain * c[0]
        matrix[-1, -1] = 1
    return matrix


def gain_limit(a, b, c, ki, delay, pid_dt=PID_DT):
    def stable(kp):
        roots = np.linalg.eigvals(closed_loop(a, b, c, kp, ki, delay, pid_dt))
        # Free joint position symmetries have poles at 1, not asymptotically stable positions.
        return np.max(np.abs(roots)) <= 1.0 + 1e-8
    grid = np.linspace(0, 1, 1001)
    # Find the first unstable gain after an actually stable interval.
    previous = None
    for x in grid:
        if stable(x):
            previous = x
        elif previous is not None:
            lo, hi = previous, x
            for _ in range(40):
                mid = (lo + hi) / 2
                if stable(mid): lo = mid
                else: hi = mid
            return float((lo + hi) / 2)
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', type=Path, default=MODELS / 'world_torque.xml')
    parser.add_argument('--robot', type=Path, default=MODELS / 'robot_torque.xml')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--pid-dt', type=float, default=PID_DT)
    parser.add_argument('--physics-dt', type=float, default=None)
    args = parser.parse_args()
    original = mujoco.MjModel.from_xml_path(str(args.world.resolve()))
    if not np.isfinite(args.pid_dt) or args.pid_dt <= 0:
        parser.error('pid dt must be finite and positive')
    model = make_isolated_model(args.world, args.robot, args.physics_dt)
    inertia = verify_copy(original, model)
    a, b, c = transition(model, args.pid_dt)
    summary = {'mujoco_version': mujoco.__version__, 'physics_dt_s': float(model.opt.timestep),
               'pid_dt_s': args.pid_dt, 'isolated_effective_inertia_kg_m2': inertia,
               'method': 'Centered finite differences of MuJoCo mj_step at stationary zero-velocity '
                         'contact-free equilibrium; integer physics steps and zero-order hold; '
                         'unsaturated production PI, no transport jitter; linearization is local.',
               'integrator_enum': int(model.opt.integrator),
               'limits_kp': {}, 'cases': {}}
    for ki in (0.0, 0.025, 0.05):
        summary['limits_kp'][f'ki_{ki}'] = {
            f'delay_{delay}_samples': gain_limit(a, b, c, ki, delay, args.pid_dt)
            for delay in (0, 1, 2)}
    for name, kp, ki in (('PI9', 0.02, 0.025), ('K004', 0.04, 0.025), ('PI4', 0.05, 0.05),
                         ('PI5', 0.075, 0.05), ('PI6', 0.1, 0.05), ('PI3', 0.15, 0.05)):
        entry = {}
        for delay in (0, 1, 2):
            roots = np.linalg.eigvals(closed_loop(a, b, c, kp, ki, delay, args.pid_dt))
            roots = [complex(x) for x in roots if abs(x - 1) > 1e-6]
            root = max(roots, key=abs)
            entry[f'delay_{delay}_samples'] = {
                'dominant_non_neutral_pole': [root.real, root.imag],
                'magnitude': abs(root), 'linear_velocity_stable': abs(root) < 1}
        summary['cases'][name] = {'kp': kp, 'ki': ki, **entry}
    text = json.dumps(summary, indent=2, allow_nan=False)
    if args.output:
        with args.output.open('x', encoding='utf-8') as stream:
            stream.write(text + '\n')
    print(text)


if __name__ == '__main__':
    main()
