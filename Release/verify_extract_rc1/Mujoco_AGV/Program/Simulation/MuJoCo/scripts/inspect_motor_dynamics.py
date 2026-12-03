"""Inspect compiled wheel parameters and a local, contact-free sampled-data approximation."""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
import yaml

DEFAULT_MODEL = Path(__file__).resolve().parents[1] / 'models/world_torque.xml'
DEFAULT_PID = Path(__file__).resolve().parents[4] / 'Program/ROS2/ros2_ws/src/agv_controller/config/pid.yaml'
WHEELS = ('fl', 'fr', 'rl', 'rr')


def inspect(model_path, pid_dt, kp, ki, pid_path=DEFAULT_PID):
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    mass = np.zeros((model.nv, model.nv))
    mujoco.mj_fullM(model, data, mass)
    inverse = np.linalg.inv(mass)
    with Path(pid_path).open(encoding='utf-8') as stream:
        pid_config = yaml.safe_load(stream)['wheel_pid']
    result = {'model': str(Path(model_path).resolve()), 'mujoco_version': mujoco.__version__,
              'physics_timestep_s': float(model.opt.timestep), 'pid_dt_s': pid_dt,
              'kp': kp, 'ki': ki, 'contact_count_at_initial_state': int(data.ncon),
              'limitations': 'Initial mass matrix, no contact constraints; local scalar model, '
                             'continuous viscous damping and ideal zero-order hold; no delay, '
                             'saturation, roller damping, gravity, or coupling dynamics in poles.',
              'wheels': {}}
    for wheel in WHEELS:
        joint = model.joint(f'wheel_{wheel}_joint').id
        body = model.body(f'wheel_{wheel}').id
        actuator = model.actuator(f'motor_{wheel}').id
        dof = int(model.jnt_dofadr[joint])
        inertia = 1.0 / inverse[dof, dof]
        damping = float(model.dof_damping[dof])
        a = np.exp(-damping * pid_dt / inertia)
        g = -np.expm1(-damping * pid_dt / inertia) / damping if damping else pid_dt / inertia
        # State is [angular speed, previous integral]; PID integrates before computing output.
        matrix = np.array([[a - g * (kp + ki * pid_dt), g], [-ki * pid_dt, 1.0]])
        poles = np.linalg.eigvals(matrix) if ki else np.array([a - g * kp])
        gear = float(model.actuator_gear[actuator, 0])
        result['wheels'][wheel] = {
            'body_mass_kg': float(model.body_mass[body]),
            'body_principal_inertia_kg_m2': model.body_inertia[body].tolist(),
            'body_inertia_orientation_wxyz': model.body_iquat[body].tolist(),
            'joint_axis': model.jnt_axis[joint].tolist(),
            'joint_mass_matrix_diagonal_kg_m2': float(mass[dof, dof]),
            'effective_inertia_free_other_dofs_kg_m2': float(inertia),
            'damping_nms_rad': damping, 'armature_kg_m2': float(model.dof_armature[dof]),
            'frictionloss_nm': float(model.dof_frictionloss[dof]), 'gear': gear,
            'ctrl_limited': bool(model.actuator_ctrllimited[actuator]),
            'ctrl_range': model.actuator_ctrlrange[actuator].tolist(),
            'force_limited': bool(model.actuator_forcelimited[actuator]),
            'actuator_force_range': model.actuator_forcerange[actuator].tolist(),
            'joint_torque_range_from_actuator_nm': sorted((gear * model.actuator_forcerange[actuator]).tolist()),
            'controller_torque_limit_nm': [float(pid_config[wheel.upper()]['torque_min']),
                                           float(pid_config[wheel.upper()]['torque_max'])],
            'local_poles_real_imag': [[float(x.real), float(x.imag)] for x in poles],
            'local_spectral_radius': float(max(abs(poles))),
            'local_stable': bool(max(abs(poles)) < 1.0),
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, default=DEFAULT_MODEL)
    parser.add_argument('--pid-config', type=Path, default=DEFAULT_PID)
    parser.add_argument('--pid-dt', type=float, default=0.01)
    parser.add_argument('--kp', type=float, default=0.15)
    parser.add_argument('--ki', type=float, default=0.05)
    parser.add_argument('--output', type=Path, help='optional JSON file, must not already exist')
    args = parser.parse_args()
    if not all(np.isfinite(x) for x in (args.pid_dt, args.kp, args.ki)) or args.pid_dt <= 0 or args.kp < 0 or args.ki < 0:
        parser.error('PID dt must be positive and gains must be finite and nonnegative')
    text = json.dumps(inspect(args.model, args.pid_dt, args.kp, args.ki, args.pid_config), indent=2, allow_nan=False)
    if args.output:
        with args.output.open('x', encoding='utf-8') as stream:
            stream.write(text + '\n')
    print(text)


if __name__ == '__main__':
    main()
