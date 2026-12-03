"""Headless torque-model verification; does not use or modify the ROS bridge.

The +/-1 N m limit is a simulation assumption based on the existing model's
force limit, not a real motor specification. Results do not validate hardware.
"""

import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
WHEELS = ('fl', 'fr', 'rl', 'rr')
LIMIT_NM = 1.0  # Must match the explicitly assumed test range in robot_torque.xml.


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def compare_xml_models(models_dir):
    """Detect any change outside the actuator section, including new geometry."""
    velocity = ET.parse(models_dir / 'robot.xml').getroot()
    torque = ET.parse(models_dir / 'robot_torque.xml').getroot()
    for root in (velocity, torque):
        actuator = root.find('actuator')
        require(actuator is not None, 'Missing actuator section')
        root.remove(actuator)
    require(ET.tostring(velocity) == ET.tostring(torque),
            'robot.xml and robot_torque.xml differ outside actuator section')
    velocity_world = ET.parse(models_dir / 'world.xml').getroot()
    torque_world = ET.parse(models_dir / 'world_torque.xml').getroot()
    includes = torque_world.findall('include')
    torque_include = [item for item in includes if item.get('file') == 'robot_torque.xml']
    require(len(torque_include) == 1, 'Expected exactly one torque robot include')
    torque_include[0].set('file', 'robot.xml')
    require(ET.tostring(velocity_world) == ET.tostring(torque_world),
            'World files differ beyond robot include')


def checked_control(data, actuator_ids, values):
    values = np.asarray(values, dtype=float)
    if values.shape != (4,) or not np.isfinite(values).all():
        raise ValueError('Expected four finite torque commands')
    data.ctrl[actuator_ids] = values


def require_finite(data):
    require(math.isfinite(data.time), 'Non-finite simulation time')
    for name in ('qpos', 'qvel', 'qacc', 'ctrl', 'sensordata', 'actuator_force', 'qfrc_actuator'):
        require(np.isfinite(getattr(data, name)).all(), f'Non-finite {name}')


def run_steps(model, data, steps):
    warnings = [data.warning[i].number for i in range(len(data.warning))]
    for _ in range(steps):
        old_time = data.time
        mujoco.mj_step(model, data)
        require_finite(data)
        require(math.isclose(data.time - old_time, model.opt.timestep, rel_tol=1e-8, abs_tol=1e-10),
                'Simulation time did not advance; possible automatic reset')
    for item in (mujoco.mjtWarning.mjWARN_BADQPOS, mujoco.mjtWarning.mjWARN_BADQVEL,
                 mujoco.mjtWarning.mjWARN_BADQACC, mujoco.mjtWarning.mjWARN_BADCTRL):
        index = int(item)
        require(data.warning[index].number == warnings[index], f'MuJoCo warning: {item}')


def main():
    parser = argparse.ArgumentParser(description='Verify torque-only MJCF model headlessly')
    parser.add_argument('--models-dir', type=Path, default=ROOT / 'models')
    args = parser.parse_args()
    models_dir = args.models_dir.resolve()
    compare_xml_models(models_dir)
    velocity_model = mujoco.MjModel.from_xml_path(str(models_dir / 'world.xml'))
    model = mujoco.MjModel.from_xml_path(str(models_dir / 'world_torque.xml'))
    data = mujoco.MjData(model)
    print(f'MuJoCo {mujoco.__version__}; torque model loaded: '
          f'{model.nu} actuators, {model.njnt} joints, {model.nsensor} sensors')
    require(model.nu == 4 and model.njnt == 37 and model.nsensor == 12,
            'Unexpected actuator/joint/sensor count')
    require((model.nu, model.njnt, model.nsensor, model.nq, model.nv) ==
            (velocity_model.nu, velocity_model.njnt, velocity_model.nsensor,
             velocity_model.nq, velocity_model.nv), 'Compiled model dimensions differ')
    require(math.isclose(model.opt.timestep, 0.002, abs_tol=1e-12), 'Unexpected timestep')
    ids = [model.actuator('motor_' + wheel).id for wheel in WHEELS]
    dofs = [model.jnt_dofadr[model.joint('wheel_' + wheel + '_joint').id] for wheel in WHEELS]
    for wheel, actuator_id in zip(WHEELS, ids):
        joint_id = model.joint('wheel_' + wheel + '_joint').id
        require(model.actuator_trntype[actuator_id] == mujoco.mjtTrn.mjTRN_JOINT and
                model.actuator_trnid[actuator_id, 0] == joint_id, 'Wrong actuator transmission')
        require(np.allclose(model.actuator_gear[actuator_id], [1, 0, 0, 0, 0, 0]), 'Unexpected gear')
        require(model.actuator_ctrllimited[actuator_id] and model.actuator_forcelimited[actuator_id],
                'Actuator limits are disabled')
        require(np.allclose(model.actuator_ctrlrange[actuator_id], [-LIMIT_NM, LIMIT_NM]) and
                np.allclose(model.actuator_forcerange[actuator_id], [-LIMIT_NM, LIMIT_NM]),
                'Unexpected torque/force limits')
        require(math.isclose(model.actuator_gainprm[actuator_id, 0], 1.0) and
                np.allclose(model.actuator_biasprm[actuator_id], 0), 'Not a direct motor actuator')
        model.sensor('wheel_' + wheel + '_position')
        model.sensor('wheel_' + wheel + '_velocity')
    model.sensor('imu_accelerometer')
    model.sensor('imu_gyroscope')

    # Reject NaN/Inf before passing commands to MuJoCo; do not inject invalid state.
    for invalid in (math.nan, math.inf, -math.inf):
        previous = data.ctrl.copy()
        try:
            checked_control(data, ids, [invalid, 0, 0, 0])
        except ValueError:
            require(np.array_equal(data.ctrl, previous), 'Invalid command changed actuator control')
            continue
        raise RuntimeError('Invalid command was not rejected')
    checked_control(data, ids, [0, 0, 0, 0])
    mujoco.mj_forward(model, data)
    require_finite(data)
    require(np.allclose(data.actuator_force[ids], 0, atol=1e-12), 'Zero command produced actuator force')
    run_steps(model, data, 500)  # 1 s simulation time; not a long-term drift acceptance test.

    for wheel, index in zip(WHEELS, range(4)):
        # mj_forward reports instantaneous actuator forces in joint coordinates.
        for torque in (0.25, -0.25, 2.0, -2.0):
            mujoco.mj_resetData(model, data)
            command = [0.0] * 4
            command[index] = torque
            checked_control(data, ids, command)
            mujoco.mj_forward(model, data)
            expected = max(-LIMIT_NM, min(LIMIT_NM, torque))
            require_finite(data)
            require(math.isclose(data.actuator_force[ids[index]], expected, abs_tol=1e-9),
                    f'{wheel}: actuator force did not match clamped command')
            require(math.isclose(data.qfrc_actuator[dofs[index]], expected, abs_tol=1e-9),
                    f'{wheel}: joint torque differs from command')
            for other in range(4):
                if other != index:
                    require(abs(data.qfrc_actuator[dofs[other]]) < 1e-9,
                            f'{wheel}: another wheel received torque')

        # Compare opposite torques and the zero-command baseline from identical initial states.
        velocities = []
        for torque in (-0.25, 0.0, 0.25):
            mujoco.mj_resetData(model, data)
            command = [0.0] * 4
            command[index] = torque
            checked_control(data, ids, command)
            run_steps(model, data, 25)
            velocities.append(float(data.qvel[dofs[index]]))
        require(velocities[0] < velocities[1] < velocities[2],
                f'{wheel}: signed torque did not produce expected relative joint motion: {velocities}')
        require(velocities[0] < 0 < velocities[2],
                f'{wheel}: absolute joint rotation did not follow torque sign: {velocities}')
        print(f'{wheel.upper()}: +/- torque, clamps, independent joint torque and motion OK; '
              f'velocities={velocities}')

    checked_control(data, ids, [0, 0, 0, 0])
    print('Torque model checks passed; limits are simulation assumptions, not motor specifications.')


if __name__ == '__main__':
    main()
