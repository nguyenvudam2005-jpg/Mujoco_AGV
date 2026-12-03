"""Validate compiled MuJoCo actuators and convert joint torque to ctrl."""
import math


def actuator_contract(model, mode, mujoco, actuator_ids, joint_ids):
    if mode not in ('velocity', 'torque'):
        raise ValueError('actuator_mode must be velocity or torque')
    if model.nu != 4 or len(set(actuator_ids)) != 4:
        raise ValueError('Model must contain exactly four distinct wheel actuators')
    contracts = []
    for actuator, joint in zip(actuator_ids, joint_ids):
        if (model.actuator_trntype[actuator] != mujoco.mjtTrn.mjTRN_JOINT or
                model.actuator_trnid[actuator][0] != joint or
                model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_HINGE or
                model.actuator_dyntype[actuator] != mujoco.mjtDyn.mjDYN_NONE or
                model.actuator_gaintype[actuator] != mujoco.mjtGain.mjGAIN_FIXED):
            raise ValueError('Actuator must use fixed gain, no dynamics and the expected hinge joint')
        gear = [float(x) for x in model.actuator_gear[actuator]]
        gain = float(model.actuator_gainprm[actuator][0])
        bias = [float(x) for x in model.actuator_biasprm[actuator][:3]]
        lo, hi = (float(x) for x in model.actuator_ctrlrange[actuator])
        if (not all(math.isfinite(x) for x in gear + [gain, lo, hi] + bias) or
                gear[0] == 0 or any(x != 0 for x in gear[1:]) or
                not model.actuator_ctrllimited[actuator] or not lo < 0 < hi):
            raise ValueError('Invalid gear, gain, bias or actuator ctrlrange')
        if mode == 'velocity':
            if (gear[0] != 1.0 or gain <= 0 or
                    model.actuator_biastype[actuator] != mujoco.mjtBias.mjBIAS_AFFINE or
                    bias[0] != 0 or bias[1] != 0 or not math.isclose(bias[2], -gain)):
                raise ValueError('velocity mode requires a wheel velocity servo with gear 1')
            contracts.append((1.0, lo, hi))
        else:
            if (model.actuator_biastype[actuator] != mujoco.mjtBias.mjBIAS_NONE or
                    gain != 1.0 or any(x != 0 for x in bias) or
                    not model.actuator_forcelimited[actuator]):
                raise ValueError('torque mode requires a force-limited direct motor, not a velocity servo')
            force_lo, force_hi = (float(x) for x in model.actuator_forcerange[actuator])
            if not all(math.isfinite(x) for x in (force_lo, force_hi)) or not force_lo < 0 < force_hi:
                raise ValueError('Torque motor requires finite forcerange containing zero')
            # Gain=1: actuator force equals ctrl. Joint torque = gear * force.
            contracts.append((gear[0], max(lo, force_lo), min(hi, force_hi)))
    return tuple(contracts)


def command_to_ctrl(values, mode, contracts):
    if len(values) != 4 or not all(math.isfinite(value) for value in values):
        raise ValueError('Expected four finite wheel values')
    output = []
    for value, (gear, lo, hi) in zip(values, contracts):
        ctrl = value / gear if mode == 'torque' else value
        output.append(min(max(ctrl, lo), hi))
    return output
