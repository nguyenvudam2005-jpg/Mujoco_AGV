"""Optional, read-only physics snapshots from the bridge's sole MjData owner."""

import csv
import math
import time

import mujoco
import numpy as np

WHEELS = ('fl', 'fr', 'rl', 'rr')


class DebugCSV:
    def __init__(self, path, model):
        self.model = model
        self.body = model.body('base_link').id
        self.dofs = [int(model.jnt_dofadr[model.joint(f'wheel_{w}_joint').id]) for w in WHEELS]
        self.actuators = [model.actuator(f'motor_{w}').id for w in WHEELS]
        self.diagnostic = {}
        self.diag_time = None
        self.diag_stamp_ns = None
        self.file = open(path, 'x', encoding='utf-8', newline='')
        self.pid_path = str(path) + '.pid.csv'
        self.pid_file = None
        self.pid_writer = None
        common = ['sim_time_s', 'diagnostic_stamp_ns', 'diagnostic_age_wall_ms',
                  'pid_sample_valid', 'pid_encoder_stamp_ns', 'pid_dt_ms', 'pid_error_reason', 'encoder_timeout',
                  'controller_state', 'bridge_command_timeout', 'robot_x_m', 'robot_y_m',
                  'robot_z_m', 'roll_rad', 'pitch_rad', 'yaw_rad', 'all_contact_pairs']
        suffixes = ['setpoint_rad_s', 'pid_measurement_rad_s', 'wheel_velocity_rad_s',
                    'error_rad_s', 'p_nm', 'i_nm', 'd_nm', 'pid_torque_nm',
                    'commanded_torque_nm', 'actuator_force_nm', 'actual_joint_actuator_torque_nm',
                    'joint_accel_rad_s2', 'joint_constraint_torque_nm', 'saturated', 'contact_count', 'contact_pairs',
                    'contact_normal_force_n', 'contact_joint_torque_nm']
        self.writer = csv.DictWriter(self.file, fieldnames=common +
                                     [f'{wheel}_{name}' for wheel in WHEELS for name in suffixes])
        self.writer.writeheader()
        self.rows = 0

    def set_diagnostic(self, values, stamp_ns):
        self.diagnostic = dict(values)
        self.diag_stamp_ns = stamp_ns
        self.diag_time = time.monotonic()

    def write_pid_sample(self, values, stamp_ns, receive_sim_s):
        if self.pid_file is None:
            self.pid_file = open(self.pid_path, 'x', encoding='utf-8', newline='')
            fields = ['publish_stamp_ns', 'receive_sim_s', 'pid_update_sequence',
                      'pid_encoder_stamp_ns', 'pid_dt_ms', 'state', 'command_timeout',
                      'encoder_timeout', 'encoder_age_ms', 'encoder_samples_received',
                      'encoder_samples_rejected', 'pid_error_reason']
            fields += [f'{w}.{key}' for w in WHEELS for key in
                       ('setpoint_rad_s', 'limited_setpoint_rad_s', 'measurement_rad_s',
                        'error_rad_s', 'p', 'i', 'd', 'torque_nm', 'saturated')]
            self.pid_writer = csv.DictWriter(self.pid_file, fieldnames=fields, extrasaction='ignore')
            self.pid_writer.writeheader()
        row = dict(values)
        row.update(publish_stamp_ns=stamp_ns, receive_sim_s=receive_sim_s)
        self.pid_writer.writerow(row)
        self.pid_file.flush()

    def write(self, data, bridge_timeout):
        m = self.model
        diag = self.diagnostic
        w, x, y, z = map(float, data.xquat[self.body])
        roll = math.atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (w*y - z*x))))
        yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
        row = dict(sim_time_s=float(data.time), diagnostic_stamp_ns=self.diag_stamp_ns,
                   diagnostic_age_wall_ms='' if self.diag_time is None else
                   1000 * (time.monotonic() - self.diag_time),
                   pid_sample_valid=diag.get('pid_sample_valid', ''),
                   pid_encoder_stamp_ns=diag.get('pid_encoder_stamp_ns', ''),
                   pid_dt_ms=diag.get('pid_dt_ms', ''), pid_error_reason=diag.get('pid_error_reason', ''),
                   encoder_timeout=diag.get('encoder_timeout', ''),
                   controller_state=diag.get('state', ''), bridge_command_timeout=bridge_timeout,
                   robot_x_m=float(data.xpos[self.body][0]), robot_y_m=float(data.xpos[self.body][1]),
                   robot_z_m=float(data.xpos[self.body][2]), roll_rad=roll, pitch_rad=pitch, yaw_rad=yaw)
        contacts = [[] for _ in WHEELS]
        normals = [0.0] * 4
        torques = np.zeros(4)
        all_pairs = []
        for idx in range(data.ncon):
            contact = data.contact[idx]
            g1, g2 = int(contact.geom1), int(contact.geom2)
            n1 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g1) or f'geom_{g1}'
            n2 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g2) or f'geom_{g2}'
            pair = f'{n1}|{n2}'
            all_pairs.append(pair)
            force = np.zeros(6)
            mujoco.mj_contactForce(m, data, idx, force)
            for i, wheel in enumerate(WHEELS):
                if any(name.startswith((f'roller_{wheel}_', f'hub_{wheel}')) for name in (n1, n2)):
                    contacts[i].append(pair)
                    normals[i] += float(force[0])
            # mj_contactForce is the wrench on geom2 in the contact frame.
            frame = np.asarray(contact.frame).reshape(3, 3)
            force_world, torque_world = frame.T @ force[:3], frame.T @ force[3:]
            for geom, sign in ((g1, -1.0), (g2, 1.0)):
                body = int(m.geom_bodyid[geom])
                if body == 0:
                    continue
                jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
                mujoco.mj_jac(m, data, jacp, jacr, contact.pos, body)
                generalized = sign * (jacp.T @ force_world + jacr.T @ torque_world)
                torques += generalized[self.dofs]
        row['all_contact_pairs'] = ';'.join(all_pairs)
        for i, wheel in enumerate(WHEELS):
            dof, actuator = self.dofs[i], self.actuators[i]
            values = {'setpoint_rad_s': diag.get(f'{wheel}.setpoint_rad_s', ''),
                      'pid_measurement_rad_s': diag.get(f'{wheel}.measurement_rad_s', ''),
                      'wheel_velocity_rad_s': float(data.qvel[dof]),
                      'error_rad_s': diag.get(f'{wheel}.error_rad_s', ''),
                      'p_nm': diag.get(f'{wheel}.p', ''), 'i_nm': diag.get(f'{wheel}.i', ''),
                      'd_nm': diag.get(f'{wheel}.d', ''), 'pid_torque_nm': diag.get(f'{wheel}.torque_nm', ''),
                      'commanded_torque_nm': float(data.ctrl[actuator]),
                      'actuator_force_nm': float(data.actuator_force[actuator]),
                      'actual_joint_actuator_torque_nm': float(data.qfrc_actuator[dof]),
                      'joint_accel_rad_s2': float(data.qacc[dof]),
                      'joint_constraint_torque_nm': float(data.qfrc_constraint[dof]),
                      'saturated': diag.get(f'{wheel}.saturated', ''),
                      'contact_count': len(contacts[i]), 'contact_pairs': ';'.join(contacts[i]),
                      'contact_normal_force_n': normals[i], 'contact_joint_torque_nm': float(torques[i])}
            row.update({f'{wheel}_{key}': value for key, value in values.items()})
        self.writer.writerow(row)
        self.rows += 1
        if self.rows % 50 == 0:
            self.file.flush()

    def close(self):
        self.file.close()
        if self.pid_file is not None:
            self.pid_file.close()
