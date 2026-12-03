import math
import unittest
from pathlib import Path

import mujoco
import numpy as np

from agv_mujoco_bridge.actuator_contract import actuator_contract, command_to_ctrl


MODELS = Path(__file__).resolve().parents[5] / 'Simulation/MuJoCo/models'
WHEELS = ('fl', 'fr', 'rl', 'rr')


def load(world, mode):
    model = mujoco.MjModel.from_xml_path(str(MODELS / world))
    ids = [model.actuator('motor_' + wheel).id for wheel in WHEELS]
    joints = [model.joint('wheel_' + wheel + '_joint').id for wheel in WHEELS]
    return model, ids, joints, actuator_contract(model, mode, mujoco, ids, joints)


class TestActuatorContract(unittest.TestCase):
    def test_velocity_model_and_regression(self):
        model, ids, joints, limits = load('world.xml', 'velocity')
        self.assertEqual(model.nu, 4)
        self.assertEqual(command_to_ctrl([25, -25, 3, -3], 'velocity', limits), [20, -20, 3, -3])
        with self.assertRaises(ValueError):
            actuator_contract(model, 'torque', mujoco, ids, joints)

    def test_torque_mapping_and_force(self):
        model, ids, joints, limits = load('world_torque.xml', 'torque')
        self.assertEqual(command_to_ctrl([2, -2, 0.25, -0.25], 'torque', limits),
                         [1, -1, 0.25, -0.25])
        for i, joint in enumerate(joints):
            for torque in (-0.25, 0.0, 0.25):
                data = mujoco.MjData(model)
                values = [0.0] * 4
                values[i] = torque
                data.ctrl[ids] = command_to_ctrl(values, 'torque', limits)
                mujoco.mj_forward(model, data)
                self.assertAlmostEqual(data.actuator_force[ids[i]], torque, places=10)
                self.assertAlmostEqual(data.qfrc_actuator[model.jnt_dofadr[joint]], torque, places=10)
                self.assertTrue(np.isfinite(data.qacc).all())
        with self.assertRaises(ValueError):
            actuator_contract(model, 'velocity', mujoco, ids, joints)

    def test_invalid_and_gearing(self):
        _, _, _, limits = load('world_torque.xml', 'torque')
        for values in ([1, 2, 3], [0, math.nan, 0, 0], [0, 0, math.inf, 0]):
            with self.assertRaises(ValueError):
                command_to_ctrl(values, 'torque', limits)
        # Synthetic gear verifies conversion, including a reversed transmission.
        synthetic = ((2.0, -1.0, 1.0), (-2.0, -1.0, 1.0),
                     (1.0, -1.0, 1.0), (1.0, -1.0, 1.0))
        self.assertEqual(command_to_ctrl([1, 1, 4, -4], 'torque', synthetic), [0.5, -0.5, 1, -1])

    def test_reject_wrong_joint_and_extra_actuator(self):
        model, ids, joints, _ = load('world_torque.xml', 'torque')
        with self.assertRaises(ValueError):
            actuator_contract(model, 'torque', mujoco, ids, joints[::-1])
        with self.assertRaises(ValueError):
            actuator_contract(model, 'torque', mujoco, ids[:3] + ids[:1], joints)


if __name__ == '__main__':
    unittest.main()
