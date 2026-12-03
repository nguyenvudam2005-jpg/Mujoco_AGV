import csv
from pathlib import Path

import mujoco
import pytest

from agv_mujoco_bridge.debug_csv import DebugCSV, WHEELS


def test_contact_torque_and_physics_snapshot(tmp_path):
    world = Path(__file__).resolve().parents[5] / 'Simulation/MuJoCo/models/world_torque.xml'
    model = mujoco.MjModel.from_xml_path(str(world))
    data = mujoco.MjData(model)
    path = tmp_path / 'debug.csv'
    log = DebugCSV(path, model)
    for _ in range(200):
        data.ctrl[:] = 0.05
        mujoco.mj_step(model, data)
    mujoco.mj_forward(model, data)
    assert data.ncon > 0
    log.set_diagnostic({'pid_sample_valid': 'true', 'pid_dt_ms': '10'}, 123)
    log.write_pid_sample({'pid_update_sequence': '1', 'pid_encoder_stamp_ns': '100',
                          'fl.measurement_rad_s': '2.9', 'fl.error_rad_s': '0.1'}, 123, data.time)
    log.write(data, False)
    log.close()
    with path.open(newline='', encoding='utf-8') as stream:
        row = next(csv.DictReader(stream))
    assert row['diagnostic_stamp_ns'] == '123'
    assert row['pid_dt_ms'] == '10'
    assert row['all_contact_pairs']
    with (tmp_path / 'debug.csv.pid.csv').open(newline='', encoding='utf-8') as stream:
        pid_row = next(csv.DictReader(stream))
    assert pid_row['pid_update_sequence'] == '1'
    assert pid_row['pid_encoder_stamp_ns'] == '100'
    assert pid_row['fl.error_rad_s'] == '0.1'
    for wheel in WHEELS:
        dof = model.jnt_dofadr[model.joint(f'wheel_{wheel}_joint').id]
        assert float(row[f'{wheel}_actual_joint_actuator_torque_nm']) == pytest.approx(0.05)
        # This model has no wheel limit/friction constraints: contact projection
        # equals the solver's generalized constraint force at the wheel DOF.
        assert float(row[f'{wheel}_contact_joint_torque_nm']) == pytest.approx(
            data.qfrc_constraint[dof], abs=1e-8)
    with pytest.raises(FileExistsError):
        DebugCSV(path, model)
