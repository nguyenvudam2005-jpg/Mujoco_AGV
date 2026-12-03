import csv
import json
from pathlib import Path
import subprocess
import sys
import numpy as np
import mujoco
import pytest


def test_isolated_matrix_and_production_pid(tmp_path):
    project = Path(__file__).resolve().parents[2]
    script = project / 'Program/Simulation/MuJoCo/scripts/test_isolated_motor.py'
    output = tmp_path / 'isolated'
    subprocess.run([sys.executable, str(script), '--output-dir', str(output), '--duration', '1.0'], check=True)
    result = json.loads((output / 'summary.json').read_text(encoding='utf-8'))
    assert 0.0005 < result['isolated_effective_inertia_kg_m2'] < 0.0007
    assert result['pid_dt_s'] == 0.01 and result['physics_dt_s'] == 0.002
    assert result['cases']['P1']['rmse_rad_s'] < 0.07
    assert result['cases']['P3']['std_rad_s'] > 0.2
    assert (output / 'response.png').is_file() and (output / 'spectrum.png').is_file()
    for name in ('P1', 'P2', 'P3', 'PI'):
        with (output / f'{name}.csv').open(newline='', encoding='utf-8') as stream:
            rows = list(csv.DictReader(stream))
        assert len(rows) == 501
        assert all(abs(float(r['command_torque_nm'])) <= 0.2 + 1e-12 for r in rows)
        assert sum(int(r['pid_updated']) for r in rows) == 100


def test_custom_gains_with_one_cycle_delay(tmp_path):
    project = Path(__file__).resolve().parents[2]
    script = project / 'Program/Simulation/MuJoCo/scripts/test_isolated_motor.py'
    output = tmp_path / 'delayed'
    subprocess.run([sys.executable, str(script), '--output-dir', str(output), '--duration', '1.0',
                    '--delay-samples', '1', '--case', 'PI5:0.075:0.05'], check=True)
    result = json.loads((output / 'summary.json').read_text(encoding='utf-8'))
    assert result['artificial_actuator_delay_samples'] == 1
    assert set(result['cases']) == {'PI5'}
    assert result['cases']['PI5']['std_rad_s'] > 0.2
    with (output / 'PI5.csv').open(newline='', encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    assert float(rows[5]['command_torque_nm']) == 0.0
    assert float(rows[5]['pid_output_torque_nm']) != 0.0
    assert float(rows[10]['command_torque_nm']) == float(rows[5]['pid_output_torque_nm'])


def test_world_1ms_changes_only_timestep():
    models = Path(__file__).resolve().parents[2] / 'Program/Simulation/MuJoCo/models'
    base = mujoco.MjModel.from_xml_path(str(models / 'world_torque.xml'))
    variant = mujoco.MjModel.from_xml_path(str(models / 'world_torque_1ms.xml'))
    assert base.opt.timestep == 0.002 and variant.opt.timestep == 0.001
    for name in ('body_pos', 'body_quat', 'body_mass', 'body_inertia', 'body_ipos', 'body_iquat',
                 'jnt_axis', 'jnt_pos', 'dof_damping', 'dof_armature', 'dof_frictionloss',
                 'geom_type', 'geom_pos', 'geom_quat', 'geom_size', 'geom_friction', 'geom_solref',
                 'geom_solimp', 'geom_contype', 'geom_conaffinity', 'geom_condim', 'geom_margin',
                 'actuator_gear', 'actuator_ctrlrange', 'actuator_forcerange', 'actuator_gainprm',
                 'actuator_biasprm', 'actuator_trnid'):
        np.testing.assert_array_equal(getattr(base, name), getattr(variant, name))
    assert base.opt.integrator == variant.opt.integrator
    np.testing.assert_array_equal(base.opt.gravity, variant.opt.gravity)


def test_200hz_dt_and_two_sample_delay(tmp_path):
    project = Path(__file__).resolve().parents[2]
    script = project / 'Program/Simulation/MuJoCo/scripts/test_isolated_motor.py'
    output = tmp_path / 'two_delay'
    subprocess.run([sys.executable, str(script), '--output-dir', str(output), '--duration', '0.1',
                    '--physics-dt', '0.001', '--pid-dt', '0.005', '--delay-samples', '2',
                    '--case', 'PI9:0.02:0.025'], check=True)
    with (output / 'PI9.csv').open(newline='', encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 101 and sum(int(row['pid_updated']) for row in rows) == 20
    assert float(rows[5]['pid_dt_ms']) == pytest.approx(5.0)
    assert float(rows[5]['pid_output_torque_nm']) != 0
    assert float(rows[5]['command_torque_nm']) == float(rows[10]['command_torque_nm']) == 0
    assert float(rows[15]['command_torque_nm']) == float(rows[5]['pid_output_torque_nm'])
    assert all(row['encoder_timeout'] == 'not_simulated' for row in rows)
    updates = [row for row in rows if int(row['pid_updated'])]
    stamps = [float(row['encoder_timestamp_s']) for row in updates]
    assert all(b > a for a, b in zip(stamps, stamps[1:]))
    assert all(float(row['pid_dt_ms']) == pytest.approx(5.0) for row in updates)
    assert all(float(row['encoder_age_sim_ms']) == pytest.approx(0.0) for row in updates)


def test_linearization_200hz_delay_thresholds(tmp_path):
    project = Path(__file__).resolve().parents[2]
    script = project / 'Program/Simulation/MuJoCo/scripts/analyze_isolated_stability.py'
    output = tmp_path / 'stability.json'
    subprocess.run([sys.executable, str(script), '--output', str(output), '--pid-dt', '0.005',
                    '--physics-dt', '0.001'], check=True)
    data = json.loads(output.read_text(encoding='utf-8'))
    limits = data['limits_kp']['ki_0.05']
    assert limits['delay_0_samples'] == pytest.approx(0.24119, abs=0.001)
    assert limits['delay_1_samples'] == pytest.approx(0.12093, abs=0.001)
    assert limits['delay_2_samples'] == pytest.approx(0.07482, abs=0.001)
