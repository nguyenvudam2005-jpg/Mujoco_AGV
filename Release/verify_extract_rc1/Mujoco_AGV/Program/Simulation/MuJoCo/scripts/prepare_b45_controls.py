"""Create disposable B45 controls; never modify the source world or PID YAML."""
import argparse
import copy
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', required=True, type=Path, help='new, non-existing directory')
    parser.add_argument('--wheel', choices=('fl', 'fr', 'rl', 'rr'), default='fl')
    args = parser.parse_args()
    project = Path(__file__).resolve().parents[4]
    models = project / 'Program/Simulation/MuJoCo/models'
    pid = project / 'Program/ROS2/ros2_ws/src/agv_controller/config/pid.yaml'
    robot = ET.parse(models / 'robot_torque.xml')
    for mesh in robot.findall('.//mesh'):
        if mesh.get('file'):
            mesh.set('file', str((models / mesh.get('file')).resolve()))
    count = 0
    for geom in robot.findall('.//geom'):
        if geom.get('name', '').startswith(f'roller_{args.wheel}_'):
            geom.set('contype', '0')
            geom.set('conaffinity', '0')
            count += 1
    if count != 8:
        raise ValueError(f'Expected eight roller geoms, got {count}')
    world = ET.parse(models / 'world_torque.xml')
    for include in world.findall('include'):
        if include.get('file') == 'environment.xml':
            include.set('file', str((models / 'environment.xml').resolve()))
    config = yaml.safe_load(pid.read_text(encoding='utf-8'))
    p_only = copy.deepcopy(config)
    for wheel in p_only['wheel_pid'].values():
        wheel['ki'] = 0.0
    args.output_dir.mkdir(parents=True, exist_ok=False)
    robot.write(args.output_dir / 'robot_torque.xml', encoding='utf-8', xml_declaration=True)
    world.write(args.output_dir / 'world_torque.xml', encoding='utf-8', xml_declaration=True)
    for name, values in (('p_only.yaml', p_only), ('pi.yaml', config)):
        (args.output_dir / name).write_text(yaml.safe_dump(values, sort_keys=False), encoding='utf-8')
    print(f'Created {args.output_dir}; only {args.wheel.upper()} roller collision disabled in copied model.')


if __name__ == '__main__':
    main()
