"""Write an experiment-only PI9 YAML copy without changing watchdog or torque limits."""
import argparse
from pathlib import Path

import yaml

source = Path(__file__).resolve().parents[4] / 'Program/ROS2/ros2_ws/src/agv_controller/config/pid.yaml'
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source', type=Path, default=source)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
with args.source.open(encoding='utf-8') as stream:
    config = yaml.safe_load(stream)
for wheel in ('FL', 'FR', 'RL', 'RR'):
    entry = config['wheel_pid'][wheel]
    if (entry['torque_min'], entry['torque_max']) != (-0.2, 0.2):
        raise ValueError(f'{wheel} torque limits are not the required ±0.2 N m')
    entry.update(kp=0.02, ki=0.025, kd=0.0)
with args.output.open('x', encoding='utf-8') as stream:
    yaml.safe_dump(config, stream, sort_keys=False)
print(f'PI9 experiment config written to {args.output}; watchdog and torque limits unchanged')
