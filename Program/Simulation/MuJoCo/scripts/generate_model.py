"""Validate CAD-derived MJCF and optionally export a separate compiled model."""
import argparse
from pathlib import Path
import mujoco

ROOT = Path(__file__).resolve().parents[1]
WHEELS = ('fl', 'fr', 'rl', 'rr')

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--world', type=Path, default=ROOT/'models/world.xml')
    p.add_argument('--output', type=Path, help='Optional separate MJB output; original XML is never changed')
    a = p.parse_args()
    m = mujoco.MjModel.from_xml_path(str(a.world.resolve()))
    for w in WHEELS:
        m.joint(f'wheel_{w}_joint')
        m.actuator(f'motor_{w}')
        m.sensor(f'wheel_{w}_position')
        m.sensor(f'wheel_{w}_velocity')
    for name in ('imu_accelerometer', 'imu_gyroscope', 'gt_position', 'gt_orientation'):
        m.sensor(name)
    m.site('imu_site')
    print(f'MODEL OK | bodies={m.nbody} joints={m.njnt} actuators={m.nu} sensors={m.nsensor} dt={m.opt.timestep:g}s')
    for w in WHEELS:
        print(w.upper(), 'wheel center (m):', m.body(f'wheel_{w}').pos, 'ctrl range:', m.actuator(f'motor_{w}').ctrlrange)
    print('IMU local position:', m.site('imu_site').pos)
    if a.output:
        if a.output.suffix.lower() != '.mjb':
            p.error('--output must end in .mjb')
        if a.output.exists():
            p.error('Output already exists; choose a new path')
        a.output.parent.mkdir(parents=True, exist_ok=True)
        mujoco.mj_saveModel(m, str(a.output), None)
        print('Exported:', a.output)

if __name__ == '__main__':
    main()
