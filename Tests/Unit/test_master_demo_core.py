import importlib.util
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / 'Program/ROS2/ros2_ws/src'


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, ROOT / path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_encoder_imu_odometry_uses_body_frame():
    module = load('odom_core', 'agv_odometry/scripts/odometry_node.py')
    core = module.OdometryCore(max_dt=2)
    assert not core.update(0, 0, 0, 0)
    assert core.update(1, 0, 0, math.pi / 2)
    assert core.update(2, 1, 0, 0)
    assert abs(core.x) < 1e-9
    assert abs(core.y - 1) < 1e-9


def test_pose_transforms_world_error_to_body():
    module = load('pose_core', 'agv_controller/scripts/pose_controller_node.py')
    vx, vy, wz = module.compute((0, 0, math.pi / 2), (1, 0, math.pi / 2), 1, 1, 1, 1)
    assert abs(vx) < 1e-9
    assert abs(vy + 1) < 1e-9
    assert abs(wz) < 1e-9


def test_settling_rejects_moving_wheels_and_body():
    module = load('settling_core', 'agv_trajectory/agv_trajectory/planning.py')
    args = (0.01, 0.01, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), 0.05, 0.05, 0.02, 0.03, 0.3)
    assert module.settling_ready(*args)
    assert not module.settling_ready(*args[:2], (0.03, 0.0, 0.0), *args[3:])
    assert not module.settling_ready(*args[:3], (0.0, 0.0, 0.0, 0.31), *args[4:])
    assert not module.settling_ready(*args[:3], None, *args[4:])
    since, complete = module.settling_window(None, True, 1.0, 0.5)
    assert not complete
    since, complete = module.settling_window(since, False, 1.3, 0.5)
    assert since is None and not complete
    since, complete = module.settling_window(since, True, 2.0, 0.5)
    assert not complete
    assert module.settling_window(since, True, 2.5, 0.5)[1]


def test_all_reference_shapes_are_continuous_and_finish():
    module = load('planning_core', 'agv_trajectory/agv_trajectory/planning.py')
    for shape in ('line', 'square', 'rectangle', 'l', 'triangle'):
        points = module.make_path(shape, 1, 0.5, 2, (0, 0))
        assert all(math.dist(a, b) > 0 for a, b in zip(points, points[1:]))
        assert module.reference(points, 0.1, 0)[0] == points[0]
        assert module.reference(points, 0.1, 1000)[0] == points[-1]
        assert module.reference(points, 0.1, 1000)[2]
        duration = module.path_duration(points, 0.1)
        assert not module.reference(points, 0.1, duration - 1e-6)[2]
        assert module.reference(points, 0.1, duration + 1e-6)[2]
