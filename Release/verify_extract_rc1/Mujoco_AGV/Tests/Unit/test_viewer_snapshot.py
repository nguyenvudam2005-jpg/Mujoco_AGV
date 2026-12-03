import importlib.util
import queue
import threading
import time
from pathlib import Path

import mujoco
import numpy as np


def test_display_snapshot_does_not_mutate_physics():
    root = Path(__file__).resolve().parents[2]
    path = root / 'Program/ROS2/ros2_ws/src/agv_mujoco_bridge/agv_mujoco_bridge/viewer_process.py'
    spec = importlib.util.spec_from_file_location('viewer_process', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    model = mujoco.MjModel.from_xml_path(str(root / 'Program/Simulation/MuJoCo/models/world_torque.xml'))
    physics = mujoco.MjData(model); display = mujoco.MjData(model)
    mujoco.mj_step(model, physics)
    state = module.snapshot(physics)
    module.restore_display(display, state)
    display.qpos[0] += 1.0
    assert not np.array_equal(display.qpos, physics.qpos)
    assert physics.time == state[-1]


def test_viewer_consumes_timestamped_snapshot_without_stepping(monkeypatch):
    import mujoco.viewer
    root = Path(__file__).resolve().parents[2]
    path = root / 'Program/ROS2/ros2_ws/src/agv_mujoco_bridge/agv_mujoco_bridge/viewer_process.py'
    spec = importlib.util.spec_from_file_location('viewer_process_worker', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    world = str(root / 'Program/Simulation/MuJoCo/models/world_torque.xml')
    model = mujoco.MjModel.from_xml_path(world); data = mujoco.MjData(model)
    frames, status = queue.Queue(), queue.Queue()
    frames.put((module.snapshot(data), time.monotonic()))
    class Handle:
        calls = 0
        def __enter__(self): return self
        def __exit__(self, *_): pass
        def is_running(self): return self.calls == 0
        def sync(self): self.calls += 1
    handle = Handle()
    monkeypatch.setattr(mujoco.viewer, 'launch_passive', lambda *_: handle)
    module.run_viewer(world, 5, frames, status, threading.Event())
    assert handle.calls == 1
    assert status.get_nowait()['state'] == 'ready'
