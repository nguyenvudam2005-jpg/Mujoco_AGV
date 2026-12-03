"""Exercise the timing wrapper without requiring ROS on the development host."""
import ast
from collections import deque
from pathlib import Path
from types import SimpleNamespace


def test_publish_timing_counts_only_successful_calls():
    path = Path(__file__).resolve().parents[2] / 'Program/ROS2/ros2_ws/src/agv_mujoco_bridge/agv_mujoco_bridge/bridge_node.py'
    tree = ast.parse(path.read_text(encoding='utf-8'))
    bridge = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == 'BridgeNode')
    method = next(node for node in bridge.body if isinstance(node, ast.FunctionDef) and node.name == 'measured_publish')
    module = ast.fix_missing_locations(ast.Module(body=[method], type_ignores=[]))
    ticks = iter((1.002, 1.005))
    namespace = {'time': SimpleNamespace(perf_counter=lambda: next(ticks))}
    exec(compile(module, str(path), 'exec'), namespace)
    stats = {'construct': deque(maxlen=512), 'publish': deque(maxlen=512), 'count': 0}
    instance = SimpleNamespace(topic_perf={'clock': stats})
    sent = []
    namespace['measured_publish'](instance, 'clock', SimpleNamespace(publish=sent.append), 'message', 1.0)
    assert sent == ['message'] and stats['count'] == 1
    assert abs(stats['construct'][0] - 2.0) < 1e-9
    assert abs(stats['publish'][0] - 3.0) < 1e-9
