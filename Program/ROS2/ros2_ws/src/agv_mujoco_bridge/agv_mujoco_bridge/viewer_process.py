"""Viewer-only process: a separate MjData receives snapshots, never steps physics."""
import queue
import time


def snapshot(data):
    return (data.qpos.copy(), data.qvel.copy(), data.act.copy(), data.ctrl.copy(), float(data.time))


def restore_display(data, state):
    qpos, qvel, act, ctrl, stamp = state
    data.qpos[:] = qpos; data.qvel[:] = qvel
    data.act[:] = act; data.ctrl[:] = ctrl; data.time = stamp


def run_viewer(model_path, fps, frames, status, stop):
    import mujoco
    from mujoco import viewer
    model = mujoco.MjModel.from_xml_path(model_path)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    last_report = time.monotonic(); last_cpu = time.process_time(); frame_count = 0; sync_seconds = 0.0
    latency_sum = 0.0
    with viewer.launch_passive(model, data) as handle:
        try: status.put_nowait({'state': 'ready'})
        except queue.Full: pass
        while not stop.is_set() and handle.is_running():
            try: state, sent_steady = frames.get(timeout=0.1)
            except queue.Empty: continue
            latency_sum += max(0.0, time.monotonic() - sent_steady)
            # Never advance physics: this model is a display-only copy.
            restore_display(data, state)
            mujoco.mj_forward(model, data)
            begin = time.monotonic(); handle.sync(); sync_seconds += time.monotonic() - begin
            frame_count += 1
            now = time.monotonic()
            if now - last_report >= 1.0:
                cpu = time.process_time(); interval = now-last_report
                report = {'state': 'ready', 'frames': frame_count, 'sync_seconds': sync_seconds,
                          'interval_s': interval, 'ipc_mean_ms': 1000 * latency_sum / frame_count,
                          'cpu_percent_one_core': 100 * (cpu-last_cpu) / interval}
                try: status.put_nowait(report)
                except queue.Full: pass
                last_report = now; last_cpu = cpu; frame_count = 0; sync_seconds = 0.0; latency_sum = 0.0
