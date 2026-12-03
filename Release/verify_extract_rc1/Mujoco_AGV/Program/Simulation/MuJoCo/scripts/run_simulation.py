"""
AGV MECANUM - MUJOCO SIMULATION
Standalone simulation without ROS 2.
"""

import argparse
import csv
import math
import time
from pathlib import Path
from contextlib import nullcontext

import mujoco
import numpy as np

# ==========================================
# CONFIGURATION
# ==========================================

ROOT = Path(__file__).resolve().parents[1]

W = ("fl", "fr", "rl", "rr")

PATTERNS = {
    "idle":     (0, 0, 0, 0),
    "forward":  (1, 1, 1, 1),
    "backward": (-1, -1, -1, -1),
    "left":     (-1, 1, 1, -1),
    "right":    (1, -1, -1, 1),
    "ccw":      (-1, 1, -1, 1),
    "cw":       (1, -1, 1, -1),
    "fl":       (1, 0, 0, 0),
    "fr":       (0, 1, 0, 0),
    "rl":       (0, 0, 1, 0),
    "rr":       (0, 0, 0, 1),
}


# ==========================================
# MAIN PROGRAM
# ==========================================

def main():

    parser = argparse.ArgumentParser(
        description="AGV MuJoCo Simulation"
    )

    parser.add_argument(
        "--world",
        type=Path,
        default=ROOT / "models/world.xml"
    )

    parser.add_argument(
        "--mode",
        choices=PATTERNS,
        default="idle"
    )

    parser.add_argument(
        "--speed",
        type=float,
        default=3.0
    )

    parser.add_argument(
        "--duration",
        type=float,
        default=10.0
    )

    parser.add_argument(
        "--headless",
        action="store_true"
    )

    parser.add_argument(
        "--csv",
        type=Path,
        default=ROOT.parents[2] / "Tests/CSV" /
        f"simulation_{time.time_ns()}.csv"
    )

    args = parser.parse_args()

    if not math.isfinite(args.speed) or not 0 <= args.speed <= 20:
        parser.error("Speed must be between 0 and 20 rad/s")

    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error("Duration must be positive")

    # ==========================================
    # LOAD MODEL
    # ==========================================

    print("[SYSTEM] Loading MuJoCo model...")

    m = mujoco.MjModel.from_xml_path(
        str(args.world.resolve())
    )

    d = mujoco.MjData(m)

    mujoco.mj_forward(m, d)

    print("[SYSTEM] MODEL OK")
    print("[SYSTEM] Mode:", args.mode)
    print("[SYSTEM] Speed:", args.speed, "rad/s")
    print("[SYSTEM] Duration:", args.duration, "s")

    # ==========================================
    # MOTOR CONFIGURATION
    # ==========================================

    ids = [
        m.actuator("motor_" + w).id
        for w in W
    ]

    target = np.array(
        PATTERNS[args.mode],
        dtype=float
    ) * args.speed

    for i, value in zip(ids, target):

        if m.actuator_ctrllimited[i]:
            lo, hi = m.actuator_ctrlrange[i]

            if not lo <= value <= hi:
                raise ValueError("Motor target out of range")

    # ==========================================
    # SENSOR READING
    # ==========================================

    def sensor(name):
        return d.sensor(name).data.copy()

    # ==========================================
    # CSV CONFIGURATION
    # ==========================================

    fields = ["time_s", "phase"]

    fields += [
        f"target_{w}_rad_s" for w in W
    ]

    fields += [
        f"vel_{w}_rad_s" for w in W
    ]

    fields += [
        f"pos_{w}_rad" for w in W
    ]

    fields += [
        "ax", "ay", "az",
        "gx", "gy", "gz",
        "x_m", "y_m", "z_m",
        "yaw_rad"
    ]

    args.csv.parent.mkdir(
        parents=True,
        exist_ok=True
    )

    if args.csv.exists():
        parser.error("CSV already exists")

    # ==========================================
    # OPEN MUJOCO VIEWER
    # ==========================================

    if args.headless:

        context = nullcontext(None)

    else:

        from mujoco import viewer

        print("[SYSTEM] Opening MuJoCo Viewer...")

        context = viewer.launch_passive(m, d)

    # ==========================================
    # SIMULATION CONFIGURATION
    # ==========================================

    dt = float(m.opt.timestep)

    stride = max(1, round(0.02 / dt))

    settle_time = 1.0
    stop_time = 1.0

    steps = math.ceil(
        (settle_time + args.duration + stop_time) / dt
    )

    # ==========================================
    # SIMULATION LOOP
    # ==========================================

    with context as v, args.csv.open(
        "x", newline=""
    ) as f:

        writer = csv.writer(f)
        writer.writerow(fields)

        start = time.monotonic()

        print("[SYSTEM] Simulation started")

        try:

            for k in range(steps):

                if v is not None and not v.is_running():
                    break

                # ------------------------------
                # CONTROL PHASE
                # ------------------------------

                if d.time < settle_time:

                    phase = "settle"

                elif d.time < settle_time + args.duration:

                    phase = "active"

                else:

                    phase = "stop"

                if phase == "active":

                    cmd = target

                else:

                    cmd = np.zeros(4)

                # ------------------------------
                # MOTOR CONTROL
                # ------------------------------

                d.ctrl[ids] = cmd

                mujoco.mj_step(m, d)

                if not np.isfinite(d.qpos).all():
                    raise RuntimeError("Invalid position")

                if not np.isfinite(d.qvel).all():
                    raise RuntimeError("Invalid velocity")

                # ------------------------------
                # SENSOR DATA
                # ------------------------------

                if k % stride == 0 or k == steps - 1:

                    mujoco.mj_forward(m, d)

                    wheel_vel = [
                        sensor(f"wheel_{w}_velocity")[0]
                        for w in W
                    ]

                    wheel_pos = [
                        sensor(f"wheel_{w}_position")[0]
                        for w in W
                    ]

                    accel = sensor("imu_accelerometer")

                    gyro = sensor("imu_gyroscope")

                    position = sensor("gt_position")

                    qw, qx, qy, qz = sensor(
                        "gt_orientation"
                    )

                    yaw = math.atan2(
                        2 * (qw * qz + qx * qy),
                        1 - 2 * (qy * qy + qz * qz)
                    )

                    # --------------------------
                    # SAVE CSV
                    # --------------------------

                    writer.writerow([
                        d.time,
                        phase,
                        *cmd,
                        *wheel_vel,
                        *wheel_pos,
                        *accel,
                        *gyro,
                        *position,
                        yaw
                    ])

                    # --------------------------
                    # UPDATE VIEWER
                    # --------------------------

                    if v is not None:
                        v.sync()

                # ------------------------------
                # REAL-TIME SIMULATION
                # ------------------------------

                if v is not None:

                    time.sleep(
                        max(
                            0,
                            start + (k + 1) * dt
                            - time.monotonic()
                        )
                    )

        except KeyboardInterrupt:

            print("[SYSTEM] Stopped by user")

        finally:

            d.ctrl[:] = 0

    # ==========================================
    # RESULT
    # ==========================================

    print("[SYSTEM] Simulation ended")
    print("[TIME]", d.time, "s")
    print("[POSITION]", sensor("gt_position"))
    print("[CSV]", args.csv)


# ==========================================
# ENTRY POINT
# ==========================================

if __name__ == "__main__":
    main()