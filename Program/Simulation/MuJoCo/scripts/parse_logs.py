"""
AGV MECANUM - ANALYZE SIMULATION LOGS
"""

import argparse
import csv
import math
from pathlib import Path

WHEELS = ("fl", "fr", "rl", "rr")


def main():

    parser = argparse.ArgumentParser(
        description="Analyze AGV simulation CSV"
    )

    parser.add_argument("csv_file", type=Path)
    parser.add_argument("--plot-dir", type=Path)

    args = parser.parse_args()

    # READ CSV
    with args.csv_file.open(newline="") as f:
        rows = list(csv.DictReader(f))

    active = [
        r for r in rows
        if r["phase"] == "active"
    ]

    if not active:
        parser.error("No active samples")

    def val(row, key):
        return float(row[key])

    print("=" * 50)
    print("AGV SIMULATION REPORT")
    print("=" * 50)

    print("Total samples:", len(rows))
    print("Active samples:", len(active))

    # ENCODER ANALYSIS
    print("\n[ENCODER]")

    for w in WHEELS:

        errors = [
            val(r, f"target_{w}_rad_s")
            - val(r, f"vel_{w}_rad_s")
            for r in active
        ]

        rmse = math.sqrt(
            sum(e * e for e in errors)
            / len(errors)
        )

        print(
            f"{w.upper()} | "
            f"RMSE = {rmse:.6f} rad/s | "
            f"MAX = {max(map(abs, errors)):.6f}"
        )

    # POSITION ANALYSIS
    x0 = val(active[0], "x_m")
    y0 = val(active[0], "y_m")

    dx = val(active[-1], "x_m") - x0
    dy = val(active[-1], "y_m") - y0

    distance = math.hypot(dx, dy)

    max_drift = max(
        math.hypot(
            val(r, "x_m") - x0,
            val(r, "y_m") - y0
        )
        for r in active
    )

    print("\n[POSITION]")
    print(f"Delta X: {dx * 1000:.4f} mm")
    print(f"Delta Y: {dy * 1000:.4f} mm")
    print(f"Final drift: {distance * 1000:.4f} mm")
    print(f"Maximum drift: {max_drift * 1000:.4f} mm")

    # YAW ANALYSIS
    dyaw = (
        val(active[-1], "yaw_rad")
        - val(active[0], "yaw_rad")
    )

    dyaw = math.atan2(
        math.sin(dyaw),
        math.cos(dyaw)
    )

    print("\n[IMU / ORIENTATION]")
    print(f"Yaw change: {math.degrees(dyaw):.6f} deg")
    print("(Yaw from ground truth, not IMU integration)")

    # OPTIONAL PLOTS
    if args.plot_dir:

        import matplotlib
        matplotlib.use("Agg")

        import matplotlib.pyplot as plt

        args.plot_dir.mkdir(
            parents=True,
            exist_ok=True
        )

        t = [val(r, "time_s") for r in rows]

        for w in WHEELS:

            plt.figure()

            plt.plot(
                t,
                [val(r, f"target_{w}_rad_s") for r in rows],
                label="Target"
            )

            plt.plot(
                t,
                [val(r, f"vel_{w}_rad_s") for r in rows],
                label="Actual"
            )

            plt.xlabel("Time (s)")
            plt.ylabel("Speed (rad/s)")
            plt.title(f"Wheel {w.upper()}")
            plt.legend()
            plt.grid()
            plt.tight_layout()

            plt.savefig(
                args.plot_dir / f"wheel_{w}.png"
            )

            plt.close()

        plt.figure()

        plt.plot(
            [val(r, "x_m") for r in rows],
            [val(r, "y_m") for r in rows]
        )

        plt.xlabel("X (m)")
        plt.ylabel("Y (m)")
        plt.title("AGV Trajectory")
        plt.axis("equal")
        plt.grid()
        plt.tight_layout()

        plt.savefig(
            args.plot_dir / "trajectory.png"
        )

        plt.close()

        print("\n[PLOTS]", args.plot_dir)

    print("\n[ANALYSIS COMPLETED]")


if __name__ == "__main__":
    main()