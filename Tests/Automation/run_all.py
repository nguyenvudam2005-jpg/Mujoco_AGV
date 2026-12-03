"""Entry point: Batch 01 by default; later batches are explicit and blocked until ready."""
import argparse

from common import invoke_phase_stub
from run_motor_pid import main as motor_main


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--batch', choices=('01', '02', '03', '04', '05'), default='01')
    batch = parser.parse_args().batch
    reasons = {'02': ('Batch02_Odometry', 'Odometry chưa triển khai.'),
               '03': ('Batch03_Pose', 'Pose controller chưa triển khai.'),
               '04': ('Batch04_Trajectory', 'Trajectory controller/generator chưa hoàn chỉnh.'),
               '05': ('Batch05_System', 'Phụ thuộc Batch 02–04 chưa hoàn thành.')}
    return motor_main() if batch == '01' else invoke_phase_stub(*reasons[batch])


if __name__ == '__main__':
    raise SystemExit(main())
