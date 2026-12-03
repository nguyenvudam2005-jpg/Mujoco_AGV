# ROS 2 node và topic graph

```mermaid
flowchart LR
  CC[agv_control_center] -->|/trajectory/target PoseStamped| PC[agv_pose_controller]
  PC -->|/auto/cmd_vel Twist| CC
  CC -->|/cmd_vel Twist| K[agv_kinematics_node]
  K -->|/wheel/command Float64MultiArray rad/s| MC[agv_motor_controller_node]
  MC -->|/wheel/torque_command Float64MultiArray N m| B[agv_mujoco_bridge]
  B -->|/joint_states JointState| K
  B -->|/joint_states JointState| MC
  K -->|/kinematics/twist TwistStamped| O[agv_odometry_node]
  B -->|/imu/data Imu| O
  O -->|/odom Odometry| PC
  O -->|/odom Odometry| CC
  B -.->|/ground_truth/odom Odometry| CC
  B -->|/clock Clock| SIM[use_sim_time nodes]
  MC -.->|/diagnostics DiagnosticArray| CC
  B -.->|/diagnostics DiagnosticArray| CC
```

Bridge cũng phát `/joint_states`, `/imu/data` cho Control Center; odometry phát TF. E-stop dùng `/motor_controller/emergency_stop` kiểu `std_srvs/SetBool`; `/odometry/reset` là Trigger. PID samples chỉ được phát khi debug được bật. ROS graph và QoS thực tế cần kiểm tra trên Ubuntu; sơ đồ mô tả torque mode của master launch.
