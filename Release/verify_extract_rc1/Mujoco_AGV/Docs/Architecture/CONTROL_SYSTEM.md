# Motor, Mecanum, IMU và điều khiển pose

```mermaid
flowchart LR
  V[Twist base_link] --> IK[IK FL FR RL RR]
  IK --> REF[Tốc độ bánh đặt]
  REF --> PID[PID tốc độ x4 anti-windup]
  PID --> T[Torque giới hạn]
  T --> PHY[Physics]
  PHY --> ENC[Encoder FL FR RL RR]
  ENC --> PID
  ENC --> FK[FK body twist]
  FK --> OD[Odometry tích phân]
  PHY --> IMU[IMU gyro]
  IMU --> OD
  OD --> POS[Điều khiển pose P]
  TARGET[Tham chiếu pose theo sim time] --> POS
  POS -->|world sang body| V
```

Yaw mục tiêu cố định theo cấu hình; yaw odometry tích phân gyro, IMU không cung cấp orientation. Motor PID dùng dt từ timestamp sensor; PID có anti-windup và kiểm tra dt. Ma trận, offset và đơn vị xem [KINEMATICS](../KINEMATICS.md); dấu tiếp xúc và độ chính xác vật lý chưa được nghiệm thu đầy đủ.

## Trajectory theo thời gian

```mermaid
flowchart LR
  Config[Hình và cấu hình] --> Points[make_path: waypoint]
  Clock[Simulation time] --> Ref[reference: cubic từng đoạn]
  Points --> Ref
  Ref --> Target[PoseStamped yaw cố định]
  Target --> Pose[Pose controller]
  Pose --> Cmd[body Twist có giới hạn]
  Ref -->|đổi đoạn theo thời gian| Next[Waypoint tiếp theo]
```

Không có điều kiện dừng ổn định tại từng waypoint; điều kiện đích được xét khi tham chiếu kết thúc.
