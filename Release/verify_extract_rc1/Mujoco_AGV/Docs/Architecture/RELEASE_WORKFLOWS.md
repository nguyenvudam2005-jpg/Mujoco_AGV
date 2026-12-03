# Luồng V1.0.0-rc.1

Các sơ đồ tóm tắt thực tế, kết hợp với [ROS2_GRAPH](ROS2_GRAPH.md), [CONTROL_SYSTEM](CONTROL_SYSTEM.md), [STATE_MACHINE](STATE_MACHINE.md) và [DATA_FLOW](DATA_FLOW.md); không biểu diễn một state ARMED riêng chưa triển khai.

```mermaid
sequenceDiagram
  participant U as Người dùng
  participant L as Launcher
  participant S as ROS stack
  participant B as Browser
  U->>L: build; demo
  L->>S: launch và chờ feedback
  B->>S: HTTP polling
  S-->>B: control readiness và Viewer status
  B->>S: START nếu ready
```

```mermaid
flowchart LR
  Physics --> Encoder --> MotorPID --> Torque --> Physics
  Encoder --> FK --> Odometry --> PoseYaw --> IK --> MotorPID
  Physics --> IMU --> Odometry
  Trajectory --> WaypointTheoThoiGian --> PoseYaw
  Physics -.-> GroundTruthDanhGia
```

```mermaid
flowchart TD
  Encoder --> WatchdogSteady
  Command --> WatchdogSteady
  WatchdogSteady -->|timeout| LatchedFault
  LatchedFault --> ZeroTorque
  LatchedFault --> Diagnostic
  Dashboard -->|RESET| LauncherRestart
  LauncherRestart --> WaitingFeedback
  WaitingFeedback -->|fresh| Ready
```

```mermaid
flowchart LR
  Bridge -->|bounded snapshot| ViewerProcess
  Browser -->|poll HTTP| ControlCenter
  ControlCenter --> SerialLogger --> Export
  Bridge --> Diagnostics --> ControlCenter
  ConnectionTest -->|bốn cấu hình IDLE| Review
  Review -->|đạt và được xem xét| LineSquare
  LineSquare -->|đủ bằng chứng| FiveShapes
```
