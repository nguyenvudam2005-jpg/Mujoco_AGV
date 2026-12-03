# System architecture và data flow

```mermaid
flowchart LR
  UI[Dashboard localhost] -->|HTTP action| CC[Control Center]
  CC -->|PoseStamped target| P[Pose controller]
  O[Odometry] -->|odom feedback| P
  P -->|auto cmd_vel| CC
  CC -->|cmd_vel| K[Mecanum IK]
  K -->|wheel speed reference| M[Motor PID x4]
  M -->|wheel torque| B[MuJoCo bridge]
  B --> PHY[MuJoCo physics]
  PHY -->|encoder| K
  PHY -->|encoder| M
  K -->|body twist FK| O
  PHY -->|IMU gyro| O
  PHY -.->|ground truth: đánh giá| CC
  O -->|estimated pose| CC
  CC --> LOG[Serial Monitor và CSV]
```

Tham chiếu hình được sinh trong `agv_trajectory.planning`, phân quyền lệnh trong `control_center.py`; bridge là owner duy nhất của MjData trong DEMO. Không có đường GT vào pose controller.

```mermaid
flowchart LR
  Physics[Bridge MjData physics] -->|snapshot giới hạn một frame| Viewer[Process Viewer MjData riêng]
  Viewer -.->|thống kê sync| Physics
```

Viewer chỉ gọi `mj_forward` trên dữ liệu hiển thị riêng, không bước physics và không điều khiển robot. Chưa xác minh runtime Viewer trên Ubuntu.

Nếu Viewer đóng, lỗi hoặc heartbeat cũ, bridge tiếp tục physics và báo `agv_viewer` riêng; watchdog và điều kiện feedback điều khiển vẫn độc lập. Dashboard dùng HTTP polling; không có WebSocket.
