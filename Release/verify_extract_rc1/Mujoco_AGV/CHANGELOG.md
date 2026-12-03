# V1.0.0-rc.1

Bản ứng viên đóng gói trạng thái hiện tại, không phải chứng nhận nghiệm thu.

- Mô hình AGV Mecanum bốn bánh, torque actuator mô phỏng và ROS 2 integration.
- Motor PI9 cho DEMO, encoder/IMU, odometry, IK/FK, pose/yaw, năm hình và final settling theo ngưỡng giả định.
- Dashboard, Serial Monitor, First Fault, logging, automation và Connection Test A.
- Viewer process riêng, fault latch và instrumentation timing.
- Tài liệu, AI context, kiểm kê, Graphify và gói phát hành. Không thay đổi thuật toán trong đợt đóng gói này.

Known issue: encoder timeout vẫn xảy ra; kết quả test sau nâng cấu hình theo người dùng chưa có dữ liệu nguồn trong workspace. Chưa nghiệm thu năm hình hoặc độ chính xác vật lý.
