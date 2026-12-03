# DECISIONS — quyết định

- PI9 là cấu hình demo đối chứng thực nghiệm B45, chưa chứng minh tối ưu. Physics 500 Hz và encoder 100 Hz là tần số simulation, không đảm bảo wall rate. Viewer 5 FPS được chọn cho demo theo lượt test người dùng báo, không suy ra nguyên nhân gốc.


- Viewer chết/không phản hồi không làm bridge thoát: báo Viewer riêng, control vẫn chịu watchdog. HTTP polling hiện có, không phải WebSocket. START phải có clock, bridge, sensor và motor diagnostic sẵn sàng; sau FAULT yêu cầu RESET. Lưu First Fault có context và tối đa 2 s dữ liệu sau lỗi; không coi số mẫu HTTP 1 Hz là đo mọi gián đoạn DDS.

> Global fix: Viewer process riêng chỉ hiển thị snapshot, không bước physics hoặc điều khiển MjData chính; encoder timeout latch đến reset, không đổi ngưỡng watchdog. Completion yêu cầu ổn định pose, tốc độ thân và bánh; ngưỡng settling.yaml ASSUMED, chưa nghiệm thu. Không đổi waypoint theo thời gian khi chưa có bằng chứng tại góc.

- ROS 2 + MuJoCo torque mode, một owner MjData; dùng motor PID bên ngoài, không chồng velocity actuator với PID.
- Mecanum theo FL/FR/RL/RR, SI và quy ước ROS; yaw nội bộ radian. Ground truth chỉ đánh giá, odometry dùng encoder/FK và gyro.
- Giữ watchdog, E-stop và giới hạn; không tăng timeout để che hiệu năng. DEMO dùng bản sao PI9, không sửa gain nguồn.
- Tiến độ quỹ đạo và timeout hội tụ theo simulation time; watchdog dùng steady time. Đường cong waypoint theo thời gian, chưa có xác nhận đạt điểm trung gian.
- Không xóa bằng chứng B45 hoặc file chưa rõ; tài liệu cũ giữ ở [Archive](Archive/DECISIONS_legacy.md), không suy ra mọi phương án đã được nghiệm thu.
