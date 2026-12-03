# STATE — trạng thái hiện tại

> Người dùng báo cáo Connection Test sau nâng VM: headless FAIL, Viewer 5 PASS, Viewer 10 FAIL, Viewer 20 PASS; RTF 0,949/0,784/0,712 và gap 142,77/37,81/41,25 ms tương ứng headless/5/20. Chưa có dữ liệu nguồn lượt sau trong workspace. VM: 4 vCPU, 8 GB, SVGA3D/OpenGL 4.3, Mesa Accelerated: no theo người dùng. Lượt line/square có thể kết thúc sớm, chưa kết luận PASS hoặc nguyên nhân fault. 5 FPS là lựa chọn demo, không chứng minh timeout đã hết.


> Ubuntu Connection Test A 2026-12-03 (người dùng cung cấp, REPORT trong `ConnectionTest_Result.tar.gz` xác nhận): bốn chế độ FAIL, gap motor lớn nhất headless 107,64 ms, Viewer 5/10 FPS 146,61/143,99 ms; Viewer 20 FPS không đạt READY. Encoder timeout trực tiếp vượt 100 ms; tầng gây trễ chưa xác định. Windows: dashboard tách HTTP/ROS/feedback/motor/control, bridge bổ sung đo theo topic; chưa đo lại Ubuntu, chưa chứng minh cải thiện RTF hoặc sửa timeout. Giữ watchdog, latch, tần số và QoS. Sao lưu hai file nguồn tại `AI/Archive/rollback_connection_20261203/`.

> Connection/timeout P0: đã sửa bridge không thoát khi Viewer chết/đóng, phân biệt `agv_viewer` với control readiness, thêm 5 FPS và `--mode connection-test` IDLE bốn cấu hình. START/manual sau FAULT yêu cầu RESET. Đã bổ sung đo timing và First Fault, nhưng **chưa chạy Ubuntu**; chưa xác định nguyên nhân runtime 3D hay xác nhận khắc phục timeout. Không đổi gain, mô hình, watchdog hoặc settling.

> Global fix chưa kiểm thử ROS/Viewer Ubuntu: Viewer process riêng nhận snapshot bounded; motor encoder/command timeout và PID error latch tới reset, bổ sung thống kê gap tại motor; completion yêu cầu vận tốc và dwell với ngưỡng ASSUMED trong agv_bringup/config/settling.yaml. Chưa chứng minh năm hình hết timeout; giữ PI9, watchdog và mô hình.

- Có mã năm hình, Dashboard/Serial Monitor, headless/3D, logger, suite năm hình. Người dùng cho biết đường thẳng có thể completed và headless cải thiện hiệu năng; đã báo timeout ở các hình nhiều đoạn và rung.
- Timeout hội tụ đích đã sửa từ 30 s wall sang 30 s simulation; chưa có báo cáo Ubuntu đầy đủ xác nhận hết timeout. Waypoint đổi theo thời gian, chưa có settling waypoint; completed hiện yêu cầu tốc độ thấp và dwell theo ngưỡng ASSUMED.
- DEMO qua launcher tạo bản sao PI9 Kp=.02, Ki=.025, Kd=0, ±.2 N·m; nguồn YAML không phải PI9. Physics/encoder cấu hình 500/100 Hz simulation, PID mục tiêu 100 Hz; watchdog encoder motor .1 s steady.
- IMU không xuất orientation; yaw ước lượng từ gyro. Ground truth chỉ đánh giá. Có profiler, Run ID và capture trước FAULT; chưa chứng minh hiệu năng/độ tin cậy trên Ubuntu sau các thay đổi mới.
- Workspace hiện không được Git nhận diện. Phiên Windows kiểm tra Python 3.12.10 / MuJoCo 4.0.1 / NumPy 2.5.5; không suy ra phiên bản Ubuntu. Kết quả và tiến độ lịch sử tại [STATE legacy](Archive/STATE_legacy.md), đặc biệt B45.
