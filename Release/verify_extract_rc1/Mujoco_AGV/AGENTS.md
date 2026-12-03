# AGENTS.md — AGV ROS 2 + MuJoCo

Ngôn ngữ làm việc: tiếng Việt. Ưu tiên tính đúng đắn, bằng chứng và thay đổi nhỏ; không mở rộng phạm vi hoặc thay đổi mục tiêu. Kiểm tra `git status` trước khi sửa; workspace có thể không phải Git repository. Không commit/push nếu chưa được yêu cầu.

## Tiếp nhận và bộ nhớ

Đọc `AI/PROJECT.md`, `AI/STATE.md`, `AI/TASKS.md`, `AI/HANDOFF.md`; tìm có mục tiêu trong `AI_MEMORY/`, source và tài liệu liên quan. Kiến trúc và quyết định tại `AI/ARCHITECTURE.md`, `AI/DECISIONS.md`, `Docs/Architecture/`; lịch sử nguyên vẹn tại `AI/Archive/`. Cập nhật trạng thái, công việc và bàn giao sau thay đổi có ý nghĩa, phân biệt kết quả đo, người dùng báo cáo, giả định và chưa kiểm chứng.

## Môi trường và tổ chức

Windows phát triển; Ubuntu VMware, ROS 2 Jazzy, MuJoCo và colcon là môi trường đích. Kiểm tra phiên bản, venv và `rclpy`/`mujoco` trước khi phụ thuộc; không tự dùng sudo, thay phiên bản hay cài global. ROS code ở `Program/ROS2/ros2_ws/src/`; MJCF và mesh ở `Program/Simulation/MuJoCo/`; test và dữ liệu ở `Tests/`. `run_agv.py` là launcher chính. Firmware chỉ dự phòng.

## Graphify và phụ thuộc

Với thay đổi kiến trúc hoặc phân tích phạm vi ảnh hưởng, ưu tiên query `graphify-out/graph.json` khi công cụ khả dụng, xem `Docs/Architecture/DEPENDENCIES.md` và xác minh bằng source. Cập nhật graph khi thay đổi cấu trúc đáng kể; không quét lại cho sửa nhỏ hoặc đọc log/dữ liệu lớn không cần thiết. Graph AST không thay thế kiểm tra ROS topics, YAML, XML, mesh hay kết quả chạy.

## Điều khiển và an toàn

Giữ quy ước ROS X tiến, Y trái, Z lên; góc radian, thứ tự bánh FL/FR/RL/RR, phân biệt world/odom/base_link và simulation/steady/wall time. Không dùng ground truth làm phản hồi odometry/điều khiển; không sửa qpos để giả lập thành công. Kiểm tra FK/IK, yaw wrap, giới hạn bánh, dt và dữ liệu hữu hạn. Không tự đổi thông số vật lý, PID, yaw/pose, IMU, odometry, watchdog, torque limit hoặc timeout khi ngoài yêu cầu/thiếu bằng chứng. Giữ E-stop, quyền điều khiển actuator và một owner MjData; không thêm thuật toán nâng cao ngoài phạm vi.

Không xóa/di chuyển file chưa rõ tác dụng; giữ bằng chứng B45 và dữ liệu nghiên cứu, kiểm tra phụ thuộc và quyền sandbox trước khi dọn dẹp. Không sửa file ngoài dự án hoặc cấu hình AI toàn cục. Không đưa credential vào tài liệu.

## Thực hiện và kiểm thử

Kiểm tra code/config liên quan, lập kế hoạch ngắn, triển khai trong phạm vi, build/test phù hợp và báo lỗi còn lại. Windows chỉ xác nhận phần tương thích; không tuyên bố build/runtime ROS Ubuntu hay nghiệm thu vật lý khi chưa chạy. Không chạy FULL, 48 lượt A/B/C hay quét PID nếu không được yêu cầu. Báo thay đổi, kiểm thử và giới hạn; không coi completed là robot đã dừng hoặc đạt tiêu chí vật lý.

RC: đọc `VERSION`, `RELEASE_REPORT.md`, `Docs/TECHNICAL_V1.md`. Trên Ubuntu đã source ROS Jazzy và venv dùng `python3 run_agv.py --mode build`, tiếp đó `--mode connection-test`; chỉ chạy motion sau khi đánh giá kết quả. Xem [sơ đồ](Docs/Architecture/README.md) và xác minh bằng source. Không tự thay PI9, IK/FK, IMU, encoder, odometry, pose/yaw, trajectory, settling, watchdog, fault latch, physics, Viewer hay dashboard control logic khi không được yêu cầu và thiếu bằng chứng.
