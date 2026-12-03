# Giao diện ROS 2

> Sơ đồ topic của master launch hiện tại: [ROS2_GRAPH](Architecture/ROS2_GRAPH.md). Phần sau chứa lịch sử và các topic đề xuất, không phải tất cả đều được triển khai; xác minh source và ROS graph runtime trước sử dụng.

Bridge hiện khai báo `/wheel/command`, `/joint_states`, `/imu/data`, `/ground_truth/odom` và `/clock`; người dùng báo cáo đã kiểm thử bridge cơ bản. Node động học đăng ký `/cmd_vel`, `/joint_states`, `/wheel/command` và `/kinematics/twist`; người dùng xác nhận build và ROS Node Integration Test PASS trên Ubuntu. B35/B36 chưa đủ số liệu để nghiệm thu; các topic khác bên dưới vẫn là thiết kế đề xuất; xem [STATE.md](../AI/STATE.md).

B42 đã viết `agv_motor_controller_node`: subscribe `/wheel/command` (Float64MultiArray, rad/s) và `/joint_states` (JointState, khớp tên); publish `/wheel/torque_command` (Float64MultiArray, N·m, FL/FR/RL/RR) và `/diagnostics` (DiagnosticArray, mặc định 10 Hz). QoS mặc định reliable/volatile depth 10; chưa xác minh runtime. Service `/motor_controller/emergency_stop` (SetBool) và `/motor_controller/reset` (Trigger). B43 bridge subscribe đúng một topic theo mode nhưng không phân quyền publisher. `/wheel/command` không có timestamp và node động học phát zero liên tục sau timeout `/cmd_vel`, nên watchdog chỉ phát hiện mất message tại topic, không chứng minh còn lệnh nguồn.

| Topic | Kiểu dự kiến | Mục đích |
|---|---|---|
| `/trajectory/path` | `nav_msgs/Path` | Hiển thị đường hình học |
| `/trajectory/reference` | `geometry_msgs/PoseStamped` | Pose tham chiếu |
| `/trajectory/velocity` | `geometry_msgs/TwistStamped` | Vận tốc tham chiếu |
| `/cmd_vel` | `geometry_msgs/Twist` | Vận tốc thân |
| `/wheel/reference` | `sensor_msgs/JointState` | Tốc độ bánh đặt |
| `/wheel/command` | `std_msgs/Float64MultiArray` | Lệnh actuator |
| `/joint_states` | `sensor_msgs/JointState` | Trạng thái joint |
| `/kinematics/twist` | `geometry_msgs/TwistStamped` | FK từ encoder; frame `base_link`, timestamp từ JointState |
| `/imu/data` | `sensor_msgs/Imu` | IMU |
| `/odom` | `nav_msgs/Odometry` | Odometry |
| `/ground_truth/odom` | `nav_msgs/Odometry` | Ground truth mô phỏng |
| `/clock`, `/tf`, `/tf_static`, `/diagnostics` | Kiểu ROS tương ứng | Thời gian, transform, chẩn đoán |

Ánh xạ `JointState` theo tên joint; `/wheel/command` hiện dùng thứ tự FL, FR, RL, RR, đơn vị rad/s cho actuator vận tốc. `Float64MultiArray` không có timestamp nguồn; bridge đo timeout bằng monotonic clock từ callback, nên cần đánh giá lệnh cũ trong hàng đợi và độ trễ xử lý. `Twist` cũng không có timestamp. `Path` không mô tả đầy đủ trajectory theo thời gian; pose và vận tốc truyền riêng cần đồng bộ.

Node B33 dùng reliable/volatile depth 10 cho `/joint_states`, `/wheel/command` và `/kinematics/twist`, tương thích về chính sách với bridge hiện tại; `/cmd_vel` dùng reliable/volatile depth 1. Cần xác nhận kết nối QoS bằng runtime. Node dùng wall timer (100 Hz mặc định) và steady clock (timeout 0.5 s mặc định), kể cả khi `use_sim_time` bật; `/kinematics/twist` giữ nguyên timestamp encoder. Mất lệnh hoặc lệnh không hợp lệ đưa setpoint về zero; khi JointState không hợp lệ node không publish twist. Thông số `geometry_path`, `command_rate`, `command_timeout` được đọc lúc khởi động. Do `Twist` không có timestamp nguồn, node không thể xác minh tuổi lệnh trước khi callback nhận; không dùng nhiều nguồn phát `/wheel/command` đồng thời.

Cần xác định nguồn `/clock` duy nhất và xử lý thời gian quay lùi khi reset. Các service reset, pause, start/stop trajectory và reset controller/odometry chỉ là dự kiến; tên, kiểu và ngữ nghĩa chưa chốt.

Phase 05 B43 đã viết hai mode; chưa build/test ROS và chưa có phân quyền publisher:

| Topic | Kiểu đề xuất | Nguồn → đích | Hợp đồng |
|---|---|---|---|
| `/wheel/command` | `std_msgs/Float64MultiArray` | Kinematics → Motor Controller trong torque mode; → Bridge trong velocity mode hiện tại | FL/FR/RL/RR, rad/s; không đổi đơn vị |
| `/joint_states` | `sensor_msgs/JointState` | Bridge → Motor Controller và FK | Ánh xạ tên, velocity rad/s, timestamp sim; từ chối thiếu/trùng/sai kích thước/NaN/Inf, cũ hoặc thời gian không hợp lệ |
| `/wheel/torque_command` | `std_msgs/Float64MultiArray` | Motor Controller → Bridge trong torque mode | FL/FR/RL/RR, N·m tại joint sau xác minh gear và dấu; 4 số hữu hạn, clamp theo cấu hình đã xác nhận |
| `/kinematics/twist` | `geometry_msgs/TwistStamped` | Kinematics → thành phần đánh giá/khác | FK độc lập, frame `base_link`, timestamp encoder; không dùng làm phản hồi tốc độ từng bánh |
| `/clock` | `rosgraph_msgs/Clock` | Bridge → node dùng sim time | Nguồn thời gian mô phỏng duy nhất; không dùng thay đồng hồ watchdog |

QoS dự kiến reliable/volatile, queue nhỏ để giảm tích tụ lệnh; chính sách và độ sâu cụ thể cần kiểm thử với bridge, không khẳng định đạt. Cả hai `Float64MultiArray` không có timestamp: timeout steady từ lúc nhận chỉ phát hiện im lặng sau callback, không xác nhận tuổi nguồn hay phát hiện replay; cần đánh giá message có timestamp/sequence, DDS backlog và khả năng thay giao diện trước khi triển khai. `/wheel/command` có thể tiếp tục là zero khi Kinematics mất `/cmd_vel`; không dùng tần suất nhận topic đó làm bằng chứng nguồn `/cmd_vel` còn sống.

Velocity mode: bridge nhận `/wheel/command` rad/s và launch không chạy PID. Torque mode: bridge chỉ nhận `/wheel/torque_command`, xác thực actuator motor và chuyển torque sang ctrl theo gear. Mode cố định, sai model từ chối startup. Launch chỉ tạo một bridge nhưng không ngăn node bên ngoài phát `/clock` hay nhiều publisher lệnh; cần kiểm tra ROS graph trước khi chạy. Xem [ARCHITECTURE.md](../AI/ARCHITECTURE.md).
