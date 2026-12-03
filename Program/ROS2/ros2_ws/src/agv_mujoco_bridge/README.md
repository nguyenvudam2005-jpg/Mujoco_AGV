# AGV MuJoCo bridge V1.0 — PARTIAL

Chỉ dùng một bridge hoặc `run_simulation.py` cho mỗi phiên mô phỏng. Bridge mặc định headless; Viewer tùy chọn có lỗi segmentation fault khi đóng đã được báo cáo và chưa xác minh lại. Không dùng ground truth làm phản hồi điều khiển tiêu chuẩn. B43 tách `velocity` và `torque`; PID ngoài chỉ dùng với model torque. Chưa kiểm thử ROS Ubuntu sau thay đổi B43.

MuJoCo Python 4.0.1 phải có sẵn trong cùng interpreter với `rclpy`; đây là dependency được quản lý bởi môi trường hiện có, không tự cài qua package này.

### B45.8: ghi debug và xem 3D

Build `agv_mujoco_bridge`, `agv_controller` và `agv_bringup`, source workspace; từ `Program/ROS2/ros2_ws`:

```bash
colcon build --packages-select agv_mujoco_bridge agv_controller agv_bringup
source install/setup.bash
MODEL_PATH="$(realpath ../../Simulation/MuJoCo/models/world_torque.xml)"
ros2 launch agv_bringup phase05.launch.py actuator_mode:=torque model_path:="$MODEL_PATH" headless:=false debug_csv_path:="$PWD/b45_8_debug.csv"
```

Bridge là simulation owner duy nhất; Viewer chỉ xem cùng `MjData`. Không chạy bridge hoặc script mô phỏng thứ hai trong cùng bài thử. Chạy publisher setpoint của bài B45 ở terminal khác theo quy trình hiện có. Có thể dùng `headless:=true` để đối chiếu tải Viewer. Đường dẫn CSV phải chưa tồn tại và thư mục cha phải có sẵn; đóng node để flush. Viewer từng có báo cáo segfault khi đóng, cần kiểm tra thực tế.

CSV ghi sau mỗi bước vật lý (500 Hz với cấu hình hiện tại), sau `mj_forward`: thời gian mô phỏng, tốc độ/gia tốc joint, ctrl, `actuator_force`, `qfrc_actuator`, tư thế ground truth, tất cả cặp contact và contact theo bánh. Mô men contact là tổng lực/mô men contact chiếu qua Jacobian về DOF bánh, kể cả contact trên con lăn con; `contact_normal_force_n` là tổng độ lớn lực pháp tuyến của contact gắn geom bánh đó. `qfrc_actuator` là mô men tổng quát thực ở DOF; với model motor gear=1 nó tương ứng lực actuator. Đây là trạng thái sau `mj_forward`, không phải tích phân xung lực contact trong cả kỳ.

Các trường PID, bão hòa, timeout là **diagnostic ROS nhận gần nhất**, không đồng bộ chính xác với dòng vật lý và có thể lặp hoặc trống. Dùng `diagnostic_stamp_ns`, `diagnostic_age_wall_ms`, `pid_encoder_stamp_ns`, `pid_sample_valid` và `pid_dt_ms` để đánh giá độ cũ; diagnostic mặc định 10 Hz không quan sát được mọi cập nhật PID 100 Hz. `pid_dt_ms` là dt của lần PID thành công gần nhất, không phải `encoder_dt_ms`; khi không có snapshot PID hợp lệ không diễn giải giá trị 0 là dt thực. Ghi CSV và Viewer làm tăng tải, có thể thay đổi jitter; so sánh với lần chạy không ghi. `bridge_command_timeout` là watchdog của bridge, khác `encoder_timeout` của controller. Trường rỗng là chưa nhận diagnostic, không có nghĩa là false.

Từ thư mục gốc dự án trên Ubuntu, sau khi source ROS 2 Jazzy:

```bash
cd Program/ROS2/ros2_ws
colcon build --packages-select agv_mujoco_bridge
source install/setup.bash
MODEL_PATH="$(realpath ../../Simulation/MuJoCo/models/world.xml)"
ros2 launch agv_mujoco_bridge bridge.launch.py model_path:="$MODEL_PATH"
```

Hoặc chạy trực tiếp (các tham số khác có mặc định trong node):

```bash
ros2 run agv_mujoco_bridge bridge_node --ros-args -p model_path:="$MODEL_PATH"
```

`model_path` bắt buộc trỏ đến `world.xml` hiện có cùng các file include và mesh; mặc định rỗng để tránh phụ thuộc đường dẫn máy. Chế độ Viewer: chạy trực tiếp với `-p headless:=false`. Node dừng nếu `physics_rate` không khớp timestep, nếu tần số publish không chia hết physics rate, hoặc dữ liệu vật lý không hợp lệ. Tần số thực phụ thuộc hiệu năng; không cam kết real-time.

Các tham số: `model_path`, `actuator_mode` (mặc định `velocity`, cố định khi chạy), `headless` (true), `physics_rate` (500 Hz), `encoder_rate` (100 Hz), `imu_rate` (100 Hz), `ground_truth_rate` (50 Hz), `command_timeout` (0.5 s monotonic). Cấu hình launch ở `config/simulation.yaml`. Các node tiêu thụ có thể đặt `use_sim_time:=true`; vòng physics không dùng ROS time. Dùng `agv_bringup/phase05.launch.py` cho chuỗi PID, xem `Docs/USER_GUIDE.md`.

Bridge nhận `/wheel/command` (rad/s) trong velocity mode hoặc `/wheel/torque_command` (N·m tại joint) trong torque mode, thứ tự FL/FR/RL/RR. Các topic phản hồi: `/joint_states` (`JointState`); `/imu/data` (`Imu`, `imu_link`, không ước lượng orientation); `/ground_truth/odom` (`Odometry`, pose trong `world`, twist trong `base_link`); `/clock` (`Clock`). Publisher và subscriber dùng QoS mặc định depth 10 (reliable, volatile). Mọi timestamp được lấy từ thời gian mô phỏng.

Ví dụ kiểm tra thủ công trên Ubuntu ở terminal khác đã source môi trường:

```bash
ros2 topic hz /clock
ros2 topic hz /joint_states
ros2 topic hz /imu/data
ros2 topic hz /ground_truth/odom
ros2 topic echo /joint_states --once
ros2 topic echo /imu/data --once
ros2 topic echo /ground_truth/odom --once
ros2 topic pub -r 10 /wheel/command std_msgs/msg/Float64MultiArray "{data: [2.0, 2.0, 2.0, 2.0]}"
```

Dừng publisher và kiểm tra lệnh về 0 sau timeout. Kiểm tra riêng lệnh sai số phần tử, NaN/Inf, giới hạn ctrlrange, chiều twist khi robot quay, timestamp, shutdown và Viewer tùy chọn. Các lệnh trên là kế hoạch kiểm thử, chưa phải kết quả PASS.
