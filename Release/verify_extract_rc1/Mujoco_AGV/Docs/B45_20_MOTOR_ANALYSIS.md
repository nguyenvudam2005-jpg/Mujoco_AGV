# B45.20 — Thu thập và phân tích dao động

Tài liệu này là kế hoạch thực nghiệm, chưa phải kết quả PASS. Chỉ chạy một bridge và một publisher `/wheel/command`; không khởi động `agv_bringup/phase05.launch.py` cùng lúc vì launch đó cũng khởi động node động học phát `/wheel/command`. Dừng mỗi lượt trước khi bắt đầu lượt tiếp theo. Bắt đầu mọi lượt với bridge mới để có cùng trạng thái ban đầu; đặt cùng khoảng thời gian mô phỏng và cùng cách khởi động lệnh. Các ngưỡng, thời gian loại quá độ và điều kiện nghiệm thu cần được thống nhất trước khi kết luận.

## Chuẩn bị (Terminal 1)

Mở terminal tại thư mục gốc dự án; source ROS 2 Jazzy và môi trường Python hiện dùng chung `rclpy`, `mujoco`, `numpy`, `matplotlib`, `yaml`. Không tự cài gói. Từ thư mục gốc:

```bash
source /opt/ros/jazzy/setup.bash
cd Program/ROS2/ros2_ws
colcon build --packages-select agv_controller agv_mujoco_bridge agv_bringup
source install/setup.bash
python3 -c 'import rclpy, mujoco, numpy, matplotlib, yaml; print("dependencies OK; MuJoCo", mujoco.__version__)'
python3 ../../Simulation/MuJoCo/scripts/prepare_b45_controls.py --output-dir "$PWD/b4520_controls" --wheel fl
mkdir -p b4520_results
```

Thư mục `b4520_controls` phải chưa tồn tại. Trong đó `world_torque.xml` và `robot_torque.xml` là bản sao đối chứng chỉ tắt collision tám con lăn FL; `pi.yaml` sao chép cấu hình hiện tại, `p_only.yaml` chỉ đổi Ki thành 0. Không chỉnh model/YAML gốc. FL không chạm sàn trong bản sao nhưng vẫn có quán tính và liên kết cơ khí với robot; đây không phải động cơ tháo rời. Trong các thử một bánh, ba bánh còn lại có setpoint 0 và vẫn được controller điều khiển.

## Terminal 1 — bridge, owner duy nhất

Mỗi lượt chọn `RUN` mới. Các biến dưới đây minh họa một bánh FL **có contact**, PI:

```bash
RUN=fl_floor_pi
MODEL="$PWD/../../Simulation/MuJoCo/models/world_torque.xml"
ros2 run agv_mujoco_bridge bridge_node --ros-args \
  -p model_path:="$(realpath "$MODEL")" -p actuator_mode:=torque -p headless:=true \
  -p debug_csv_path:="$PWD/b4520_results/$RUN.csv"
```

CSV không được tồn tại trước lượt chạy. Đổi `headless:=false` cho bài Viewer riêng, giữ lại nguồn lệnh và model như nhau. Viewer và ghi CSV có thể ảnh hưởng tốc độ thực; các tần số trong mô phỏng không bảo đảm thời gian thực. Chỉ tắt bridge sau khi đã dừng publisher và controller. `Ctrl-C` cho node flush file; Viewer từng được báo cáo có lỗi khi đóng.

## Terminal 2 — controller

Mở terminal thứ hai tại cùng `Program/ROS2/ros2_ws`, source cùng môi trường ROS/Python và `source install/setup.bash`. Với trường hợp FL có contact, PI:

```bash
MODEL="$PWD/../../Simulation/MuJoCo/models/robot_torque.xml"
PID="$PWD/b4520_controls/pi.yaml"
ros2 run agv_controller agv_motor_controller_node --ros-args \
  -p use_sim_time:=true -p torque_model_path:="$(realpath "$MODEL")" \
  -p pid_config_path:="$(realpath "$PID")" -p debug_pid_samples:=true
```

Khi dùng world sao chép không contact, `MODEL="$PWD/b4520_controls/robot_torque.xml"`; phải dùng đúng robot XML được world của bridge include. P-only dùng `PID="$PWD/b4520_controls/p_only.yaml"`. Các thông số watchdog và giới hạn được giữ như cấu hình nguồn. Debug stream chỉ phát khi PID update thành công, không phát khi đang chờ hoặc lỗi; watchdog tổng thể vẫn theo dõi qua `/diagnostics` và CSV vật lý.

## Terminal 3 — setpoint

Mở terminal thứ ba tại cùng workspace, source ROS và `install/setup.bash`, sau đó phát lệnh cho một bánh:

```bash
ros2 topic pub -r 100 /wheel/command std_msgs/msg/Float64MultiArray '{data: [3.0, 0.0, 0.0, 0.0]}'
```

Chạy trong khoảng thời gian đã chọn, dừng bằng `Ctrl-C`, xác nhận mô men về 0; sau đó dừng controller và bridge. Với bài bốn bánh thay bằng `{data: [3.0, 3.0, 3.0, 3.0]}`. Không chạy publisher khác trên `/wheel/command`.

Lặp lại với cùng quy trình và `RUN` riêng:

| RUN | World ở Terminal 1 | Robot XML ở Terminal 2 | YAML | Lệnh |
|---|---|---|---|---|
| fl_floor_pi | model gốc | robot gốc | `pi.yaml` | một bánh |
| fl_air_pi | `b4520_controls/world_torque.xml` | `b4520_controls/robot_torque.xml` | `pi.yaml` | một bánh |
| fl_floor_p | model gốc | robot gốc | `p_only.yaml` | một bánh |
| fl_air_p | bản sao | bản sao | `p_only.yaml` | một bánh |
| all_floor_pi | model gốc | robot gốc | `pi.yaml` | bốn bánh |
| all_floor_p | model gốc | robot gốc | `p_only.yaml` | bốn bánh |

`RUN=...`, `MODEL=...`, `PID=...` là phép gán trong terminal tương ứng; thay giá trị trước khi chạy lệnh từng terminal ở trên. Không thay gain nguồn. Các điều kiện P-only/PI khác nhau về Ki đúng mục đích đối chứng, không coi đầu ra là kết quả cùng một hệ vật lý khi dùng world tắt contact.

## Terminal 4 — phân tích sau khi dừng lượt

Trong cùng workspace, source môi trường Python và dùng file CSV có được; ví dụ với lượt `all_floor_pi`:

```bash
python3 ../../Simulation/MuJoCo/scripts/analyze_motor_debug.py \
  "$PWD/b4520_results/all_floor_pi.csv" \
  --pid-csv "$PWD/b4520_results/all_floor_pi.csv.pid.csv" \
  --output-dir "$PWD/b4520_results/all_floor_pi_plots" --start 2 --end 10
```

Khoảng 2–10 s chỉ là ví dụ phân tích, không phải tiêu chí nghiệm thu; chọn trước và giữ như nhau cho các lượt. Dữ liệu thô không bị lọc. `physics_speed_torque_fft.png` hiển thị tốc độ, torque và điểm thay đổi cặp contact cùng phổ Hann sau trừ trung bình; `pid_samples.png` hiển thị setpoint, đo, sai số và P/I/D theo timestamp encoder. Script từ chối FFT nếu timestamp vật lý không tăng hoặc có gap sai quá 1% bước mẫu; tần số tính theo thời gian **mô phỏng**, không phải wall clock. Tương quan cùng thời điểm và thay đổi contact là chỉ dấu, không chứng minh quan hệ nhân quả; cần đối chiếu thử đối chứng.

Mỗi dòng `.pid.csv` là snapshot của một update PID thành công, có `pid_update_sequence`, timestamp encoder, timestamp publish ROS, simulation time khi bridge nhận, dt, trạng thái và các thành phần. So số thứ tự để phát hiện mẫu stream bị mất; đầu/cuối lượt không thể chứng minh đủ nếu không đối chiếu số liệu ROS. Nếu file không xuất hiện, kiểm tra `debug_pid_samples:=true`, kết nối topic và controller ACTIVE. Luồng và CSV vật lý bất đồng bộ: ghép theo timestamp encoder với `sim_time_s` khi phân tích trạng thái tại thời điểm đo, không coi torque ở timestamp encoder là torque đã được áp dụng ngay; `receive_sim_s` chỉ là thời điểm bridge nhận telemetry, không chứng minh thời điểm bridge nhận torque. `commanded_torque_nm` trong CSV vật lý là ctrl thực sự được bridge giữ; `actual_joint_actuator_torque_nm`, constraint/contact torque là trạng thái `mj_forward` tại thời điểm đó.

Trường `encoder_timeout` trong mỗi PID snapshot thành công thường là false; nó không thay thế theo dõi `/diagnostics` khi không có update. Diagnostic 10 Hz có thể bỏ lỡ lỗi thoáng qua. Không dùng kết quả RMSE hoặc tương quan nếu có khoảng trống, sequence mất, lỗi watchdog, hoặc thời gian/điều kiện không tương đương mà chưa báo cáo rõ.
