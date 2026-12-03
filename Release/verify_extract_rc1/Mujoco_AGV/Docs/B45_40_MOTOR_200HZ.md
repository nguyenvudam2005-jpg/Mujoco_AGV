# B45.40 — Đối chứng 100/200 Hz

`world_torque_1ms.xml` dùng cùng robot và môi trường với world 2 ms, chỉ đổi timestep. Test so sánh model compile về hình học, mass, inertia, damping, armature, friction, contact và actuator. Bridge yêu cầu physics rate bằng nghịch đảo timestep và encoder rate chia hết physics rate: 500/200 không hợp lệ, 1000/200 hợp lệ. Mặc định dự án không đổi.

Đã chạy 18 bài cô lập trên Windows/MuJoCo 4.0.1: 10 s/bài, physics 1 ms, PID 5 ms, sáu gain và trễ actuator 0/5/10 ms. CSV ghi timestamp/tuổi encoder theo simulation time và PID dt; timeout ghi `not_simulated` vì bài cô lập không có ROS hay watchdog. Kết quả ở `Tests/Results/b45_40_0ms`, `b45_40_5ms`, `b45_40_10ms`. RMSE, mean error, STD và FFT dùng nửa sau; saturation theo update PID, không lọc dữ liệu. FFT bin đầu 0,2 Hz có thể là quá độ chậm, không chứng minh dao động tuần hoàn.

Phân tích finite-difference `mjd_transitionFD` dùng `implicitfast` 1 ms và 5 bước giữ torque tại cân bằng đứng yên không contact, chưa bão hòa. Ki=0,05 cho ngưỡng Kp đầu tiên xấp xỉ 0,24119 / 0,12093 / 0,07482 với trễ 0/5/10 ms. Đây là kết quả cục bộ, không chứng minh ổn định tại 3 rad/s, có contact hoặc jitter ROS.

## Chạy cô lập trên Ubuntu

Từ thư mục gốc, với Python có `mujoco`, `numpy`, `matplotlib`, `yaml`, `pytest` và `g++`:

```bash
python3 Program/Simulation/MuJoCo/scripts/analyze_isolated_stability.py \
  --world Program/Simulation/MuJoCo/models/world_torque_1ms.xml --pid-dt 0.005
for delay in 0 1 2; do
  python3 Program/Simulation/MuJoCo/scripts/test_isolated_motor.py \
    --world Program/Simulation/MuJoCo/models/world_torque_1ms.xml --pid-dt 0.005 \
    --delay-samples "$delay" --output-dir "Tests/Results/b45_40_ubuntu_delay_${delay}" \
    --case G02:0.02:0.025 --case G04:0.04:0.025 --case G05:0.05:0.05 \
    --case G075:0.075:0.05 --case G10:0.1:0.05 --case G15:0.15:0.05
done
python3 -m pytest -q Tests/Unit/test_isolated_motor_experiment.py
```

Output phải chưa tồn tại. `--physics-dt` chỉ đổi model FL trong bộ nhớ; `--delay-samples` là số chu kỳ PID, 0/1/2 tương ứng 0/5/10 ms tại 200 Hz.

## Robot đầy đủ trên Ubuntu/VMware

Chưa có dữ liệu đo 200 Hz thực tế trong phiên này. Dùng cùng PI9, initial state, thời lượng, cửa sổ phân tích, headless và setpoint cho cả ba lượt. Khởi động lại bridge/controller mỗi lượt; không chạy node động học hoặc publisher `/wheel/command` khác. Chỉ có một bridge sở hữu MuJoCo. Ghi CSV và process quan sát làm tăng tải; lặp thêm lượt không CSV để đo ảnh hưởng instrumentation.

### Terminal 1 — build, YAML thử nghiệm và bridge

Từ thư mục gốc, source môi trường Python đang dùng chung `rclpy` và `mujoco`:

```bash
source /opt/ros/jazzy/setup.bash
cd Program/ROS2/ros2_ws
colcon build --packages-select agv_controller agv_mujoco_bridge
source install/setup.bash
mkdir -p b45_40_results
python3 ../../Simulation/MuJoCo/scripts/prepare_b45_40_config.py \
  --output "$PWD/b45_40_results/pi9.yaml"
```

YAML chỉ tạo một lần; file phải chưa tồn tại. Nó sao chép cấu hình nguồn, chỉ đổi gain PI9, kiểm tra torque ±0,2 và giữ watchdog. YAML nguồn trong workspace hiện là PI3, không giả định đã là PI9.

Chọn **một** dòng biến cho mỗi lượt, rồi chạy bridge:

```bash
# A: physics 500 / encoder và PID 100 Hz
RUN=a_500_100; MODEL="$PWD/../../Simulation/MuJoCo/models/world_torque.xml"; PHYS=500.0; ENCODER=100.0
# B: physics 1000 / encoder và PID 100 Hz
# RUN=b_1000_100; MODEL="$PWD/../../Simulation/MuJoCo/models/world_torque_1ms.xml"; PHYS=1000.0; ENCODER=100.0
# C: physics 1000 / encoder và PID 200 Hz
# RUN=c_1000_200; MODEL="$PWD/../../Simulation/MuJoCo/models/world_torque_1ms.xml"; PHYS=1000.0; ENCODER=200.0
ros2 run agv_mujoco_bridge bridge_node --ros-args \
  -p model_path:="$(realpath "$MODEL")" -p actuator_mode:=torque -p headless:=true \
  -p physics_rate:="$PHYS" -p encoder_rate:="$ENCODER" \
  -p debug_csv_path:="$PWD/b45_40_results/$RUN.csv"
```

### Terminal 2 — controller

Tại cùng `Program/ROS2/ros2_ws`, source ROS và `install/setup.bash`. Dùng `RATE=100.0` cho A/B, `RATE=200.0` cho C:

```bash
RATE=100.0
ros2 run agv_controller agv_motor_controller_node --ros-args \
  -p use_sim_time:=true -p torque_model_path:="$(realpath ../../Simulation/MuJoCo/models/robot_torque.xml)" \
  -p pid_config_path:="$PWD/b45_40_results/pi9.yaml" -p control_rate:="$RATE" \
  -p debug_pid_samples:=true
```

Controller phát torque mỗi control timer tick, kể cả khi không có encoder mới; PID chỉ cập nhật khi timestamp encoder mới. Do timer/executor bất đồng bộ, encoder 200 Hz và control 200 Hz không bảo đảm 200 PID update/s thực tế.

### Terminal 3 — setpoint

Tại cùng workspace sau khi source ROS và `install/setup.bash`:

```bash
ros2 topic pub -r 100 /wheel/command std_msgs/msg/Float64MultiArray \
  '{data: [3.0, 3.0, 3.0, 3.0]}'
```

Dừng publisher sau cùng thời lượng đã chọn, chờ watchdog đưa torque về 0, rồi dừng controller và bridge bằng Ctrl-C để flush. Mỗi lượt dùng CSV mới.

### Terminal 4 — đo tốc độ thực

Tại cùng workspace và môi trường ROS Python, chọn `RUN` như Terminal 1. Khởi động sau khi hệ thống ổn định và quan sát cùng thời gian cho ba lượt:

```bash
RUN=a_500_100
python3 ../../Simulation/MuJoCo/scripts/measure_motor_rates.py \
  --seconds 30 --output "$PWD/b45_40_results/${RUN}_rates.csv"
```

CSV ghi callback monotonic wall time, encoder timestamp, PID sequence/dt/encoder age và diagnostic quan sát được. `.json` báo rate, p95/max gap, tỉ lệ simulation/wall time và sequence thiếu giữa các mẫu nhận được. Rate là thời điểm tại observer, gồm jitter transport/executor/observer; sequence không kiểm tra được mẫu trước khi kết nối hoặc sau khi dừng. Torque message không timestamp nên không đo chính xác latency encoder→actuator. Diagnostic lỗi chỉ 10 Hz và có thể bỏ sót lỗi thoáng qua; số đếm 0 không chứng minh không có timeout.

### Terminal 5 — phân tích cùng phương pháp

Sau khi dừng lượt, tại workspace đã source:

```bash
RUN=a_500_100
python3 ../../Simulation/MuJoCo/scripts/analyze_motor_debug.py \
  "$PWD/b45_40_results/$RUN.csv" --pid-csv "$PWD/b45_40_results/$RUN.csv.pid.csv" \
  --output-dir "$PWD/b45_40_results/${RUN}_plots" --start 2 --end 10
```

Lặp B/C cùng cửa sổ simulation-time đã chọn trước. Kiểm tra sequence, rate, age, dt và gap trước khi so sánh; PI telemetry và physics CSV bất đồng bộ. Không coi PI3 diagnostic RMSE 0,274 là trực tiếp so sánh được với physics CSV nếu phương pháp hoặc cửa sổ khác nhau.
