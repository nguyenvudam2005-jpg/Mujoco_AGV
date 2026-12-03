# Hướng dẫn sử dụng

> Hướng dẫn hiện hành tại [README.md](../README.md). Nội dung dưới đây là lịch sử, có thể chưa phản ánh master launcher.

Phase 05 B43 mới được viết, **chưa build hoặc kiểm thử ROS đầu-cuối trên Ubuntu**. Kiểm tra môi trường theo [INSTALLATION.md](INSTALLATION.md), model và giới hạn giả định theo [ROBOT_SPEC.md](ROBOT_SPEC.md).

Từ `Program/ROS2/ros2_ws` trên Ubuntu Jazzy:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to agv_bringup --symlink-install
source install/setup.bash
colcon test --packages-select agv_controller agv_mujoco_bridge --event-handlers console_direct+
colcon test-result --verbose
```

Launch velocity, chưa kiểm chứng B43 trên Ubuntu:

```bash
ros2 launch agv_bringup phase05.launch.py actuator_mode:=velocity \
  model_path:="$(realpath ../../Simulation/MuJoCo/models/world.xml)" headless:=true
```

Torque yêu cầu gain và giới hạn hợp lệ trong `agv_controller/config/pid.yaml`; hiện các giá trị là `null` và controller từ chối khởi động. Sau khi có cấu hình thử nghiệm được xác nhận:

```bash
ros2 launch agv_bringup phase05.launch.py actuator_mode:=torque \
  model_path:="$(realpath ../../Simulation/MuJoCo/models/world_torque.xml)" \
  headless:=true use_sim_time:=true
```

Launch torque yêu cầu world include trực tiếp `robot_torque.xml`, tạo bridge, kinematics và motor controller; velocity chỉ có hai node đầu. Không chạy bridge hoặc publisher `/clock` thứ hai; launch không ngăn tiến trình bên ngoài. Kiểm tra topic, mode, QoS và giới hạn trước khi phát lệnh. ±1 N·m là giả định mô phỏng, không phải thông số động cơ thật. Zero torque không giữ robot đứng yên. E-stop dùng `/motor_controller/emergency_stop` (`SetBool`), nhả rồi gọi `/motor_controller/reset` (`Trigger`); vẫn cần lệnh và encoder mới. Đánh giá theo [TEST_PLAN.md](../AI/TEST_PLAN.md).

`Tests/Results/` chứa `Logs/`, `CSV/`, `Plots/` từ khung ban đầu; `Tests/CSV/` và `Tests/Plots/` cũng tồn tại theo sơ đồ cập nhật. Chưa chọn vị trí lưu chuẩn; cần thống nhất trước khi xuất dữ liệu.

