# B45.31.7 — Động lực học và thử nghiệm động cơ FL cô lập

## Phạm vi

`inspect_motor_dynamics.py` nạp world MuJoCo và báo cáo mass, quán tính chính/hướng, joint, actuator và ma trận khối lượng tại trạng thái ban đầu. `effective_inertia_free_other_dofs_kg_m2 = 1/(M⁻¹)ᵢᵢ` cho phép các DOF khác phản ứng tức thời nhưng **không xét contact**; `joint_mass_matrix_diagonal_kg_m2 = Mᵢᵢ` tương ứng giữ cố định các DOF còn lại. Các giá trị phụ thuộc trạng thái và điều kiện ràng buộc. Giới hạn controller được đọc từ YAML nguồn; ctrlrange/forcerange đến từ actuator đã compile.

Cực rời rạc là phép xấp xỉ tuyến tính một DOF với damping wheel, zero-order hold lý tưởng, dt PID 10 ms, không bão hòa, không trễ và không có contact; không mô tả đầy đủ hệ coupled, damping con lăn hoặc PI anti-windup. Đây không phải chứng nhận ổn định toàn hệ.

`test_isolated_motor.py` trích body FL cùng hub, tám con lăn, các hinge và motor nguyên gốc từ `robot_torque.xml` vào model MuJoCo trong bộ nhớ. Gốc wheel được cố định tại world, không có chassis hay sàn; collision bị tắt trên bản sao. Trọng lực, integrator và timestep giữ theo world gốc. Script kiểm tra ma trận khối lượng của các DOF FL khi chassis cố định, mass/inertia, axis, damping, armature, frictionloss và thông số actuator so với model gốc trước khi chạy. Quán tính hiệu dụng cô lập khác kết quả world tự do vì điều kiện cố định chassis khác nhau.

Script biên dịch `isolated_pid_shim.cpp` cùng chính `agv_controller/src/pid_controller.cpp` bằng g++, rồi gọi lớp `PIDController` qua C ABI. Tham số giới hạn đầu ra/tích phân ±0,2 N·m, filter 0, max dt 0,05 s theo cấu hình nguồn. Mẫu encoder đầu tiên chỉ khởi tạo thời điểm; PID cập nhật sau mỗi 10 ms, torque giữ giữa các bước vật lý 2 ms. Không có ROS, watchdog, hàng đợi, trễ truyền, va chạm hoặc tải sàn. Đây là kiểm thử động lực học một bánh, không đánh giá end-to-end.

## Chạy trên Ubuntu

Từ thư mục gốc dự án, dùng môi trường Python có sẵn `mujoco`, `numpy`, `matplotlib`, `yaml` và trình biên dịch `g++`:

```bash
python3 -c 'import mujoco,numpy,matplotlib,yaml; print("MuJoCo", mujoco.__version__)'
g++ --version
python3 Program/Simulation/MuJoCo/scripts/inspect_motor_dynamics.py
python3 Program/Simulation/MuJoCo/scripts/test_isolated_motor.py \
  --output-dir Tests/Results/b45_31_7_ubuntu --duration 10
python3 -m pytest -q Tests/Unit/test_isolated_motor_experiment.py
```

Thư mục output phải chưa tồn tại. Có thể truyền `--output Tests/Results/model_inspection.json` cho inspector; file cũng phải chưa tồn tại. `--world`, `--robot`, `--pid-config` và `--compiler` cho phép chọn tài nguyên/môi trường; nếu đổi nguồn world/robot, kiểm tra copy sẽ dừng khi thông số động lực học không tương thích. Các script không sửa model hoặc YAML nguồn.

## Định nghĩa kết quả

Mỗi case có CSV 500 Hz theo thời gian mô phỏng, gồm setpoint, tốc độ, torque và P/I/D; `pid_updated=1` đánh dấu update 100 Hz. `summary.json`, `response.png`, `spectrum.png` và bốn CSV được lưu ở output. Mean, RMSE so với 3 rad/s, standard deviation và FFT dùng nửa sau lượt chạy; không lọc dữ liệu. FFT loại DC, dùng cửa sổ Hann; `null` nghĩa là không có đỉnh khác 0 đáng kể. Overshoot lấy cực đại toàn lượt so với setpoint. Settling time là thời điểm đầu tiên sau lần cuối ra ngoài dải ±2% setpoint mà tín hiệu còn ở trong dải đến hết lượt; `null` nếu chưa vào dải trong thời gian thử. Đây là quy ước phân tích, không phải ngưỡng nghiệm thu. Tỷ lệ saturation tính trên số lần PID update của toàn lượt.

`Tests/Results/b45_31_7_isolated_final` là kết quả 10 s trên Windows, MuJoCo 4.0.1; không thay thế việc chạy Ubuntu. Nếu cần đánh giá độ trễ encoder/bridge hay tương tác bốn bánh, phải dùng bài thử ROS và contact B45.20; không dùng kết quả cô lập làm đại diện cho chúng.

## B45.34 — Ma trận gain và trễ mẫu

Có thể thay ma trận mặc định bằng các đối số `--case NAME:KP:KI` lặp lại; Kd giữ bằng 0. `--delay-samples 1` thêm trễ nhân tạo chính xác một chu kỳ 10 ms vào đường torque. CSV có `pid_output_torque_nm` (output mới) và `command_torque_nm` (torque đã được áp dụng); điều này không đo hay tái tạo jitter thực ROS.

```bash
python3 Program/Simulation/MuJoCo/scripts/analyze_isolated_stability.py
python3 Program/Simulation/MuJoCo/scripts/test_isolated_motor.py \
  --output-dir Tests/Results/b45_34_ubuntu --case PI4:0.05:0.05 \
  --case PI5:0.075:0.05 --case PI6:0.1:0.05 --case PI7:0.1:0.025
python3 Program/Simulation/MuJoCo/scripts/test_isolated_motor.py \
  --output-dir Tests/Results/b45_34_delay_ubuntu --delay-samples 1 \
  --case PI4:0.05:0.05 --case PI5:0.075:0.05 \
  --case PI6:0.1:0.05 --case PI7:0.1:0.025
```

Inspector ổn định mới dùng `mjd_transitionFD` sai phân trung tâm trên chính bước `mj_step` của FL cô lập, tại trạng thái đứng yên không contact. Ma trận 10 ms được tạo từ năm bước 2 ms với torque không đổi, bao gồm integrator `implicitfast`, damping và các DOF con lăn; mô hình PI tuyến tính chưa bão hòa và xét riêng trễ actuator 0 hoặc 1 chu kỳ. Các mode vị trí quay tự do trung hòa có cực 1, do đó không kết luận trạng thái vị trí quay là ổn định tiệm cận. Đây là tuyến tính hóa cục bộ quanh vận tốc 0, không chứng minh ổn định ở 3 rad/s, có contact hoặc trễ thay đổi.

Kết quả Windows MuJoCo 4.0.1: ngưỡng Kp đầu tiên gần 0,12076 cho P và 0,12051 cho Ki=0,05 khi không trễ; với một chu kỳ trễ lần lượt gần 0,06090 và 0,06041. Thử phi tuyến không trễ PI4–PI7 hội tụ trong mô hình cô lập; thêm trễ một chu kỳ tạo dao động lớn ở PI5–PI7. PI4 vẫn hội tụ nhưng overshoot khoảng 78,26% với bước 3 rad/s. Xem `Tests/Results/b45_34_stability.json`, `b45_34_pi4_pi7/summary.json`, `b45_34_delay1/summary.json`; chưa chạy lại B45.34 trên Ubuntu. Đỉnh 0,2 Hz ở một số FFT là bin đầu của cửa sổ 5 s và có thể phản ánh sai số quá độ chậm, không chứng minh một dao động tuần hoàn 0,2 Hz.
