# Kế hoạch kiểm thử

Bản dự thảo, chưa có test được chạy trong phiên này. Mỗi kết quả cần kèm phương pháp, phiên bản, thời gian, cấu hình và bằng chứng; ngưỡng chính thức cần người dùng xác nhận.

| ID | Cấp | Trường hợp dự kiến | Tiêu chí / bằng chứng |
|---|---|---|---|
| ENV-01 | Môi trường | ROS 2 và MuJoCo; cùng interpreter nếu dùng bridge Python | Ghi phiên bản, đường dẫn và import |
| KIN-01 | Unit | Zero, tiến, ngang, quay, tổ hợp; thuận sau nghịch | Đúng dấu, sai số số học trong dung sai được xác định |
| CTRL-01 | Unit | PID, bão hòa, anti-windup, reset, dt và yaw qua ±π | Đầu ra hữu hạn và đúng đặc tả; dung sai TBD |
| INT-01 | Integration | Bridge, topic, frame, QoS, timeout, clock, reset | Giao tiếp phù hợp và dừng theo thiết kế |
| SIM-01 | Simulation | Joint, actuator, tiếp xúc Mecanum | Kiểm tra chiều, giới hạn và giả định |
| ODO-01 | Simulation | Odometry và ground truth | Cùng frame/thời gian; ngưỡng TBD |
| TRAJ-01 | Trajectory | Điểm đặt, thẳng, vuông fixed yaw; sau đó chữ nhật, L, tam giác | Tham chiếu theo thời gian; ngưỡng TBD |
| SAFE-01 | Integration | Mất lệnh/phản hồi, dừng và reset | Actuator chuyển về trạng thái dừng theo thiết kế |
| REP-01 | Evaluation | Lặp lại thử nghiệm cùng cấu hình | Lưu phiên bản, seed nếu có, dữ liệu và biến thiên |

Tại thời điểm đồng bộ, `e_i = sqrt((x_ref-x)^2 + (y_ref-y)^2)` và `RMSE = sqrt(mean(e_i^2))`. Ghi sai số cực đại, sai số đích, yaw đã wrap, sai số odometry và điều kiện thử. Xác định thời điểm kết thúc, số lần lặp, xử lý mẫu thiếu và ngưỡng trước đánh giá.

Tài liệu hiện có đề xuất vận tốc 0,3 m/s, sai số đích ≤ 10 mm, yaw ≤ 0,5° và RMSE ≤ 20 mm; chưa là tiêu chí nghiệm thu chính thức. Chưa có log, CSV hay đồ thị được xác minh; nơi lưu chuẩn còn cần thống nhất.

## Tổng kết Phase 03 theo báo cáo người dùng

Build 7 package thành công; bridge nhận lệnh và truyền cảm biến; bốn bánh 3 rad/s làm robot tiến khoảng 660.65 mm và tự dừng khi ngừng gửi lệnh. Encoder trung bình 99.134 Hz, IMU 99.686 Hz, ground truth 49.970 Hz và `/clock` 499.768 Hz; người dùng ghi nhận khoảng cách encoder tối đa 107 ms và một message IMU bị mất. Khởi động bridge không cần `--prefix` và không thấy lỗi Python. Đây là kết quả báo cáo, chưa kiểm tra lại trong phiên này; chưa có đường dẫn log, thời gian, phiên bản mã nguồn, cách đo và điều kiện tải. Không quy đổi tần số trung bình thành PASS cho jitter hay mức mất dữ liệu.

- **INT-01 — PARTIAL:** xác nhận lại `ros2 node list`, `ros2 node info`, `ros2 topic list -t`, `ros2 topic info -v` và dữ liệu sau sửa Python; kiểm tra frame, QoS, clock, timestamp, tốc độ, NaN/Inf, bão hòa và shutdown. Reset service chưa thấy trong mã; không đánh dấu đạt.
- **SAFE-01 — PARTIAL:** đã quan sát tự dừng; chưa đo chính xác 0.5 s. Ghi thời điểm bridge nhận lệnh cuối và thời điểm setpoint actuator trở về 0 bằng cùng monotonic clock, đo nhiều lần kể cả khi có tải. Đo riêng thời gian robot dừng vật lý; phân biệt độ trễ callback/hàng đợi và trễ do vòng mô phỏng.
- **JITTER-01 — TODO:** ghi thời gian nhận wall clock và timestamp mô phỏng, tổng số mẫu, khoảng thời gian, QoS, tải hệ thống, phân bố khoảng cách và số mẫu thiếu; so sánh timestamp phát/nhận khi có thể. Xác định nguyên nhân 107 ms và một mẫu IMU mất, không tự suy ra do DDS, VM hay bridge.
- **POSE-01 — TODO:** ghi frame, trạng thái ban đầu, thời điểm và phương pháp tính độ lệch 20.5 mm; so sánh phép thử trôi 60 s riêng biệt.
- **KIN-01 — PARTIAL:** test toán FK/IK và dữ liệu sai đã được người dùng báo cáo PASS; kiểm thử độc lập dấu bánh và chuyển động trong mô hình còn cần xác nhận. Ngưỡng và dung sai cho phần còn lại phải được xác định trước khi kết luận.

Phase 03 vẫn PARTIAL. Cần lưu evidence, điều kiện, tiêu chí và kết quả cho từng bài kiểm thử trước khi nghiệm thu; chưa có bằng chứng cho tất cả các hạng mục trong DoD.

## Tổng kết Phase 04 và kế hoạch Phase 05

Người dùng xác nhận trên Ubuntu ROS 2 Jazzy: build `agv_description` và `agv_kinematics` thành công; YAML cài đúng; CTest 5/5 PASS; colcon test-result 6 tests, 0 errors, 0 failures, 0 skipped. Các nhóm IK, FK, Node Logic, Geometry YAML và ROS 2 Node Integration PASS; node từ chối `cmd_vel` và joint velocity không hợp lệ, executable và launch tồn tại. Đây là hai cách đếm kết quả kiểm thử, không suy ra 11 test độc lập. Chưa kiểm tra log, revision, cấu hình hoặc chạy lại trong phiên này.

**B35/B36: PARTIAL — chưa đủ số liệu thực tế để nghiệm thu.** Chưa có nội dung test gốc, phương pháp, ngưỡng và kết quả chi tiết trong yêu cầu tổng kết; không gán PASS hoặc tự đặt nội dung cho hai mã này. Các test phần mềm đã báo cáo không chứng minh hướng, độ trượt hoặc độ chính xác động học trong mô phỏng/robot thật. `KIN-01` vẫn PARTIAL: các kiểm thử toán và node đã báo cáo PASS, xác minh độc lập dấu/tiếp xúc và điều kiện còn lại chưa xác nhận.

Phase 05 — kế hoạch chưa thực hiện:

- **PID-UNIT:** từng bánh; `dt` hợp lệ/không hợp lệ, reset, giới hạn torque, bão hòa, anti-windup, đạo hàm và nhiễu; kiểm tra độc lập không dùng ground truth.
- **PID-ACTUATOR:** xác nhận gear, dấu, đơn vị, `ctrlrange`, `forcerange`, và chỉ một actuator/source trên mỗi bánh; thử từng bánh, lệnh zero torque, dừng và hồi quy velocity mode.
- **PID-RESPONSE:** đo tốc độ đặt/thực tế, torque, thời gian xác lập, độ quá điều chỉnh, sai số và bão hòa với bước, đảo chiều, tải và các lần lặp; ngưỡng TBD, không tự điều chỉnh vật lý.
- **PID-SAFETY:** mất lệnh, mất/già encoder, publisher chết, pause `/clock`, reset/quay lùi thời gian, đổi mode và dừng; xác minh watchdog wall clock, `dt` simulation time và tính toàn vẹn trạng thái PID. Zero torque không tự chứng minh robot đã dừng.

Lưu lệnh, logs/CSV, timestamp, revision, cấu hình actuator/gear, thời gian, điều kiện thử và ngưỡng; các mục PID trên đều TODO, không phải PASS.

### B38 — Ma trận kiểm chứng thiết kế PID (tất cả TODO)

- **PID-UNIT-01:** bốn instance độc lập, sai số dương/âm, `dt` không hợp lệ, NaN/Inf, khởi tạo/đặt lại, derivative-on-measurement tại bước setpoint và nhiễu; kiểm tra đơn vị P/I/D.
- **PID-AW-01:** bão hòa trên/dưới, conditional integration không đẩy sâu, tích phân được tháo khi sai số đảo chiều, integral reset khi fault/stop; thử wheel lock theo tín hiệu fault được định nghĩa, không suy ra khóa chỉ từ tốc độ.
- **PID-TIME-01:** encoder timestamp lặp/lùi/tương lai, quá hạn, out-of-order, mất mẫu, reset `/clock`, pause/clock đứng; không cộng tích phân hai lần cho sample, không lấy hiệu giữa steady và sim time. Ghi actual `dt` và so sánh tần số 100/500 Hz, không giả định lockstep.
- **PID-SAFE-01:** timeout lệnh và encoder theo steady clock, mất node PID, lệnh cũ/replay, command zero được phát lặp khi mất `/cmd_vel`, callback/executor/bridge bị trễ, mode sai, torque NaN/Inf; chứng minh reset và ngắt tác động theo mode, đo thời gian thực tế. Zero torque không được đánh đồng robot đã dừng; thử tái enable chỉ sau điều kiện rearm được chốt.
- **PID-MODE-01:** cấu hình velocity đối chứng và cấu hình torque riêng, xác minh actuator/transmission/gear, `ctrlrange`, `forcerange`, dấu và đơn vị; velocity servo và torque motor không cùng tác động, bridge torque mode không nhận speed trực tiếp; chỉ một nguồn điều khiển. Không đưa torque mode vào chạy khi giới hạn còn TBD.
- **PID-RESP-01:** thử đơn bánh rồi bốn bánh với step, đảo chiều, tải và nhiễu; ghi setpoint, encoder, torque, bão hòa, thời gian, thông số, lặp lại, regression velocity mode. Ngưỡng, giới hạn, PID gain và số lần thử TBD.

Thời gian lệnh/phản hồi lấy từ simulation time hoặc steady clock đúng mục đích, ghi cả hai để phân tích. Các trường hợp trên là kế hoạch, chưa khẳng định cơ chế tương ứng đã tồn tại hoặc test đã chạy. B35/B36 vẫn chưa nghiệm thu.

**B40 — PARTIAL:** `test_pid_controller.cpp` đã được biên dịch và chạy thành công độc lập với g++ trên Windows: P/I/D, first sample, derivative kick/filter, reset, output/integral saturation, anti-windup và unwind, `dt` biến thiên/sai/quá lớn, NaN/Inf/tràn, setters và hai instance độc lập. Chưa chạy build/CTest ROS 2 trên Ubuntu; test độc lập không chứng minh bốn vòng tích hợp, watchdog, node hoặc actuator. Các hạng mục PID-ACTUATOR, PID-RESPONSE và PID-SAFETY vẫn TODO.

**B41 — PARTIAL:** `test_wheel_pid_manager.cpp` và hồi quy `test_pid_controller.cpp` đã chạy thành công độc lập bằng g++ Windows. Test gồm zero, setpoint đồng nhất/khác nhau, giới hạn tốc độ đồng tỷ lệ, sai số/P/I/torque, giới hạn và anti-windup riêng, reset một/toàn bộ, NaN/Inf, `dt`, timestamp cũ/lặp, lỗi từng bánh và rollback toàn bộ, emergency latch/rearm và epoch mới có kiểm soát. `test_wheel_pid_config.cpp` và việc cài YAML chưa chạy trên Ubuntu; ROS node, watchdog và E-stop đầu-cuối chưa được kiểm thử. PID-ACTUATOR, PID-RESPONSE và PID-SAFETY đầu-cuối vẫn TODO.

**B42 — PARTIAL:** `test_motor_control_logic.cpp` đã chạy độc lập thành công bằng g++ Windows: khởi động, thứ tự/giới hạn torque, duplicate, hai watchdog, NaN/Inf, timestamp lùi, reset và E-stop. Đã viết launch test ROS dùng gain giả lập để kiểm tra topic, diagnostics, dữ liệu sai và service; chưa chạy trên Ubuntu. Cần bổ sung kết quả runtime và đo watchdog, jitter encoder (đã từng tới 107 ms, lớn hơn mặc định 100 ms), QoS, clock pause/reset, message cũ sau reset và receiver-side timeout trước nghiệm thu. Các giá trị test không phải gain được tuning.

**B43 — PARTIAL:** bốn test `test_actuator_contract.py` đã chạy với MuJoCo 4.0.1/Python 3.12 trên Windows: load hai world, mismatch mode, tên joint, gear giả lập, saturation, NaN/Inf, torque zero/±0.25 tới `actuator_force` và `qfrc_actuator`. Script `test_torque_actuator.py` chạy thành công trên Windows: kiểm tra bốn bánh, bão hòa, chiều quay ± và 1 s zero. `test_bridge_ros_integration.py` đã viết cho topic mode, clock, mismatch, invalid và watchdog; bốn test ROS bị skip vì thiếu rclpy. Chưa có kết quả launch ba node, shutdown, encoder timeout, QoS hay hiệu năng Ubuntu; cần đo thực tế, không suy ra nghiệm thu PID hoặc B35/B36.

### B39 — Kiểm tra torque model

Trạng thái: **PARTIAL**. Kiểm tra tĩnh đã so sánh XML của hai robot sau khi bỏ actuator và world sau khi chuẩn hóa include: phần còn lại giống nhau; bốn motor gear 1, joint giữ nguyên, 37 joint theo XML gồm freejoint, 12 sensor, timestep 0.002 s. Đây chưa phải kiểm thử MuJoCo runtime.

Trên Ubuntu trong môi trường Python có MuJoCo 4.0.1 và NumPy, chạy `python3 Program/Simulation/MuJoCo/scripts/test_torque_actuator.py` từ gốc dự án. Script dự kiến load cả hai world; kiểm tra số lượng, transmission, gear, ctrlrange, forcerange, `actuator_force` và `qfrc_actuator` khi zero, ±0.25 và ±2 N·m; kiểm tra từng bánh bằng các mẫu mô men âm/zero/dương từ cùng trạng thái reset; so sánh chuyển động, kiểm tra hữu hạn và warning trong mô phỏng, từ chối NaN/Inf trước MuJoCo. Thử zero 1 s không phải nghiệm thu drift dài hạn. **Các phép thử runtime này chưa chạy trong phiên B39**, chưa được đánh dấu PASS. Lưu log, version MuJoCo, cấu hình và lỗi nếu có; kiểm tra B35/B36 vẫn riêng.
