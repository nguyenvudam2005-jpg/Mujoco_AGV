# Thông số robot

> V1.0.0-rc.1: phần B39 bên dưới là lịch sử. Bridge hiện hỗ trợ torque mode và master DEMO dùng `world_torque.xml`; kết luận lịch sử rằng bridge chỉ hiểu velocity không còn đúng. Model tải trên Windows với MuJoCo 4.0.1 có tổng khối lượng mô phỏng 7 kg, base 5 kg; không phải phép đo robot thật.

Tổng hợp từ tài liệu hiện có; cần nguồn đo hoặc xác nhận trước khi dùng làm cấu hình chính thức.

| Thông số | Giá trị | Trạng thái |
|---|---|---|
| Loại, số bánh | Mecanum, 4 bánh | Theo tài liệu dự án |
| Chiều dài khung | 420 mm | Người dùng xác nhận ngày 2026-11-30 |
| Chiều rộng khung | 394 mm | Người dùng xác nhận ngày 2026-11-30 |
| Đường kính bánh | 100 mm | Theo tài liệu dự án |
| Bán kính bánh | 50 mm | Suy ra từ đường kính |
| Chuyển động phẳng | x, y, yaw | Mục tiêu thiết kế |
| Động cơ Planet 30 W × 4 | Tham khảo | Chưa xác nhận |

Người dùng xác nhận kích thước khung 420 × 394 mm, giải quyết sự mâu thuẫn trước đây. Nửa chiều dài và chiều rộng khung lần lượt là 210 mm và 197 mm; các giá trị này không mặc định là nửa khoảng cách tâm bánh.

Đối chiếu B30 với `Program/Simulation/MuJoCo/models/robot.xml`, các tâm joint bánh theo `base_link`, đơn vị m:

| Bánh | X | Y | Z |
|---|---:|---:|---:|
| FL | 0.162346 | 0.169955 | 0 |
| FR | 0.162346 | -0.169945 | 0 |
| RL | -0.168000 | 0.169955 | 0 |
| RR | -0.168000 | -0.169945 | 0 |

Khoảng cách tâm bánh dọc 0.330346 m, ngang 0.339900 m; `a = 0.165173 m`, `b = 0.169950 m`. Trung điểm bốn tâm tại **(-0.002827, +0.000005, 0) m** so với gốc `base_link`. Đây là độ lệch hình học trong mô hình, không phải phép đo sai lệch vị trí ban đầu 20.5 mm.

MJCF mô tả bán kính ngoài danh nghĩa 0.050 m, con lăn góc 45° với hai hướng xen kẽ, trục dương bốn joint `(0, 1, 0)` và giới hạn điều khiển từng velocity actuator ±20 rad/s; các thông số tiếp xúc và giới hạn là giả định nguyên mẫu, chưa xác nhận với robot thật. Hướng chuyển động thực và quy ước dấu động học cần kiểm thử độc lập.

Nguồn cấu hình hình học cho phía ROS là `Program/ROS2/ros2_ws/src/agv_description/config/robot.yaml`; `a` và `b` được suy ra từ khoảng cách, không lưu bản thứ hai. MJCF vẫn chứa bản hình học vật lý riêng và chưa được tự động đồng bộ với YAML; phải kiểm tra nhất quán khi thay đổi. B31 bổ sung bộ nạp YAML, chưa kiểm thử bộ nạp trên Ubuntu.

Còn thiếu hoặc cần xác minh so với robot thật: chiều cao, chiều rộng bánh, khoảng sáng gầm, khối lượng, trọng tâm, quán tính, ma sát, cản, tỷ số truyền, tốc độ và mô men động cơ, encoder và IMU. Không lấy nửa kích thước khung thay khoảng cách tâm bánh.

## B39 — Actuator mô phỏng torque

`robot.xml`/`world.xml` gốc vẫn dùng 4 velocity actuator `motor_fl/fr/rl/rr`: `kv=0.3`, `ctrlrange=[-20,20]` rad/s là giới hạn setpoint tốc độ, `forcerange=[-1,1]` là giới hạn lực actuator mô phỏng giả định. Không có `gear` tường minh hoặc default override trong các XML này; tài liệu MuJoCo quy định mặc định gear đầu tiên là 1, cần kiểm chứng model biên dịch. Bốn wheel joint có `damping=0.001`, `armature=0.00005`; `frictionloss` không khai báo, mặc định MuJoCo là 0 nếu không có default override. Đây là thông số nguyên mẫu, chưa có căn cứ là thông số động cơ hoặc tổn hao thực. Tiếp xúc con lăn có ma sát riêng, không đồng nhất với joint `frictionloss`.

`robot_torque.xml` và `world_torque.xml` là bản thử nghiệm tách biệt: bốn `<motor>` cùng tên và joint, `gear=1`, `ctrlrange=[-1,1]`, `forcerange=[-1,1]`. Với joint hinge, motor direct và gear 1, kỳ vọng lệnh `ctrl` trong khoảng này ánh xạ 1:1 sang mô men joint N·m. **±1 N·m là giả định kiểm thử**: chọn cùng thang lực actuator ±1 hiện có, không suy ra từ ±20 rad/s hay từ động cơ 30 W; chưa xác nhận mô men, tỷ số truyền hoặc torque-speed envelope của robot thật.

Phần ngoài actuator được kiểm tra tĩnh là giống `robot.xml`; timestep world 0.002 s, IMU, sensor, joint và hình học giữ nguyên. Hai file robot là bản sao tách biệt: mỗi khi sửa một bản phải kiểm tra đồng bộ bằng `scripts/test_torque_actuator.py`. Chưa load hoặc kiểm thử động torque model trong phiên B39; xác nhận mapping, giới hạn, dấu và độ ổn định cần chạy script trên Ubuntu. Bridge hiện chỉ hiểu lệnh tốc độ `/wheel/command`: **không dùng bridge hiện tại với world torque**, vì cùng giá trị sẽ mang nghĩa khác và không có cơ chế mode an toàn.
