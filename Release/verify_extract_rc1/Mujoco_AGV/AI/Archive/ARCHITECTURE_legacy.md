# ARCHITECTURE.md — AGV Trajectory Tracking

> Người dùng xác nhận ngày 2026-11-30: khung dài 420 mm, rộng 394 mm. Khoảng cách tâm bánh vẫn chưa xác định; xem [ROBOT_SPEC.md](../Docs/ROBOT_SPEC.md).

**Version:** 1.0  
**Project:** AGV_Trajectory_Tracking  
**Platform:** Ubuntu — ROS 2 Jazzy — MuJoCo  
**Architecture:** Modular — Closed-loop Control  
**Status:** Proposed Architecture

---

## 01. ARCHITECTURE OVERVIEW — KIẾN TRÚC TỔNG QUAN

Hệ thống được xây dựng theo kiến trúc module, phân tách thuật toán điều khiển, giao tiếp dữ liệu và mô phỏng vật lý.

Các thành phần chính:

1. Trajectory Generator — Sinh quỹ đạo.
2. Position Controller — Điều khiển vị trí và góc.
3. Mecanum Kinematics — Động học robot.
4. Motor Controller — Điều khiển tốc độ bánh.
5. MuJoCo Bridge — Giao tiếp ROS 2 và MuJoCo.
6. MuJoCo Physics — Mô phỏng vật lý.
7. Sensor System — Encoder và IMU.
8. Odometry — Ước lượng trạng thái.
9. Evaluation — Thu thập và đánh giá kết quả.

Hệ thống sử dụng điều khiển vòng kín, trong đó dữ liệu cảm biến được phản hồi về bộ điều khiển để hiệu chỉnh sai số.

Thông số và phạm vi dự án được quản lý trong AI/PROJECT.md.

---

## 02. SYSTEM STRUCTURE — CẤU TRÚC HỆ THỐNG

```text
AGV SYSTEM
│
├── Application Layer
│   ├── Trajectory Generator
│   └── System Management
│
├── Control Layer
│   ├── Position PID
│   ├── Yaw PID
│   ├── Mecanum Kinematics
│   └── Motor PID x4
│
├── Communication Layer
│   ├── ROS 2 Topics
│   ├── ROS Parameters
│   ├── ROS Services
│   └── MuJoCo Bridge
│
├── Simulation Layer
│   ├── Robot Model
│   ├── Actuators
│   ├── Physics Engine
│   └── Environment
│
├── Feedback Layer
│   ├── Encoder x4
│   ├── IMU
│   └── Odometry
│
└── Evaluation Layer
    ├── Ground Truth
    ├── Data Logging
    ├── Error Analysis
    └── Visualization
```

### Nguyên tắc phân tầng

- Application Layer quản lý nhiệm vụ và quỹ đạo.
- Control Layer thực hiện thuật toán điều khiển.
- Communication Layer truyền nhận dữ liệu.
- Simulation Layer thực thi mô phỏng vật lý.
- Feedback Layer cung cấp trạng thái phản hồi.
- Evaluation Layer đánh giá chất lượng hệ thống.

Không để một module đảm nhiệm quá nhiều trách nhiệm không liên quan.

---

## 03. PROJECT STRUCTURE — TỔ CHỨC MÃ NGUỒN

```text
Program/
├── Firmware/                      # Dự phòng
├── ROS2/
│   └── ros2_ws/
│       └── src/
│           ├── agv_description/
│           ├── agv_kinematics/
│           ├── agv_controller/
│           ├── agv_trajectory/
│           ├── agv_odometry/
│           ├── agv_mujoco_bridge/
│           └── agv_bringup/
│
└── Simulation/
    └── MuJoCo/
        ├── models/
        │   ├── robot.xml
        │   ├── environment.xml
        │   └── world.xml
        ├── scenes/
        ├── meshes/
        └── scripts/
            ├── generate_model.py
            ├── run_simulation.py
            └── parse_logs.py
```

Cấu trúc tổng thể của repository được quy định trong AGENTS.md.

Không tạo lại Hardware/.

Không triển khai Firmware trong giai đoạn mô phỏng hiện tại.

Các package và file trên là kiến trúc mục tiêu, không mặc định đã tồn tại hoặc có thể build.

---

## 04. ROS 2 PACKAGES — TRÁCH NHIỆM CÁC PACKAGE

### 4.1. agv_description

Quản lý mô tả và thông số robot:

- Kích thước khung 420 × 394 mm.
- Bánh Mecanum Ø100 mm.
- Vị trí tâm bánh.
- Thông số hình học.
- URDF/Xacro khi cần.
- Các frame và tài nguyên mô tả robot.

Cấu hình hình học phải nhất quán với mô hình MJCF.

Không nhầm kích thước khung với khoảng cách tâm bánh.

### 4.2. agv_kinematics

B33 bổ sung `agv_kinematics_node` C++ tách khỏi thư viện FK/IK: `/cmd_vel` → IK → `/wheel/command`; `/joint_states` → FK → `/kinematics/twist`. Node lấy geometry từ YAML `agv_description`, dùng wall timer và steady timeout độc lập `/clock`; `use_sim_time` được hỗ trợ, timestamp twist sao chép từ encoder. QoS và giới hạn xem [ROS2_TOPICS.md](../Docs/ROS2_TOPICS.md). Người dùng xác nhận build và ROS Node Integration Test PASS trên Ubuntu; chưa chạy lại trong phiên tổng kết B37.

Thực hiện:

- Động học thuận Mecanum.
- Động học nghịch Mecanum.
- Biến đổi hệ tọa độ.
- Giới hạn tốc độ bánh.
- Chuẩn hóa và kiểm tra đơn vị.

Đầu vào động học nghịch:

- Vx, Vy, Wz.

Đầu ra:

- W_FL, W_FR, W_RL, W_RR.

Động học thuận thực hiện phép chuyển đổi ngược lại.

Module toán học phải có khả năng kiểm thử độc lập, không phụ thuộc trực tiếp vào MuJoCo.

### 4.3. agv_controller

Quản lý thuật toán điều khiển:

- PID tốc độ bốn bánh.
- PID vị trí X và Y.
- PID góc yaw.
- Điều khiển bám quỹ đạo.
- Giới hạn vận tốc và gia tốc.
- Giới hạn đầu ra.
- Anti-windup.
- Timeout.
- Điều kiện dừng.

Không chứa mô hình vật lý hoặc chức năng sinh quỹ đạo.

### 4.4. agv_trajectory

Quản lý:

- Waypoint.
- Quỹ đạo tham chiếu.
- Vận tốc tham chiếu.
- Góc hướng tham chiếu.
- Quy luật thời gian.
- Chuyển tiếp giữa các đoạn.

Các dạng quỹ đạo:

- Đường thẳng.
- Hình vuông.
- Hình chữ nhật.
- Hình chữ L.
- Hình tam giác.

Không trực tiếp điều khiển actuator.

### 4.5. agv_odometry

Thực hiện:

- Tiếp nhận encoder và IMU.
- Tính động học thuận.
- Ước lượng vận tốc.
- Tích phân vị trí và góc hướng.
- Xuất Odometry.
- Quản lý timestamp và frame.
- Reset trạng thái ước lượng.

Sử dụng thuật toán động học từ agv_kinematics, không viết lại công thức độc lập.

### 4.6. agv_mujoco_bridge

Là cầu nối chính giữa ROS 2 và MuJoCo.

Nhiệm vụ:

- Load mô hình MJCF.
- Khởi tạo MjModel và MjData.
- Nhận lệnh điều khiển.
- Ánh xạ lệnh sang actuator.
- Thực hiện bước mô phỏng.
- Đọc joint và sensor.
- Publish encoder, IMU và Ground Truth.
- Publish thời gian mô phỏng.
- Quản lý Viewer, reset và dừng hệ thống.

Không chứa PID, động học hoặc thuật toán bám quỹ đạo của các package khác.

### 4.7. agv_bringup

Quản lý:

- Launch file.
- ROS Parameters.
- Cấu hình hệ thống.
- Đường dẫn mô hình.
- Khởi động các node.
- Chế độ mô phỏng.
- Lựa chọn quỹ đạo.
- Điều phối quá trình khởi động và tắt hệ thống.

Không chứa thuật toán điều khiển chính.

---

## 05. ROS 2 NODES — KIẾN TRÚC NODE

Danh sách node dự kiến:

| Node | Package | Chức năng |
|---|---|---|
| trajectory_node | agv_trajectory | Sinh quỹ đạo |
| position_controller_node | agv_controller | PID X, Y, yaw |
| mecanum_node | agv_kinematics | Chuyển vận tốc robot thành tốc độ bánh |
| motor_controller_node | agv_controller | PID tốc độ bốn bánh |
| odometry_node | agv_odometry | Ước lượng trạng thái |
| mujoco_bridge_node | agv_mujoco_bridge | Mô phỏng và giao tiếp |
| evaluation_node | Package phù hợp | Thu thập và đánh giá dữ liệu |

Không bắt buộc mỗi module toán học phải là một node ROS 2.

Có thể sử dụng thư viện hoặc class độc lập trong cùng process nếu không cần truyền dữ liệu qua Topic.

Kiến trúc node chỉ được tách thêm khi có lợi ích rõ ràng về khả năng kiểm thử, tái sử dụng hoặc tổ chức hệ thống.

---

## 06. DATA FLOW — LUỒNG DỮ LIỆU

### 6.1. Luồng điều khiển chính

```text
Trajectory Generator
        │
        │ Xref, Yref, Yaw_ref
        ▼
Position / Yaw Controller
        │
        │ Vx, Vy, Wz
        ▼
Mecanum Inverse Kinematics
        │
        │ Wheel Speed Reference
        ▼
Motor PID x4
        │
        │ Actuator Commands
        ▼
MuJoCo Bridge
        │
        ▼
MuJoCo Physics
        │
        ├── Encoder Feedback
        ├── IMU Feedback
        └── Ground Truth
```

### 6.2. Vòng phản hồi tốc độ

```text
Wheel Speed Reference
        │
        ▼
Motor PID
        │
        ▼
Actuator / MuJoCo
        │
        ▼
Encoder Feedback
        │
        └──────> Motor PID
```

Mỗi bánh có một bộ điều khiển tốc độ độc lập nếu sử dụng PID tốc độ bên ngoài MuJoCo.

### 6.3. Vòng phản hồi vị trí

```text
Trajectory Reference
        │
        ▼
Position Controller
        │
        ▼
Robot Motion
        │
        ▼
Encoder + IMU
        │
        ▼
Odometry
        │
        └──────> Position Controller
```

### 6.4. Luồng đánh giá

```text
Trajectory Reference ──┐
Ground Truth ──────────┤
Odometry ──────────────┼──> Evaluation
Motor Feedback ────────┤        │
Controller Output ─────┘        ▼
                           CSV / Plots
```

Ground Truth được tách khỏi vòng điều khiển tiêu chuẩn và sử dụng chủ yếu để đánh giá.

Nếu sử dụng Ground Truth trong chế độ kiểm thử riêng bộ điều khiển, phải ghi rõ cấu hình kiểm thử.

---

## 07. ROS 2 COMMUNICATION — GIAO TIẾP ROS 2

### 7.1. Danh sách Topic đề xuất

| Topic | Message dự kiến | Chức năng |
|---|---|---|
| /trajectory/path | nav_msgs/Path | Hiển thị đường tham chiếu |
| /trajectory/reference | geometry_msgs/PoseStamped | Vị trí và góc tham chiếu |
| /trajectory/velocity | geometry_msgs/TwistStamped | Vận tốc tham chiếu |
| /cmd_vel | geometry_msgs/Twist | Vận tốc robot yêu cầu |
| /wheel/reference | sensor_msgs/JointState | Tốc độ bánh đặt |
| /wheel/command | std_msgs/Float64MultiArray | Lệnh actuator |
| /joint_states | sensor_msgs/JointState | Trạng thái các joint |
| /imu/data | sensor_msgs/Imu | Dữ liệu IMU |
| /odom | nav_msgs/Odometry | Trạng thái ước lượng |
| /ground_truth/odom | nav_msgs/Odometry | Trạng thái thực tế mô phỏng |
| /clock | rosgraph_msgs/Clock | Thời gian mô phỏng |
| /tf | tf2_msgs/TFMessage | Transform động |
| /tf_static | tf2_msgs/TFMessage | Transform tĩnh |
| /diagnostics | diagnostic_msgs/DiagnosticArray | Trạng thái hệ thống |

Tên Topic và Message trên là thiết kế đề xuất, chưa phải đặc tả đã xác nhận.

Nếu vị trí và vận tốc tham chiếu được truyền qua hai Topic, phải có cơ chế đồng bộ timestamp. Khi không cần thiết, ưu tiên giao diện đơn giản hơn hoặc dữ liệu thống nhất.

nav_msgs/Path chỉ biểu diễn đường tham chiếu, không mặc định cung cấp đầy đủ quy luật thời gian của Trajectory Tracking.

### 7.2. Quy ước dữ liệu bánh

Thứ tự cố định:

```text
Index 0: FL
Index 1: FR
Index 2: RL
Index 3: RR
```

Đối với JointState, phải ánh xạ theo tên joint và kiểm tra thứ tự dữ liệu.

Đối với Float64MultiArray, phải quy định chính xác thứ tự, đơn vị và ý nghĩa từng phần tử trong Docs/ROS2_TOPICS.md.

Float64MultiArray không có Header. Nếu cần timestamp hoặc định danh lệnh, phải chọn Message phù hợp hơn.

### 7.3. Services dự kiến

| Service | Chức năng |
|---|---|
| /simulation/reset | Reset mô phỏng |
| /simulation/pause | Tạm dừng |
| /trajectory/start | Bắt đầu quỹ đạo |
| /trajectory/stop | Dừng quỹ đạo |
| /odometry/reset | Reset Odometry |
| /controller/reset | Reset PID |

Chỉ triển khai Service khi cần thiết.

Ưu tiên sử dụng std_srvs/Trigger hoặc std_srvs/SetBool nếu đáp ứng yêu cầu.

### 7.4. Quy tắc QoS

- Dữ liệu cảm biến: Ưu tiên dữ liệu mới và độ trễ thấp.
- Lệnh điều khiển: QoS phải tương thích giữa Publisher và Subscriber.
- Dữ liệu trạng thái: Chọn QoS phù hợp với yêu cầu cập nhật.
- Dữ liệu cảm biến và điều khiển phải có cơ chế xử lý quá hạn.
- Không mặc định Reliable luôn tốt hơn Best Effort.

Đặc tả QoS chi tiết được quản lý trong Docs/ROS2_TOPICS.md.

---

## 08. CONTROL ARCHITECTURE — KIẾN TRÚC ĐIỀU KHIỂN

### 8.1. Điều khiển phân tầng

Vòng ngoài:

- PID vị trí X.
- PID vị trí Y.
- PID góc yaw.

Vòng trong:

- PID tốc độ FL.
- PID tốc độ FR.
- PID tốc độ RL.
- PID tốc độ RR.

Vòng ngoài sinh vận tốc robot.

Động học nghịch chuyển vận tốc robot thành tốc độ bánh.

Vòng trong điều khiển tốc độ từng bánh để đáp ứng giá trị đặt.

### 8.2. Bộ điều khiển PID

Mỗi bộ PID cần quản lý:

- Kp, Ki, Kd.
- Setpoint.
- Feedback.
- Error.
- Integral.
- Derivative.
- Output.
- Output Limit.
- Anti-windup.
- Reset.
- dt.

Ưu tiên sử dụng một module PID có khả năng tái sử dụng thay vì viết bảy thuật toán PID trùng nhau.

### 8.3. Động học Mecanum

Thông số đã xác nhận:

- Chassis Length = 0.420 m.
- Chassis Width = 0.394 m.
- Wheel Radius = 0.050 m.

Thông số cần xác định:

- a = Lw/2.
- b = Ww/2.
- Roller orientation.
- Wheel rotation direction.

Không sử dụng trực tiếp chiều dài và chiều rộng khung thay cho khoảng cách tâm bánh.

Ma trận động học chính thức được quản lý trong Docs/KINEMATICS.md sau khi xác nhận quy ước hình học.

### 8.4. Biến đổi hệ tọa độ

Khi vận tốc được tính trong hệ tọa độ tham chiếu:

```text
Vx_body = cos(yaw) × Vx_world
        + sin(yaw) × Vy_world

Vy_body = -sin(yaw) × Vx_world
        + cos(yaw) × Vy_world

Wz_body = Wz_world
```

Sau khi biến đổi, sử dụng vận tốc trong base_link để tính động học nghịch.

### 8.5. Giới hạn điều khiển

Hệ thống phải hỗ trợ:

- Giới hạn Vx, Vy, Wz.
- Giới hạn gia tốc.
- Giới hạn tốc độ từng bánh.
- Giới hạn lực hoặc mô men actuator.
- Timeout lệnh điều khiển.
- Timeout dữ liệu phản hồi.
- Điều kiện dừng tại điểm đích.

Các giới hạn chính thức phải được xác nhận và lưu trong file cấu hình.

---

## 09. MUJOCO ARCHITECTURE — KIẾN TRÚC MÔ PHỎNG

### 9.1. Mô hình MJCF

**robot.xml**

- Khung robot: 420 × 394 mm.
- Bốn bánh Mecanum Ø100 mm.
- Body.
- Joint.
- Geometry.
- Mass.
- Inertia.
- Actuator.
- Sensor.

**environment.xml**

- Mặt sàn.
- Gravity và các thiết lập vật lý liên quan.
- Friction.
- Ánh sáng.
- Camera quan sát.

**world.xml**

- Tổng hợp robot và môi trường.
- Là mô hình đầu vào chính của phiên mô phỏng.

Phải kiểm tra cấu trúc include và tránh khai báo trùng các thành phần MJCF.

### 9.2. Actuator

Có hai phương án triển khai:

**Phương án A — Velocity Actuator**

Sử dụng actuator điều khiển vận tốc của MuJoCo để kiểm tra chuyển động ban đầu.

**Phương án B — Torque Actuator + External PID**

Sử dụng bộ PID tốc độ bên ngoài để tính lệnh mô men điều khiển.

Phương án A phù hợp kiểm chứng động học nhanh.

Phương án B phù hợp nghiên cứu PID tốc độ.

Không sử dụng hai vòng điều khiển tốc độ chồng nhau mà chưa đánh giá tương tác.

### 9.2.1. Phase 05 — Phương án PID tốc độ bốn bánh (đề xuất)

Phase 05 có thư viện `PIDController` B40, bộ điều phối B41 và node B42; node chưa build/test ROS 2 trên Ubuntu. Bốn vòng PID độc lập FL/FR/RL/RR nhận tốc độ đặt và encoder, sinh mô men không dùng ground truth. Tách ROS I/O khỏi thuật toán PID, cấu hình gain và giới hạn theo bánh; gain chưa được chốt.

Luồng đề xuất: kinematics phát **wheel speed reference** (rad/s) → motor PID nhận encoder `joint_states` → phát **wheel torque command** (N·m theo quy ước đã xác minh) → bridge kiểm tra lệnh và cập nhật actuator → physics → encoder. Cần thiết kế topic/message, timestamp, QoS, thứ tự bánh và cơ chế lựa chọn chế độ; ground truth chỉ để đánh giá. Không để node kinematics và PID cùng phát lệnh đến một actuator. Topic `/wheel/command` hiện là lệnh tốc độ rad/s: không đổi ngầm đơn vị của topic đang hoạt động; dùng giao diện torque phân biệt hoặc cơ chế chọn chế độ có kiểm chứng, và sửa bridge/launch tương ứng khi được giao.

Mô hình hiện tại dùng bốn `<velocity>` với `kv=0.3`, `ctrlrange=-20 20` rad/s và `forcerange=-1 1` là giới hạn giả định của mô hình. Theo [MuJoCo XML Reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html), velocity actuator là servo có phản hồi vận tốc; đặt PID tốc độ ngoài lên cùng servo sẽ tạo vòng tốc độ chồng nhau. Phương án đề xuất: thử cấu hình `<motor>` truyền động joint cho lệnh lực/mô men trực tiếp và chỉ một PID ngoài; xác minh `gear`, đơn vị truyền động, chiều dấu, `ctrlrange`, `forcerange` và mô men tại joint trước khi kết luận. Không tự chuyển đổi ±20 rad/s thành giới hạn N·m, cũng không coi ±1 của mô hình hiện tại là đặc tính động cơ thật. `ctrlrange` giới hạn lệnh điều khiển, còn `forcerange` giới hạn lực actuator; ảnh hưởng gear phải được đo/kiểm chứng.

Chuyển đổi phải loại bỏ hoặc vô hiệu velocity servo đang tác động lên cùng bánh, duy trì đường velocity hiện tại cho hồi quy bằng chế độ/cấu hình tách biệt, và xác minh chỉ một nguồn điều khiển đang hoạt động. Bridge hiện giả định `/wheel/command` là setpoint tốc độ và zero nghĩa là zero speed reference; trong torque mode, zero torque có thể để robot trôi, không mặc định là phanh hoặc giữ vị trí. Thiết kế trạng thái dừng an toàn theo mode, giữ watchdog độc lập tại bridge khi controller chết, xử lý mất lệnh/mất encoder, bão hòa, sai dấu, reset và chuyển mode; không dùng nguồn dữ liệu cũ làm phản hồi.

Định thời: bước physics 0.002 s hiện tại; 100 Hz cho PID/encoder chỉ là đề xuất cần đo. PID dùng `dt` từ thời gian mô phỏng/timestamp hợp lệ, không tích phân khi pause, `dt<=0`, thời gian quay lùi hoặc phản hồi quá hạn; reset trạng thái khi reset/chuyển mode. Watchdog mất giao tiếp dùng steady wall clock độc lập `/clock` để tránh mắc kẹt khi mô phỏng ngừng; phân biệt timeout wall với tuổi dữ liệu/tính toán theo simulation time. Có giới hạn đầu ra, anti-windup, derivative phù hợp nhiễu và không để tích phân tăng khi bị khóa hoặc bão hòa.

Thứ tự dự kiến: thống nhất interface/mode/giới hạn; kiểm tra actuator torque từng bánh trong mô phỏng headless; unit test PID và an toàn; thử vòng tốc độ từng bánh trước khi ghép bốn bánh; đo đáp ứng bước, đảo chiều, nhiễu, tải, bão hòa, dừng, mất encoder/lệnh, pause/reset và lặp lại; kiểm thử hồi quy velocity mode. Cần số liệu, ngưỡng và xác nhận phù hợp trước khi nghiệm thu, không chỉnh tham số vật lý để làm đẹp kết quả.

### 9.2.2. B38 — Thiết kế mode, cấu hình và đồng bộ (chưa triển khai)

Hai cấu hình mô hình độc lập: **velocity** giữ nguyên world/robot và bridge hiện tại cho đối chứng; **torque** là phương án mô hình riêng trong tương lai, chỉ có một `<motor>` truyền động mỗi joint và không có velocity servo cùng tác động. Không giả định có thể đổi mode runtime: khởi động theo cấu hình rõ ràng, validate loại actuator/tên joint, transmission, gear, giới hạn, đơn vị và nguồn điều khiển; sai hoặc mơ hồ thì từ chối khởi động, không fallback. Luôn chỉ một chủ sở hữu bước `MjData` và một nguồn tác động mỗi bánh. MuJoCo 4.0.1 cần được kiểm tra trực tiếp; tham khảo [MuJoCo Modeling](https://mujoco.readthedocs.io/en/4.0.0/modeling.html) về actuator shortcut/default. Không sửa hoặc chốt mô hình torque trong B38.

Luồng torque mode đề xuất:

```text
/cmd_vel -> agv_kinematics_node -> /wheel/command [rad/s]
                                         |
/joint_states [encoder rad/s, sim stamp] +-> motor_controller_node (PID x4)
                                                   |
                                                   v
                              /wheel/torque_command [N·m] -> torque bridge -> motor
```

`/wheel/command` tiếp tục là `Float64MultiArray` FL/FR/RL/RR rad/s. `/wheel/torque_command` đề xuất `Float64MultiArray` cùng thứ tự, N·m tại joint sau xác minh mapping `gear`; topic tách biệt giúp không nhầm đơn vị. Trong torque mode bridge phải chỉ chấp nhận torque topic, không ghi trực tiếp `/wheel/command` lên actuator; velocity mode hiện tại chỉ nhận speed. Hai mode không cùng điều khiển MjData. Giao thức/handshake và enforcement chưa tồn tại, cần triển khai và kiểm thử sau; thêm topic không tự đảm bảo loại actuator hay độc quyền publisher. FK vẫn subscribe encoder độc lập.

`PIDController` thuần C++ nhận cấu hình + sample đã xác thực, `update(ref, measured, dt)` trả torque và trạng thái bão hòa, `reset()` xóa trạng thái. `FourWheelSpeedController` sở hữu bốn đối tượng độc lập, ánh xạ theo tên joint, validate toàn bộ vector, xử lý lỗi/reset đồng thời, không trộn tích phân. `MotorControllerNode` tách ROS I/O, cache dữ liệu, mode, watchdog, timestamp và chẩn đoán; một executor/đồng bộ rõ ràng, không cấp phát động tùy tiện trong chu kỳ. Chi tiết công thức và đơn vị tại [CONTROL_THEORY.md](../Docs/CONTROL_THEORY.md).

Cấu trúc cấu hình dự kiến (sơ đồ, **không phải YAML có thể chạy**; `null` là TBD bắt buộc xác định trước chạy):

```yaml
motor_speed_controller:
  control_rate_hz: 100.0  # đề xuất, chưa đo đáp ứng
  command_timeout_wall_s: null
  encoder_timeout_wall_s: null
  max_encoder_age_sim_s: null
  max_dt_sim_s: null
  wheels:
    FL: {kp: null, ki: null, kd: null, torque_min_nm: null, torque_max_nm: null, derivative_filter_tau_s: null}
    FR: {kp: null, ki: null, kd: null, torque_min_nm: null, torque_max_nm: null, derivative_filter_tau_s: null}
    RL: {kp: null, ki: null, kd: null, torque_min_nm: null, torque_max_nm: null, derivative_filter_tau_s: null}
    RR: {kp: null, ki: null, kd: null, torque_min_nm: null, torque_max_nm: null, derivative_filter_tau_s: null}
```

Thiếu/bất hợp lệ thông số phải từ chối enable; không mặc định null thành 0 hoặc chọn giới hạn giả. Thêm cấu hình integral clamp/block detection chỉ sau khi chốt chính sách. `control_rate_hz`, ngưỡng timeout, `max_dt` và QoS phải đo, kiểm thử và xác nhận.

Physics 500 Hz/2 ms, PID 100 Hz/10 ms là tỉ lệ danh nghĩa 5 bước/chu kỳ; hai process ROS, scheduler, DDS và `/clock` không bảo đảm 5 bước chính xác hay lockstep. Ghi sim timestamp encoder và `/clock`, tần số wall, trễ và số mẫu mất; 107 ms khoảng cách encoder đã báo cáo cần điều tra. Tại kỳ PID chỉ xử lý sample mới nhất hợp lệ và timestamp tăng; không lặp tích phân nhiều lần trên cùng sample để đuổi kịp. `dt = t_encoder,k - t_encoder,k-1`; cần xác minh cùng epoch với `/clock`, giới hạn `dt`, trường hợp timestamp tương lai, reset/quay lùi, sample lặp và pause. Timestamps simulation và steady arrival khác miền, không trừ trực tiếp; kiểm tra age sim chỉ trong cùng miền, thời gian mất liên lạc bằng steady clock riêng.

Watchdog lệnh và encoder theo steady wall clock chạy kể cả không có `/clock`; PID phải dừng tích phân khi `/clock` đóng băng/mất, đồng thời từ chối tái sử dụng sample cũ. Watchdog bridge độc lập khi controller chết; nếu bridge đơn luồng không thực thi được trong lúc bị treo thì không có bảo đảm wall-time, và phải kiểm tra an toàn trước **bước physics kế tiếp**, không tạo thread cùng sửa `MjData`. Timeout + jitter được đo, không suy ra chính xác 0.5 s. Cả lệnh tốc độ và torque hiện đề xuất dạng không timestamp: không xác minh tuổi nguồn/độ mới từ nội dung, cần xem xét header/sequence hoặc chế độ và hàng đợi trong thiết kế tiếp theo. Kinematics hiện phát zero lặp lại khi mất `/cmd_vel`, nên watchdog chỉ xem `/wheel/command` vẫn mới không phát hiện được mất nguồn gốc; cần chính sách dừng/enable riêng, không tự coi nhận zero là bằng chứng cmd_vel còn sống.

### 9.3. Mô hình bánh Mecanum

Có thể triển khai:

- Mô hình tiếp xúc đơn giản hóa đã được kiểm chứng.
- Mô hình vật lý đầy đủ với con lăn.

Giai đoạn đầu ưu tiên mô hình đơn giản đủ khả năng mô phỏng chuyển động đa hướng.

Phải ghi rõ giới hạn của mô hình.

Không sử dụng bốn bánh thông thường rồi giả định robot có khả năng chuyển động ngang chính xác.

### 9.4. Vòng lặp mô phỏng

```text
Initialize Model
       │
       ▼
Receive ROS Commands
       │
       ▼
Validate Commands
       │
       ▼
Apply Actuator Input
       │
       ▼
MuJoCo Step
       │
       ▼
Read Sensors
       │
       ▼
Publish Feedback
       │
       ▼
Update Viewer if needed
       │
       └──────> Repeat
```

Chỉ một thành phần chịu trách nhiệm cập nhật trạng thái vật lý MjData tại một thời điểm.

Không sử dụng Viewer để quyết định tần số điều khiển.

Không sửa trực tiếp qpos trong vòng lặp điều khiển để tạo kết quả bám quỹ đạo giả.

---

## 10. TIMING & SYNCHRONIZATION — ĐỒNG BỘ THỜI GIAN

Tần số đề xuất ban đầu:

| Thành phần | Tần số | Chu kỳ |
|---|---|---|
| Physics Step | 500 Hz | 2 ms |
| Motor PID | 100 Hz | 10 ms |
| Encoder Feedback | 100 Hz | 10 ms |
| IMU Feedback | 100 Hz | 10 ms |
| Odometry | 100 Hz | 10 ms |
| Position PID | 50 Hz | 20 ms |
| Trajectory Generator | 50 Hz | 20 ms |
| Evaluation | 50 Hz | 20 ms |
| Viewer | 30 Hz | Khoảng 33 ms |

Các thông số trên chưa được kiểm chứng thực nghiệm.

### Quy tắc đồng bộ

- MuJoCo là nguồn thời gian mô phỏng chính.
- MuJoCo Bridge publish /clock.
- Các node sử dụng use_sim_time khi chạy mô phỏng.
- Vòng điều khiển sử dụng timestamp hoặc dt phù hợp.
- Không tính PID bằng dt bằng 0 hoặc âm.
- Reset mô phỏng phải xử lý việc thời gian quay về giá trị ban đầu.
- Khi tạm dừng mô phỏng, tránh tiếp tục tích lũy PID.
- Phân biệt timeout theo thời gian mô phỏng và thời gian thực.
- Không giả định ROS 2 callback luôn chạy đúng chu kỳ yêu cầu.

Phải đo tần số, độ trễ và độ ổn định thực tế trước khi tối ưu.

---

## 11. TF & ODOMETRY — HỆ TỌA ĐỘ VÀ PHẢN HỒI

### 11.1. Cấu trúc TF dự kiến

```text
odom
└── base_link
    ├── imu_link
    ├── wheel_fl
    ├── wheel_fr
    ├── wheel_rl
    └── wheel_rr
```

world là hệ tọa độ Ground Truth của MuJoCo.

Không mặc định world và odom luôn trùng nhau trong quá trình mô phỏng.

Nếu cần liên kết hai hệ tọa độ để đánh giá hoặc hiển thị, phải xác định phép biến đổi và nguồn phát rõ ràng.

### 11.2. Quy tắc TF

- Mỗi transform chỉ có một nguồn phát chính.
- Odometry Node chịu trách nhiệm transform odom → base_link nếu được cấu hình phát TF.
- Các transform cố định và joint transform được quản lý bởi mô tả robot hoặc thành phần phù hợp.
- Không phát đồng thời Ground Truth và Odometry lên cùng một transform.
- Tất cả transform phải có timestamp phù hợp.

### 11.3. Odometry

Đầu vào:

- Tốc độ bốn bánh.
- Vận tốc góc IMU.
- Timestamp.

Quá trình:

1. Tính động học thuận.
2. Ước lượng vận tốc thân robot.
3. Ước lượng góc yaw.
4. Biến đổi vận tốc sang hệ odom.
5. Tích phân vị trí.
6. Publish Odometry.

Ground Truth được dùng để đánh giá sai số, không thay thế thuật toán ước lượng tiêu chuẩn.

---

## 12. CONFIGURATION — QUẢN LÝ CẤU HÌNH

Các file cấu hình dự kiến:

```text
config/
├── robot.yaml
├── motor_pid.yaml
├── position_pid.yaml
├── trajectory.yaml
├── simulation.yaml
└── system.yaml
```

| File | Nội dung |
|---|---|
| robot.yaml | Thông số hình học robot |
| motor_pid.yaml | PID tốc độ bốn bánh |
| position_pid.yaml | PID X, Y, yaw |
| trajectory.yaml | Waypoint và quỹ đạo |
| simulation.yaml | Bước thời gian, mô hình vật lý |
| system.yaml | Tần số, timeout, chế độ hệ thống |

Các file phải được đặt trong package chịu trách nhiệm phù hợp.

agv_bringup quản lý việc nạp cấu hình khi khởi động.

Không tạo nhiều bản cấu hình robot hoặc PID mâu thuẫn.

Nếu MJCF và YAML chứa thông số hình học tương ứng, phải có cơ chế sinh dữ liệu hoặc kiểm tra tính nhất quán.

Không hard-code đường dẫn tuyệt đối của máy tính.

---

## 13. SYSTEM STATE — TRẠNG THÁI HOẠT ĐỘNG

Các trạng thái dự kiến:

```text
INIT
  │
  ▼
READY
  │
  ▼
RUNNING ──────> COMPLETED
  │                  │
  ├──> PAUSED        │
  │       │          │
  │       └──> RUNNING
  │
  ├──> STOPPED
  │
  └──> ERROR

Reset ────────> INIT
```

| Trạng thái | Ý nghĩa |
|---|---|
| INIT | Khởi tạo mô hình và hệ thống |
| READY | Sẵn sàng nhận nhiệm vụ |
| RUNNING | Đang chạy quỹ đạo |
| PAUSED | Tạm dừng |
| COMPLETED | Đạt điều kiện hoàn thành |
| STOPPED | Đã dừng theo yêu cầu hoặc timeout |
| ERROR | Phát hiện lỗi hệ thống |

Điều kiện RUNNING:

- Mô hình hợp lệ.
- Controller sẵn sàng.
- Cảm biến và phản hồi hợp lệ.
- Quỹ đạo hợp lệ.
- Thông số điều khiển hợp lệ.

Điều kiện dừng:

- Hoàn thành quỹ đạo.
- Người dùng yêu cầu.
- Lệnh điều khiển quá hạn.
- Dữ liệu phản hồi không hợp lệ.
- Phát hiện lỗi nghiêm trọng.

Khi dừng, actuator phải chuyển về trạng thái dừng phù hợp với loại điều khiển.

Không mặc định lệnh mô men bằng 0 sẽ làm robot dừng ngay lập tức.

---

## 14. TESTING & EVALUATION — KIẾN TRÚC KIỂM THỬ

### 14.1. Phân cấp kiểm thử

| Cấp | Nội dung |
|---|---|
| Unit | Động học, PID, biến đổi tọa độ |
| Integration | ROS 2 Topic, Bridge, dữ liệu |
| Simulation | Vật lý, actuator, cảm biến |
| Motion | Tiến, lùi, ngang, chéo, xoay |
| Trajectory | Bám các dạng quỹ đạo |
| Regression | Kiểm tra chức năng sau thay đổi |
| Performance | Sai số, RMSE, độ ổn định |

### 14.2. Dữ liệu đánh giá

Thu thập:

- Reference.
- Ground Truth.
- Odometry.
- Sai số X, Y, yaw.
- Tốc độ đặt và thực tế từng bánh.
- Tín hiệu PID.
- Lệnh actuator.
- Simulation Time.
- Controller State.

Dữ liệu tham chiếu và Ground Truth phải được đồng bộ thời gian trước khi tính sai số bám quỹ đạo.

### 14.3. Tổ chức kết quả

```text
Tests/
├── Unit/
├── Integration/
├── Simulation/
├── Trajectories/
├── Results/
├── CSV/
└── Plots/
```

Tiêu chí nghiệm thu được quản lý trong AI/TEST_PLAN.md.

Không đánh giá hệ thống thành công chỉ dựa trên quan sát Viewer.

---

## 15. DEPENDENCY & IMPLEMENTATION — PHỤ THUỘC VÀ TRIỂN KHAI

### 15.1. Quan hệ phụ thuộc

```text
agv_description
       │
       ├──> agv_kinematics
       ├──> agv_controller
       ├──> agv_odometry
       └──> agv_mujoco_bridge

agv_kinematics
       ├──> agv_controller
       └──> agv_odometry

agv_trajectory
       └──> Trajectory Reference

agv_bringup
       └──> Launch toàn bộ hệ thống
```

Động học là module toán học dùng chung.

Controller không phụ thuộc trực tiếp vào Physics Engine.

MuJoCo Bridge không phụ thuộc vào thuật toán điều khiển cụ thể.

Các node giao tiếp qua giao diện đã thống nhất.

Không tạo phụ thuộc vòng giữa các package.

### 15.2. Ngôn ngữ triển khai đề xuất

| Thành phần | Ngôn ngữ ưu tiên |
|---|---|
| agv_kinematics | C++ |
| agv_controller | C++ |
| agv_odometry | C++ |
| agv_trajectory | Python hoặc C++ |
| agv_mujoco_bridge | Python |
| agv_bringup | Python Launch |
| Data Analysis | Python |

Đây là phương án đề xuất, chưa phải quyết định bắt buộc.

Có thể sử dụng Python cho giai đoạn prototype để kiểm chứng nhanh.

Không duy trì hai bản triển khai C++ và Python giống nhau nếu không có nhu cầu rõ ràng.

### 15.3. Trình tự triển khai

1. Kiểm tra môi trường.
2. Xây dựng mô hình MuJoCo.
3. Kiểm tra Bridge.
4. Kiểm chứng động học.
5. Kiểm tra chuyển động cơ bản.
6. Xây dựng PID tốc độ.
7. Xây dựng Odometry.
8. Xây dựng PID vị trí và yaw.
9. Bám quỹ đạo đường thẳng.
10. Mở rộng các quỹ đạo hình học.
11. Đánh giá và tối ưu.

Mỗi giai đoạn phải có kiểm thử phù hợp trước khi chuyển sang giai đoạn tiếp theo.

---

## 16. ARCHITECTURE RULES — NGUYÊN TẮC KIẾN TRÚC

- Separation of Concerns.
- Single Responsibility.
- Modular Design.
- Closed-loop Control.
- Single Source of Configuration.
- Clear Data Ownership.
- Consistent Coordinate Frames.
- Consistent Simulation Time.
- Independent Testing.
- Reproducible Evaluation.

Không thiết kế quá mức cần thiết.

Không tạo nhiều nguồn điều khiển cùng một actuator.

Không sử dụng dữ liệu Ground Truth để che giấu sai số Odometry.

Không viết trùng thuật toán giữa các package.

Không tự ý thay đổi kiến trúc đã xác nhận.

Các thay đổi kiến trúc quan trọng phải được ghi trong AI/DECISIONS.md.

Các giao diện chi tiết được quản lý trong Docs/ROS2_TOPICS.md.

Trạng thái triển khai được quản lý trong AI/STATE.md và AI/TASKS.md.

Kiến trúc này là thiết kế mục tiêu, không phải báo cáo về hệ thống đã triển khai thành công.

---

# END OF ARCHITECTURE.md

## B42 — Motor controller (đã viết, chưa kiểm thử ROS)

`agv_motor_controller_node` đọc `/wheel/command` và `/joint_states`, gọi `MotorControlLogic` rồi `WheelPIDManager`; phát `/wheel/torque_command` và `/diagnostics`. Timer điều khiển và watchdog dùng steady/wall; dt dùng timestamp encoder, không update lại mẫu trùng. Timestamp lùi hoặc clock lùi khóa đến reset. Dữ liệu lỗi/timeout xóa lệnh và PID; setpoint zero đưa torque zero, không phải phanh chủ động. E-stop `SetBool` khóa; nhả E-stop vẫn cần `Trigger` reset, sau đó cần lệnh và encoder mới. Tham số trong `pid.yaml` và ROS override; giới hạn PID phải nằm trong giao của ctrlrange/forcerange đọc từ `robot_torque.xml` B39 (kiểm tra tĩnh, không xác nhận model thực thi). Callback single-thread executor; không bảo đảm watchdog khi executor/tiến trình treo. Topic lệnh không timestamp nên không thể xác nhận nguồn hoặc loại trừ hoàn toàn message cũ trong DDS sau reset. Cần kiểm soát nguồn, hàng đợi, mode và watchdog ở bridge trước tích hợp.

## B43 — Bridge hai mode (PARTIAL)

Velocity: kinematics → `/wheel/command` rad/s → bridge velocity. Torque: kinematics → `/wheel/command` → PID → `/wheel/torque_command` N·m → bridge torque. Một process bridge sở hữu MjData và clock trong launch; model biên dịch phải có đúng bốn actuator, joint, loại servo/motor, gain, bias, gear và giới hạn phù hợp. Torque ctrl = joint torque / gear, chặn theo giao ctrlrange và forcerange. Lệnh lỗi hoặc timeout xóa lệnh và đặt ctrl zero; không phải phanh. Mode read-only sau startup, không fallback. `phase05.launch.py` dừng toàn launch nếu node bắt buộc thoát; torque cần sim time và world include trực tiếp robot torque mà controller đọc. Chưa có cơ chế phân quyền publisher hoặc ngăn bridge khác/clock thứ hai từ ngoài launch; Float64MultiArray không chống replay. ROS runtime chưa xác minh.
