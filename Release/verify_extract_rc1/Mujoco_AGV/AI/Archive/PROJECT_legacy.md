# PROJECT.md — AGV Trajectory Tracking

> Người dùng xác nhận ngày 2026-11-30: khung dài 420 mm, rộng 394 mm. Xem [ROBOT_SPEC.md](../Docs/ROBOT_SPEC.md).

**Project:** AGV_Trajectory_Tracking  
**Type:** Robotics Simulation & Control System  
**Platform:** Ubuntu — ROS 2 Jazzy — MuJoCo  
**Development AI:** Claude Code & OpenAI Codex  
**Status:** Initial Development

---

## 01. PROJECT OVERVIEW — TỔNG QUAN DỰ ÁN

AGV Trajectory Tracking là dự án nghiên cứu và mô phỏng hệ thống điều khiển robot AGV Mecanum 4 bánh, sử dụng ROS 2 và MuJoCo trên Ubuntu.

Robot dự kiến sử dụng bốn bánh Mecanum đường kính 100 mm, khung 420 × 394 mm, có khả năng di chuyển đa hướng và điều khiển độc lập vị trí, vận tốc, góc hướng.

ROS 2 đảm nhiệm:

- Tổ chức hệ thống điều khiển.
- Giao tiếp giữa các module.
- Xử lý dữ liệu cảm biến.
- Thực thi thuật toán động học và PID.
- Điều khiển bám quỹ đạo.
- Thu thập dữ liệu đánh giá.

MuJoCo đảm nhiệm:

- Mô phỏng vật lý robot.
- Mô phỏng động cơ, bánh xe và cảm biến.
- Mô phỏng tiếp xúc, ma sát và độ trượt.
- Cung cấp Ground Truth.
- Hiển thị mô hình 3D.

Mục tiêu là kiểm chứng thuật toán điều khiển trong môi trường mô phỏng trước khi xem xét triển khai trên robot thực tế.

---

## 02. OBJECTIVES & SCOPE — MỤC TIÊU VÀ PHẠM VI

### 2.1. Mục tiêu chính

- Xây dựng mô hình AGV Mecanum 4 bánh.
- Kết nối ROS 2 với MuJoCo.
- Xây dựng động học thuận và nghịch.
- Điều khiển độc lập tốc độ bốn bánh.
- Điều khiển vị trí X, Y và góc yaw.
- Mô phỏng encoder và IMU.
- Ước lượng vị trí bằng Odometry.
- Điều khiển robot đến điểm đặt.
- Điều khiển bám quỹ đạo.
- Tự hiệu chỉnh sai số.
- Thu thập dữ liệu, đánh giá và tối ưu PID.

### 2.2. Mục tiêu phát triển phần mềm

- Kiến trúc phần mềm dạng module.
- Phân tách thuật toán điều khiển và mô phỏng vật lý.
- Kiểm thử độc lập từng thành phần.
- Quản lý thông số thông qua cấu hình.
- Mã nguồn dễ đọc, bảo trì và tái sử dụng.
- Hỗ trợ phối hợp Claude và Codex.
- Đảm bảo kết quả kiểm thử có khả năng tái lập.

### 2.3. Ngoài phạm vi hiện tại

Không tự ý triển khai:

- SLAM, Nav2.
- Camera AI và nhận diện vật thể.
- LiDAR Navigation.
- Điều hướng và tránh vật cản.
- Multi-Robot System.
- Firmware STM32/ESP32.
- Thiết kế PCB, mạch điện và phần cứng.
- Điều khiển robot thực tế.

Program/Firmware/ chỉ là thư mục dự phòng.

Không tạo lại thư mục Hardware/.

---

## 03. TECHNOLOGY STACK — CÔNG NGHỆ SỬ DỤNG

| Thành phần | Công nghệ |
|---|---|
| Hệ điều hành mục tiêu | Ubuntu (phiên bản thực tế TBD) |
| Middleware | ROS 2 Jazzy |
| Simulation Engine | MuJoCo |
| Ngôn ngữ | C/C++ và Python |
| Build System | Colcon |
| Version Control | Git |
| IDE | Visual Studio Code |
| Mô hình robot | MJCF/XML |
| Hiển thị mô phỏng | MuJoCo Viewer |
| Hiển thị ROS 2 | RViz2 khi cần |
| Tính toán | NumPy |
| Phân tích dữ liệu | Python, Matplotlib |
| Định dạng dữ liệu | CSV |
| AI Development | Claude Code, Codex |

Phiên bản thực tế của Ubuntu, Python, MuJoCo và dependency phải được kiểm tra trước khi triển khai.

Phải xác minh khả năng sử dụng rclpy và mujoco trong cùng môi trường Python nếu sử dụng Python Bridge.

Không mặc định phần mềm đã được cài đặt hoặc hoạt động chính xác.

---

## 04. ROBOT SPECIFICATIONS — THÔNG SỐ ROBOT

### 4.1. Thông số đã xác nhận

| Thông số | Ký hiệu | Giá trị | Trạng thái |
|---|---|---|---|
| Loại robot | - | AGV Mecanum | CONFIRMED |
| Số bánh | N | 4 | CONFIRMED |
| Chiều dài khung | L | 0.420 m | CONFIRMED |
| Chiều rộng khung | W | 0.394 m | CONFIRMED |
| Đường kính bánh | D | 0.100 m | CONFIRMED |
| Bán kính bánh | r | 0.050 m | DERIVED |
| Nửa chiều dài khung | L/2 | 0.210 m | DERIVED |
| Nửa chiều rộng khung | W/2 | 0.197 m | DERIVED |
| Bậc tự do điều khiển | DOF | 3 | CONFIRMED |
| Số động cơ | N_motor | 4 | CONFIRMED |
| Loại động cơ | - | Planet | REFERENCE |
| Công suất mỗi động cơ | P | 30 W | REFERENCE |

### 4.2. Bố trí bánh xe

```text
               FRONT (+X)

          FL              FR
        ┌────┐          ┌────┐
        │    ├──────────┤    │
        └────┤          ├────┘
             │    ↑ X   │
         +Y ←┼────O     │
             │          │
             │   AGV    │
        ┌────┤          ├────┐
        │    ├──────────┤    │
        └────┘          └────┘
          RL              RR

                  REAR

       Khung: 420 × 394 mm
       Bánh: Mecanum Ø100 mm
```

Thứ tự bánh thống nhất:

- FL: Front Left — Trước trái.
- FR: Front Right — Trước phải.
- RL: Rear Left — Sau trái.
- RR: Rear Right — Sau phải.

Hướng con lăn và chiều quay dương của từng bánh phải được xác minh trước khi chốt ma trận động học.

### 4.3. Thông số chưa xác định

| Thông số | Ký hiệu | Giá trị |
|---|---|---|
| Khoảng cách tâm bánh dọc | Lw | TBD |
| Khoảng cách tâm bánh ngang | Ww | TBD |
| Nửa khoảng cách tâm bánh dọc | a | TBD |
| Nửa khoảng cách tâm bánh ngang | b | TBD |
| Chiều cao khung | H | TBD |
| Chiều rộng bánh | Bw | TBD |
| Khoảng sáng gầm | Hc | TBD |
| Tổng khối lượng robot | m | TBD |
| Khối lượng bánh | mw | TBD |
| Trọng tâm | CoM | TBD |
| Mô men quán tính | Ixx, Iyy, Izz | TBD |
| Góc con lăn | Alpha | TBD |
| Hệ số ma sát | Mu | TBD |
| Hệ số cản | Damping | TBD |
| Tỷ số truyền | G | TBD |
| Điện áp động cơ | U | TBD |
| Tốc độ động cơ | RPM | TBD |
| Mô men động cơ | T | TBD |
| Độ phân giải encoder | CPR | TBD |

### 4.4. Thông số động học

- L, W: Kích thước tổng thể khung.
- Lw, Ww: Khoảng cách giữa tâm các bánh.
- a = Lw/2.
- b = Ww/2.
- r = 0.050 m.

Không mặc định Lw = L hoặc Ww = W.

Phải xác định vị trí tâm bánh trước khi chốt ma trận động học.

### 4.5. Quản lý thông số

- CONFIRMED: Đã xác nhận.
- DERIVED: Giá trị được tính toán.
- REFERENCE: Thông số tham chiếu.
- ASSUMED: Giả định mô phỏng.
- TBD: Chưa xác định.

Không tự ý thay đổi kích thước khung và đường kính bánh đã xác nhận.

Không coi thông số động cơ Planet 30 W là thông số chính thức khi chưa được xác nhận cho mô hình lần này.

Không suy ra mô men động cơ chỉ từ công suất nếu thiếu tốc độ và đặc tính động cơ.

Thông số chi tiết được quản lý trong Docs/ROBOT_SPEC.md và file cấu hình robot.

ROS 2 và MuJoCo phải sử dụng thông số hình học nhất quán.

---

## 05. COORDINATE SYSTEM — HỆ TỌA ĐỘ

### 5.1. Quy ước ROS

- X: Hướng về phía trước robot.
- Y: Hướng về bên trái robot.
- Z: Hướng lên trên.
- Yaw dương: Ngược chiều kim đồng hồ khi nhìn từ trên xuống.
- Sử dụng hệ tọa độ tay phải.

### 5.2. Bậc tự do

Robot có ba bậc tự do chuyển động trên mặt phẳng:

- X: Vị trí dọc hệ tọa độ tham chiếu.
- Y: Vị trí ngang hệ tọa độ tham chiếu.
- Yaw: Góc hướng quanh trục Z.

Vận tốc điều khiển trong hệ tọa độ thân robot:

- Vx: Vận tốc dọc.
- Vy: Vận tốc ngang.
- Wz: Vận tốc góc.

Robot phải có khả năng tiến, lùi, đi ngang, đi chéo, xoay tại chỗ và vừa di chuyển vừa xoay.

### 5.3. Các frame chính

| Frame | Chức năng |
|---|---|
| world | Hệ tọa độ mô phỏng, Ground Truth |
| odom | Hệ tọa độ tham chiếu Odometry |
| base_link | Hệ tọa độ thân robot |
| imu_link | Hệ tọa độ IMU |
| wheel_fl | Bánh trước trái |
| wheel_fr | Bánh trước phải |
| wheel_rl | Bánh sau trái |
| wheel_rr | Bánh sau phải |

### 5.4. Đơn vị

Sử dụng hệ đơn vị SI:

- Vị trí và khoảng cách: m.
- Góc: rad.
- Vận tốc: m/s.
- Vận tốc góc và tốc độ bánh: rad/s.
- Gia tốc: m/s².
- Gia tốc góc: rad/s².
- Khối lượng: kg.
- Mô men: N·m.
- Lực: N.
- Thời gian: s.
- Tần số: Hz.

Góc có thể chuyển sang độ khi hiển thị.

Chi tiết được quản lý trong Docs/COORDINATE_SYSTEM.md.

---

## 06. SYSTEM ARCHITECTURE — KIẾN TRÚC HỆ THỐNG

### 6.1. Luồng điều khiển

```text
Trajectory Generator
        |
        v
Position / Yaw Controller
        |
        v
Mecanum Inverse Kinematics
        |
        v
Motor Speed PID x4
        |
        v
MuJoCo Bridge
        |
        v
MuJoCo Physics
        |
        +----> Ground Truth ----> Evaluation
        |
        v
Encoder / IMU
        |
        +----> Motor Speed Feedback
        |
        v
Mecanum Forward Kinematics
        |
        v
Odometry
        |
        +----> Position / Yaw Controller
```

### 6.2. Các package ROS 2

| Package | Trách nhiệm |
|---|---|
| agv_description | Mô tả và thông số robot |
| agv_kinematics | Động học thuận/nghịch |
| agv_controller | PID và điều khiển bám quỹ đạo |
| agv_trajectory | Sinh quỹ đạo tham chiếu |
| agv_odometry | Ước lượng vị trí, vận tốc, góc hướng |
| agv_mujoco_bridge | Giao tiếp ROS 2 và MuJoCo |
| agv_bringup | Launch và cấu hình hệ thống |

### 6.3. MuJoCo Bridge

Nhiệm vụ:

- Khởi tạo và quản lý mô hình.
- Nhận lệnh điều khiển từ ROS 2.
- Chuyển lệnh thành tín hiệu actuator.
- Điều phối bước thời gian vật lý.
- Đọc joint và sensor.
- Xuất encoder, IMU và Ground Truth.
- Đồng bộ thời gian ROS 2 và MuJoCo.
- Quản lý khởi động, reset và dừng mô phỏng.

Bridge không chứa thuật toán PID, động học hoặc sinh quỹ đạo thuộc module khác.

### 6.4. Mô hình MuJoCo

Vị trí: Program/Simulation/MuJoCo/

- models/robot.xml: Mô hình robot.
- models/environment.xml: Môi trường.
- models/world.xml: Mô hình tổng hợp.
- scenes/: Kịch bản mô phỏng.
- meshes/: Tài nguyên 3D.
- scripts/: Script hỗ trợ.

### 6.5. Nguyên tắc kiến trúc

- Phân tách thuật toán điều khiển và mô phỏng.
- Module toán học có thể kiểm thử độc lập.
- Không viết trùng thuật toán giữa các package.
- Mỗi actuator có một nguồn điều khiển chính.
- Không sử dụng bánh thông thường để giả lập Mecanum nếu chưa có mô hình tiếp xúc phù hợp.
- Ghi rõ giới hạn của mô hình Mecanum đơn giản hóa.
- Ground Truth phục vụ đánh giá.
- Odometry là nguồn phản hồi vị trí trong kiểm thử hệ thống tiêu chuẩn.

Chi tiết được quản lý trong AI/ARCHITECTURE.md.

---

## 07. CONTROL SYSTEM — HỆ THỐNG ĐIỀU KHIỂN

### 7.1. Các tầng điều khiển

**Tầng 1 — Trajectory Generator**

Sinh vị trí, vận tốc, góc hướng và thời gian tham chiếu.

**Tầng 2 — Position Controller**

Tính sai số X, Y, yaw và sinh vận tốc điều khiển Vx, Vy, Wz.

**Tầng 3 — Mecanum Kinematics**

Chuyển đổi vận tốc robot thành tốc độ bốn bánh và ngược lại.

**Tầng 4 — Motor Speed Controller**

Điều khiển tốc độ từng bánh và tính tín hiệu actuator.

**Tầng 5 — MuJoCo Physics**

Thực thi tín hiệu điều khiển và cung cấp phản hồi vật lý.

### 7.2. Các vòng PID dự kiến

| Controller | Kp | Ki | Kd |
|---|---|---|---|
| Motor FL | TBD | TBD | TBD |
| Motor FR | TBD | TBD | TBD |
| Motor RL | TBD | TBD | TBD |
| Motor RR | TBD | TBD | TBD |
| Position X | TBD | TBD | TBD |
| Position Y | TBD | TBD | TBD |
| Yaw | TBD | TBD | TBD |

Dự kiến sử dụng bảy vòng PID:

- Bốn PID tốc độ thuộc vòng điều khiển bên trong.
- Ba PID vị trí và góc hướng thuộc vòng điều khiển bên ngoài.

Số lượng vòng điều khiển thực tế phụ thuộc cách thiết lập actuator.

Không sử dụng hai vòng PID tốc độ chồng lên nhau khi chưa xác định rõ tương tác.

### 7.3. Yêu cầu điều khiển

- Giới hạn vận tốc robot.
- Giới hạn tốc độ bánh.
- Giới hạn gia tốc.
- Giới hạn đầu ra PID.
- Anti-windup.
- Reset trạng thái PID.
- Kiểm tra dt.
- Chuẩn hóa sai số góc.
- Xử lý dữ liệu không hợp lệ.
- Timeout lệnh điều khiển.
- Điều kiện dừng tại điểm đích.
- Reset mô phỏng.

Tham số PID phải có khả năng cấu hình.

Không tự ý chốt PID khi chưa có kết quả kiểm thử.

---

## 08. TRAJECTORY TRACKING — BÀI TOÁN BÁM QUỸ ĐẠO

### 8.1. Trạng thái và sai số

Trạng thái robot:

- X(t).
- Y(t).
- Yaw(t).

Trạng thái tham chiếu:

- Xref(t).
- Yref(t).
- Yaw_ref(t).

Vận tốc tham chiếu:

- Vx_ref(t).
- Vy_ref(t).
- Wz_ref(t).

Sai số điều khiển:

```text
ex = Xref - X
ey = Yref - Y
e_yaw = normalize(Yaw_ref - Yaw)

e_position = sqrt(ex² + ey²)
```

Bộ điều khiển tính Vx, Vy, Wz để giảm sai số.

Trạng thái tham chiếu và phản hồi phải cùng hệ tọa độ và tương ứng về thời gian.

Nếu vận tốc được tính trong hệ world hoặc odom, phải biến đổi sang base_link trước khi áp dụng động học nghịch.

### 8.2. Phân biệt bài toán

**Path Following:** Bám đường hình học, không bắt buộc đi qua từng điểm tại thời gian xác định.

**Trajectory Tracking:** Bám trạng thái tham chiếu phụ thuộc thời gian.

Dự án hướng tới Trajectory Tracking hoàn chỉnh.

Có thể triển khai điều khiển điểm đặt và Path Following trước để kiểm chứng hệ thống.

### 8.3. Chế độ góc hướng

- Fixed Yaw: Giữ nguyên góc thân robot.
- Heading Following: Xoay theo hướng di chuyển.
- Independent Yaw Tracking: Điều khiển góc hướng độc lập.

Ưu tiên kiểm thử Fixed Yaw trước.

Không mặc định robot Mecanum phải xoay 90 độ tại mỗi góc của quỹ đạo hình vuông.

### 8.4. Các dạng quỹ đạo

Các waypoint dưới đây sử dụng đơn vị mét và là thông số thử nghiệm đề xuất.

| Quỹ đạo | Waypoint |
|---|---|
| Đường thẳng | (0,0) → (2,0) |
| Hình vuông | (0,0) → (2,0) → (2,2) → (0,2) → (0,0) |
| Hình chữ nhật | (0,0) → (3,0) → (3,2) → (0,2) → (0,0) |
| Hình chữ L | (0,0) → (2,0) → (2,2) |
| Hình tam giác | (0,0) → (2,0) → (1,1.732) → (0,0) |

Mục tiêu kiểm thử:

- Đường thẳng: Sai số ngang, điểm đích và giữ góc.
- Hình vuông: Chuyển động đa hướng và chuyển tiếp 90 độ.
- Hình chữ nhật: Độ ổn định và sai số tích lũy.
- Chữ L: Chuyển hướng và dừng tại điểm cuối.
- Tam giác: Phối hợp Vx, Vy và xử lý góc nhọn.

### 8.5. Quy tắc sinh quỹ đạo

- Kích thước quỹ đạo phải có khả năng cấu hình.
- Waypoint chỉ mô tả hình học đường đi.
- Trajectory Tracking cần có quy luật thời gian và vận tốc.
- Không thay đổi vận tốc tức thời ngoài giới hạn vật lý.
- Xử lý góc bằng giảm tốc, dừng hoặc làm trơn theo yêu cầu.
- Không tự ý làm tròn góc khi yêu cầu bám chính xác đường hình học.
- Xác định góc hướng tham chiếu cho từng bài kiểm thử.

---

## 09. SENSOR & ODOMETRY — CẢM BIẾN VÀ ƯỚC LƯỢNG

### 9.1. Encoder

Mô phỏng bốn encoder tương ứng với bốn bánh.

Dữ liệu:

- Góc quay.
- Tốc độ góc.
- Chiều quay.
- Số xung nếu sử dụng encoder rời rạc.

Mục đích:

- Phản hồi PID tốc độ.
- Động học thuận.
- Ước lượng vận tốc.
- Tính Odometry.

### 9.2. IMU

Dự kiến sử dụng IMU mô phỏng sáu trục:

- Gia tốc ba trục.
- Vận tốc góc ba trục.

Sử dụng để hỗ trợ ước lượng yaw và trạng thái chuyển động.

Không mặc định IMU sáu trục cung cấp yaw tuyệt đối không trôi.

### 9.3. Odometry

Đầu vào:

- Encoder.
- IMU.

Đầu ra:

- X, Y, Yaw.
- Vx, Vy, Wz.
- Timestamp.
- Frame ID.

Đánh giá sai số Odometry bằng cách so sánh với Ground Truth trong cùng hệ tọa độ và thời gian.

### 9.4. Ground Truth

Ground Truth là trạng thái thực tế của robot do MuJoCo cung cấp.

Sử dụng để:

- Đánh giá Odometry.
- Đánh giá sai số bám quỹ đạo.
- Phân tích độ trượt.
- Kiểm chứng thuật toán.

Không sử dụng Ground Truth thay thế Odometry trong kiểm thử hệ thống hoàn chỉnh.

Có thể sử dụng Ground Truth để kiểm thử riêng bộ điều khiển nếu ghi rõ chế độ kiểm thử.

Không can thiệp trực tiếp vào trạng thái vật lý của robot để giả lập kết quả điều khiển thành công.

---

## 10. SYSTEM TIMING — TẦN SỐ HỆ THỐNG

### 10.1. Thông số đề xuất

| Thành phần | Tần số | Chu kỳ |
|---|---|---|
| MuJoCo Physics | 500 Hz | 2 ms |
| Motor PID | 100 Hz | 10 ms |
| Encoder | 100 Hz | 10 ms |
| IMU | 100 Hz | 10 ms |
| Odometry | 100 Hz | 10 ms |
| Position Controller | 50 Hz | 20 ms |
| Trajectory Generator | 50 Hz | 20 ms |
| Data Logging | 50 Hz | 20 ms |
| Viewer | 30 Hz | Khoảng 33 ms |

Đây là thông số thử nghiệm đề xuất, chưa phải cấu hình chính thức.

### 10.2. Đồng bộ thời gian

- MuJoCo quản lý bước thời gian vật lý.
- Thống nhất /clock và use_sim_time khi sử dụng thời gian mô phỏng.
- Dữ liệu phải có timestamp phù hợp.
- PID phải sử dụng dt chính xác.
- Xử lý dt không hợp lệ.
- Không sử dụng tốc độ Viewer làm thời gian lấy mẫu PID.
- Phân biệt thời gian mô phỏng và thời gian thực.

Tần số thực tế phải được đánh giá dựa trên hiệu năng máy tính, độ ổn định vật lý, độ trễ ROS 2 và chất lượng điều khiển.

---

## 11. PERFORMANCE & TESTING — HIỆU NĂNG VÀ KIỂM THỬ

### 11.1. Mục tiêu đề xuất

| Chỉ số | Giá trị |
|---|---|
| Vận tốc tham chiếu | 0.3 m/s |
| Sai số vị trí điểm đích | ≤ 10 mm |
| Sai số góc điểm đích | ≤ 0.5° |
| RMSE vị trí | ≤ 20 mm |
| Sai số cực đại | TBD |
| Sai số tốc độ bánh | TBD |
| Thời gian xác lập | TBD |
| Độ quá điều chỉnh | TBD |
| Sai số Odometry | TBD |
| Vận tốc và gia tốc tối đa | TBD |

Các giá trị trên chỉ là mục tiêu nghiên cứu đề xuất.

Tiêu chí nghiệm thu chính thức phải được người dùng xác nhận và lưu trong AI/TEST_PLAN.md.

### 11.2. Phương pháp đánh giá

So sánh:

- Quỹ đạo tham chiếu.
- Quỹ đạo Ground Truth.
- Quỹ đạo Odometry.

Các chỉ số:

- Sai số X, Y, yaw.
- Sai số vị trí tổng hợp.
- Sai số tốc độ bánh.
- RMSE.
- Sai số cực đại.
- Sai số điểm đích.
- Thời gian hoàn thành.
- Độ ổn định qua nhiều lần thử.

Phân biệt sai số bám đường hình học và sai số bám quỹ đạo theo thời gian.

### 11.3. Trình tự kiểm thử

1. Unit Test.
2. ROS 2 Build.
3. Integration Test.
4. Simulation Test.
5. Trajectory Test.
6. Regression Test.
7. Performance Evaluation.

Kiểm tra chuyển động cơ bản trước khi chạy quỹ đạo.

### 11.4. Yêu cầu ổn định

Không được xuất hiện:

- Dao động điều khiển kéo dài.
- Mất ổn định vật lý.
- Tích lũy PID không kiểm soát.
- Lệnh điều khiển không hợp lệ.
- Vận tốc vượt giới hạn.
- Mất đồng bộ thời gian nghiêm trọng.
- Chuyển động không kiểm soát khi mất lệnh hoặc phản hồi.

Không đánh giá thành công chỉ dựa trên hình ảnh mô phỏng.

---

## 12. DATA COLLECTION — THU THẬP DỮ LIỆU

### 12.1. Dữ liệu cần lưu

**Time Data**

- Simulation time, timestamp, control dt.

**Reference Data**

- Xref, Yref, Yaw_ref.
- Vx_ref, Vy_ref, Wz_ref.

**Ground Truth và Odometry**

- X, Y, Yaw.
- Vx, Vy, Wz.

**Error Data**

- Error X, Error Y, Error Yaw.
- Position Error.
- Odometry Error.

**Motor Data**

- Tốc độ đặt và thực tế của FL, FR, RL, RR.
- Sai số tốc độ.
- Tín hiệu actuator.

**Control Data**

- Command Vx, Vy, Wz.
- PID Output.
- Controller State.
- Trajectory State.
- Saturation State.

### 12.2. Các đồ thị cần có

- Quỹ đạo tham chiếu và Ground Truth.
- Odometry so với Ground Truth.
- Sai số X, Y, yaw theo thời gian.
- Sai số vị trí tổng hợp.
- Tốc độ đặt và thực tế từng bánh.
- Tín hiệu PID.
- Vận tốc robot.
- So sánh trước và sau khi điều chỉnh PID.

### 12.3. Quản lý kết quả

- Tests/Results/: Báo cáo kết quả.
- Tests/CSV/: Dữ liệu đo.
- Tests/Plots/: Đồ thị phân tích.

Mỗi lần kiểm thử cần ghi lại phiên bản mã nguồn, cấu hình robot, thông số PID, điều kiện ban đầu, quỹ đạo, tần số, bước thời gian và tiêu chí nghiệm thu.

Không tạo dữ liệu giả hoặc trình bày kết quả lý thuyết như kết quả thực nghiệm.

---

## 13. DEVELOPMENT ROADMAP — LỘ TRÌNH PHÁT TRIỂN

### Phase 00 — Project Initialization

- Xây dựng khung dự án.
- Hoàn thiện tài liệu AI và AI_MEMORY.
- Thiết lập Git.
- Xác định thông số và yêu cầu.

### Phase 01 — Environment Verification

- Kiểm tra Ubuntu, ROS 2, Python, MuJoCo.
- Kiểm tra Colcon và dependency.
- Xác minh rclpy và mujoco.
- Kiểm tra MuJoCo Viewer.

### Phase 02 — Robot Modeling

- Mô hình khung 420 × 394 mm.
- Mô hình bánh Mecanum Ø100 mm.
- Xác định vị trí tâm bánh.
- Xây dựng robot.xml, environment.xml, world.xml.
- Thiết lập joint, actuator và sensor.
- Kiểm tra ma sát và ổn định vật lý.

### Phase 03 — ROS 2 Integration

- Xây dựng package cần thiết.
- Xây dựng MuJoCo Bridge.
- Thiết lập Topic, Parameters và phản hồi.
- Đồng bộ thời gian.

### Phase 04 — Mecanum Kinematics

- Động học thuận và nghịch.
- Biến đổi tọa độ.
- Kiểm thử công thức.
- Kiểm tra tiến, lùi, ngang, chéo và xoay.

### Phase 05 — Motor Control

- Phản hồi tốc độ bánh.
- PID tốc độ.
- Giới hạn đầu ra và anti-windup.
- Đánh giá đáp ứng động cơ.

### Phase 06 — Odometry

- Encoder và IMU.
- Ước lượng vận tốc, vị trí và yaw.
- So sánh Ground Truth.
- Đánh giá sai số.

### Phase 07 — Position Control

- PID X, Y, yaw.
- Điều khiển đến điểm đặt.
- Giữ góc hướng.
- Kiểm tra sai số và điều kiện dừng.

### Phase 08 — Basic Trajectory Tracking

- Sinh quỹ đạo.
- Bám đường thẳng.
- Bám hình vuông.
- Kiểm tra chuyển đoạn và sai số.

### Phase 09 — Extended Trajectory Tracking

- Hình chữ nhật.
- Hình chữ L.
- Hình tam giác.
- Kiểm tra các chế độ yaw.
- Kiểm tra độ ổn định.

### Phase 10 — Evaluation and Optimization

- Thu thập CSV.
- Vẽ đồ thị.
- Tính RMSE và sai số cực đại.
- Tối ưu PID.
- Kiểm tra khả năng tái lập.
- Hoàn thiện báo cáo và tài liệu.

Lộ trình trên là kế hoạch phát triển, không phải tiến độ thực tế.

Tiến độ chính thức được quản lý trong AI/STATE.md và AI/TASKS.md.

---

## 14. DELIVERABLES — SẢN PHẨM VÀ TIÊU CHÍ HOÀN THÀNH

### 14.1. Sản phẩm đầu ra

- Các package ROS 2.
- Module động học Mecanum.
- Module PID.
- Module sinh quỹ đạo.
- Module Odometry.
- MuJoCo Bridge.
- Mô hình AGV với kích thước được xác nhận.
- Mô hình bánh Mecanum Ø100 mm.
- Mô hình actuator, encoder và IMU.
- Launch file và file cấu hình.
- Hệ thống kiểm thử.
- Dữ liệu CSV.
- Đồ thị sai số và đáp ứng PID.
- Báo cáo kết quả.
- Hướng dẫn cài đặt và sử dụng.
- Tài liệu hỗ trợ Claude và Codex.

### 14.2. Tiêu chí thành công

- Mô hình đúng thông số robot đã xác nhận.
- MuJoCo hoạt động ổn định.
- ROS 2 giao tiếp thành công với MuJoCo.
- Robot di chuyển đa hướng đúng yêu cầu.
- Động học thuận/nghịch được kiểm chứng.
- PID tốc độ hoạt động đúng.
- Odometry ước lượng được vị trí và góc hướng.
- Robot điều khiển được đến điểm đặt.
- Robot hoàn thành các quỹ đạo yêu cầu.
- Đáp ứng tiêu chí nghiệm thu đã xác nhận.
- Kết quả được chứng minh bằng dữ liệu.
- Có khả năng tái lập kết quả.
- Mã nguồn và tài liệu đúng kiến trúc.

Không đánh giá thành công chỉ vì chương trình build được hoặc robot xuất hiện trong MuJoCo Viewer.

### 14.3. Hướng phát triển tương lai

Sau khi hoàn thành hệ thống cơ bản, có thể xem xét:

- Feedforward, Adaptive PID, LQR, MPC.
- Sensor Fusion và EKF.
- Mô phỏng nhiễu, trượt bánh và tải trọng.
- A*, Nav2, SLAM và tránh vật cản.
- Triển khai thuật toán xuống STM32.
- Giao tiếp UART và CAN Bus.
- Kiểm thử trên robot thực tế.

Các nội dung này chưa thuộc phạm vi triển khai hiện tại.

---

## 15. DOCUMENTATION & PRINCIPLES — TÀI LIỆU VÀ NGUYÊN TẮC

### 15.1. Hệ thống tài liệu AI

| File | Chức năng |
|---|---|
| AGENTS.md | Quy tắc chung và Codex |
| CLAUDE.md | Quy tắc riêng Claude |
| AI/PROJECT.md | Tổng quan, mục tiêu và phạm vi |
| AI/ARCHITECTURE.md | Kiến trúc hệ thống |
| AI/STATE.md | Trạng thái hiện tại |
| AI/TASKS.md | Danh sách nhiệm vụ |
| AI/DECISIONS.md | Quyết định kỹ thuật |
| AI/HANDOFF.md | Bàn giao Claude và Codex |
| AI/TEST_PLAN.md | Kế hoạch kiểm thử |
| AI/PLUGINS.md | Công cụ và plugin |
| AI/prompts/ | Prompt tái sử dụng |
| AI_MEMORY/ | Kiến thức dài hạn |

### 15.2. Tài liệu kỹ thuật

| File | Chức năng |
|---|---|
| Docs/REQUIREMENTS.md | Đặc tả yêu cầu |
| Docs/ROBOT_SPEC.md | Thông số robot |
| Docs/KINEMATICS.md | Công thức động học |
| Docs/CONTROL_THEORY.md | Lý thuyết điều khiển |
| Docs/ROS2_TOPICS.md | Đặc tả giao tiếp |
| Docs/COORDINATE_SYSTEM.md | Quy ước tọa độ |
| Docs/INSTALLATION.md | Cài đặt môi trường |
| Docs/USER_GUIDE.md | Hướng dẫn sử dụng |

PROJECT.md là tài liệu tổng quan, không thay thế tài liệu kiến trúc chi tiết, file cấu hình, trạng thái tiến độ hoặc kết quả kiểm thử.

Không sao chép cùng một nội dung dài vào nhiều file.

### 15.3. Nguyên tắc phát triển

- Model before control.
- Kinematics before trajectory.
- Motor control before position control.
- Feedback before closed-loop tracking.
- Verification before optimization.
- Simulation before physical deployment.
- Evidence before conclusions.
- Simplicity before complexity.

Phát triển từ cơ bản đến nâng cao.

Kiểm chứng từng thành phần trước khi tích hợp.

Không tối ưu khi chưa có dữ liệu.

Không sử dụng giả định như thông số đã xác nhận.

Không mở rộng phạm vi ngoài yêu cầu.

Mục tiêu cuối cùng là xây dựng hệ thống AGV Mecanum 4 bánh, khung 420 × 394 mm, bánh Ø100 mm, có khả năng bám quỹ đạo chính xác, ổn định, kiểm chứng được và tái sử dụng lâu dài.

---

# END OF PROJECT.md
