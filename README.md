# 🤖 AGV ROBOT — ROS2 & MUJOCO SIMULATION

![ROS2](https://img.shields.io/badge/ROS2-Jazzy-22314E?style=for-the-badge&logo=ros)
![MuJoCo](https://img.shields.io/badge/MuJoCo-Simulation-00A67E?style=for-the-badge)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=for-the-badge&logo=python&logoColor=white)
![C++](https://img.shields.io/badge/C++-Embedded-00599C?style=for-the-badge&logo=cplusplus)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420?style=for-the-badge&logo=ubuntu)
![Version](https://img.shields.io/badge/Version-1.0.0--rc.1-orange?style=for-the-badge)
![Status](https://img.shields.io/badge/Status-Under_Validation-yellow?style=for-the-badge)

---

## 📖 1. Giới thiệu dự án — Introduction

**Mujoco_AGV** là dự án nghiên cứu, thiết kế, mô phỏng và phát triển hệ thống điều khiển robot tự hành AGV sử dụng cơ cấu bốn bánh Mecanum, kết hợp ROS2 và MuJoCo.

Dự án hướng tới xây dựng một hệ thống robot có khả năng di chuyển đa hướng, điều khiển vận tốc, xác định vị trí, bám quỹ đạo và giám sát trạng thái thông qua giao diện điều khiển trực quan.

Hệ thống được phát triển theo kiến trúc module, cho phép mở rộng và chuyển giao các thuật toán điều khiển từ môi trường mô phỏng sang robot thực tế trong tương lai.

### Mục tiêu nghiên cứu

- Nghiên cứu hệ thống điều khiển robot di động.
- Xây dựng mô hình động học robot Mecanum.
- Nghiên cứu bộ điều khiển PID.
- Điều khiển vận tốc độc lập bốn động cơ.
- Xử lý dữ liệu Encoder và IMU.
- Xây dựng hệ thống Odometry.
- Điều khiển vị trí và góc hướng robot.
- Xây dựng thuật toán bám quỹ đạo.
- Tích hợp hệ thống truyền thông ROS2.
- Mô phỏng động lực học bằng MuJoCo.
- Xây dựng giao diện điều khiển và giám sát.
- Thu thập, phân tích và đánh giá dữ liệu điều khiển.

---

## 👨‍💻 2. Thông tin tác giả — Author

| Thông tin | Nội dung |
|---|---|
| Họ và tên | Nguyễn Vũ Đảm |
| Chuyên ngành | Điện – Điện tử |
| Trường | Đại học Kinh tế - Kỹ thuật Công nghiệp |
| Lĩnh vực nghiên cứu | Robotics, Embedded Systems, Automation |
| Định hướng nghề nghiệp | Robotics Engineer |
| Loại dự án | Personal Research & Development |
| Năm thực hiện | 2026 |

---

## 🚀 3. Chức năng chính — Features

### 3.1. Điều khiển robot

- Điều khiển robot Mecanum bốn bánh.
- Di chuyển tiến và lùi.
- Di chuyển sang trái và sang phải.
- Di chuyển theo phương chéo.
- Quay tại chỗ.
- Kết hợp chuyển động tịnh tiến và chuyển động quay.
- Điều khiển vận tốc độc lập từng bánh.
- Điều khiển bằng chế độ Manual và Auto.

### 3.2. Điều khiển tự động

Hệ thống hỗ trợ năm dạng quỹ đạo:

| STT | Quỹ đạo | Trajectory |
|---:|---|---|
| 1 | Đường thẳng | Line |
| 2 | Hình vuông | Square |
| 3 | Hình chữ nhật | Rectangle |
| 4 | Hình chữ L | L-Shape |
| 5 | Hình tam giác | Triangle |

Các quỹ đạo sử dụng chung hệ thống điều khiển vị trí, góc hướng, động học và Motor PID.

### 3.3. Mô phỏng

- Mô phỏng vật lý robot bằng MuJoCo.
- Mô phỏng cơ cấu bánh Mecanum.
- Mô phỏng động cơ và phản hồi Encoder.
- Mô phỏng dữ liệu IMU.
- Mô phỏng ma sát và tiếp xúc mặt sàn.
- Hiển thị robot trong môi trường 3D.
- Hỗ trợ chế độ Headless.
- Tách Viewer khỏi vòng điều khiển vật lý.

### 3.4. Giao diện điều khiển

- Web Dashboard.
- Điều khiển Manual.
- Điều khiển Auto.
- Hiển thị quỹ đạo 2D.
- Hiển thị trạng thái kết nối.
- Giám sát vị trí robot.
- Giám sát vận tốc bánh xe.
- Giám sát dữ liệu Encoder và IMU.
- Giám sát Motor PID.
- START, STOP, RESET và Emergency Stop.
- Serial Monitor.
- Data Logger.
- Xuất dữ liệu phục vụ phân tích.

---

## 🛠️ 4. Công nghệ sử dụng — Technology Stack

| Công nghệ | Ứng dụng |
|---|---|
| C/C++ | Lập trình hệ thống điều khiển |
| Python | Mô phỏng, xử lý dữ liệu và automation |
| ROS2 Jazzy | Kiến trúc và truyền thông robot |
| MuJoCo | Mô phỏng động lực học |
| NumPy | Tính toán dữ liệu |
| HTML/CSS/JavaScript | Web Dashboard |
| XML/MJCF | Mô hình vật lý robot |
| YAML | Cấu hình hệ thống |
| CMake | Build chương trình C++ |
| Colcon | Build ROS2 workspace |
| Autodesk Inventor | Thiết kế cơ khí |
| Ubuntu | Môi trường phát triển |
| VMware | Môi trường máy ảo |
| Graphify | Phân tích kiến trúc mã nguồn |
| Git/GitHub | Quản lý và lưu trữ mã nguồn |

---

## ⚙️ 5. Thông số kỹ thuật — Technical Specifications

### 5.1. Robot Model

| Thông số | Giá trị |
|---|---|
| Loại robot | AGV / Mobile Robot |
| Cơ cấu di chuyển | Mecanum Drive |
| Số bánh chủ động | 4 |
| Thứ tự bánh | FL, FR, RL, RR |
| Bán kính bánh mô phỏng | 0.05 m |
| Đường kính bánh mô phỏng | 100 mm |
| Wheelbase mô phỏng | 330.346 mm |
| Track width mô phỏng | 339.9 mm |
| Cảm biến | Encoder + IMU |
| Hệ thống điều khiển | Closed-loop Control |
| Môi trường mô phỏng | MuJoCo |

Các thông số trên thuộc mô hình mô phỏng hiện tại, có thể khác với thiết kế cơ khí thực tế.

### 5.2. Control System

| Thông số | Giá trị |
|---|---|
| Physics Frequency | 500 Hz |
| Physics Timestep | 0.002 s |
| Encoder Frequency | 100 Hz |
| Motor PID Frequency | 100 Hz |
| Motor Controller | PI9 |
| Kp | 0.02 |
| Ki | 0.025 |
| Kd | 0 |
| Torque Limit | ±0.2 N.m |
| Encoder Watchdog | 100 ms |
| Viewer Configuration | 5 / 10 / 20 / 30 FPS |

Tần số Physics, Encoder và PID được xác định theo thời gian mô phỏng.

Tần số thực tế theo Wall Time phụ thuộc vào tài nguyên phần cứng và Real Time Factor.

---

## 🏗️ 6. Kiến trúc hệ thống — System Architecture

```mermaid
flowchart TD
    A[Web Dashboard] --> B[Control Center]

    B --> C[Manual Control]
    B --> D[Auto Trajectory]

    D --> E[Trajectory Generator]
    E --> F[Position and Yaw Controller]

    C --> G[CMD VEL]
    F --> G

    G --> H[Mecanum Inverse Kinematics]
    H --> I[Wheel Velocity Commands]

    I --> J[Motor PI Controller]
    J --> K[Wheel Torque Commands]

    K --> L[MuJoCo Physics]

    L --> M[Encoder]
    L --> N[IMU]
    L --> O[Ground Truth]

    M --> J
    M --> P[Forward Kinematics]
    P --> Q[Odometry]
    N --> Q

    Q --> F
    Q --> A

    L --> R[State Snapshot]
    R --> S[Independent 3D Viewer]

    O --> T[Performance Evaluation]

    M --> U[Data Logger]
    N --> U
    J --> U
    Q --> U
    O --> U
```

### Nguyên tắc thiết kế

- Kiến trúc module.
- Phân tách tầng điều khiển và tầng mô phỏng.
- Phân tách tầng điều khiển và tầng hiển thị.
- Truyền thông giữa các module thông qua ROS2.
- Điều khiển vòng kín sử dụng phản hồi cảm biến.
- Ground Truth chỉ phục vụ đánh giá mô phỏng.
- Không sử dụng Ground Truth làm tín hiệu phản hồi điều khiển robot.

---

## 📐 7. Động học robot — Mecanum Kinematics

### 7.1. Quy ước tọa độ

- Trục X: hướng tiến của robot.
- Trục Y: hướng trái của robot.
- Trục Z: hướng lên trên.
- Wz: vận tốc góc quanh trục Z.
- Chiều quay dương: ngược chiều kim đồng hồ.

Thứ tự bánh:

```text
             FRONT
               ↑

       FL             FR
        ┌─────────────┐
        │             │
        │     AGV     │
        │             │
        └─────────────┘
       RL             RR

              REAR
```

### 7.2. Inverse Kinematics

Chuyển đổi vận tốc robot thành vận tốc góc của từng bánh:

$$
\omega_{FL} =
\frac{V_x - V_y - K\omega_z}{r}
$$

$$
\omega_{FR} =
\frac{V_x + V_y + K\omega_z}{r}
$$

$$
\omega_{RL} =
\frac{V_x + V_y - K\omega_z}{r}
$$

$$
\omega_{RR} =
\frac{V_x - V_y + K\omega_z}{r}
$$

Trong đó:

- r: bán kính bánh xe.
- K: tổng khoảng cách từ tâm robot đến trục bánh theo hai phương.
- Vx: vận tốc theo trục X.
- Vy: vận tốc theo trục Y.
- Wz: vận tốc góc của robot.

### 7.3. Forward Kinematics

Chuyển đổi vận tốc góc bánh xe thành vận tốc robot:

$$
V_x =
\frac{r}{4}
(\omega_{FL}+\omega_{FR}+\omega_{RL}+\omega_{RR})
$$

$$
V_y =
\frac{r}{4}
(-\omega_{FL}+\omega_{FR}+\omega_{RL}-\omega_{RR})
$$

$$
\omega_z =
\frac{r}{4K}
(-\omega_{FL}+\omega_{FR}-\omega_{RL}+\omega_{RR})
$$

---

## 🎯 8. Hệ thống điều khiển — Control System

Hệ thống điều khiển được xây dựng theo nhiều tầng:

```mermaid
flowchart TD
    A[Target Trajectory]
    B[Position Controller]
    C[Yaw Controller]
    D[Velocity Command]
    E[Mecanum IK]
    F[Wheel Velocity Setpoint]
    G[Motor PI Controller]
    H[Motor Torque]
    I[Robot Physics]
    J[Encoder and IMU]
    K[Odometry]

    A --> B
    A --> C
    B --> D
    C --> D
    D --> E
    E --> F
    F --> G
    G --> H
    H --> I
    I --> J
    J --> G
    J --> K
    K --> B
    K --> C
```

### 8.1. Motor PID Controller

Công thức PID tổng quát:

$$
u(t)=K_p e(t)
+K_i\int_0^t e(\tau)d\tau
+K_d\frac{de(t)}{dt}
$$

Sai số vận tốc:

$$
e(t)=\omega_{target}(t)-\omega_{actual}(t)
$$

Phiên bản hiện tại sử dụng bộ điều khiển PI9:

```yaml
Kp: 0.02
Ki: 0.025
Kd: 0.0
torque_limit: 0.2
```

Các chức năng:

- Closed-loop velocity control.
- Independent wheel control.
- Integral accumulation.
- Anti-windup.
- Torque saturation.
- Feedback validation.
- Watchdog protection.
- Zero-torque fault handling.

### 8.2. Position Controller

Bộ điều khiển vị trí sử dụng sai số giữa vị trí đặt và vị trí ước lượng từ Odometry.

$$
e_x=x_{target}-x_{odom}
$$

$$
e_y=y_{target}-y_{odom}
$$

Mục tiêu:

- Điều khiển robot tiến tới vị trí đặt.
- Giảm sai số bám quỹ đạo.
- Giới hạn vận tốc.
- Điều chỉnh chuyển động theo hệ tọa độ robot.

### 8.3. Yaw Controller

$$
e_{\theta}
=
\operatorname{wrap}
(\theta_{target}-\theta_{odom})
$$

Bộ điều khiển Yaw có nhiệm vụ duy trì và điều chỉnh góc hướng robot trong quá trình di chuyển.

### 8.4. Final Settling

Robot cần đáp ứng các điều kiện hội tụ trước khi báo hoàn thành:

- Sai số vị trí nằm trong giới hạn.
- Sai số Yaw nằm trong giới hạn.
- Vận tốc thân robot đủ nhỏ.
- Vận tốc bánh xe đủ nhỏ.
- Duy trì trạng thái ổn định trong khoảng thời gian quy định.

Các ngưỡng settling hiện tại vẫn cần được nghiệm thu thực tế.

---

## 📡 9. ROS2 Communication

Các ROS2 package chính:

| Package | Chức năng |
|---|---|
| agv_description | Thông tin và mô tả robot |
| agv_interfaces | Giao diện dữ liệu |
| agv_kinematics | Forward và Inverse Kinematics |
| agv_controller | Motor PID và Watchdog |
| agv_odometry | Ước lượng vị trí robot |
| agv_trajectory | Điều khiển quỹ đạo và Control Center |
| agv_mujoco_bridge | Kết nối ROS2 với MuJoCo |
| agv_bringup | Khởi động và cấu hình hệ thống |

### Luồng dữ liệu điều khiển

```mermaid
flowchart LR
    A[CMD VEL] --> B[Kinematics]
    B --> C[Wheel Command]
    C --> D[Motor Controller]
    D --> E[Wheel Torque]
    E --> F[MuJoCo Bridge]
    F --> G[Joint States]
    G --> D
    G --> H[Forward Kinematics]
    H --> I[Odometry]
```

### Các topic quan trọng

| Topic | Nội dung |
|---|---|
| /clock | Simulation Clock |
| /cmd_vel | Lệnh vận tốc robot |
| /wheel/command | Vận tốc đặt của bánh |
| /wheel/torque_command | Torque điều khiển bánh |
| /joint_states | Phản hồi trạng thái bánh xe |
| /kinematics/twist | Vận tốc tính từ động học |
| /diagnostics | Thông tin chẩn đoán |

Danh sách topic đầy đủ và kiểu message được xác định trong mã nguồn ROS2 của dự án.

---

## 🖥️ 10. MuJoCo Simulation

MuJoCo được sử dụng để mô phỏng:

- Cấu trúc cơ khí robot.
- Động lực học.
- Khối lượng và quán tính.
- Ma sát.
- Tiếp xúc giữa bánh xe và mặt sàn.
- Động cơ.
- Encoder.
- IMU.
- Ground Truth.
- Chuyển động robot Mecanum.

### Kiến trúc Viewer

```mermaid
flowchart LR
    subgraph Control
        A[Physics Engine]
        B[ROS2 Bridge]
        C[Sensor Feedback]
        A --> B
        A --> C
    end

    A --> D[Latest State Snapshot]

    subgraph Visualization
        E[Independent Viewer Process]
        F[3D Rendering]
        E --> F
    end

    D --> E
```

Viewer sử dụng process riêng để giảm ảnh hưởng của hiển thị 3D lên vòng điều khiển.

Viewer không trực tiếp điều khiển robot, không tạo nguồn Simulation Clock thứ hai và có thể bỏ frame hiển thị khi cần thiết.

---

## 🛡️ 11. Safety System

Hệ thống được tích hợp các cơ chế bảo vệ:

- Encoder Watchdog.
- Command Watchdog.
- Feedback validation.
- Simulation Clock validation.
- Fault Latch.
- Emergency Stop.
- Zero Torque.
- Connection Readiness.
- Manual Reset.

```mermaid
stateDiagram-v2
    [*] --> INITIALIZING
    INITIALIZING --> READY: Valid feedback
    READY --> RUNNING: START
    RUNNING --> COMPLETED: Settling satisfied
    RUNNING --> STOPPED: STOP
    RUNNING --> FAULT: Timeout or invalid feedback
    READY --> FAULT: Feedback fault
    RUNNING --> EMERGENCY_STOP: E-stop
    FAULT --> INITIALIZING: RESET
    EMERGENCY_STOP --> INITIALIZING: RESET
    COMPLETED --> READY
    STOPPED --> READY
```

Sơ đồ trên minh họa các trạng thái vận hành chính.

Khi xuất hiện lỗi nghiêm trọng, hệ thống chuyển sang trạng thái an toàn và không tự động tiếp tục chuyển động sau Fault.

---

## 📂 12. Cấu trúc dự án — Project Structure

```text
Mujoco_AGV/
│
├── Program/
│   ├── Firmware/
│   │
│   ├── ROS2/
│   │   └── ros2_ws/
│   │       └── src/
│   │           ├── agv_description/
│   │           ├── agv_interfaces/
│   │           ├── agv_kinematics/
│   │           ├── agv_controller/
│   │           ├── agv_odometry/
│   │           ├── agv_trajectory/
│   │           ├── agv_mujoco_bridge/
│   │           └── agv_bringup/
│   │
│   └── Simulation/
│       └── MuJoCo/
│           ├── models/
│           ├── meshes/
│           └── scripts/
│
├── Docs/
│   ├── Architecture/
│   ├── Technical/
│   └── Archive/
│
├── Tests/
│   ├── Unit/
│   ├── Integration/
│   ├── Simulation/
│   ├── Trajectories/
│   ├── Automation/
│   └── Results/
│
├── AI/
│   ├── PROJECT.md
│   ├── ARCHITECTURE.md
│   ├── STATE.md
│   ├── TASKS.md
│   ├── DECISIONS.md
│   ├── HANDOFF.md
│   ├── TEST_PLAN.md
│   └── PLUGINS.md
│
├── AI_MEMORY/
├── graphify-out/
├── AGENTS.md
├── README.md
└── run_agv.py
```

Cây thư mục thể hiện các thành phần chính, không liệt kê toàn bộ file nghiên cứu và dữ liệu thử nghiệm.

---

## 💻 13. Môi trường phát triển — Development Environment

### Software

| Phần mềm | Môi trường |
|---|---|
| Host OS | Windows |
| Virtual Machine | VMware |
| Guest OS | Ubuntu 24.04 |
| ROS2 | Jazzy |
| Python | 3.12 |
| MuJoCo | Python Package |
| Compiler | GCC/G++ |
| IDE | Visual Studio Code |

### Cấu hình máy ảo đang sử dụng

| Thành phần | Cấu hình |
|---|---|
| CPU | Intel Core i5-1135G7 |
| Virtual CPU | 4 vCPU |
| RAM | 8 GB |
| Graphics | VMware SVGA3D |
| OpenGL | 4.3 |

Cấu hình này là môi trường phát triển hiện tại, không phải yêu cầu phần cứng tối thiểu đã được xác nhận.

---

## 📥 14. Cài đặt — Installation

### 14.1. Clone Repository

```bash
git clone <YOUR_REPOSITORY_URL>
cd Mujoco_AGV
```

### 14.2. Kiểm tra ROS2

```bash
source /opt/ros/jazzy/setup.bash
ros2 --help
```

### 14.3. Tạo môi trường Python nếu chưa có

```bash
python3 -m venv ~/mujoco_ws/.venv \
    --system-site-packages
```

Kích hoạt:

```bash
source ~/mujoco_ws/.venv/bin/activate
```

Cài đặt các dependency cơ bản:

```bash
python3 -m pip install mujoco numpy
```

Kiểm tra MuJoCo:

```bash
python3 -c "import mujoco; print(mujoco.__version__)"
```

Các dependency bổ sung cần được cài đặt theo cấu hình và tài liệu môi trường thực tế của dự án.

### 14.4. Cài dependency ROS2

Trong môi trường đã có rosdep:

```bash
cd Program/ROS2/ros2_ws

rosdep install \
    --from-paths src \
    --ignore-src \
    -r -y
```

Sau đó quay về thư mục gốc dự án.

---

## ▶️ 15. Hướng dẫn sử dụng — Quick Start

### 15.1. Kết nối Shared Folder trên VMware

Nếu sử dụng thư mục chia sẻ Windows - Ubuntu:

```bash
ls /mnt/hgfs/
```

Nếu Shared Folder chưa được mount:

```bash
sudo mkdir -p /mnt/hgfs

sudo vmhgfs-fuse .host:/ /mnt/hgfs \
    -o allow_other
```

Truy cập dự án:

```bash
cd /mnt/hgfs/Mujoco_AGV/
```

Nếu clone trực tiếp repository trên Ubuntu, sử dụng đường dẫn thư mục đã clone thay cho đường dẫn Shared Folder.

### 15.2. Thiết lập môi trường

```bash
source /opt/ros/jazzy/setup.bash

source ~/mujoco_ws/.venv/bin/activate

cd /mnt/hgfs/Mujoco_AGV/
```

### 15.3. Build dự án

```bash
python3 run_agv.py --mode build
```

### 15.4. Chạy mô phỏng 3D

```bash
python3 run_agv.py --mode demo
```

Chế độ nhẹ:

```bash
python3 run_agv.py --mode demo --viewer-fps 5
```

Các chế độ khác:

```bash
python3 run_agv.py --mode demo --viewer-fps 10
```

```bash
python3 run_agv.py --mode demo --viewer-fps 20
```

```bash
python3 run_agv.py --mode demo --viewer-fps 30
```

### 15.5. Chạy Headless

```bash
python3 run_agv.py --mode demo --headless
```

### 15.6. Mở Web Dashboard

Mở Terminal thứ hai:

```bash
xdg-open http://127.0.0.1:8765/
```

Hoặc truy cập trực tiếp:

```text
http://127.0.0.1:8765/
```

### 15.7. Dừng chương trình

Tại Terminal đang chạy DEMO:

```text
Ctrl + C
```

Không chạy nhiều phiên DEMO đồng thời.

---

## 🎮 16. Web Dashboard

Dashboard là giao diện điều khiển và giám sát trung tâm.

### Manual Mode

- Điều khiển hướng di chuyển.
- Điều khiển vận tốc.
- Điều khiển chuyển động quay.
- Điều khiển đa hướng.

### Auto Mode

- Chọn quỹ đạo.
- Thiết lập thông số.
- START.
- Theo dõi tiến trình.
- Theo dõi Waypoint.
- Theo dõi sai số.
- STOP.
- RESET.

### Monitoring

- System Status.
- Connection Status.
- Control Readiness.
- Viewer Status.
- Encoder Feedback.
- IMU Feedback.
- Motor PID.
- Torque.
- Odometry.
- Ground Truth.
- Frequency.
- Real Time Factor.
- Watchdog.

### Serial Monitor

Hỗ trợ theo dõi các nhóm dữ liệu:

```text
[SYSTEM]
[TRAJECTORY]
[WAYPOINT]
[TARGET]
[CMD_VEL]
[ENCODER]
[PID]
[TORQUE]
[IMU]
[ODOMETRY]
[GROUND_TRUTH]
[ERROR]
[FREQUENCY]
[WATCHDOG]
```

Dữ liệu có thể được ghi lại và xuất ra để phục vụ nghiên cứu, phân tích và debug.

---

## 🧪 17. Kiểm thử — Testing

### 17.1. Connection Test

```bash
python3 run_agv.py --mode connection-test
```

Chương trình kiểm tra lần lượt:

| Test | Chế độ | Thời gian lấy mẫu |
|---|---|---|
| A1 | Headless | 60 giây |
| A2 | Viewer 5 FPS | 60 giây |
| A3 | Viewer 10 FPS | 60 giây |
| A4 | Viewer 20 FPS | 60 giây |

Robot không thực hiện quỹ đạo trong bài kiểm thử này.

Các thông số đánh giá:

- Control Readiness.
- Encoder Feedback.
- Encoder Gap.
- Physics Frequency.
- PID Frequency.
- Real Time Factor.
- Watchdog.
- Viewer Performance.

### 17.2. Trajectory Test

Kiểm thử năm dạng quỹ đạo:

```bash
python3 run_agv.py --mode trajectory-test
```

Kiểm thử kết hợp Viewer 3D:

```bash
python3 run_agv.py \
    --mode trajectory-test \
    --suite-viewer \
    --viewer-fps 5
```

### 17.3. Launcher Help

Xem các tùy chọn hiện có:

```bash
python3 run_agv.py --help
```

### 17.4. Debug Data

Dữ liệu kiểm thử được lưu trong:

```text
~/AGV_Debug/
```

Các thư mục chính:

```text
AGV_Debug/
├── Automation/
│   ├── Build/
│   ├── ConnectionTest/
│   └── TrajectorySuite/
├── serial_monitor/
└── runs/
```

---

## 📊 18. Kết quả nghiên cứu — Experimental Results

### Connection Test

Kết quả kiểm thử sau khi nâng tài nguyên máy ảo lên 4 vCPU và 8 GB RAM, đồng thời bổ sung công cụ đo thời gian:

| Mode | RTF | Encoder Max Gap | Result |
|---|---:|---:|---|
| Headless | 0.949 | 142.77 ms | FAIL |
| Viewer 5 FPS | 0.784 | 37.81 ms | PASS |
| Viewer 10 FPS | N/A | N/A | FAIL - Startup |
| Viewer 20 FPS | 0.712 | 41.25 ms | PASS |

Kết quả cho thấy hệ thống có khả năng hoạt động ổn định trong một số cấu hình kiểm thử IDLE.

Chế độ Viewer 5 FPS được ưu tiên sử dụng trong quá trình phát triển hiện tại.

### Trajectory Validation

| Quỹ đạo | Đã triển khai | Nghiệm thu |
|---|---|---|
| Line | Yes | In Progress |
| Square | Yes | In Progress |
| Rectangle | Yes | Pending |
| L-Shape | Yes | Pending |
| Triangle | Yes | Pending |

Việc hoàn thành kiểm thử kết nối không đồng nghĩa với việc đã nghiệm thu độ chính xác chuyển động.

Các kết quả cần tiếp tục được đánh giá thông qua dữ liệu toàn phiên, sai số vị trí, sai số góc hướng và độ ổn định của hệ thống.

---

## 📈 19. Performance Evaluation

Các tiêu chí đánh giá:

- Position Error.
- Yaw Error.
- Cross-track Error.
- Tracking RMSE.
- Wheel Velocity RMSE.
- Motor Response.
- Torque Saturation.
- Encoder Receive Gap.
- Physics Frequency.
- PID Frequency.
- Real Time Factor.
- Connection Stability.
- Settling Time.

Công thức RMSE:

$$
RMSE =
\sqrt{\frac{1}{N}\sum_{i=1}^{N}
(y_i-\hat{y}_i)^2}
$$

Ground Truth được sử dụng làm dữ liệu tham chiếu để đánh giá độ chính xác của mô hình và thuật toán.

---

## 🧠 20. AI-Assisted Development

Dự án sử dụng các công cụ AI hỗ trợ quá trình phát triển phần mềm:

- OpenAI Codex.
- Graphify.
- AI Context Management.
- AI-assisted Debugging.
- Code Analysis.
- Documentation Generation.

AI được sử dụng để hỗ trợ:

- Phân tích kiến trúc mã nguồn.
- Hỗ trợ phát triển chương trình.
- Phân tích lỗi.
- Kiểm tra thuật toán.
- Viết Unit Test.
- Phân tích dữ liệu kiểm thử.
- Cập nhật tài liệu.
- Quản lý context dự án.

Các quyết định kỹ thuật và kết quả kiểm thử cần được đối chiếu với mã nguồn và dữ liệu thực tế.

### Graphify

Sơ đồ quan hệ mã nguồn được lưu tại:

```text
graphify-out/
```

Các file quan trọng:

- [Graphify Architecture](graphify-out/graph.html)
- [Graphify Report](graphify-out/GRAPH_REPORT.md)
- [System Architecture](Docs/Architecture/README.md)

---

## 🔧 21. Troubleshooting

### Shared Folder không tồn tại

```bash
sudo mkdir -p /mnt/hgfs

sudo vmhgfs-fuse .host:/ /mnt/hgfs \
    -o allow_other
```

### ROS2 chưa được source

```bash
source /opt/ros/jazzy/setup.bash
```

### Python Environment chưa được kích hoạt

```bash
source ~/mujoco_ws/.venv/bin/activate
```

### Dashboard không kết nối

Kiểm tra:

- DEMO đang chạy.
- ROS2 Bridge hoạt động.
- Encoder và IMU có dữ liệu.
- Motor Controller đang Ready.
- Hệ thống không ở trạng thái Fault.
- Dashboard đang sử dụng đúng địa chỉ.

### Encoder Timeout

Kiểm tra:

- Encoder Age.
- Encoder Receive Gap.
- Motor Watchdog.
- ROS2 Publisher.
- Subscriber Callback.
- CPU Load.
- Viewer Performance.
- First Fault Log.

Không vô hiệu hóa Watchdog hoặc tăng Timeout tùy tiện để bỏ qua lỗi.

### Viewer 3D chạy chậm

Có thể sử dụng chế độ Viewer nhẹ:

```bash
python3 run_agv.py --mode demo --viewer-fps 5
```

Hoặc chế độ Headless:

```bash
python3 run_agv.py --mode demo --headless
```

---

## 🗺️ 22. Roadmap

### Phase 01 — Foundation

- [x] Robot mechanical concept.
- [x] MuJoCo model.
- [x] ROS2 workspace.
- [x] Development environment.

### Phase 02 — Motion Control

- [x] Mecanum inverse kinematics.
- [x] Mecanum forward kinematics.
- [x] Encoder feedback.
- [x] Motor PID controller.
- [x] IMU integration.
- [x] Odometry.

### Phase 03 — Autonomous Control

- [x] Position controller.
- [x] Yaw controller.
- [x] Trajectory generator.
- [x] Line trajectory.
- [x] Square trajectory.
- [x] Rectangle trajectory.
- [x] L-shape trajectory.
- [x] Triangle trajectory.

### Phase 04 — Monitoring and Safety

- [x] Web Dashboard.
- [x] Manual control.
- [x] Auto control.
- [x] Serial Monitor.
- [x] Data Logger.
- [x] Watchdog.
- [x] Fault Latch.
- [x] Emergency Stop implementation.

### Phase 05 — Validation

- [x] Connection Test implementation.
- [x] Trajectory Test implementation.
- [x] Independent Viewer process.
- [x] Timing instrumentation.
- [x] Graphify architecture analysis.
- [ ] Complete connection stability validation.
- [ ] Complete five-trajectory validation.
- [ ] Physical accuracy evaluation.
- [ ] Final release acceptance.

### Phase 06 — Future Development

- [ ] Real robot integration.
- [ ] STM32/ESP32 firmware integration.
- [ ] Hardware communication.
- [ ] Sensor fusion improvement.
- [ ] Path planning.
- [ ] Autonomous navigation.
- [ ] Obstacle avoidance.
- [ ] Real-world testing.

Các mục đã đánh dấu hoàn thành thể hiện chức năng đã được triển khai, không mặc định toàn bộ chức năng đã vượt qua kiểm thử nghiệm thu.

---

## 📚 23. References

- [ROS2 Documentation](https://docs.ros.org/en/jazzy/)
- [MuJoCo Documentation](https://mujoco.readthedocs.io/)
- [Python Documentation](https://docs.python.org/3/)
- [NumPy Documentation](https://numpy.org/doc/)
- [Ubuntu Documentation](https://documentation.ubuntu.com/)
- [Git Documentation](https://git-scm.com/doc)
- [GitHub Documentation](https://docs.github.com/)

---

## 📌 24. Project Status

**Current Version: V1.0.0-rc.1**

**Development Status: Simulation and Validation**

Phiên bản hiện tại tập trung vào xây dựng và kiểm thử hệ thống điều khiển robot AGV trong môi trường mô phỏng.

Các chức năng điều khiển chính, mô hình vật lý, ROS2 Communication, Dashboard và hệ thống thu thập dữ liệu đã được triển khai.

Độ ổn định kết nối, lỗi Timeout gián đoạn và độ chính xác của toàn bộ năm quỹ đạo vẫn đang được tiếp tục xác minh.

---

## 👤 25. Developer

**Nguyễn Vũ Đảm**

Electrical & Electronics Engineering Student

Robotics | Embedded Systems | Automation | Control Systems

University of Economics - Technology for Industries

Vietnam — 2026

---

<div align="center">

### 🤖 AGV ROBOT — ROS2 & MUJOCO

**From Simulation to Real Robotics**

Research • Design • Control • Simulation • Development

⭐ Star this repository if you find it useful.

</div>
