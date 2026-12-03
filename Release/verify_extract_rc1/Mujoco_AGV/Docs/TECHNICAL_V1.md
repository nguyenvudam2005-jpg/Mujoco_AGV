# Tổng hợp kỹ thuật V1.0.0-rc.1

Tài liệu này là chỉ mục hiện hành; lịch sử tại AI/Archive và Docs/B45 có thể mô tả phiên bản trước. Mã và cấu hình mới là nguồn xác nhận cuối cùng.

- [Kiến trúc hệ thống, Viewer](Architecture/SYSTEM_ARCHITECTURE.md), [ROS node/topic](Architecture/ROS2_GRAPH.md), [data flow và logging](Architecture/DATA_FLOW.md), [state machine và watchdog](Architecture/STATE_MACHINE.md), [phụ thuộc](Architecture/DEPENDENCIES.md).
- [Thông số robot](ROBOT_SPEC.md), [hệ tọa độ](COORDINATE_SYSTEM.md), [Mecanum IK/FK](KINEMATICS.md), [motor và điều khiển](Architecture/CONTROL_SYSTEM.md), [kiểm thử](../AI/TEST_PLAN.md), [cài đặt](INSTALLATION.md), [hướng dẫn](../README.md).
- Bridge sở hữu physics MjData; Viewer process dùng snapshot và MjData riêng. Clock/sensor mang simulation time; watchdog motor dùng steady time. ROS X tiến Y trái Z lên, bánh FL/FR/RL/RR. Ground truth chỉ đánh giá.
- Encoder joint position/velocity từ MuJoCo → `/joint_states` → motor và FK. IMU gyro/accel → `/imu/data`; odometry dùng FK và gyro, không dùng orientation IMU hay ground truth. Độ phân giải encoder và phần cứng IMU thật chưa xác nhận.
- Điều khiển pose P dùng sai số world chuyển sang body, yaw đặt theo cấu hình. `planning.py` tạo tham chiếu năm hình theo simulation time; waypoint đổi theo thời gian, không xác nhận dừng tại từng điểm. Completion thêm kiểm tra tốc độ/dwell, các ngưỡng là giả định chưa nghiệm thu.
- Motor PID dùng encoder timestamp cho dt, giới hạn torque và watchdog. DEMO tạo bản sao PI9 Kp=0,02 Ki=0,025 Kd=0, ±0,2 N·m; cấu hình nguồn có gain khác. PI9 là lựa chọn thực nghiệm đối chứng, không chứng nhận tối ưu hay an toàn robot thật. Các lý do và bằng chứng B45 phải đọc cùng báo cáo gốc.
- Dashboard dùng HTTP polling; control center quyết định readiness và khóa START, E-stop gọi service, RESET yêu cầu launcher khởi tạo stack. Serial Monitor là snapshot, không đại diện mọi mẫu PID; export theo Run ID, First Fault có giới hạn bộ đệm.

## Phụ thuộc và tái tạo

Ubuntu, ROS 2 Jazzy, colcon, C++17, Python, rclpy, ament, launch/launch_ros, các ROS message/service packages trong bảy `package.xml`, yaml-cpp và tinyxml2 theo package; Python cần MuJoCo, NumPy, PyYAML, setuptools và pytest cho unit tests. `setup.py` không khóa MuJoCo/NumPy: phải tự xác minh cùng interpreter ROS; không có lockfile đảm bảo tái tạo tuyệt đối. Windows đã thấy Python 3.12.10, MuJoCo 4.0.1, NumPy 2.5.5, PyYAML 6.0.4; không suy ra phiên bản Ubuntu. Người dùng trước đó báo Python Ubuntu 3.12.3 và MuJoCo 4.0.1. `package.xml`/`setup.py` hiện ghi version 0.0.0, maintainer TBD và license TODO; VERSION là phiên bản gói RC, không phải phiên bản từng package hay giấy phép đã xác định.

Launcher mặc định dùng `~/mujoco_ws/.venv/bin/python3`, `/opt/ros/jazzy/setup.bash`, `/usr/bin/colcon`, build ngoài source ở `~/AGV_Build` và dữ liệu ở `~/AGV_Debug`. Có biến AGV_PYTHON, AGV_ROS_SETUP, AGV_COLCON, AGV_BUILD_ROOT, AGV_DEBUG_ROOT, AGV_TEST_DOMAIN. MJCF tham chiếu mesh tương đối; không chuyển model riêng khỏi thư mục meshes.
