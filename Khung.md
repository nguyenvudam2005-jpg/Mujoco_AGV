# Khung dự án dự kiến

Sơ đồ này mô tả cấu trúc mục tiêu, không khẳng định các package hoặc mô hình đã được triển khai. Trạng thái thực tế xem [README.md](README.md) và [AI/STATE.md](AI/STATE.md). Các thư mục `Tests/Results/CSV`, `Tests/Results/Plots` và `agv_interfaces` cũng đang tồn tại; vị trí lưu chuẩn và nhu cầu custom interface chưa được quyết định.

```text
AGV_Trajectory_Tracking/
├── Program/                      # Toàn bộ code chạy
│   ├── Firmware/                 # Thiết bị thực (STM32/ESP32)
│   ├── ROS2/                     # Hệ điều khiển chính
│   │   └── ros2_ws/
│   │       ├── src/              # Package nguồn
│   │   │   ├── agv_description/      # Mô tả robot
│   │   │   ├── agv_kinematics/       # Động học Mecanum
│   │   │   ├── agv_controller/       # PID controller
│   │   │   ├── agv_trajectory/       # Sinh quỹ đạo
│   │   │   ├── agv_odometry/         # Vị trí robot
│   │   │   ├── agv_mujoco_bridge/    # **Quan trọng: Kết nối Mujoco-ROS2**
│   │   │   └── agv_bringup/          # Launch hệ thống
│   │   ├── build/                    # Sinh tự động
│   │   ├── install/                  # Sinh tự động
│   │   └── log/                      # Nhật ký build
│   └── Simulation/                 # Mô phỏng
│       └── MuJoCo/
│           ├── models/               # MJCF/XML models
│           │   ├── robot.xml         # Mô hình robot
│           │   ├── environment.xml   # Môi trường
│           │   └── world.xml         # World file
│           ├── scenes/               # Các scene mô phỏng
│           ├── meshes/               # Mô hình 3D
│           └── scripts/               # Script hỗ trợ
│               ├── generate_model.py  # Tự động tạo mô hình
│               ├── run_simulation.py  # Chạy mô phỏng
│               └── parse_logs.py      # Phân tích dữ liệu
│
├── Docs/                         # Tài liệu kỹ thuật
│   ├── REQUIREMENTS.md      # Yêu cầu bài toán
│   ├── ROBOT_SPEC.md        # Thông số kỹ thuật
│   ├── KINEMATICS.md        # Công thức động học
│   ├── CONTROL_THEORY.md    # Lý thuyết PID
│   ├── ROS2_TOPICS.md       # Topic, Message
│   ├── COORDINATE_SYSTEM.md # Quy ước tọa độ
│   ├── INSTALLATION.md      # Cài đặt môi trường
│   └── USER_GUIDE.md        # Hướng dẫn mô phỏng
│
├── Tests/                      # Kiểm thử & Đánh giá
│   ├── Unit/              # Test hàm, module
│   ├── Integration/       # Test kết nối module
│   ├── Simulation/        # Test mô phỏng
│   ├── Trajectories/      # Test các dạng quỹ đạo
│   ├── Results/           # Kết quả thực nghiệm
│   ├── CSV/               # Dữ liệu vị trí/góc/sai số
│   └── Plots/             # Đồ thị đánh giá
│
├── AI/                       # Kiến thức Claude/Codex
│   ├── PROJECT.md          # Mục tiêu, phạm vi
│   ├── ARCHITECTURE.md     # Kiến trúc, luồng dữ liệu
│   ├── STATE.md            # Trạng thái hiện tại
│   ├── TASKS.md            # Danh sách công việc
│   ├── DECISIONS.md        # Quyết định kỹ thuật
│   ├── HANDOFF.md          # Bàn giao Claude ↔ Codex
│   ├── TEST_PLAN.md        # Kế hoạch kiểm thử
│   ├── PLUGINS.md          # Công cụ, plugin
│   └── prompts/            # Prompt tái sử dụng
│
├── AI_MEMORY/              # 💾 BỀM NHỚ PERSISTENT
│   ├── user_*.md           # Thông tin user
│   ├── feedback_*.md       # Phản hồi cách tiếp cận
│   ├── project_*.md        # Thông tin dự án
│   └── reference_*.md      # Con trỏ tài nguyên
│
├── .claude/                # Cấu hình cho Claude
│   ├── settings.json       # Cấu hình dự án
│   ├── rules/              # Quy tắc lập trình
│   ├── agents/             # AI Agent chuyên biệt
│   └── skills/             # Skill riêng dự án
│
├── .codex/                 # Cấu hình cho Codex
│   └── config.toml         # Cấu hình Codex
│
├── .mcp.json               # Cấu hình MCP Claude
├── graphify-out/           # Dữ liệu Graphify
├── README.md               # Giới thiệu dự án
└── CLAUDE.md               # Chỉ dẫn Claude cấp dự án
```
