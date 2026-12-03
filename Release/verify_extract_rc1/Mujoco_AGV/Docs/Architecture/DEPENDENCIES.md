# Phụ thuộc mã và tổ chức

```mermaid
flowchart TD
  Launcher[run_agv.py] --> Suite[Tests/Automation/trajectory_suite.py]
  Launcher --> Master[Tests/Automation/master_tests.py]
  Launcher --> Common[Tests/Automation/common.py]
  Launcher --> Launch[agv_bringup/master.launch.py]
  Launch --> Bridge[agv_mujoco_bridge]
  Launch --> Kin[agv_kinematics]
  Launch --> Ctrl[agv_controller]
  Launch --> Odom[agv_odometry]
  Launch --> Traj[agv_trajectory]
  Bridge --> Models[MuJoCo models và mesh]
  Kin --> Desc[agv_description robot.yaml]
  Traj --> Planning[planning.py]
  Traj --> Serial[serial_monitor.py và web/index.html]
```

```text
./
├── run_agv.py, README.md, AGENTS.md
├── Program/ROS2/ros2_ws/src/     ROS 2 packages
├── Program/Simulation/MuJoCo/    models, meshes, scripts
├── Tests/Automation/             helper launcher và pipeline
├── Tests/Unit/, Results/, CSV/   test và dữ liệu nghiên cứu
├── Docs/Architecture/            sơ đồ kiểm tra từ source
├── AI/ và AI/Archive/            trạng thái hiện tại và lịch sử
└── graphify-out/                 graph AST
```

Graphify 0.9.122 code-only: XML, YAML, nội dung tài liệu và quan hệ topic ROS không được trích ngữ nghĩa; một số file không cho symbol. Chẩn đoán graph ban đầu có 6 self-loop; graph có thể thiếu cạnh, chỉ dùng làm chỉ mục. Đối chiếu source và cấu hình trước khi sửa/xóa. Xem `graphify-out/GRAPH_REPORT.md` và `graph.html`.
