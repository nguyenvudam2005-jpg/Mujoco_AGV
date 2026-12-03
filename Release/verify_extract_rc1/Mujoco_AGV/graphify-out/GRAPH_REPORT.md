# Graph Report - Mujoco  (2026-12-03)

## Corpus Check
- 93 files · ~62,986 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 21 file(s) not represented in the graph (top: .xml 13, (none) 4, .cfg 2)

## Summary
- 946 nodes · 1984 edges · 51 communities (37 shown, 14 thin omitted)
- Extraction: 95% EXTRACTED · 5% INFERRED · 0% AMBIGUOUS · INFERRED: 94 edges (avg confidence: 0.85)
- Token cost: 0 input · 0 output

## Community Hubs (Navigation)
- json
- wheel_pid_manager.hpp
- pathlib
- test_motor_node_ros.launch.py
- FL
- BridgeNode
- MotorControlLogic
- MotorControllerNode
- WheelPIDManager
- motor_control_logic.cpp
- PIDController
- NodeLogic
- KinematicsNode
- phase05.launch.py
- math
- EncoderTiming
- test_viewer_snapshot.py
- odometry_node.py
- math
- ControlState
- pid_controller.cpp
- bridge_node.py
- robot_geometry
- RobotGeometry
- ros__parameters
- pid_controller.hpp
- PIDConfig
- PIDStatus
- RateRecorder
- Observer
- main
- actuator_contract
- WheelDiagnostic
- stdexcept
- test_master_demo_core.py
- test_idle_connection_suite_runs_four_isolated_modes
- test_five_cases_restart_and_check_run_evidence
- ros__parameters
- test_wheel_pid_manager.cpp
- wheel_pid_config_yaml.cpp
- TestNodeROS
- ros__parameters
- test_forward.cpp
- TestMotorNode
- Wheel

## God Nodes (most connected - your core abstractions)
1. `MotorControlLogic` - 74 edges
2. `MotorControllerNode` - 43 edges
3. `WheelPIDManager` - 32 edges
4. `PIDController` - 30 edges
5. `ControlCenter` - 24 edges
6. `WheelPIDResult` - 23 edges
7. `NodeLogic` - 21 edges
8. `EncoderTiming` - 18 edges
9. `BridgeNode` - 17 edges
10. `KinematicsNode` - 17 edges

## Surprising Connections (you probably didn't know these)
- `build()` --calls--> `new_run()`  [INFERRED]
  run_agv.py → Tests/Automation/common.py
- `build()` --calls--> `run_logged()`  [INFERRED]
  run_agv.py → Tests/Automation/common.py
- `demo()` --calls--> `new_run()`  [INFERRED]
  run_agv.py → Tests/Automation/common.py
- `demo()` --calls--> `prepare_pi9()`  [INFERRED]
  run_agv.py → Tests/Automation/run_motor_pid.py
- `environment()` --calls--> `sourced_environment()`  [INFERRED]
  run_agv.py → Tests/Automation/common.py

## Import Cycles
- None detected.

## Communities (51 total, 14 thin omitted)

### Community 0 - "json"
Cohesion: 0.06
Nodes (50): main(), build(), demo(), environment(), main(), stop_group(), invoke_phase_stub(), mark_missing_phase() (+42 more)

### Community 2 - "pathlib"
Cohesion: 0.06
Nodes (29): DebugCSV, test_contact_torque_and_physics_snapshot(), closed_loop(), gain_limit(), stable(), main(), transition(), main() (+21 more)

### Community 3 - "test_motor_node_ros.launch.py"
Cohesion: 0.12
Nodes (3): generate_test_description(), generate_test_description(), main()

### Community 4 - "FL"
Cohesion: 0.04
Nodes (47): derivative_filter, integral_max, integral_min, kd, ki, kp, max_dt_s, torque_max (+39 more)

### Community 5 - "BridgeNode"
Cohesion: 0.14
Nodes (4): BridgeNode, simulation_stamp(), timed_callback(), TestBridgeROS

### Community 6 - "MotorControlLogic"
Cohesion: 0.05
Nodes (29): MotorControlLogic, clock_fault_, command_arrival_, command_fault_, command_timeout_s_, emergency_, encoder_arrival_, encoder_dt_ms_ (+21 more)

### Community 7 - "MotorControllerNode"
Cohesion: 0.06
Nodes (26): MotorControllerNode, command_sub_, command_timeout_ms_, control_timer_, diagnostic_pub_, diagnostic_timer_, encoder_callback_count_, encoder_callback_ns_ (+18 more)

### Community 8 - "WheelPIDManager"
Cohesion: 0.05
Nodes (37): ManagerStatus, EMERGENCY_STOP, INVALID_INPUT, OK, PID_FAILURE, STALE_ENCODER, WheelIndex, FL (+29 more)

### Community 9 - "motor_control_logic.cpp"
Cohesion: 0.15
Nodes (11): WheelValues, MotorControlLogic::command(), MotorControlLogic::commandAgeMs(), MotorControlLogic::emergencyStop(), MotorControlLogic::encoder(), MotorControlLogic::encoderAgeMs(), MotorControlLogic::invalidCommand(), MotorControlLogic::invalidEncoder() (+3 more)

### Community 10 - "PIDController"
Cohesion: 0.12
Nodes (9): PIDController, config_, error_, filtered_measurement_derivative_, initialized_, output_, previous_measurement_, terms_ (+1 more)

### Community 11 - "NodeLogic"
Cohesion: 0.09
Nodes (22): BodyTwist, vx_m_s, vy_m_s, yaw_rate_rad_s, MecanumKinematics, geometry_, WheelSpeeds, NodeLogic (+14 more)

### Community 12 - "KinematicsNode"
Cohesion: 0.16
Nodes (8): KinematicsNode, cmd_sub_, command_pub_, joint_sub_, log_clock_, logic_, timer_, twist_pub_

### Community 14 - "math"
Cohesion: 0.24
Nodes (5): make_path(), path_duration(), reference(), settling_ready(), slew()

### Community 15 - "EncoderTiming"
Cohesion: 0.18
Nodes (8): EncoderTiming, count_, have_previous_, max_ms_, next_, previous_, values_, main()

### Community 17 - "odometry_node.py"
Cohesion: 0.23
Nodes (7): main(), __init__(), on_imu(), on_twist(), seconds(), OdometryCore, wrap()

### Community 18 - "math"
Cohesion: 0.06
Nodes (11): ControlCenter, do_GET(), do_POST(), reply(), finite_number(), fmt(), row(), limited() (+3 more)

### Community 19 - "ControlState"
Cohesion: 0.15
Nodes (13): ControlState, ACTIVE, CLOCK_ERROR, COMMAND_TIMEOUT, EMERGENCY_STOP, ENCODER_TIMEOUT, INVALID_COMMAND, INVALID_ENCODER (+5 more)

### Community 20 - "pid_controller.cpp"
Cohesion: 0.32
Nodes (10): PIDController::PIDController(), PIDController::reset(), PIDController::setDerivativeFilter(), PIDController::setGains(), PIDController::setIntegralLimits(), PIDController::setMaxDt(), PIDController::setOutputLimits(), valid_config() (+2 more)

### Community 22 - "bridge_node.py"
Cohesion: 0.21
Nodes (5): finite_positive(), main(), restore_display(), run_viewer(), snapshot()

### Community 23 - "robot_geometry"
Cohesion: 0.18
Nodes (10): robot_geometry, max_wheel_angular_velocity_rad_s, reference_frame, roller_angle_rad, track_width_m, wheel_center_x_m, wheel_center_y_m, wheel_order (+2 more)

### Community 24 - "RobotGeometry"
Cohesion: 0.18
Nodes (9): RobotGeometry, max_wheel_angular_velocity_rad_s, roller_angle_rad, track_width_m, wheel_center_x_m, wheel_center_y_m, wheel_radius_m, wheelbase_m (+1 more)

### Community 25 - "ros__parameters"
Cohesion: 0.18
Nodes (10): agv_mujoco_bridge, ros__parameters, actuator_mode, command_timeout, encoder_rate, ground_truth_rate, headless, imu_rate (+2 more)

### Community 26 - "pid_controller.hpp"
Cohesion: 0.20
Nodes (4): PIDTerms, derivative, integral, proportional

### Community 27 - "PIDConfig"
Cohesion: 0.20
Nodes (10): PIDConfig, derivative_filter_tau_s, integral_max, integral_min, kd, ki, kp, max_dt_s (+2 more)

### Community 28 - "PIDStatus"
Cohesion: 0.22
Nodes (10): PIDResult, output, status, PIDStatus, DT_TOO_LARGE, INVALID_DT, INVALID_INPUT, NUMERICAL_ERROR (+2 more)

### Community 31 - "main"
Cohesion: 0.31
Nodes (7): compute(), main(), extract(), __init__(), on_odom(), on_target(), tick()

### Community 32 - "actuator_contract"
Cohesion: 0.42
Nodes (4): actuator_contract(), command_to_ctrl(), load(), TestActuatorContract

### Community 33 - "WheelDiagnostic"
Cohesion: 0.25
Nodes (8): WheelDiagnostic, at_torque_limit, error_rad_s, limited_setpoint_rad_s, measurement_rad_s, pid_status, setpoint_rad_s, terms

### Community 35 - "stdexcept"
Cohesion: 0.18
Nodes (6): check(), main(), near(), expect_throw(), expect_wheels(), main()

### Community 36 - "test_master_demo_core.py"
Cohesion: 0.60
Nodes (5): load(), test_all_reference_shapes_are_continuous_and_finish(), test_encoder_imu_odometry_uses_body_frame(), test_pose_transforms_world_error_to_body(), test_settling_rejects_moving_wheels_and_body()

### Community 39 - "test_five_cases_restart_and_check_run_evidence"
Cohesion: 0.40
Nodes (3): test_five_cases_restart_and_check_run_evidence(), request(), send()

### Community 40 - "ros__parameters"
Cohesion: 0.40
Nodes (4): agv_kinematics_node, ros__parameters, command_rate, command_timeout

### Community 41 - "test_wheel_pid_manager.cpp"
Cohesion: 0.80
Nodes (4): check(), main(), near(), zero()

### Community 45 - "wheel_pid_config_yaml.cpp"
Cohesion: 0.26
Nodes (10): TorqueLimits, maximum, minimum, loadTorqueModelLimits(), field(), loadFile(), loadWheelPIDConfig(), number() (+2 more)

### Community 49 - "ros__parameters"
Cohesion: 0.29
Nodes (6): agv_control_center, ros__parameters, settle_dwell_sim_s, settle_linear_m_s, settle_wheel_rad_s, settle_yaw_rate_rad_s

### Community 50 - "test_forward.cpp"
Cohesion: 0.67
Nodes (5): expect_near(), expect_throw(), expect_twist(), expect_wheels(), main()

### Community 52 - "Wheel"
Cohesion: 0.40
Nodes (5): Wheel, FL, FR, RL, RR

## Knowledge Gaps
- **153 isolated node(s):** `config_`, `error_`, `filtered_measurement_derivative_`, `initialized_`, `output_` (+148 more)
  These have ≤1 connection - possible missing edges. (Counts symbols only; 415 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **14 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `MotorControllerNode` connect `MotorControllerNode` to `.encoder`, `motor_controller_node.cpp`, `MotorControlLogic`, `EncoderTiming`?**
  _High betweenness centrality (0.114) - this node is a cross-community bridge._
- **Are the 6 inferred relationships involving `MotorControlLogic` (e.g. with `.command()` and `.diagnostics()`) actually correct?**
  _`MotorControlLogic` has 6 INFERRED edges - model-reasoned connections that need verification._
- **What connects `config_`, `error_`, `filtered_measurement_derivative_` to the rest of the system?**
  _153 weakly-connected nodes found - possible missing edges._
- **Should `json` be split into smaller, more focused modules?**
  _Cohesion score 0.055783817951959545 - nodes in this community are weakly interconnected._
- **Why does `MotorControlLogic` connect `MotorControlLogic` to `wheel_pid_manager.hpp`, `.encoder`, `MotorControllerNode`, `WheelPIDManager`, `motor_control_logic.cpp`, `EncoderTiming`, `ControlState`?**
  _High betweenness centrality (0.112) - this node is a cross-community bridge._
- **Should `pathlib` be split into smaller, more focused modules?**
  _Cohesion score 0.06278538812785388 - nodes in this community are weakly interconnected._
- **Why does `WheelPIDManager` connect `WheelPIDManager` to `wheel_pid_manager.hpp`, `MotorControlLogic`, `motor_control_logic.cpp`, `PIDController`, `ControlState`?**
  _High betweenness centrality (0.057) - this node is a cross-community bridge._