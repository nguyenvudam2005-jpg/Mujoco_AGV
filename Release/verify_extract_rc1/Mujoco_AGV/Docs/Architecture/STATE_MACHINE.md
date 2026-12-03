# State machine và watchdog

```mermaid
stateDiagram-v2
  [*] --> idle
  idle --> running: START và feedback hợp lệ
  stopped --> running: START
  completed --> running: START
  fault --> [*]: RESET qua launcher trước START
  running --> paused: PAUSE
  paused --> running: RESUME và feedback hợp lệ
  running --> completed: hết tham chiếu và duy trì ổn định
  running --> fault: feedback clock hoặc goal timeout
  running --> stopped: STOP
  paused --> stopped: STOP
  idle --> manual: lệnh manual
  manual --> stopped: STOP
  running --> emergency_stop: E STOP
  emergency_stop --> [*]: RESET khởi động lại stack
```

E-stop có thể được gửi từ các trạng thái khác; RESET do launcher restart stack, không phải service reset physics. Encoder timeout, command timeout và PID error motor được giữ đến reset tường minh. Motor watchdog dựa steady time; goal settling timeout 30 giây simulation time. Hoàn thành cần điều kiện pose, tốc độ thân và bánh duy trì liên tục theo ngưỡng ASSUMED trong `agv_bringup/config/settling.yaml`; chưa nghiệm thu trên Ubuntu.

```mermaid
flowchart TD
  Encoder[Encoder callback] --> WD[Motor watchdog steady time]
  Command[Lệnh bánh] --> WD
  WD -->|timeout hoặc dữ liệu lỗi| Zero[Torque zero và diagnostic]
  Sensors[Odometry encoder IMU diagnostic] --> Health[Control Center freshness]
  Clock[Simulation clock] --> Health
  Health -->|mất phản hồi hoặc clock lỗi| Fault[FAULT và lệnh zero]
  Ref[Cuối thời gian tham chiếu] --> Goal{Đạt tolerance?}
  Goal -->|không trong 30 giây sim| Fault
```
