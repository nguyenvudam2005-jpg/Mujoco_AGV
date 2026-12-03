# Dashboard, logging và automation

```mermaid
flowchart LR
  Browser -->|HTTP localhost| CC[Control Center ROS node]
  CC -->|ROS topics| Control[Pose, kinematics, motor, bridge]
  Control -->|odom, encoder, IMU, diagnostics| CC
  Control -.->|ground truth evaluation| CC
  CC -->|5 Hz snapshot| Q[Hàng đợi logger]
  Q --> JSONL[JSONL server]
  JSONL -->|export Run ID mới nhất| ZIP[CSV TXT ZIP summary]
  Fault --> Ring[Bộ đệm trước lỗi] --> ZIP
```

```mermaid
flowchart TD
  Start[trajectory-test] --> New[Khởi động stack headless mới]
  New --> Ready{Sẵn sàng và odom ban đầu gần 0?}
  Ready -->|không| StopSuite[Dừng suite]
  Ready -->|có| Run[Chạy một hình]
  Run --> Evidence[Lưu kết quả và serial ZIP]
  Evidence --> Stop[Dừng stack]
  Stop --> Next{Còn hình?}
  Next -->|có| New
  Next -->|không| Report[REPORT và summary]
```

Điều kiện PASS chỉ là completed có mẫu ground truth, không phải nghiệm thu vật lý. Năm hình chạy mỗi hình một lần; build, quick, standard, full có phạm vi khác, xem README.
