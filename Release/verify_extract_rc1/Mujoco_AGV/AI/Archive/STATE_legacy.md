# STATE.md — AGV Trajectory Tracking

> Trajectory suite: 7 test Python và FK/IK/PID C++ độc lập PASS trên Windows; chưa thử suite trên Ubuntu, chưa nghiệm thu chuyển động. Thông tin mới nhất tại HANDOFF.md.

> Trajectory suite đã viết và kiểm tra mã thuần Windows; timeout đích dùng simulation time, export theo Run ID. Chưa chạy ROS/MuJoCo Ubuntu, chưa thể kết luận bốn hình hết timeout. Xem HANDOFF.md.

> Trajectory fix đang thực hiện: timeout hội tụ dùng simulation time; Serial export theo Run ID, thêm telemetry waypoint. Chưa xác minh Ubuntu; xem HANDOFF.md.

> Headless comparison 2026-12-03: có profiler và capture FAULT đầu tiên 6 giây; 5 test Windows PASS. Chưa chạy đối chứng Ubuntu, chưa xác nhận encoder_timeout được giải quyết. Xem HANDOFF.md.

> Performance fix 2026-12-03: đã giảm tải Viewer/serial, thêm diagnostic và tách lý do lỗi; Windows test PASS, chưa benchmark hay xác nhận khắc phục timeout trên Ubuntu. Xem HANDOFF.md.

> Performance fix 2026-12-03 đang thực hiện: Viewer 20/30 FPS theo wall time và diagnostic đo bridge đã viết, lý do FAULT đã tách; chưa kiểm thử Ubuntu. Xem HANDOFF.md.

> Serial Monitor: đã triển khai Dashboard và logger bất đồng bộ; chưa kiểm thử ROS/Ubuntu hoặc benchmark hiệu năng. IMU yaw và physics Hz là N/A; PID hiển thị từ diagnostic. Xem HANDOFF.md.

> 2026-12-03: mã Master DEMO đã được viết trước phiên này nhưng chưa xác minh trên ROS/Ubuntu. Đã nối START với hình và tham số đang chọn, bổ sung CSV odometry và lưu mẫu khi lỗi hoặc E-stop. FULL có smoke năm hình, không chạy lại 48 lượt A/B/C. Windows: 3 test core, 5 test automation PASS; compileall PASS. Xem HANDOFF.md; các bảng cũ bên dưới chưa phản ánh mã mới.

> Cập nhật 2026-12-02 theo kết quả người dùng cung cấp; chưa kiểm tra lại log, CSV hoặc cấu hình trong phiên này. Các tài liệu khác có thể còn mô tả trạng thái cũ.

**Project:** AGV_Trajectory_Tracking  
**Current Phase:** Phase 05 — Motor Speed PID (PARTIAL); Phase 02, 03 và 04 vẫn PARTIAL  
**Current Task:** Automation Batch 01 — Motor PID (PARTIAL; chờ chạy Ubuntu)  
**Status:** PARTIAL  
**Last Updated:** 2026-12-02  
**Last Agent:** Codex

---

## 01. CURRENT STATE — TRẠNG THÁI HIỆN TẠI

Automation Batch 01: Đã tạo `Tests/Automation/` cho preflight, colcon build/test, so sánh A/B/C cùng PI9, ma trận chuyển động, ghi CSV/diagnostic/physics, đo wall-rate, thử command/encoder watchdog và xuất báo cáo. Các phase 02–05 báo BLOCKED do module hoặc điều kiện còn thiếu; không suy diễn PASS. Logic tổng hợp và báo cáo được kiểm thử bằng dữ liệu tổng hợp trên Windows; chưa chạy pipeline, ROS runtime, watchdog thực tế hoặc Integration Test sau sửa YAML trên Ubuntu/VMware. Tiêu chí nghiệm thu đầy đủ và nội dung B46–B48 chưa xác nhận. Xem Tests/Automation/README.md; B45 chưa PASS.

B45.36–B45.39 theo báo cáo người dùng: PI9 Kp=0.02 Ki=0.025 đạt bài cô lập với trễ 0/10 ms, overshoot 2.5% khi trễ 10 ms, không bão hòa; robot đầy đủ RMSE bốn bánh FL/FR/RL/RR lần lượt 0.402827/0.401705/0.394921/0.395933 rad/s, trung bình 0.398847 rad/s, mean error khoảng 0.2609%, FFT khoảng 3.8 Hz. PI3 diagnostic RMSE tham chiếu 0.274 rad/s nhưng phương pháp lấy mẫu có thể khác. Chưa nhận CSV/log để xác minh chi tiết. YAML nguồn workspace vẫn PI3; PI9 chỉ dùng bản sao thử nghiệm.

B45.40: World 1 ms riêng dùng lại robot/môi trường gốc, test compile so sánh thông số vật lý; ma trận 18 case cô lập 200 Hz với trễ 0/5/10 ms đã chạy Windows/MuJoCo 4.0.1, watchdog và wall-time không mô phỏng. PI3 không trễ có RMSE 0.00209 rad/s nhưng dao động khi trễ 5/10 ms; không suy diễn sang robot đầy đủ. Có công cụ đo tần số ROS wall-time và hướng dẫn ba cấu hình tại Docs/B45_40_MOTOR_200HZ.md; chưa đo runtime 200 Hz Ubuntu/VMware, chưa chạy ba lượt robot đầy đủ. Integration Test Ubuntu sau sửa YAML vẫn chưa xác minh. B45 chưa PASS.

B45.33: Người dùng xác nhận đã chạy Ubuntu/MuJoCo 4.0.1, quán tính cô lập 0.0006027668684463835 kg·m² và kết quả P1/P2 ổn định, P3/PI dao động 50 Hz như báo cáo. B45.34: đã thêm ma trận gain tùy chỉnh, trễ torque nhân tạo một chu kỳ và tuyến tính hóa MuJoCo `implicitfast`; PI4–PI7 đã thử Windows, PI8 và phần còn lại của yêu cầu bị cắt chưa được cung cấp. Tuyến tính hóa cục bộ cho Ki=0.05 có ngưỡng Kp khoảng 0.12051 không trễ, 0.06041 với trễ một chu kỳ; thử phi tuyến PI5–PI7 dao động có trễ, PI4 hội tụ nhưng overshoot ~78%. Các kết quả này chỉ áp dụng mô hình cô lập và chưa xác minh B45.34 trên Ubuntu. Xem Docs/B45_31_7_ISOLATED_MOTOR.md. Chưa chỉnh gain chính; B45 chưa PASS.

B45.31.7: Đã tạo inspector model compile và bài thử cô lập FL không contact, chassis cố định, dùng PIDController C++ gốc. Windows/MuJoCo 4.0.1 chạy ma trận 10 s: P1/P2 hội tụ, P3/PI dao động khoảng 50 Hz trong mô hình cô lập không trễ, bão hòa khoảng 70% số update; số liệu và điều kiện tại Docs/B45_31_7_ISOLATED_MOTOR.md và Tests/Results/b45_31_7_isolated_final/summary.json. Không suy ra hiện tượng này giải thích hoàn toàn các đỉnh 16–22 Hz hoặc 3.8 Hz trong robot ROS/contact. Các kết quả B45.30 do người dùng báo cáo gồm PI bốn bánh RMSE 0.274 rad/s, đỉnh 3.8 Hz và thử FL có/không collision với P/PI; chưa nhận CSV để kiểm tra. Người dùng cho biết tiến độ đến B45.29 nhưng chưa cung cấp chi tiết B45.23–B45.29; không suy đoán trạng thái. Cần chạy lại Ubuntu; B45 chưa PASS.

B45.22.7: Người dùng báo cáo Ubuntu Jazzy chạy 12 test, 0 errors, 2 failures; integration test Motor Controller báo lỗi yaml-cpp `illegal flow end` tại file tạm. Fixture cũ ghép chuỗi YAML và ghi thừa một dấu `}` ở cuối mỗi mapping bánh; file tạm chưa có cơ chế dọn dẹp. Đã dùng `yaml.safe_dump`, thêm cleanup khi launch shutdown và fallback atexit, kiểm tra timestamp và trường PID diagnostic. Cấu trúc/kiểu YAML và cleanup được kiểm tra độc lập trên Windows; 5 test debug CSV/actuator độc lập qua. Chưa chạy lại integration test và colcon trên Ubuntu, chưa PASS; không suy diễn cả hai failure đều đã được khắc phục chỉ từ lỗi YAML đã biết. B45 chưa PASS.

B45.20 theo báo cáo người dùng: PI 1/2/3 có RMSE trung bình lần lượt 0.3111/0.3588/0.2813 rad/s; PI 3 headless RMSE 0.2740, sai số trung bình 0.45%, vận tốc khoảng 2.5–3.6 rad/s. Không thấy timeout/PID error trong mẫu diagnostic 10 Hz headless; encoder khoảng 96–100 Hz headless và 57 Hz khi mở Viewer, torque publisher 100 Hz. Diagnostic 10 Hz không loại trừ lỗi thoáng qua. Đã mở rộng CSV B45.8, telemetry PID mỗi update thành công, phân tích FFT/correlation và chuẩn bị bài đối chứng; chưa có CSV B45.20 để phân tích, chưa xác minh tích hợp ROS Ubuntu. Xem Docs/B45_20_MOTOR_ANALYSIS.md. B45 chưa PASS.

B45.15: Theo báo cáo người dùng, PI lần 1 Kp=0.1, Ki=0.05, Kd=0 có sai số trung bình 0.47%, RMSE trung bình 0.31105 rad/s; PI lần 2 Kp=0.05, Ki=0.05, Kd=0 có sai số trung bình 0.235%, RMSE trung bình 0.35875 rad/s, tăng khoảng 15.33%, và cả bốn bánh dao động lớn hơn. PI lần 3 Kp=0.15, Ki=0.05, Kd=0 đã được thử theo báo cáo B45.20 ở trên.

B45.12 theo báo cáo người dùng, PI lần 1 (Kp=0.1, Ki=0.05, Kd=0), setpoint 3 rad/s: sai số trung bình bốn bánh 0.47%; RMSE FL/FR/RL/RR lần lượt 0.3186/0.3055/0.3151/0.3050 rad/s. Robot chạy êm khi quan sát 3D; RMSE và độ lệch chuẩn chưa đạt mục tiêu 0.1 rad/s theo báo cáo, chưa có số độ lệch chuẩn hoặc log/CSV để đối chiếu. Kết quả PI lần 2 ở trên. B45 chưa PASS.

B45.7 theo báo cáo người dùng: PI Kp=0.1, Ki=0.05, Kd=0 dao động 2.5–3.7 rad/s, FL đạt 8.5513 rad/s tại 5.96 s, RR tụt 0.1296 rad/s tại 6.85 s, ba bánh tăng khoảng 5.51 rad/s tại 12.21 s. Chưa có dữ liệu contact/tư thế hoặc bằng chứng nguyên nhân. B45.8 bổ sung CSV tùy chọn trong bridge và Viewer dùng cùng owner; chưa chạy tích hợp ROS/Ubuntu. Model biên dịch Windows/MuJoCo 4.0.1: thông số bốn joint/actuator đối xứng, có 8 con lăn mỗi bánh. Thử hở vòng riêng 0.05 N·m cho thấy robot có thể rời sàn hữu hạn rồi rơi, không chứng minh sự kiện B45.7. Không thay đổi gain/model/giới hạn. B45 chưa PASS.

B45.5: Theo kết quả người dùng cung cấp, tại lệnh 3 rad/s với P (Kp=0.1, Ki=Kd=0), FL/FR/RL/RR đo lần lượt 2.798821/2.793575/2.802561/2.796873 rad/s; sai số trung bình tại thời điểm đo khoảng 6.73%, không bão hòa mô men, không encoder timeout hoặc mẫu bị từ chối. Chưa có log/CSV hay phương pháp xác định trạng thái xác lập. PI lần 1 đã được chạy theo báo cáo B45.7 ở trên và chưa PASS.

Dự án đã kiểm thử bridge cơ bản và Phase 04 trên Ubuntu theo báo cáo người dùng; Phase 02, 03 và 04 vẫn PARTIAL. B35/B36 chưa đủ số liệu nghiệm thu. B43 đã viết bridge hai mode và launch tích hợp; test actuator MuJoCo 4.0.1 trên Windows thành công. Kết quả P thực tế mới nhất theo báo cáo ở trên; PI và thay đổi diagnostic mới chưa kiểm thử trên Ubuntu.

### Mục tiêu hiện tại

- Hoàn thiện cấu trúc dự án.
- Hoàn thiện hệ thống tài liệu AI.
- Thiết lập AI_MEMORY/.
- Xác định thông số robot.
- Xác định kiến trúc điều khiển.
- Kiểm tra môi trường Ubuntu, ROS 2 và MuJoCo.
- Phát triển tích hợp ROS 2 sau khi xác minh các phụ thuộc môi trường cần thiết.

### Trạng thái tổng quan

- Khung dự án: Đã rà soát; thư mục hiện tại chưa được Git nhận diện là repository.
- Thông số hình học mô hình: khung 420 × 394 mm; tâm bánh dọc 0.330346 m, ngang 0.3399 m.
- Kiến trúc hệ thống: Đã đề xuất.
- Tài liệu AI: Đã soạn bản nháp; còn các điểm cần xác nhận.
- Môi trường phát triển: Chưa xác minh đầy đủ.
- FK, IK, bộ nạp YAML và node ROS 2 đã được build và kiểm thử trên Ubuntu theo xác nhận người dùng: `agv_description` và `agv_kinematics` build thành công; CTest 5/5 PASS; colcon test-result 6 tests, 0 errors, 0 failures, 0 skipped. Hai bộ đếm thuộc hai báo cáo, không cộng thành 11 test độc lập.
- Người dùng xác nhận `robot.yaml` được cài đúng vị trí, executable và launch tồn tại; các test IK, FK, Node Logic, Geometry YAML và ROS Node Integration PASS, node từ chối `cmd_vel` và joint velocity không hợp lệ. Chưa kiểm tra lại log trong phiên tổng kết.
- Bridge nhận lệnh bốn bánh 3 rad/s, robot đi tiến khoảng 660.65 mm và tự dừng sau khi ngừng gửi lệnh; chưa đo chính xác thời gian timeout.
- Tần số đo theo báo cáo: encoder 99.134/100 Hz, IMU 99.686/100 Hz, ground truth 49.970/50 Hz, clock 499.768/500 Hz. Encoder có khoảng cách tối đa 107 ms giữa hai message; IMU từng mất một message. Các trị số trung bình không xác nhận độ trễ cực đại hay tỷ lệ mất mẫu.
- Độ lệch vị trí ban đầu khoảng 20.5 mm chưa rõ nguyên nhân, frame hay phương pháp đo; không đồng nhất với phép thử trôi đứng yên 60 giây.
- Mô phỏng: người dùng báo cáo đã kiểm thử sáu hướng Mecanum, quay CW/CCW, actuator, encoder, IMU và thu thập, phân tích CSV; headless hoạt động.
- Tồn đọng: trôi khoảng 19.5 mm khi đứng yên 60 giây; RMSE tốc độ bánh trong chuyển động tổng hợp khoảng 0.198–0.217 rad/s; segmentation fault khi đóng Viewer; chưa đối chiếu độ chính xác vật lý với robot thật.
- Chưa có đường dẫn bằng chứng, cấu hình thử chi tiết hoặc ngưỡng nghiệm thu cho các số đo này trong yêu cầu; không suy ra đạt/ngưỡng.

Không mặc định các thành phần đã hoạt động nếu chưa kiểm tra thực tế.

---

## 02. ENVIRONMENT STATUS — TRẠNG THÁI MÔI TRƯỜNG

| Thành phần | Version | Priority | Status |
|---|---|---|---|
| Ubuntu | TBD | P0 | NOT_VERIFIED |
| Python | 3.12.3 | P0 | PREVIOUSLY_TESTED (người dùng xác nhận) |
| ROS 2 | Jazzy | P0 | PREVIOUSLY_TESTED (người dùng xác nhận) |
| MuJoCo | 4.0.1 | P0 | PREVIOUSLY_TESTED (người dùng báo cáo) |
| rclpy | TBD | P0 | PREVIOUSLY_TESTED (import theo người dùng) |
| ROS 2 + MuJoCo | Jazzy / 4.0.1 | P0 | PREVIOUSLY_TESTED (cùng Python theo người dùng) |
| Colcon | TBD | P1 | NOT_VERIFIED |
| Git | TBD | P1 | NOT_VERIFIED |
| NumPy | TBD | P1 | NOT_VERIFIED |
| Claude Code | TBD | P1 | NOT_VERIFIED |
| Codex | TBD | P1 | NOT_VERIFIED |
| Matplotlib | TBD | P2 | NOT_VERIFIED |
| MuJoCo Viewer | 4.0.1 | P2 | PREVIOUSLY_TESTED; lỗi khi đóng theo báo cáo |
| RViz2 | TBD | P3 | NOT_VERIFIED |
| AI Plugins | TBD | P3 | NOT_VERIFIED |

### 2.1. Environment Priority

- P0 — CRITICAL: Thành phần bắt buộc để hệ thống phụ thuộc có thể hoạt động.
- P1 — HIGH: Thành phần quan trọng phục vụ phát triển, build và kiểm thử.
- P2 — MEDIUM: Thành phần hỗ trợ hiển thị và đánh giá.
- P3 — OPTIONAL: Thành phần tùy chọn.

### 2.2. Verification Order

1. Ubuntu.
2. Python.
3. ROS 2 Jazzy.
4. rclpy.
5. MuJoCo.
6. ROS 2 và MuJoCo trong cùng môi trường Python.
7. Colcon.
8. Git.
9. NumPy.
10. Claude Code và Codex.
11. Các công cụ hỗ trợ còn lại.

Các thành phần độc lập có thể được kiểm tra song song.

### 2.3. Environment Rules

- Ưu tiên P0 trước P1, P2 và P3.
- Không triển khai module phụ thuộc khi môi trường bắt buộc chưa được xác minh.
- Không để plugin tùy chọn cản trở quá trình phát triển Robotics.
- Không cài lại phần mềm khi chưa xác định nguyên nhân lỗi.
- Không tự ý thay đổi môi trường toàn cục.
- Chỉ đánh dấu VERIFIED khi có bằng chứng thực thi.
- Lưu kết quả kiểm tra gần nhất trong LAST EXECUTION.
- Cập nhật Priority nếu vai trò của thành phần thay đổi theo giai đoạn.

---

## 03. ROBOT STATUS — THÔNG SỐ ROBOT

### 3.1. Thông số đã xác nhận

| Thông số | Giá trị | Status |
|---|---|---|
| Loại robot | AGV Mecanum | CONFIRMED |
| Số bánh | 4 | CONFIRMED |
| Chiều dài khung | 420 mm | CONFIRMED |
| Chiều rộng khung | 394 mm | CONFIRMED |
| Đường kính bánh | 100 mm | CONFIRMED |
| Bán kính bánh | 50 mm | DERIVED |
| Bậc tự do | X, Y, Yaw | CONFIRMED |
| Động cơ | Planet 30 W × 4 | REFERENCE |
| Khoảng cách tâm bánh dọc / ngang trong mô hình | 0.330346 / 0.3399 m | Người dùng cung cấp |
| Timestep / physics frequency | 0.002 s / 500 Hz | Người dùng cung cấp |
| Giới hạn actuator | ±20 rad/s | Người dùng cung cấp; mô hình |
| IMU sáu trục | (0, 0, 0.055) m | Người dùng cung cấp; mô hình |
| Sân mô phỏng / tấm ốp | 10 × 10 m / 4 mesh STL | Người dùng báo cáo đã kiểm thử |

### 3.2. Thông số chưa xác định

| Thông số | Giá trị | Priority |
|---|---|---|
| Hướng con lăn | TBD | P0 |
| Chiều quay dương của bánh | TBD | P0 |
| Khối lượng robot | TBD | P0 |
| Mô men quán tính | TBD | P0 |
| Trọng tâm | TBD | P0 |
| Mô hình tiếp xúc Mecanum | TBD | P0 |
| Hệ số ma sát | TBD | P1 |
| Giới hạn động cơ | TBD | P1 |
| Độ phân giải encoder | TBD | P1 |
| Thông số PID | TBD | P1 |

Thông số đầy đủ được quản lý trong:

- AI/PROJECT.md.
- Docs/ROBOT_SPEC.md.
- File cấu hình robot.

Không tự ý sử dụng kích thước khung thay cho khoảng cách tâm bánh.

Thông số chưa xác định có thể sử dụng giá trị ASSUMED trong thử nghiệm nếu được ghi rõ và không trình bày như thông số vật lý đã xác nhận.

---

## 04. DOCUMENTATION STATUS — TIẾN ĐỘ TÀI LIỆU

| File | Version | Status |
|---|---|---|
| AGENTS.md | 3.0 | DRAFT_READY |
| CLAUDE.md | 3.0 | DRAFT_READY |
| AI/PROJECT.md | 1.2 | DRAFT_READY |
| AI/ARCHITECTURE.md | 1.0 | DRAFT_READY |
| AI/STATE.md | 1.1 | DRAFT_READY |
| AI/TASKS.md | TBD | DRAFT_READY |
| AI/DECISIONS.md | TBD | DRAFT_READY |
| AI/HANDOFF.md | TBD | DRAFT_READY |
| AI/TEST_PLAN.md | TBD | DRAFT_READY |
| AI/PLUGINS.md | TBD | DRAFT_READY |
| AI_MEMORY/ | TBD | NOT_VERIFIED |
| Docs/ | TBD | NOT_VERIFIED |
| README.md | TBD | NOT_VERIFIED |

DRAFT_READY nghĩa là nội dung đã được soạn nhưng còn cần rà soát hoặc xác nhận các điểm mở.

Chỉ cập nhật DONE khi tài liệu thực tế đã được kiểm tra và đáp ứng yêu cầu.

---

## 05. DEVELOPMENT PROGRESS — TIẾN ĐỘ PHÁT TRIỂN

### 5.1. Phase Overview

| Phase | Nội dung | Priority | Status |
|---|---|---|---|
| 00 | Project Initialization | P0 | IN_PROGRESS |
| 01 | Environment Verification | P0 | PARTIAL; build và import theo báo cáo người dùng |
| 02 | Robot Modeling | P0 | PARTIAL; được phép phát triển Phase 03 |
| 03 | ROS 2 Integration | P0 | PARTIAL; đã build và kiểm thử cơ bản theo báo cáo người dùng |
| 04 | Mecanum Kinematics | P0 | PARTIAL; build và test phần mềm PASS theo người dùng, B35/B36 chưa đủ số liệu |
| 05 | Motor Speed Control | P1 | PARTIAL (B43 bridge/launch đã viết; ROS/torque integration chưa kiểm thử) |
| 06 | Odometry | P1 | TODO |
| 07 | Position and Yaw Control | P1 | TODO |
| 08 | Basic Trajectory Tracking | P1 | TODO |
| 09 | Extended Trajectory Tracking | P1 | TODO |
| 10 | Evaluation and Optimization | P1 | TODO |

### 5.2. PHASE 00 — Project Initialization

**Objective:** Hoàn thiện nền tảng tổ chức dự án.

**Definition of Done:**

- [ ] Cấu trúc thư mục đúng kiến trúc.
- [ ] AGENTS.md và CLAUDE.md tồn tại.
- [ ] Tám file quản lý chính trong AI/ được hoàn thiện.
- [ ] AI_MEMORY/ được thiết lập.
- [ ] Git repository được kiểm tra.
- [ ] Phạm vi dự án được xác định.
- [ ] Thông số hình học được ghi lại.
- [ ] Thông số chưa xác định được đánh dấu TBD.

**Status:** IN_PROGRESS.

### 5.3. PHASE 01 — Environment Verification

**Objective:** Xác minh môi trường phát triển.

**Definition of Done:**

- [ ] Xác minh Ubuntu và Python.
- [ ] ROS 2 Jazzy hoạt động.
- [ ] Import rclpy thành công.
- [ ] Import mujoco thành công.
- [ ] rclpy và mujoco hoạt động trong cùng môi trường Python nếu sử dụng Python Bridge.
- [ ] Colcon và Git hoạt động.
- [ ] Dependency bắt buộc được xác minh.
- [ ] Chạy được chương trình ROS 2 và MuJoCo cơ bản.
- [ ] Kết quả kiểm tra được ghi lại.

Plugin tùy chọn không phải điều kiện bắt buộc để hoàn thành Phase 01.

**Status:** PARTIAL; người dùng báo cáo đã build và chạy bridge; một số điều kiện môi trường còn thiếu.

### 5.4. PHASE 02 — Robot Modeling

**Objective:** Xây dựng mô hình vật lý AGV Mecanum.

**Definition of Done:**

- [ ] Mô hình khung đúng kích thước 420 × 394 mm.
- [ ] Bốn bánh Mecanum Ø100 mm.
- [ ] Xác định vị trí tâm bánh.
- [ ] Xác định hướng con lăn và chiều quay bánh.
- [ ] robot.xml và environment.xml hợp lệ.
- [ ] world.xml load thành công.
- [ ] Joint, actuator và sensor được khai báo.
- [ ] Thông số vật lý được xác định hoặc ghi rõ giả định.
- [ ] Robot đứng ổn định trong mô phỏng.
- [ ] Không xuất hiện lỗi vật lý nghiêm trọng.
- [ ] Mô hình tiếp xúc hỗ trợ đặc tính Mecanum.
- [ ] Giới hạn mô hình được ghi lại.

**Status:** PARTIAL; được phép phát triển Phase 03, chưa nghiệm thu hoàn tất.

### 5.5. PHASE 03 — ROS 2 Integration

**Objective:** Kết nối ROS 2 với MuJoCo.

**Definition of Done:**

- [ ] agv_mujoco_bridge được triển khai.
- [ ] Bridge build và khởi động thành công.
- [ ] ROS 2 gửi được lệnh đến MuJoCo.
- [ ] MuJoCo phản hồi được trạng thái joint.
- [ ] Encoder, IMU và Ground Truth được publish.
- [ ] /clock hoạt động.
- [ ] Timestamp và use_sim_time nhất quán.
- [ ] Reset và dừng mô phỏng hoạt động.
- [ ] Xử lý được lệnh quá hạn.
- [ ] Integration Test đạt.

**Status:** PARTIAL; người dùng báo cáo build và kiểm thử tích hợp cơ bản; chưa xác minh toàn bộ DoD, timeout định lượng, reset, frame/QoS và node/topic sau sửa môi trường.

### 5.6. PHASE 04 — Mecanum Kinematics

**Objective:** Kiểm chứng động học robot.

**Definition of Done:**

- [ ] Xác định ma trận động học thuận và nghịch.
- [ ] Thứ tự FL, FR, RL, RR thống nhất.
- [ ] Chiều quay và quy ước dấu chính xác.
- [ ] Đơn vị SI nhất quán.
- [ ] Biến đổi hệ tọa độ đúng.
- [ ] Unit Test FK và IK đạt.
- [ ] Kiểm tra tính nhất quán FK/IK đạt.
- [ ] Robot tiến, lùi đúng hướng.
- [ ] Robot đi ngang và đi chéo đúng hướng.
- [ ] Robot xoay đúng chiều.
- [ ] Chuyển động kết hợp được kiểm chứng.
- [ ] Giới hạn tốc độ bánh hoạt động đúng.

**Status:** PARTIAL; người dùng xác nhận test phần mềm Ubuntu PASS. B35/B36 chưa đủ số liệu; chưa suy ra nghiệm thu chuyển động mô phỏng, dấu vật lý hay toàn bộ Phase 04.

### 5.7. PHASE 05 — Motor Speed Control

**Objective:** Hoàn thiện điều khiển tốc độ bốn bánh.

**Definition of Done:**

- [ ] Đọc được tốc độ từng bánh.
- [ ] Xác định phương thức điều khiển actuator.
- [ ] Triển khai PID tốc độ bốn bánh.
- [ ] Tham số PID có thể cấu hình.
- [ ] Giới hạn đầu ra hoạt động.
- [ ] Anti-windup và reset PID hoạt động.
- [ ] Xử lý dt không hợp lệ.
- [ ] Không có vòng điều khiển tốc độ chồng chéo ngoài thiết kế.
- [ ] Kiểm thử thay đổi tốc độ đặt.
- [ ] Kiểm thử dừng và đảo chiều.
- [ ] Đáp ứng tốc độ đạt tiêu chí nghiệm thu.
- [ ] Có dữ liệu và đồ thị đánh giá PID.

**Status:** PARTIAL; B42 đã viết node, manager bốn PID và test logic độc lập; ROS build, nạp/cài YAML, bridge torque và kiểm thử động chưa hoàn tất. Giới hạn mô phỏng không phải thông số thực; gain còn TBD.

### 5.8. PHASE 06 — Odometry

**Objective:** Ước lượng vị trí và góc hướng.

**Definition of Done:**

- [ ] Tiếp nhận encoder bốn bánh và IMU.
- [ ] Tính vận tốc bằng động học thuận.
- [ ] Ước lượng X, Y và yaw.
- [ ] Xử lý đúng timestamp và dt.
- [ ] Biến đổi hệ tọa độ chính xác.
- [ ] Publish /odom.
- [ ] TF odom → base_link hoạt động nếu được sử dụng.
- [ ] Reset Odometry hoạt động.
- [ ] Xử lý dữ liệu không hợp lệ hoặc quá hạn.
- [ ] So sánh Odometry với Ground Truth.
- [ ] Sai số đạt tiêu chí nghiệm thu.
- [ ] Không sử dụng Ground Truth thay cho dữ liệu ước lượng.

**Status:** TODO.

### 5.9. PHASE 07 — Position and Yaw Control

**Objective:** Điều khiển robot đến điểm đặt.

**Definition of Done:**

- [ ] Triển khai PID vị trí X, Y và yaw.
- [ ] Nhận phản hồi từ Odometry.
- [ ] Chuẩn hóa sai số góc.
- [ ] Biến đổi vận tốc sang base_link.
- [ ] Giới hạn vận tốc và gia tốc.
- [ ] Điều khiển giữ góc hướng.
- [ ] Điều khiển đến nhiều điểm đặt.
- [ ] Robot dừng khi đạt điều kiện hoàn thành.
- [ ] Xử lý timeout và mất phản hồi.
- [ ] Không xuất hiện dao động kéo dài.
- [ ] Sai số điểm đích đạt tiêu chí nghiệm thu.

**Status:** TODO.

### 5.10. PHASE 08 — Basic Trajectory Tracking

**Objective:** Hoàn thiện bám quỹ đạo cơ bản.

**Definition of Done:**

- [ ] Sinh được quỹ đạo đường thẳng và hình vuông.
- [ ] Có quy luật thời gian và vận tốc.
- [ ] Có giới hạn vận tốc và gia tốc.
- [ ] Robot bám đường thẳng thành công.
- [ ] Robot bám hình vuông thành công.
- [ ] Kiểm chứng chế độ Fixed Yaw.
- [ ] Xử lý chuyển tiếp giữa các cạnh.
- [ ] Đo sai số theo thời gian và tại điểm đích.
- [ ] Tính RMSE.
- [ ] Đáp ứng tiêu chí nghiệm thu.
- [ ] Có CSV và đồ thị quỹ đạo.

Chỉ đi qua các waypoint chưa đủ để xác nhận Trajectory Tracking hoàn chỉnh nếu không có tham chiếu thời gian.

**Status:** TODO.

### 5.11. PHASE 09 — Extended Trajectory Tracking

**Objective:** Mở rộng các dạng quỹ đạo.

**Definition of Done:**

- [ ] Bám quỹ đạo hình chữ nhật.
- [ ] Bám quỹ đạo hình chữ L.
- [ ] Bám quỹ đạo hình tam giác.
- [ ] Xử lý chuyển tiếp giữa các đoạn.
- [ ] Kiểm chứng các chế độ yaw thuộc phạm vi.
- [ ] Kiểm tra giới hạn vận tốc và gia tốc.
- [ ] Không phát sinh mất ổn định.
- [ ] Đáp ứng tiêu chí sai số.
- [ ] Có dữ liệu và đồ thị từng quỹ đạo.
- [ ] Các quỹ đạo cơ bản không bị lỗi hồi quy.

**Status:** TODO.

### 5.12. PHASE 10 — Evaluation and Optimization

**Objective:** Đánh giá và hoàn thiện hệ thống.

**Definition of Done:**

- [ ] Thu thập dữ liệu tất cả quỹ đạo.
- [ ] Tính RMSE, sai số cực đại và sai số điểm đích.
- [ ] Đánh giá sai số Odometry.
- [ ] Đánh giá độ ổn định PID.
- [ ] So sánh Reference, Odometry và Ground Truth.
- [ ] Kiểm thử lặp lại.
- [ ] Xác minh khả năng tái lập kết quả.
- [ ] Tối ưu dựa trên dữ liệu đo.
- [ ] Regression Test đạt.
- [ ] Đáp ứng tiêu chí nghiệm thu chính thức.
- [ ] Hoàn thiện báo cáo.
- [ ] Hoàn thiện hướng dẫn cài đặt và sử dụng.
- [ ] Báo cáo các giới hạn còn tồn tại.

**Status:** TODO.

### 5.13. Phase Transition Rules

Chỉ đánh dấu Phase là DONE khi:

1. Các tiêu chí Definition of Done bắt buộc đã đạt.
2. Kiểm thử liên quan đã được thực hiện.
3. Kết quả có bằng chứng xác minh.
4. Không còn lỗi nghiêm trọng cản trở mục tiêu Phase.
5. Tài liệu trạng thái đã được cập nhật.

Các Phase độc lập có thể thực hiện song song nếu không vi phạm phụ thuộc.

Không đánh dấu DONE nếu chưa có tiêu chí nghiệm thu định lượng được xác nhận đối với Phase cần đánh giá định lượng.

Không bắt buộc hoàn thành mọi Phase trước đó nếu chúng không phải điều kiện phụ thuộc của nhiệm vụ hiện tại.

### 5.14. Phase Completion Evidence

Khi hoàn thành Phase, ghi lại:

- Phase ID.
- Completion Date.
- Responsible Agent.
- Git Revision hoặc trạng thái mã nguồn.
- Build Result.
- Test Result.
- Evidence Path.
- Remaining Limitations.

Chi tiết Test Case được quản lý trong AI/TEST_PLAN.md.

Không tính tỷ lệ hoàn thành dựa trên ước lượng tùy ý.

---

## 06. MODULE STATUS — TRẠNG THÁI MODULE

### 6.1. Module Tracking

| Module | Priority | Implementation | Build | Test |
|---|---|---|---|---|
| robot.xml | P0 | PARTIAL | N/A | PREVIOUSLY_TESTED (người dùng báo cáo) |
| environment.xml | P0 | PARTIAL | N/A | PREVIOUSLY_TESTED (mô hình theo báo cáo) |
| world.xml | P0 | PARTIAL | N/A | PREVIOUSLY_TESTED (mô hình theo báo cáo) |
| agv_description | P0 | PARTIAL | PASS (người dùng báo cáo Ubuntu) | YAML cài đúng theo báo cáo |
| agv_kinematics | P0 | PARTIAL (FK/IK, YAML, ROS node) | PASS (người dùng báo cáo Ubuntu) | PASS 5/5 CTest, 6 tests colcon (người dùng báo cáo); B35/B36 chưa nghiệm thu |
| agv_mujoco_bridge | P0 | PARTIAL | PREVIOUSLY_TESTED (người dùng báo cáo) | PREVIOUSLY_TESTED (tích hợp cơ bản; còn thiếu) |
| agv_controller | P1 | PARTIAL (PID, manager và node B42) | NOT_RUN (ROS 2 sau B42) | PARTIAL (logic C++ g++ Windows; ROS/Ubuntu chưa chạy) |
| agv_odometry | P1 | PARTIAL (khung package) | PREVIOUSLY_TESTED (người dùng báo cáo) | NOT_RUN |
| agv_trajectory | P1 | PARTIAL (khung package) | PREVIOUSLY_TESTED (người dùng báo cáo) | NOT_RUN |
| agv_bringup | P1 | PARTIAL (khung package) | PREVIOUSLY_TESTED (người dùng báo cáo) | NOT_RUN |
| generate_model.py | P2 | PARTIAL | N/A | PREVIOUSLY_TESTED (người dùng báo cáo) |
| run_simulation.py | P2 | PARTIAL | N/A | PREVIOUSLY_TESTED (người dùng báo cáo) |
| parse_logs.py | P2 | PARTIAL | N/A | PREVIOUSLY_TESTED (người dùng báo cáo) |

Các trạng thái ban đầu cần được đối chiếu với repository thực tế.

### 6.2. Module Priority

- P0 — FOUNDATION: Thành phần nền tảng.
- P1 — CORE: Thành phần điều khiển chính.
- P2 — SUPPORT: Thành phần hỗ trợ.
- P3 — OPTIONAL: Thành phần mở rộng.

### 6.3. Module Dependencies

| Module | Phụ thuộc chính |
|---|---|
| agv_description | Thông số robot |
| robot.xml | Thông số hình học và vật lý |
| environment.xml | Cấu hình môi trường |
| world.xml | robot.xml, environment.xml |
| agv_kinematics | Hình học bánh và quy ước tọa độ |
| agv_mujoco_bridge | ROS 2, MuJoCo, world.xml |
| agv_controller | Kinematics và phản hồi |
| agv_odometry | Kinematics, encoder, IMU |
| agv_trajectory | Tọa độ và giới hạn chuyển động |
| agv_bringup | Package cần khởi động |
| generate_model.py | Thông số mô hình |
| run_simulation.py | MJCF hợp lệ |
| parse_logs.py | Đặc tả dữ liệu đo |

Các phụ thuộc trên gồm phụ thuộc chức năng và dữ liệu, không mặc định là phụ thuộc biên dịch ROS 2.

### 6.4. Implementation Order

1. Xác định thông số robot.
2. agv_description và mô hình MJCF.
3. Động học Mecanum.
4. MuJoCo Bridge.
5. Kiểm tra chuyển động cơ bản.
6. PID tốc độ.
7. Odometry.
8. PID vị trí và yaw.
9. Trajectory Generator.
10. Bringup.
11. Thu thập và phân tích dữ liệu.

Có thể phát triển sớm launch file, script kiểm thử và các module độc lập để hỗ trợ triển khai.

### 6.5. Module Management Rules

- Kiểm tra dependency trước khi triển khai.
- Ưu tiên thành phần nền tảng.
- Không tạo phụ thuộc vòng.
- Không bắt buộc thực hiện tuần tự module độc lập.
- Không đánh dấu DONE nếu chưa kiểm chứng.
- Không đánh dấu PASS nếu chưa chạy test.
- Build thành công không đồng nghĩa thuật toán chính xác.
- Đánh dấu BLOCKED khi thiếu điều kiện bắt buộc.
- Cập nhật lại trạng thái nếu phát hiện lỗi hồi quy.
- Priority có thể thay đổi theo giai đoạn nhưng phải có lý do.

---

## 07. TRAJECTORY STATUS — TRẠNG THÁI QUỸ ĐẠO

| Quỹ đạo | Implementation | Test | RMSE | End Error |
|---|---|---|---|---|
| Đường thẳng | TODO | NOT_RUN | TBD | TBD |
| Hình vuông | TODO | NOT_RUN | TBD | TBD |
| Hình chữ nhật | TODO | NOT_RUN | TBD | TBD |
| Hình chữ L | TODO | NOT_RUN | TBD | TBD |
| Hình tam giác | TODO | NOT_RUN | TBD | TBD |

### Performance Targets — Proposed

| Chỉ số | Mục tiêu |
|---|---|
| Vận tốc tham chiếu | 0.3 m/s |
| Sai số vị trí điểm đích | ≤ 10 mm |
| Sai số góc điểm đích | ≤ 0.5° |
| RMSE vị trí | ≤ 20 mm |

Các thông số trên là mục tiêu đề xuất, chưa phải tiêu chí nghiệm thu chính thức.

Chưa có kết quả kiểm thử quỹ đạo của dự án mới được xác minh.

---

## 08. CURRENT CONFIGURATION — CẤU HÌNH HIỆN TẠI

### 8.1. Architecture Status

| Thành phần | Phương án | Status |
|---|---|---|
| Middleware | ROS 2 Jazzy | TARGET |
| Physics Engine | MuJoCo | TARGET |
| Bridge | Python + rclpy | PARTIAL; đã thử cơ bản theo báo cáo |
| Controller | Cascade PID | PROPOSED |
| Kinematics | Forward + Inverse | TARGET |
| Feedback | Encoder + IMU | TARGET |
| State Estimation | Odometry | TARGET |
| Evaluation | Ground Truth | TARGET |
| Initial Actuator | Velocity | PROPOSED |
| PID Actuator | Torque | PROPOSED |

TARGET là thành phần thuộc thiết kế mục tiêu.

PROPOSED là phương án chưa được xác nhận thành quyết định chính thức.

### 8.2. Timing Configuration

| Thành phần | Frequency | Status |
|---|---|---|
| MuJoCo Physics | 500 Hz | PREVIOUSLY_TESTED (người dùng báo cáo) |
| Motor PID | 100 Hz | PROPOSED |
| Encoder | 100 Hz | PROPOSED |
| IMU | 100 Hz | PROPOSED |
| Odometry | 100 Hz | PROPOSED |
| Position Controller | 50 Hz | PROPOSED |
| Trajectory Generator | 50 Hz | PROPOSED |
| Data Logging | 50 Hz | PROPOSED |
| Viewer | 30 Hz | PROPOSED |

### 8.3. PID Status

| Controller | Kp | Ki | Kd | Status |
|---|---|---|---|---|
| Motor FL | TBD | TBD | TBD | NOT_TUNED |
| Motor FR | TBD | TBD | TBD | NOT_TUNED |
| Motor RL | TBD | TBD | TBD | NOT_TUNED |
| Motor RR | TBD | TBD | TBD | NOT_TUNED |
| Position X | TBD | TBD | TBD | NOT_TUNED |
| Position Y | TBD | TBD | TBD | NOT_TUNED |
| Yaw | TBD | TBD | TBD | NOT_TUNED |

Cấu hình chính thức được quản lý trong các file thực thi và tài liệu liên quan.

Không duy trì cấu hình độc lập mâu thuẫn trong STATE.md.

---

## 09. OPEN ISSUES — VẤN ĐỀ CÒN TỒN TẠI

| ID | Vấn đề | Priority | Status |
|---|---|---|---|
| ISSUE-001 | Người dùng xác nhận rclpy và mujoco import cùng môi trường Python; chưa kiểm tra lại trong phiên này | P0 | RESOLVED (theo người dùng) |
| ISSUE-002 | Đối chiếu khoảng cách tâm bánh mô hình với robot thật | P0 | OPEN |
| ISSUE-003 | Chưa xác định khối lượng và quán tính | P0 | OPEN |
| ISSUE-004 | Chưa chốt mô hình tiếp xúc Mecanum | P0 | OPEN |
| ISSUE-005 | Chưa xác minh giới hạn động cơ thực; actuator mô hình ±20 rad/s theo báo cáo | P1 | OPEN |
| ISSUE-006 | Chưa xác định thông số PID | P1 | OPEN |
| ISSUE-007 | Chưa chốt tiêu chí nghiệm thu | P1 | OPEN |
| ISSUE-008 | Thư mục hiện tại chưa được Git nhận diện là repository | P0 | OPEN |
| ISSUE-009 | Chưa kiểm tra plugin trên Ubuntu | P3 | OPEN |
| ISSUE-010 | Trôi khoảng 19.5 mm trong 60 s đứng yên | P1 | OPEN |
| ISSUE-011 | RMSE tốc độ bánh chuyển động tổng hợp khoảng 0.198–0.217 rad/s | P1 | OPEN |
| ISSUE-012 | Segmentation fault khi đóng Viewer; headless hoạt động theo báo cáo | P1 | OPEN |
| ISSUE-013 | Chưa xác minh độ chính xác vật lý so với robot thật | P1 | OPEN |
| ISSUE-014 | Chưa có đường dẫn bằng chứng và điều kiện thử chi tiết cho kết quả được báo cáo | P1 | OPEN |
| ISSUE-015 | Encoder có khoảng cách tối đa 107 ms; IMU từng mất một message | P1 | OPEN |
| ISSUE-016 | Chưa đo chính xác timeout 0.5 s; cần khảo sát độ trễ executor và lệnh cũ trong hàng đợi | P0 | OPEN |
| ISSUE-017 | Cần xác nhận lại node, topic, kiểu, QoS sau sửa môi trường Python | P0 | OPEN |
| ISSUE-018 | Độ lệch vị trí ban đầu khoảng 20.5 mm; frame, phương pháp và nguyên nhân chưa rõ | P1 | OPEN |
| ISSUE-019 | Script thử gán cùng pattern cho left và ccw; chưa đủ cơ sở chốt dấu động học | P0 | OPEN |
| ISSUE-020 | Node kinematics kiểm tra nội dung JointState nhưng chưa kiểm tra tuổi hoặc thứ tự timestamp; cmd_vel không có timestamp nguồn | P1 | OPEN |
| ISSUE-021 | Biến thể torque chưa load/test runtime trên Ubuntu; ±1 N·m chỉ là giả định dựa trên force range mô hình, chưa xác minh robot thực | P0 | OPEN |
| ISSUE-022 | Bridge B43 đã viết torque mode; chưa kiểm chứng an toàn và runtime ROS Ubuntu | P0 | OPEN |

### Issue Management

- Cập nhật vấn đề khi có bằng chứng mới.
- Xác định Phase và module bị ảnh hưởng.
- Không giữ vấn đề đã giải quyết trong danh sách OPEN.
- Không đánh dấu vấn đề là BLOCKED nếu vẫn có thể thực hiện công việc độc lập.
- Ghi quyết định kỹ thuật vào DECISIONS.md.
- Ghi nhiệm vụ xử lý vào TASKS.md.
- Lưu bài học dài hạn vào AI_MEMORY/ nếu phù hợp.

---

## 10. CURRENT TASK — NHIỆM VỤ HIỆN TẠI

B41: triển khai manager bốn PID, khóa emergency và kiểm tra timestamp; thêm mẫu PID YAML với giá trị TBD, chưa có ROS node hay kết nối actuator.

---

## 11. LAST EXECUTION — KẾT QUẢ GẦN NHẤT

Theo báo cáo người dùng: ROS 2 Jazzy, Python 3.12, MuJoCo; build thành công 7 package; bridge khởi động không cần `--prefix` và không thấy lỗi Python, nhận lệnh và phát dữ liệu cảm biến. Số đo tần số và kết quả chuyển động được nêu tại mục 01. Node/topic sau sửa Python vẫn cần xác nhận lại. Đường dẫn log, thời gian, cấu hình thử và revision chưa được cung cấp; chưa chạy lại các phép thử trong phiên này.

B30: kiểm tra tĩnh các tọa độ joint, trục joint, trục con lăn số 0 và ctrlrange MJCF so với các giá trị số trong YAML; kiểm tra cú pháp header bằng `g++ -std=c++17 -fsyntax-only` thành công. Bán kính 0.05 m là giá trị danh nghĩa theo chú thích MJCF, chưa đo bán kính tiếp xúc. Chưa build ROS 2 hoặc chạy unit test sau thay đổi.

B31: biên dịch và chạy `test_inverse.cpp` cùng lõi IK bằng g++ trên Windows: thành công cho zero, tiến/lùi, trái/phải, CW/CCW, chéo, tổ hợp, bão hòa, offset, input/config không hợp lệ và tràn số. Chưa chạy test nạp YAML, CTest hoặc build ROS 2 trên Ubuntu; chưa xác minh dấu trong MuJoCo.

B32: biên dịch và chạy `test_forward.cpp` và chạy lại `test_inverse.cpp` cùng lõi C++ bằng g++ trên Windows; cả hai thành công. Bao gồm encoder vượt giới hạn, hai chiều FK/IK trong miền khả thi và IK bão hòa. Chưa chạy build ROS 2, test YAML/CTest Ubuntu hoặc mô phỏng sau thay đổi.

B33: biên dịch và chạy test logic node, test FK và test IK độc lập bằng g++ trên Windows thành công. Chưa chạy launch test ROS, bộ nạp YAML, build ROS 2 hoặc mô phỏng trên Ubuntu; còn cần kiểm tra QoS, timestamp và timeout thực tế.

B37: người dùng xác nhận build Ubuntu thành công, CTest 5/5 PASS và colcon 6 tests, 0 errors/failures/skipped, gồm IK, FK, Node Logic, Geometry YAML và ROS Node Integration; xác nhận từ chối dữ liệu không hợp lệ, file YAML và executable/launch. Các dòng B33 phía trên phản ánh thời điểm cũ. Chưa xem log/revision hoặc chạy lại Ubuntu trong phiên này. B35/B36 chưa đủ số liệu, không đánh dấu PASS.

B38: rà soát mã và MJCF phục vụ thiết kế; chưa build, mô phỏng hoặc chạy test PID. `agv_controller` chưa có mã PID; bridge chỉ hỗ trợ velocity mode hiện tại. Phương án torque, thông số, QoS và an toàn chưa được xác minh.

B39: kiểm tra tĩnh Python 3.12 syntax, so sánh XML robot ngoài actuator và world ngoài include, đếm 4 actuator, 37 joint và 12 sensor theo XML, đối chiếu timestep, trục và thông số joint. Chưa load hoặc chạy mô phỏng MuJoCo torque: interpreter kiểm tra trên Windows không có mujoco/NumPy; Ubuntu VMware chưa được truy cập trong phiên. Không coi các phép thử động là PASS.

B40: biên dịch và chạy test PID thuần bằng g++ trên Windows, thành công; chưa build ROS 2 hoặc chạy CTest trên Ubuntu, chưa kiểm thử bốn bánh, watchdog hay mô phỏng PID. Xem [CONTROL_THEORY.md](../Docs/CONTROL_THEORY.md).

B41: biên dịch và chạy test PID và manager độc lập bằng g++ Windows thành công; chưa build ROS 2, chạy test YAML/CTest hay xác minh file cài trên Ubuntu. Chưa kiểm thử E-stop đầu-cuối, watchdog hay mô phỏng torque.

Git: lệnh `git status --short` tại thư mục hiện tại báo không phải repository. Không có commit hoặc push trong nhiệm vụ này.

---

## 12. NEXT ACTION — CÔNG VIỆC TIẾP THEO

Build và chạy CTest PID/manager/YAML trên Ubuntu, kiểm tra YAML được cài; chạy `test_torque_actuator.py` với MuJoCo 4.0.1, lưu log/version; xác minh giới hạn mô men, mode và watchdog trước khi tích hợp. B35/B36 vẫn cần bằng chứng; xem [TASKS.md](TASKS.md).

---
## 13. STATE MANAGEMENT — QUY TẮC CẬP NHẬT

### 13.1. Start of Task

Khi bắt đầu nhiệm vụ:

1. Đọc STATE.md.
2. Kiểm tra Current Phase.
3. Kiểm tra Current Task.
4. Kiểm tra Priority.
5. Kiểm tra Dependency.
6. Kiểm tra Open Issues.
7. Đọc TASKS.md và HANDOFF.md.
8. Kiểm tra Git và mã nguồn liên quan.

Không phân tích lại toàn bộ dự án nếu thông tin hiện tại vẫn còn hiệu lực.

### 13.2. During Task

- Cập nhật trạng thái nếu có thay đổi quan trọng.
- Xác minh các dependency liên quan.
- Ghi nhận vấn đề phát sinh.
- Không đánh dấu hoàn thành trước khi kiểm thử.
- Không ghi đè thay đổi của Claude, Codex hoặc người dùng.

Không cập nhật STATE.md sau mọi thao tác nhỏ.

### 13.3. End of Task

Cập nhật những mục thực sự bị ảnh hưởng:

- Last Updated.
- Last Agent.
- Current Phase.
- Current Task.
- Environment Status.
- Development Progress.
- Definition of Done.
- Module Status.
- Trajectory Status.
- Open Issues.
- Last Execution.
- Next Action.

Không sửa các mục không thay đổi.

### 13.4. State Consistency

Khi cập nhật:

- Trạng thái Phase phải phù hợp Definition of Done.
- Trạng thái Module phải phù hợp kết quả build và test.
- Current Task phải thống nhất với TASKS.md.
- Next Action phải phù hợp Priority và Dependency.
- HANDOFF.md phải phản ánh công việc cần tiếp tục.
- Thông số chính thức phải thống nhất với PROJECT.md và Docs/.

Nếu phát hiện mâu thuẫn, xác minh nguồn trước khi cập nhật.

### 13.5. Information Ownership

| File | Trách nhiệm |
|---|---|
| PROJECT.md | Mục tiêu và phạm vi |
| ARCHITECTURE.md | Kiến trúc |
| STATE.md | Trạng thái hiện tại |
| TASKS.md | Nhiệm vụ và phụ thuộc |
| DECISIONS.md | Quyết định kỹ thuật |
| HANDOFF.md | Bàn giao |
| TEST_PLAN.md | Tiêu chí và trường hợp kiểm thử |
| PLUGINS.md | Trạng thái công cụ |
| AI_MEMORY/ | Kiến thức dài hạn |
| Tests/ | Dữ liệu và bằng chứng kiểm thử |

STATE.md không phải nhật ký phát triển.

Không sao chép toàn bộ nội dung các file khác vào đây.

Không lưu toàn bộ log, API key, mật khẩu hoặc token.

---

## 14. STATUS DEFINITIONS — QUY ƯỚC TRẠNG THÁI

### 14.1. Task and Module Status

| Status | Ý nghĩa |
|---|---|
| TODO | Chưa thực hiện |
| IN_PROGRESS | Đang thực hiện |
| DRAFT_READY | Nội dung nháp đã soạn |
| DONE | Hoàn thành và kiểm chứng |
| PARTIAL | Hoàn thành một phần |
| BLOCKED | Thiếu điều kiện bắt buộc |
| FAILED | Không đáp ứng yêu cầu |

### 14.2. Verification Status

| Status | Ý nghĩa |
|---|---|
| NOT_RUN | Chưa thực thi |
| NOT_VERIFIED | Chưa xác minh |
| VERIFIED | Đã xác minh |
| PASS | Kiểm thử đạt |
| FAIL | Kiểm thử không đạt |
| INSTALLED_REPORTED | Người dùng báo cáo đã cài |
| PREVIOUSLY_TESTED | Đã thử trước đó, chưa xác minh lại |
| NOT_TUNED | Chưa điều chỉnh tham số |
| N/A | Không áp dụng |

### 14.3. Specification Status

| Status | Ý nghĩa |
|---|---|
| CONFIRMED | Đã xác nhận |
| DERIVED | Giá trị được tính toán |
| REFERENCE | Thông số tham chiếu |
| PROPOSED | Phương án đề xuất |
| TARGET | Thành phần thiết kế mục tiêu |
| ASSUMED | Giả định phục vụ thử nghiệm |
| TBD | Chưa xác định |

### 14.4. Issue Status

| Status | Ý nghĩa |
|---|---|
| OPEN | Chưa giải quyết |
| IN_PROGRESS | Đang xử lý |
| BLOCKED | Thiếu điều kiện xử lý |
| RESOLVED | Đã xử lý và kiểm chứng |

### 14.5. Priority Definitions

| Priority | Ý nghĩa |
|---|---|
| P0 | Nền tảng hoặc bắt buộc |
| P1 | Quan trọng đối với chức năng chính |
| P2 | Hỗ trợ phát triển và đánh giá |
| P3 | Tùy chọn |

Priority xác định mức độ ưu tiên, không thay thế Dependency.

Một nhiệm vụ P1 có thể được thực hiện trước P0 nếu độc lập hoặc cần thiết để giải quyết P0.

---

## 15. CORE STATE DIRECTIVE — NGUYÊN TẮC CỐT LÕI

- State reflects reality.
- Priority guides execution.
- Dependency determines order.
- Evidence determines completion.
- Definition of Done controls phase transitions.
- Test before completion.
- Update only what changed.
- Preserve shared project knowledge.

Trạng thái phải phản ánh thực tế.

Độ ưu tiên giúp lựa chọn công việc.

Phụ thuộc xác định thứ tự triển khai.

Definition of Done xác định điều kiện hoàn thành.

Bằng chứng kiểm thử quyết định trạng thái cuối cùng.

Không đánh dấu DONE khi chưa có bằng chứng.

Không lưu thông tin dư thừa hoặc lỗi thời.

Claude và Codex phải duy trì STATE.md như nguồn trạng thái hiện tại dùng chung của dự án.

---

# END OF STATE.md

## B42 — Motor Controller Node (PARTIAL)

Đã viết node ROS và launch; kiểm thử `test_motor_control_logic` độc lập bằng g++ Windows thành công. ROS build, launch test, YAML/XML parser và runtime Ubuntu chưa chạy. `pid.yaml` vẫn null nên node từ chối khởi động cho tới khi có cấu hình thử nghiệm hợp lệ. XML B39 chỉ xác minh tĩnh ±1 N·m giả định; chưa xác minh model thực sự được bridge nạp. Bridge hiện vẫn điều khiển velocity và không nhận torque; không chạy vòng PID torque đầu-cuối ở trạng thái này. B35/B36 vẫn PARTIAL.

## B43 — Motor PID Integration (PARTIAL)

Bridge đã viết mode velocity/torque, kiểm tra model biên dịch và watchdog; `phase05.launch.py` chọn mode. Trên Windows với Python 3.12/MuJoCo 4.0.1 đã nạp hai world, chạy 4 test hợp đồng actuator, gồm force/joint torque 0 và ±0.25 N·m, bão hòa và từ chối mode sai. Script `test_torque_actuator.py` cũng chạy thành công, xác nhận dấu chuyển động từng bánh trong bài thử 25 bước. Chưa build/kiểm thử ROS Ubuntu, timeout và phản hồi đầu-cuối. Gain PID còn null, torque mode không khởi động controller với cấu hình hiện tại; ±1 N·m vẫn là giả định mô phỏng. Các dòng B42 về bridge phản ánh thời điểm cũ. B35/B36 vẫn PARTIAL.
