# Danh sách công việc

> Trajectory suite: chạy `python3 run_agv.py --mode trajectory-test` trên Ubuntu sau build; kiểm tra từng ZIP/CSV và nguyên nhân lỗi. Mã và test thuần Windows đã kiểm tra; nghiệm thu chuyển động và rung vẫn chưa xác minh.

> Trajectory fix: hoàn tất sửa timeout đích theo simulation time và Run ID trong mã; đang tạo kiểm thử headless năm hình, cần kiểm chứng Windows và Ubuntu.

> Headless comparison: build trên Ubuntu, chạy một lượt đường thẳng, xuất ZIP và kiểm tra `first_fault.json`, max gap tại subscriber Dashboard và chi phí bridge. Chưa thực hiện chạy Ubuntu; không thay watchdog/gain.

> Performance fix: mã đã hoàn thành, cần build Ubuntu và đo thử 20/30 FPS so với headless; xác minh tần số encoder/PID, RTF, watchdog, xuất CSV và reason. Chưa thay gain/timeout; không chạy 48 lượt hoặc FULL.

> Performance fix: đã giới hạn Viewer 20/30 FPS và tách lý do FAULT; tiếp tục bổ sung telemetry có cấu trúc, sửa Dashboard và kiểm thử tối thiểu. Chưa đo lại Ubuntu.

> Serial Monitor: kiểm thử trên Ubuntu dữ liệu ROS, các nút, xuất tệp, hiệu năng và watchdog khi có tải; hiện chỉ kiểm thử độc lập Windows, chưa nghiệm thu tích hợp.

> 2026-12-03 — Master DEMO: START dùng cấu hình đang chọn; CSV thêm odometry/vận tốc đồng bộ và cố lưu khi lỗi hoặc E-stop. 3 test core, 5 test batch và compileall PASS trên Windows. FULL đã thêm smoke test cho năm hình và không chạy lại 48 lượt A/B/C; chưa chạy Ubuntu. Tiếp theo: build và chạy QUICK, xác minh viewer, CSV, E-stop và các hình.

Đây là kế hoạch, không phải bằng chứng triển khai. Không tự động chuyển sang lập trình khi chỉ được giao tài liệu.

| ID | Công việc | Ưu tiên | Trạng thái / phụ thuộc |
|---|---|---|---|
| INIT-001 | Soạn và rà soát tài liệu khung | P0 | PARTIAL; còn điểm cần xác nhận |
| SPEC-001 | Xác nhận kích thước khung | P0 | DONE; người dùng xác nhận 420 × 394 mm ngày 2026-11-30 |
| SPEC-002 | Xác minh hình học bánh, quy ước dấu và hướng con lăn cho động học | P0 | PARTIAL; tâm bánh mô hình và CW/CCW đã được người dùng cung cấp, còn đối chiếu quy ước chi tiết |
| SPEC-003 | Xác định khối lượng, quán tính, tiếp xúc | P0 | TODO; ghi rõ giả định nếu thử |
| ENV-001 | Xác minh Ubuntu, ROS 2, MuJoCo và cùng interpreter nếu dùng bridge Python | P0 | PARTIAL; người dùng xác nhận Jazzy, Python 3.12.3, MuJoCo 4.0.1 và import cùng môi trường; Ubuntu và các phần còn lại chưa xác minh |
| DESIGN-001 | Chốt giao diện, actuator, clock, QoS, nguồn điều khiển | P0 | TODO |
| MODEL-001 | Xây dựng và kiểm thử mô hình | P0 | PARTIAL; đã kiểm thử theo báo cáo người dùng, còn các vấn đề MODEL-002–005 |
| MODEL-002 | Điều tra trôi khi đứng yên 60 s khoảng 19.5 mm | P1 | TODO; xác định nguyên nhân, điều kiện thử và ngưỡng |
| MODEL-003 | Phân tích RMSE tốc độ bánh chuyển động tổng hợp khoảng 0.198–0.217 rad/s | P1 | TODO; lưu phương pháp, dữ liệu và tiêu chí đánh giá |
| MODEL-004 | Điều tra segmentation fault khi đóng Viewer | P1 | TODO; headless hoạt động theo báo cáo |
| MODEL-005 | Đối chiếu độ chính xác vật lý với robot thật | P1 | TODO; cần dữ liệu robot thật và phương pháp xác minh |
| MODEL-006 | Lưu đường dẫn bằng chứng, cấu hình và điều kiện các bài thử đã báo cáo | P1 | TODO; chưa được cung cấp trong lần cập nhật này |
| ROS-003 | Phát triển tích hợp ROS 2 và MuJoCo (Phase 03) | P0 | PARTIAL; người dùng báo cáo build 7 package và kiểm thử bridge cơ bản; các kiểm thử còn thiếu xem ROS-004–008 và TEST_PLAN.md |
| ROS-004 | Đo khoảng cách message encoder/IMU, điều tra jitter 107 ms và một message IMU bị mất | P1 | TODO; lưu phương pháp, thời gian, QoS, timestamp và điều kiện tải |
| ROS-005 | Đo thời gian từ lệnh cuối đến khi setpoint actuator về 0 theo monotonic wall clock | P0 | TODO; kiểm tra nhiều lần và dưới tải, phân biệt thời điểm robot dừng thực tế |
| ROS-006 | Xác nhận node, topic, kiểu, QoS và dữ liệu sau sửa môi trường Python | P0 | TODO; khởi động lại, kiểm tra đường dẫn interpreter và kết quả |
| ROS-007 | Xác minh reset, frame, timestamp, giới hạn/lệnh sai và shutdown | P1 | TODO; reset chưa thấy triển khai trong bridge hiện tại |
| ROS-008 | Xem xét lệnh cũ trong hàng đợi và timeout khi executor bị trễ | P1 | TODO; xác định tuổi lệnh và rủi ro thực tế trước khi đề xuất sửa |
| KIN-006 | Đánh giá dữ liệu encoder cũ hoặc timestamp lặp/lùi ở node động học | P1 | TODO; hiện kiểm tra nội dung và sao chép timestamp, chưa kiểm tra tuổi/thứ tự |
| MODEL-007 | Điều tra độ lệch vị trí ban đầu khoảng 20.5 mm | P1 | TODO; chưa rõ frame, thời điểm, phương pháp đo và nguyên nhân; không gộp với trôi 60 s |
| KIN-001 | Xác định dấu joint, hướng con lăn và ma trận FK/IK cho mô hình | P0 | PARTIAL; B32 áp dụng công thức FK/IK người dùng cung cấp, còn đối chiếu chuyển động vật lý |
| KIN-002 | Thiết kế và triển khai thư viện động học C++ | P0 | PARTIAL; FK/IK và YAML đã build/test theo báo cáo Ubuntu; nghiệm thu mô phỏng chưa hoàn tất |
| KIN-003 | Kiểm thử unit FK/IK, giới hạn bánh và các trường hợp biên | P0 | PARTIAL; 5/5 CTest và 6 tests colcon không lỗi theo người dùng; không suy ra B35/B36 đạt |
| KIN-004 | Kiểm thử C++ với bridge và MuJoCo | P1 | TODO; phụ thuộc KIN-003 và xác nhận lại ROS-006; không suy ra nghiệm thu từ hình ảnh |
| KIN-005 | Node ROS 2 động học B33 | P0 | PARTIAL; build và ROS Node Integration PASS theo người dùng; kiểm thử hệ thống thực tế còn thiếu |
| B35 | Bằng chứng kiểm thử Phase 04 | P1 | PARTIAL; chưa đủ số liệu thực tế để nghiệm thu, cần xác định điều kiện, kết quả và ngưỡng theo nhiệm vụ gốc |
| B36 | Bằng chứng kiểm thử Phase 04 | P1 | PARTIAL; chưa đủ số liệu thực tế để nghiệm thu, cần xác định điều kiện, kết quả và ngưỡng theo nhiệm vụ gốc |
| PID-001 | Thiết kế giao diện setpoint tốc độ và lệnh torque | P0 | PARTIAL; B38 đề xuất topic tách biệt, còn chốt timestamp, QoS và enforcement mode |
| PID-002 | Thiết kế actuator torque và giới hạn an toàn | P0 | PARTIAL; B38 đề xuất mô hình tách biệt, còn xác minh gear, ctrlrange/forcerange, đơn vị và dừng |
| PID-003 | Thiết kế PID bốn bánh và timeout/reset | P1 | PARTIAL; B40–B42 đã viết PID, manager và logic watchdog/reset; chưa kiểm thử ROS đầu-cuối |
| PID-004 | Kế hoạch kiểm thử PID | P1 | PARTIAL; đã soạn test plan, chưa có test thực thi hoặc ngưỡng nghiệm thu |
| B45.5 | Tinh chỉnh PI lần 1 | P1 | PARTIAL; cấu hình PI và diagnostic đã được cập nhật; người dùng báo cáo thử PI tại B45.7 có dao động, chưa PASS; xem STATE.md |
| B45.8 | Điều tra PI và vật lý MuJoCo | P0 | PARTIAL; có công cụ CSV và kiểm tra model, cần chạy lại ROS/Ubuntu, thu contact/tư thế/mô men, phân biệt hở vòng với PI và kiểm tra Viewer; chưa xác định nguyên nhân B45.7, B45 chưa PASS |
| B45.13 | Tinh chỉnh PI lần 2 | P1 | PARTIAL; người dùng báo cáo kết quả thực nghiệm và so sánh với lần 1 trong STATE.md; B45 chưa PASS |
| B45.15 | Tinh chỉnh PI lần 3 | P1 | PARTIAL; người dùng báo cáo kết quả PI 3 và headless trong STATE.md; B45 chưa PASS |
| B45.20 | Phân tích dao động Motor PID | P1 | PARTIAL; bổ sung telemetry theo update PID, CSV vật lý và script phân tích/đối chứng; chờ chạy ROS Ubuntu, thu CSV và phân tích phổ/correlation thực tế; chưa xác định nguyên nhân, B45 chưa PASS |
| B45.22.7 | Sửa YAML Motor Controller Integration Test | P0 | PARTIAL; sửa fixture bằng safe_dump, dọn file tạm và bổ sung kiểm tra diagnostic; kiểm tra độc lập Windows qua, cần chạy lại colcon trên Ubuntu và xác định tình trạng cả hai failure; chưa PASS |
| B45.31.7 | Inspector động lực học và mô phỏng FL cô lập | P0 | PARTIAL; công cụ và ma trận chạy Windows/MuJoCo 4.0.1, test độc lập qua; cần chạy Ubuntu và đối chiếu điều kiện mô phỏng ROS/contact. Chưa có chi tiết B45.23–B45.29; B45 chưa PASS |
| B45.34 | Phân tích ổn định rời rạc và gain PI | P0 | PARTIAL; Ubuntu B45.33 theo báo cáo người dùng, tuyến tính hóa và PI4–PI7 chạy Windows; chờ phần còn thiếu của yêu cầu/PI8 và kiểm thử Ubuntu; B45 chưa PASS |
| B45.40 | Đối chứng motor PID 200 Hz | P0 | PARTIAL; world 1 ms và 18 thử nghiệm cô lập 200 Hz chạy Windows; chờ chạy Ubuntu/VMware, đo wall-clock và ba lượt robot đầy đủ, so sánh cùng phương pháp; integration test sau sửa YAML chưa xác minh; B45 chưa PASS |
| AUTO-01 | Automation Batch 01 — Motor PID | P0 | PARTIAL; pipeline, 48 lượt, preflight/build/test, đo và báo cáo đã viết; test dữ liệu tổng hợp Windows qua, chưa chạy ROS/Ubuntu. Nội dung B46–B48 và tiêu chí nghiệm thu chưa chốt; chưa PASS |
| AUTO-02–05 | Batch odometry, pose, trajectory, system | P1 | BLOCKED; chỉ có lệnh báo cáo trạng thái, chờ module và tiêu chí cần thiết |
| B39 | Biến thể MuJoCo torque actuator | P0 | PARTIAL; tạo model và script test, kiểm tra XML tĩnh thành công; chưa load/kiểm thử động trên Ubuntu, giới hạn ±1 N·m chỉ là ASSUMED |
| B40 | Thư viện PIDController C++ thuần | P0 | PARTIAL; có cấu hình, anti-windup, filter và test g++ Windows; build/CTest Ubuntu và tích hợp chưa chạy |
| B41 | WheelPIDManager bốn bánh | P0 | PARTIAL; manager và test độc lập g++ Windows, YAML mẫu có null; chưa build/test YAML Ubuntu hoặc tích hợp actuator |
| B42 | ROS 2 Motor Controller Node | P0 | PARTIAL; node, launch và test đã viết; test logic C++ chạy g++ Windows, chưa build/test ROS Ubuntu |
| B43 | Motor PID Integration | P0 | PARTIAL; bridge hai mode và launch đã viết, test actuator MuJoCo Windows chạy thành công; build/test ROS Ubuntu và PID đầu-cuối chưa chạy |
| CTRL-001 | Động học, controller, odometry, trajectory, bridge | P1 | TODO; triển khai từng bước |
| TEST-001 | Xác nhận điều kiện, ngưỡng nghiệm thu và bằng chứng | P1 | TODO; cần người dùng xác nhận |
| DATA-001 | Chốt nơi lưu và cấu trúc kết quả | P2 | TODO |

Xem [STATE.md](STATE.md) và [TEST_PLAN.md](TEST_PLAN.md). Chỉ đánh dấu DONE khi có bằng chứng phù hợp.

## Kế hoạch Phase 04 — Mecanum Kinematics

1. Xác định frame ROS, thứ tự FL/FR/RL/RR, dấu quay joint và hướng con lăn qua XML và thử riêng từng bánh; đối chiếu chuyển động ngang và quay bằng dữ liệu, không dùng nhãn pattern làm bằng chứng duy nhất.
2. Xác định nguồn cấu hình thống nhất cho bán kính 0.05 m, khoảng cách tâm bánh mô hình 0.330346 m và 0.3399 m (nửa khoảng cách lần lượt 0.165173 m và 0.16995 m); phân biệt giá trị mô hình và robot thật. Dẫn xuất và rà soát ma trận FK/IK theo giả thiết không trượt và quy ước dấu đã xác nhận.
3. FK/IK C++ và node ROS đã build/test trên Ubuntu theo báo cáo người dùng; B35/B36 còn thiếu số liệu và cần xác định điều kiện theo nhiệm vụ gốc.
4. Unit test zero, tiến/lùi, trái/phải, chéo, CW/CCW, tổ hợp, FK sau IK, sai số số học, NaN/Inf, cấu hình không hợp lệ và bão hòa. Thống nhất dung sai và ngưỡng trước đánh giá.
5. Sau unit test, build trên Ubuntu và kiểm thử tích hợp qua bridge bằng dữ liệu encoder và ground truth để đánh giá; đo hướng và biên độ, ghi sai số do trượt, không xem ground truth là odometry. Các tồn đọng Phase 03/02 tiếp tục theo dõi; thời điểm triển khai do người dùng giao.

## Phase 05 — Motor Speed PID (PARTIAL)

Thư viện `PIDController`, manager B41, node B42 và bridge hai mode B43 đã viết; node và YAML chưa được kiểm thử runtime ROS. Xem [ARCHITECTURE.md](ARCHITECTURE.md) và [CONTROL_THEORY.md](../Docs/CONTROL_THEORY.md). Chưa chốt gain, giới hạn mô men thực hay nghiệm thu B35/B36.

Trình tự tiếp theo: build/test B43 trên Ubuntu, kiểm chứng mode, giới hạn, nguồn lệnh, watchdog, encoder và lưu bằng chứng; kiểm thử B39 đầy đủ và đánh giá đặc tính vật lý. Không enable PID torque khi gain, mode và giới hạn chưa được xác minh. B35/B36 vẫn mở.

B42/B43 còn cần build/test Ubuntu, kiểm chứng QoS, clock, thời gian watchdog, reset, diagnostic và hàng đợi thực tế. Bridge đã kiểm tra actuator và chỉ subscribe topic của mode, nhưng chưa có phân quyền publisher hoặc cơ chế loại trừ nhiều bridge trên ROS graph.
