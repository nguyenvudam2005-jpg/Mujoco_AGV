# Quyết định và điểm cần chốt

Các mục ghi lại định hướng trong tài liệu hiện có, không khẳng định mọi chi tiết đã được phê duyệt.

- D-01: Phạm vi là mô phỏng AGV Mecanum bốn bánh và bám quỹ đạo; firmware và robot thực để sau. Nguồn: [PROJECT.md](PROJECT.md).
- D-02: ROS 2 Jazzy, Python 3.12.3 và MuJoCo 4.0.1 được người dùng xác nhận; rclpy và mujoco import được trong cùng môi trường. Phiên bản Ubuntu thực tế chưa được cung cấp; chưa kiểm tra lại trong phiên này.
- D-03: Tách điều khiển khỏi mô phỏng; ground truth dùng đánh giá, trừ bài thử riêng được ghi rõ. Nguồn: [ARCHITECTURE.md](ARCHITECTURE.md).
- D-04: Quy ước thân x trước, y trái, z lên; thứ tự bánh FL, FR, RL, RR. Người dùng báo cáo chiều quay CW/CCW đúng; quy ước dấu joint và hướng con lăn chi tiết cần đối chiếu.
- D-05: Kích thước khung dài 420 mm, rộng 394 mm; người dùng xác nhận ngày 2026-11-30. Không suy ra khoảng cách tâm bánh từ kích thước khung.
- D-06 (2026-12-02): Theo quyết định của người dùng, Phase 02 là PARTIAL và đủ điều kiện chuyển sang phát triển Phase 03. Các tồn đọng về trôi, sai số tốc độ bánh, lỗi đóng Viewer và độ chính xác vật lý vẫn phải theo dõi; quyết định này không xác nhận nghiệm thu Phase 02. Nguồn: báo cáo tiến độ người dùng; chi tiết tại [STATE.md](STATE.md) và [TASKS.md](TASKS.md).
- D-07 (2026-12-02): Tổng kết Phase 03 ở trạng thái PARTIAL: có build và kiểm thử tích hợp cơ bản theo báo cáo người dùng nhưng chưa đủ bằng chứng cho timeout định lượng, reset, frame/QoS và xác nhận lại sau sửa Python. Chuẩn bị kế hoạch Phase 04 C++; chưa triển khai. Nguồn: yêu cầu tổng kết và [STATE.md](STATE.md).
- D-08 (2026-12-02): B30 đặt cấu hình hình học ROS tại `agv_description/config/robot.yaml`, suy ra `a`, `b` từ khoảng cách tâm bánh và khai báo twist tại gốc `base_link`. Tâm hình học bánh lệch (-0.002827, +0.000005) m theo MJCF; B31 phải xét offset. MJCF là mô hình vật lý hiện hữu, chưa đồng bộ tự động với YAML; cơ chế nạp và kiểm tra nhất quán cần thực hiện về sau. Nguồn: `robot.xml`, yêu cầu B30.
- D-09 (2026-12-02): Tổng kết Phase 04 PARTIAL: người dùng xác nhận build hai package, 5/5 CTest và 6 tests colcon không lỗi; B35/B36 chưa đủ số liệu nên chưa nghiệm thu Phase 04. Phase 05 mới được thiết kế, không tự động chuyển trạng thái hay triển khai. Xem [STATE.md](STATE.md).
- D-10 (2026-12-02): Định hướng Phase 05 là khảo sát PID tốc độ ngoài với actuator motor/torque riêng thay cho velocity servo cùng bánh; chưa chốt thiết kế, interface, giới hạn hoặc sửa mô hình. Phải tách lệnh rad/s và N·m, duy trì một nguồn điều khiển và định nghĩa dừng an toàn theo mode. Xem [ARCHITECTURE.md](ARCHITECTURE.md).
- D-11 (2026-12-02): Thiết kế B38 đề xuất giữ `/wheel/command` là rad/s, thêm `/wheel/torque_command` N·m trong torque mode, PID x4 độc lập và mô hình torque riêng; velocity mode giữ làm đối chứng. Không kết nối PID torque vào velocity servo hoặc bridge cũ; mechanism mode, xác nhận dấu/gear, limits và timestamp còn phải triển khai/kiểm thử. Không suy ra B35/B36 đã nghiệm thu. Nguồn: yêu cầu người dùng và [ARCHITECTURE.md](ARCHITECTURE.md).
- D-12 (2026-12-02): B39 tạo biến thể `robot_torque.xml`/`world_torque.xml` độc lập, giữ nguyên mô hình velocity. Bốn `<motor>` gear 1 và giới hạn thử nghiệm ±1 N·m theo thang `forcerange` ±1 của mô hình velocity, không phải thông số động cơ thật và không suy ra từ ±20 rad/s. Kiểm tra tĩnh phần ngoài actuator giống nhau; kiểm thử runtime/ánh xạ torque và ổn định còn chờ Ubuntu. Bridge hiện tại không hỗ trợ torque mode; không dùng bridge với world torque. Xem [ROBOT_SPEC.md](../Docs/ROBOT_SPEC.md).
- D-13 (2026-12-02): B43 chọn mode cố định khi khởi động, xác nhận actuator MuJoCo biên dịch và tách topic; torque chuyển bằng gear và giới hạn theo ctrlrange/forcerange. Launch yêu cầu world torque include trực tiếp `robot_torque.xml` để controller kiểm tra cùng nguồn. Đã thử ánh xạ actuator riêng trên Windows; ROS tích hợp chưa xác minh. D-12 mô tả trạng thái lịch sử.

## Điểm mở

- O-01: Đã giải quyết bằng D-05.
- O-02: Tâm bánh trong mô hình được người dùng cung cấp: dọc 0.330346 m, ngang 0.3399 m; sự phù hợp với robot thật và thông số tiếp xúc, khối lượng, quán tính vẫn cần xác minh.
- O-03: Bridge được chọn dùng Python cho khung package; phương án điều khiển actuator, PID, tần số các vòng ROS và QoS chưa chốt; bước vật lý mô hình được báo cáo là 0.002 s (500 Hz), giới hạn actuator ±20 rad/s.
- O-04: Ngưỡng nghiệm thu cần người dùng xác nhận; xem [TEST_PLAN.md](TEST_PLAN.md).
- O-05: Thống nhất nơi lưu CSV/đồ thị giữa `Tests/Results/` và các thư mục trực tiếp trong `Tests/`.

Khi chốt, ghi ngày, lựa chọn, lý do, nguồn xác nhận, ảnh hưởng và phương án thay thế; cập nhật tài liệu liên quan.
