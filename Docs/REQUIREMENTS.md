# Yêu cầu dự án

Bản nháp yêu cầu, chưa khẳng định đã triển khai. Xem [mục tiêu](../AI/PROJECT.md) và [kế hoạch kiểm thử](../AI/TEST_PLAN.md).

- REQ-01: Mô phỏng chuyển động phẳng của AGV bốn bánh Mecanum, gồm tiến, ngang, chéo, quay và kết hợp.
- REQ-02: Kết nối ROS 2 và MuJoCo, trao đổi lệnh và phản hồi theo giao diện rõ ràng.
- REQ-03: Xây dựng động học thuận/nghịch kiểm thử được, dựa trên hình học và dấu bánh đã xác nhận.
- REQ-04: Điều khiển tốc độ bánh, vị trí và yaw, có giới hạn, reset và xử lý timeout phù hợp actuator.
- REQ-05: Sinh tham chiếu phụ thuộc thời gian và bám quỹ đạo; kiểm thử điểm đặt và quỹ đạo cơ bản trước.
- REQ-06: Ước lượng odometry từ phản hồi encoder/IMU dự kiến; dùng ground truth để đánh giá, trừ bài thử riêng có ghi rõ.
- REQ-07: Thu thập dữ liệu đồng bộ để đánh giá sai số, độ ổn định và khả năng lặp lại.

Dùng đơn vị SI, thống nhất frame và thời gian; phân tách điều khiển với mô phỏng và không để nhiều nguồn điều khiển cùng actuator. Mô hình tiếp xúc Mecanum phải được kiểm chứng và công bố giới hạn. Ubuntu (phiên bản thực tế TBD), ROS 2 Jazzy và MuJoCo là mục tiêu, chưa được xác minh trong phiên này. Firmware, robot thực, SLAM, Nav2 và tránh vật cản ngoài phạm vi hiện tại.

Các mục tiêu đề xuất: vận tốc 0,3 m/s, sai số vị trí đích ≤ 10 mm, yaw ≤ 0,5° và RMSE vị trí ≤ 20 mm. Chúng chưa phải tiêu chí nghiệm thu chính thức; cần người dùng xác nhận cùng điều kiện và số lần thử.
