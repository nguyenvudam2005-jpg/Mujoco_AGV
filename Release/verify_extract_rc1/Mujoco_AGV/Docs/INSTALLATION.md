# Chuẩn bị môi trường

Mục tiêu thiết kế: Ubuntu (phiên bản thực tế TBD), ROS 2 Jazzy, MuJoCo, Python/C++, Colcon và NumPy. Người dùng xác nhận Python 3.12.3, MuJoCo 4.0.1 và import rclpy/mujoco cùng môi trường; phiên bản Ubuntu và các dependency khác chưa được xác minh trong phiên này.

1. Xác định hệ điều hành, phiên bản và interpreter Python thực tế; lưu thời điểm và kết quả.
2. Xác minh ROS 2 Jazzy, `rclpy`, Colcon và MuJoCo trên môi trường mục tiêu.
3. Nếu dùng bridge Python, xác minh `rclpy` và `mujoco` import được trong cùng interpreter sau khi thiết lập môi trường ROS; ghi phiên bản và đường dẫn interpreter.
4. Kiểm tra NumPy, công cụ đồ thị và viewer theo nhu cầu; xác minh môi trường đồ họa trước khi phụ thuộc viewer.
5. Lưu bằng chứng và lỗi trong [STATE.md](../AI/STATE.md); chỉ đánh dấu VERIFIED khi đã thực sự kiểm tra.

Người dùng báo cáo build thành công 7 package trên Ubuntu và bridge khởi động không cần `--prefix`, không thấy lỗi Python. Chưa xác nhận lại node và topic sau sửa môi trường Python; phiên bản Ubuntu, đường dẫn interpreter, lệnh và log build chưa được cung cấp trong lần tổng kết này.

Từ workspace trên Ubuntu, sau khi source ROS 2 Jazzy, xác nhận interpreter và import `rclpy`/`mujoco` cùng môi trường; source `install/setup.bash`, khởi động bridge với `model_path` trỏ tới `world.xml`, rồi kiểm tra node/topic và QoS theo [TEST_PLAN.md](../AI/TEST_PLAN.md). Lệnh tham khảo được ghi trong README của package bridge; không cài lại hoặc thay phiên bản thư viện khi chưa xác định nguyên nhân. Các thư mục `build/`, `install/`, `log/` tự chúng không chứng minh kết quả build.
