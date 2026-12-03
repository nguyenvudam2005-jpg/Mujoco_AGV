# Kế hoạch unit test B31

`test_inverse.cpp` kiểm tra IK, `test_forward.cpp` kiểm tra FK và tính nhất quán hai chiều, `test_geometry_yaml.cpp` kiểm tra nạp cấu hình B30 và lỗi file thiếu. Ba executable được đăng ký với CTest:

B33 thêm `test_node_logic.cpp` cho ánh xạ tên joint, IK/FK, timeout và dữ liệu sai; `test_node_ros.launch.py` dự kiến kiểm tra luồng ROS, timestamp, `use_sim_time` khi không có `/clock`, lệnh lỗi và tự dừng. Các test ROS phải chạy thực tế trên Ubuntu trước khi ghi nhận kết quả.

- Zero, tiến/lùi, trái/phải, chéo, quay CW/CCW và chuyển động kết hợp; tốc độ bánh theo FL, FR, RL, RR.
- FK sau IK với dung sai số học được xác định; kiểm tra riêng vận tốc tại gốc `base_link` khi tâm bánh lệch.
- Giá trị hình học không hợp lệ, NaN/Inf, tốc độ bánh cực đại và giới hạn bảo toàn tỷ lệ.
- Kiểm tra nhất quán YAML với MJCF, gồm tọa độ từng bánh, ctrlrange và nguồn gốc bán kính/góc; kiểm thử trên Ubuntu và không giả định vật lý lý tưởng bằng mô hình tiếp xúc thực.

Không dùng pattern `left`/`ccw` trong script hiện tại để xác nhận mô hình vật lý. Test IK tính kết quả mong đợi theo công thức B31, không chứng minh dấu hoặc tiếp xúc vật lý MuJoCo. Test YAML cần ROS build và yaml-cpp; kiểm thử nhất quán tự động với MJCF chưa được triển khai.
