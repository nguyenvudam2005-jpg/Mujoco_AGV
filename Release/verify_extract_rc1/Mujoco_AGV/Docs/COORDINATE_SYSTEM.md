# Hệ tọa độ và đơn vị

Quy ước thiết kế: hệ tay phải; `base_link` có +x hướng trước, +y sang trái, +z hướng lên; yaw dương ngược chiều kim đồng hồ nhìn từ trên xuống. Dùng mét, giây, radian, m/s, rad/s, kg và N·m.

`world` là frame mô phỏng/ground truth; `odom` là frame odometry có thể trôi; không mặc định hai frame trùng nhau. `base_link` là frame thân; `imu_link`, `wheel_fl`, `wheel_fr`, `wheel_rl`, `wheel_rr` là các frame dự kiến. Xác định nguồn phát duy nhất cho mỗi transform và phép biến đổi `world`–`odom` khi so sánh. Thứ tự bánh FL, FR, RL, RR; chiều quay dương và hướng con lăn chưa xác định.

Với yaw θ của thân trong frame tham chiếu, chuyển vận tốc thân sang frame tham chiếu: `vx_ref = cos(θ) vx_body - sin(θ) vy_body`, `vy_ref = sin(θ) vx_body + cos(θ) vy_body`. Chiều ngược lại: `vx_body = cos(θ) vx_ref + sin(θ) vy_ref`, `vy_body = -sin(θ) vx_ref + cos(θ) vy_ref`. Dữ liệu phải cùng thời điểm và frame; chuẩn hóa sai số yaw quanh ±π.
