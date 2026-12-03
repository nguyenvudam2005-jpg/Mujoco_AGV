# TEST PLAN — kiểm thử

Người dùng báo cáo lượt mới headless FAIL, 5 PASS, 10 FAIL, 20 PASS; cần dữ liệu nguồn để kiểm chứng. Mẫu line/square có thể kết thúc sớm, chưa đánh giá PASS. Chưa có tiêu chí nghiệm thu vật lý được duyệt; đánh giá chức năng và độ chính xác riêng.


1. Windows: kiểm tra parser/import, Python syntax, unit test thuần, MJCF/mesh và C++ test độc lập nếu toolchain có; không coi là ROS runtime.
2. Ubuntu: source ROS và venv, build bằng launcher; thử headless, sau đó 3D và đo RTF, wall/sim rates, watchdog, E-stop và dữ liệu.
3. `--mode trajectory-test`: mỗi hình một stack mới, báo completed và ground truth, lưu CSV/ZIP; PASS chức năng không phải nghiệm thu sai số. So sánh odometry với GT, độ lệch vị trí/yaw, RMSE, sai số ngang/chéo, rung và tốc độ lúc dừng.
4. QUICK, STANDARD, FULL theo README; không chạy FULL hoặc A/B/C nếu không được yêu cầu. Tiêu chí sai số vật lý và bằng chứng năm hình chưa được xác nhận.

Kế hoạch lịch sử và bằng chứng B45 tại [TEST_PLAN legacy](Archive/TEST_PLAN_legacy.md) và `Tests/Results/`.
