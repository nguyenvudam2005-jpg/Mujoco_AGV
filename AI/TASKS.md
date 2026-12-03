# TASKS — công việc

- RC: thu bản gốc Connection Test sau nâng VM, xác minh source đã chạy và tương quan encoder/DDS/scheduling; xác định license và maintainer trước phát hành rộng. Chưa nghiệm thu chuyển động.


- P0: build Ubuntu và chạy lại Connection Test A bốn cấu hình; đối chiếu baseline 2026-12-03, kiểm tra timing theo topic mới và overhead đo. Cần tương quan publisher/callback bằng stamp hoặc sequence cùng miền đồng hồ để phân biệt DDS/scheduling; chưa có số đo serialization/DDS/backlog độc lập. Thu thập CPU affinity/quota, thread, RAM/swap và renderer; chưa xác định nguyên nhân gốc. Chỉ chạy line/square nếu TEST A đạt.

- P0: build Ubuntu và chạy `--mode connection-test`; nếu FAIL, phân tích `samples.jsonl`, callback encoder motor, publisher và viewer trước khi thử chuyển động. Sau TEST A cần TEST B isolation/E-stop/reset riêng; chưa được tự động hóa hoặc chạy.
- P1: chỉ sau P0 chạy line/square, rồi suite năm hình; không đổi waypoint khi chưa có bằng chứng.

> P0: build Ubuntu, kiểm tra encoder/command timeout và PID error latch/reset và Viewer 10/20 FPS, đo RTF/gap tại motor so với headless. P1: xác minh completion với ngưỡng ASSUMED và năm hình sau khi P0 ổn định; waypoint vẫn theo thời gian do thiếu dữ liệu xác nhận cần đổi.

- P0: đối chứng headless, Viewer 10 FPS và 20 FPS trên line/square; phân biệt gap observer và gap motor, xem First Fault và frame Viewer bị bỏ.

- P0: trên Ubuntu build, chạy suite năm hình headless; kiểm tra từng CSV, Run ID, timeout, ground truth/odometry và báo cáo. Không mặc định cả năm PASS.
- P0: xác minh watchdog, tốc độ wall/simulation, rung, 3D và E-stop dưới tải; đo trước khi thay tham số.
- P1: kiểm tra sai số ngang/chéo và điều kiện dừng thực tế; xác định tiêu chí nghiệm thu trước thay thuật toán.
- P1: kiểm chứng Graphify và đường dẫn trên máy Ubuntu; graph hiện chỉ AST Windows.
- Đã chuẩn hóa tài liệu, graph và cache trong phiên này; thông tin kiểm thử cụ thể xem [HANDOFF](HANDOFF.md). Các việc và mốc cũ giữ tại [TASKS legacy](Archive/TASKS_legacy.md).
