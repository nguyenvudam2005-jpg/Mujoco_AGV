# ARCHITECTURE — kiến trúc thực tế

Xem [luồng RC](../Docs/Architecture/RELEASE_WORKFLOWS.md) và [tổng hợp kỹ thuật](../Docs/TECHNICAL_V1.md).


> P0 connection: Viewer process có trạng thái riêng, không làm dừng bridge khi exit. Control ready yêu cầu clock, bridge, feedback và motor diagnostic mới; HTTP polling không phải WebSocket. Chưa xác minh Ubuntu; xem Docs/Architecture/SYSTEM_ARCHITECTURE.md.

Master launch chạy bridge MuJoCo, động học, motor controller, odometry, pose controller và control center. UI HTTP → tham chiếu → pose P → arbiter cmd_vel → IK → motor PID → torque bridge → physics; encoder/FK và IMU → odometry → pose. Ground truth đi riêng đến đánh giá. Đồ thị và ranh giới, topic, state, watchdog, logger và phụ thuộc: [Docs/Architecture](../Docs/Architecture/README.md). Graphify AST: [graph](../graphify-out/graph.html), [report](../graphify-out/GRAPH_REPORT.md); xác minh source trước khi sửa. Các phương án và thiết kế cũ được giữ trong [ARCHITECTURE legacy](Archive/ARCHITECTURE_legacy.md).
