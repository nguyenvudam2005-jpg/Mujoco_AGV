# Báo cáo V1.0.0-rc.1

## Tổng quan và trạng thái

**IMPLEMENTED:** source AGV ROS 2/MuJoCo, mô hình Mecanum torque, PI9 cho DEMO, sensor, odometry, pose/yaw, trajectory năm hình, Dashboard, Serial Monitor, Viewer process, watchdog/fault latch, Connection Test và automation. [Kiến trúc và luồng](Docs/Architecture/README.md); [dependency và thiết kế](Docs/TECHNICAL_V1.md).

**VERIFIED trên Windows:** 28 Python tests; hai test C++ độc lập motor logic/encoder timing; cú pháp Python, JavaScript, XML, YAML; ba world MuJoCo tải cùng mesh. Đây không phải runtime ROS Ubuntu. Chi tiết, kích thước, SHA256, thời gian và danh sách file trong `Release/MANIFEST_V1.0.0-rc.1.json` đi kèm ZIP; manifest ngoài ZIP tránh tự tham chiếu.

**PARTIALLY VERIFIED:** baseline Connection Test ban đầu trong dữ liệu người dùng: bốn FAIL. Người dùng báo cáo sau nâng VM headless FAIL, 5 FPS PASS, 10 FPS FAIL, 20 FPS PASS; RTF headless/5/20 là 0,949/0,784/0,712, gap 142,77/37,81/41,25 ms. Dữ liệu nguồn lượt sau chưa có trong workspace. Line/square có mẫu nhưng có thể kết thúc sớm, chưa kết luận PASS hoặc nguyên nhân fault. 5 FPS là lựa chọn demo theo kết quả báo cáo.

**NOT TESTED:** build/runtime ROS Ubuntu của snapshot đóng gói này, E-stop/isolation/reset đầy đủ, năm hình và nghiệm thu độ chính xác vật lý. **KNOWN ISSUE:** encoder timeout vẫn có thể xảy ra, tầng tạo trễ chưa xác định; Mesa báo Accelerated: no theo người dùng. Các `package.xml` ghi version 0.0.0, license TODO, maintainer TBD; không có lockfile dependency đầy đủ. Không coi package này là bản đã nghiệm thu hoặc giấy phép phát hành công khai.

## Thay đổi và bảo toàn

Không thay source runtime, gain, watchdog, physics, communication hoặc Viewer trong đợt đóng gói. Thay tài liệu README, AGENTS, AI context, Docs/Architecture/STATE_MACHINE.md và ROBOT_SPEC.md để khớp mã; thêm VERSION, CHANGELOG, AI/PLUGINS.md, Docs/TECHNICAL_V1.md, Docs/Architecture/RELEASE_WORKFLOWS.md, kiểm kê và báo cáo; cập nhật `.graphifyignore`. Graphify 0.9.122 đã chạy cập nhật; graph AST không mô tả đủ ROS, XML, YAML và mesh.

Không xóa hoặc di chuyển file nào. Không đưa cache, venv, build, install, log tạm, cấu hình cá nhân, backup lồng nhau, các ZIP khác và dữ liệu Connection Test thô vào release; chúng được giữ tại workspace. B45 và dữ liệu nghiên cứu không được xóa. Backup nguồn/config trước thay đổi: `Release/source_backup_before_rc1.zip`, có cả dữ liệu Tests/Results, không thay thế backup độc lập của toàn bộ dữ liệu nghiên cứu. Workspace không được Git nhận diện; không commit/push.

Đối chiếu 123 file source/test với backup trước thay đổi: không đổi. Kiểm kê [PROJECT_INVENTORY.csv](Docs/PROJECT_INVENTORY.csv) phân loại từng file được quét; venv, cache, build/install/log, thư mục cấu hình cá nhân, Release và rollback được loại khỏi phép quét và giữ nguyên. Manifest ghi kích thước tập file backup trước và các đường dẫn tương ứng hiện tại; không dùng chúng làm tổng dung lượng đầy đủ của workspace. Không có danh sách cleanup vì không xóa gì. Một lượt pytest ban đầu không tìm được package bridge do thiếu PYTHONPATH; chạy lại với PYTHONPATH phù hợp đạt 28 test. Phép rà soát một số mẫu credential phổ biến không phát hiện mẫu khớp, không bảo đảm chứng minh tuyệt đối không có secret.

## Chạy và công việc tiếp theo

Đọc [README](README.md): Terminal 1 source ROS/venv, build bằng `python3 run_agv.py --mode build`, sau đó chạy `--mode connection-test` hoặc `--mode demo --viewer-fps 5`; Terminal 2 mở `http://127.0.0.1:8765/`. Không chạy nhiều stack cùng lúc. Xem bản gốc log Connection Test lượt mới, xác nhận source tương ứng, phân tích tương quan publisher/callback và DDS/scheduling, xác minh VM, rồi kiểm thử motion và tiêu chí vật lý theo [kế hoạch](AI/TEST_PLAN.md). ZIP: `Release/Mujoco_AGV_V1.0.0-rc.1.zip`; checksum ở manifest ngoài ZIP.

## Kết quả đóng gói

- ZIP: 18.701.729 byte; SHA256 `cb411154f595416838b7fcc273f0b48b514f4abab62d347591b8d57da38dde9c`; đóng gói 2026-12-03 08:43:19 UTC. Manifest ngoài ZIP có 250 file, kích thước và SHA256 từng file, cùng 9 nhóm nội dung trùng; không tự ý xóa bản trùng.
- ZIP đã kiểm tra CRC, giải nén sang `Release/verify_extract_rc1/`, đối chiếu hash từng file và chạy 6 test chọn lọc từ bản giải nén: PASS. 75 liên kết nội bộ trong phạm vi kiểm tra của bản giải nén: không thiếu.
- Workspace hiện tại ngoài `Release/`: 207.581.950 byte, 5.577 file, bao gồm venv/cache. Tổng dung lượng trước thay đổi không được đo, nên không có số so sánh toàn workspace. Tập file trong backup trước thay đổi có 94.723.258 byte dữ liệu không nén; các đường dẫn tương ứng hiện tại 94.244.568 byte. Phạm vi này không bao gồm toàn bộ venv/cache và không thể dùng làm tổng workspace.
- Kiểm kê có một file chưa phân loại `.mcp.json` rỗng, được giữ tại workspace và không đưa vào ZIP. Cache và generated artifacts được phân loại hoặc nêu phạm vi loại trừ trong inventory/manifest; không xóa chúng.

Phần kết quả đóng gói này được bổ sung vào báo cáo tại workspace sau khi ZIP được tạo; bản báo cáo bên trong ZIP dẫn tới manifest bên ngoài để tránh checksum tự tham chiếu.
