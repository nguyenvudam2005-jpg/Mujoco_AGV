# AGV ROS 2 + MuJoCo

**V1.0.0-rc.1 là bản ứng viên, chưa nghiệm thu đầy đủ.** Người dùng báo cáo sau nâng VM: Connection Test headless FAIL, Viewer 5 FPS PASS, Viewer 10 FPS FAIL, Viewer 20 FPS PASS. RTF headless/5/20 khoảng 0,949/0,784/0,712; gap motor 142,77/37,81/41,25 ms. Workspace chưa có dữ liệu nguồn lượt sau để đối chiếu độc lập. Chọn Viewer 5 FPS cho demo; chưa chứng minh hết encoder timeout. Mẫu line/square có thể kết thúc sớm, chưa kết luận PASS hoặc nguyên nhân fault; năm hình chưa nghiệm thu.

VM theo người dùng: 4 vCPU, 8 GB RAM, bật Accelerate 3D Graphics, VMware SVGA3D, OpenGL 4.3; Mesa báo `Accelerated: no`, chưa xác minh tăng tốc GPU. Lượt baseline trước có 2 CPU khả dụng.



## Quick Start — Ubuntu VMware

Trong Terminal 1, thay đường dẫn nếu tên Shared Folder thực tế khác:

```bash
source /opt/ros/jazzy/setup.bash
source ~/mujoco_ws/.venv/bin/activate
cd /mnt/hgfs/Mujoco_AGV/
python3 run_agv.py --mode build
python3 run_agv.py --mode demo --viewer-fps 5
```

Trong Terminal 2 của Ubuntu, mở Dashboard:

```bash
xdg-open http://127.0.0.1:8765/
```

Nếu không có thư mục trên, xem phần đồng bộ dưới đây. Không chạy hai DEMO/test cùng lúc: chúng dùng domain ROS 71 và cổng 8765 theo mặc định.

## Giới thiệu và trạng thái

Dự án mô phỏng AGV Mecanum bốn bánh bằng MuJoCo, dùng ROS 2 Jazzy cho động học FK/IK, PI tốc độ bánh, encoder, gyro/accelerometer IMU, odometry, điều khiển pose và tham chiếu quỹ đạo theo thời gian. Control Center cung cấp Web Dashboard, Serial Monitor và logger; `run_agv.py` là launcher chính. Ground truth chỉ phục vụ đánh giá, không phản hồi điều khiển. Tham khảo [kiến trúc](Docs/Architecture/README.md), [trạng thái](AI/STATE.md) và [kế hoạch kiểm thử](AI/TEST_PLAN.md).

Mã các chế độ đã có; người dùng báo cáo đường thẳng có thể completed và headless cải thiện hiệu năng. Chưa có bằng chứng đầy đủ năm hình đạt tiêu chí vật lý; từng ghi nhận encoder timeout, RTF thấp, rung và timeout ở các hình nhiều đoạn. Kết quả Windows không chứng minh vận hành Ubuntu. Timeout đích hiện dùng simulation time, cần xác minh bằng dữ liệu mới.

## Môi trường và đồng bộ

Windows dùng để phát triển; Ubuntu VMware chạy ROS 2 Jazzy, MuJoCo, colcon, rclpy, NumPy, PyYAML, pytest và Python virtual environment. Trong phiên kiểm tra Windows: Python 3.12.10, MuJoCo 4.0.1, NumPy 2.5.5; đây không phải xác nhận phiên bản Ubuntu. Người dùng từng báo cáo Ubuntu Python 3.12.3 và MuJoCo 4.0.1. Kiểm tra trực tiếp:

```bash
lsb_release -a
printf '%s\n' "$ROS_DISTRO"
python3 --version
python3 -c 'import rclpy, mujoco, numpy, yaml; print("MuJoCo", mujoco.__version__, "NumPy", numpy.__version__)'
command -v colcon
ls /mnt/hgfs/
ls -la /mnt/hgfs/Mujoco_AGV/
```

Nếu Shared Folder chưa mount và phương án này phù hợp cấu hình VMware của bạn, chạy thủ công trên Ubuntu:

```bash
sudo mkdir -p /mnt/hgfs
sudo vmhgfs-fuse .host:/ /mnt/hgfs -o allow_other
```

Windows sửa mã, Ubuntu nhận trực tiếp qua Shared Folder; không cần copy khi mount hoạt động. Trước build xác nhận file mới:

```bash
cd /mnt/hgfs/Mujoco_AGV/
ls -l run_agv.py
grep -n 'trajectory-test' run_agv.py
```

Không tự ý đổi môi trường hoặc cài lại thư viện. Launcher mặc định yêu cầu `~/mujoco_ws/.venv/bin/python3`, `/opt/ros/jazzy/setup.bash` và `/usr/bin/colcon`; có thể cấu hình `AGV_PYTHON`, `AGV_ROS_SETUP`, `AGV_COLCON`, `AGV_BUILD_ROOT`, `AGV_DEBUG_ROOT`, `AGV_TEST_DOMAIN` trước khi chạy. `AGV_PYTHON` phải trỏ interpreter đang chạy launcher.

## Build và chạy

```bash
python3 run_agv.py --mode build
python3 run_agv.py --mode demo
python3 run_agv.py --mode demo --viewer-fps 10
python3 run_agv.py --mode demo --viewer-fps 20
python3 run_agv.py --mode demo --headless
```

Chạy từng lệnh DEMO riêng sau khi dừng phiên trước bằng Ctrl+C. Build lại khi sửa mã/package, launch hoặc HTML được cài vào workspace; không cần build lại chỉ vì thay dữ liệu đầu vào hoặc đọc báo cáo. Mặc định colcon ghi `~/AGV_Build/build`, `install`, `log`; log của lượt build nằm dưới `~/AGV_Debug/Automation/Build/`. Nếu lỗi, đọc đường dẫn log launcher in ra, xác nhận môi trường, package và `source` rồi build lại. Tùy chọn FPS 5/10/20/30 giới hạn snapshot Viewer theo wall time, không chứng minh FPS render hay độ ổn định. Viewer chạy process riêng, dữ liệu hiển thị là bản sao và tương tác trên Viewer không điều khiển physics; nếu Viewer chết, bridge tiếp tục và báo trạng thái Viewer riêng. Headless không mở cửa sổ 3D nhưng vẫn chạy physics, ROS, Dashboard, Serial Monitor và logger. Thay đổi này chưa được xác minh Viewer trên Ubuntu.

## Dashboard

Mở `http://127.0.0.1:8765/` từ Ubuntu. Giao diện dùng HTTP polling, không có WebSocket. Trạng thái từng nguồn clock, bridge, encoder, IMU, odometry, motor và Viewer được hiển thị riêng; Viewer không quyết định control ready. Motor ready dựa diagnostic gần nhất, không chứng minh không có sự cố giữa các bản tin. Nút Manual chỉ chạy khi giữ nút và có phản hồi hợp lệ; nhả để dừng. Chọn hình, kích thước, tốc độ, yaw, số vòng và sai số rồi nhấn START; START gửi cấu hình đang chọn. STOP dừng phiên; PAUSE/RESUME điều khiển phiên tự động; RESET yêu cầu launcher khởi động lại stack; EMERGENCY STOP yêu cầu motor controller khóa dừng, kiểm tra trạng thái xác nhận trên giao diện. Sau FAULT phải RESET trước START hoặc manual; reconnect HTTP không tự tiếp tục. Xem tuổi encoder/IMU, trạng thái controller, tốc độ bánh, mô-men, pose, vận tốc và sai số. Đồ thị hiện đường đặt, odometry và ground truth đã căn chỉnh tại đầu phiên; PID rate được hiển thị ở telemetry. Physics rate và RTF nằm trong nhóm FREQUENCY của Serial Monitor, không phải FPS đồ họa. Waypoint/progress là tiến độ tham chiếu theo thời gian.

## Năm quỹ đạo AUTO

Thiết lập chiều dài, chiều rộng, tốc độ, yaw cố định, số vòng và tolerance; kích thước đều phải dương. Chọn hình và START; quan sát odometry, ground truth, waypoint và kết quả. Vòng ngoài là điều khiển P pose; góc yaw được giữ cố định theo cấu hình, robot không bắt buộc xoay tại góc. Các đoạn dùng nội suy theo simulation time, giảm tốc tại cuối mỗi đoạn; waypoint chuyển theo lịch tham chiếu, không đợi sai số đạt ngưỡng. Tại đích cần vị trí trong tolerance, yaw ≤ 0,05 rad, vận tốc thân ≤ 0,02 m/s, tốc độ góc ≤ 0,03 rad/s và tốc độ từng bánh ≤ 0,3 rad/s liên tục 0,5 giây simulation. Ngưỡng tại `agv_bringup/config/settling.yaml` là ASSUMED, chưa nghiệm thu. Hết 30 giây mô phỏng chờ đích sẽ FAULT; watchdog dùng steady/wall time. Completed vẫn không chứng minh độ chính xác ground truth hoặc robot thật.

```text
Đường thẳng:  A ──→ B                 Hình vuông:    D ←── C
                                                    ↓     ↑
                                                    A ──→ B
Chữ nhật:     D ←──── C               Chữ L:         B ──→ C
              ↓       ↑                              ↑
              A ────→ B                              A
Tam giác:          C                  Chiều rộng dùng cho chữ nhật và L;
                  ↙ ↖                 hình vuông và tam giác dùng chiều dài.
                 A → B
```

Đường thẳng kiểm tra tiến; vuông, chữ nhật và tam giác khép kín; chữ L gồm hai đoạn. Đường thẳng và L đảo chiều ở vòng chẵn để không nhảy tham chiếu. Sai số ngang/chéo, rung và độ chính xác vẫn cần đo; không coi hình vẽ 3D là nghiệm thu.

## Kiểm thử

```bash
python3 run_agv.py --mode connection-test
python3 run_agv.py --mode trajectory-test
python3 run_agv.py --mode trajectory-test --suite-viewer --viewer-fps 5
python3 run_agv.py --mode test --level quick
python3 run_agv.py --mode test --level standard
python3 run_agv.py --mode test --level full
```

`trajectory-test` chạy lần lượt năm hình headless, khởi động stack mới và kiểm tra odometry ban đầu mỗi lượt; thêm `--suite-viewer --viewer-fps 10` để chạy năm hình 3D sau khi đã kiểm tra hiệu năng. PASS chỉ có nghĩa completed và có mẫu ground truth; physical accuracy là NOT_EVALUATED. Cross-track RMSE đo khoảng cách GT đã căn chỉnh đến các đoạn hình học, không phải sai số đến reference theo thời gian; PID RMSE chỉ từ mẫu diagnostic 5 Hz, không phải toàn bộ update. Số waypoint đạt/sai số từng góc chưa được xác nhận. QUICK kiểm tra HTTP, START/STOP và đường thẳng; STANDARD thêm colcon test và unit tests; FULL thêm smoke các hình, không chạy lại 48 lượt A/B/C. Các báo cáo hiện có thể ghi PARTIAL khi chưa có tiêu chí. Không cần FULL để mở DEMO. Pipeline Batch01 lịch sử riêng có 48 lượt; xem [Tests/Automation/README.md](Tests/Automation/README.md) trước khi chủ động chạy.

`connection-test` là TEST A IDLE, không gửi lệnh chuyển động: khởi động tuần tự headless và Viewer 5/10/20 FPS, lấy mẫu HTTP một lần mỗi giây trong 60 giây thực mỗi cấu hình, dừng stack giữa các lượt. Báo cáo ở `~/AGV_Debug/Automation/ConnectionTest/`. PASS chỉ phản ánh mẫu và thống kê motor được quan sát; không loại trừ gián đoạn giữa các mẫu, không xác nhận E-stop/Viewer isolation hay chuyển động. Nếu TEST A chưa ổn định, chưa chạy test quỹ đạo.

Baseline Ubuntu 2026-12-03 trong `ConnectionTest_Result.tar.gz`: cả bốn FAIL; headless RTF 0,954 và gap motor 107,64 ms; Viewer 5 FPS RTF 0,445 và gap 146,61 ms; 10 FPS RTF 0,424 và gap 143,99 ms; 20 FPS không đạt READY. Encoder timeout là nguyên nhân trực tiếp; chưa xác định tầng gây trễ. Không so sánh các max gap bất đồng bộ như cùng một mẫu. Watchdog 100 ms và latch giữ nguyên.

Bridge ghi trong `bridge_timing` tần số và mean/P95/P99 của thời gian dựng và gọi publish cho clock, joint_states, IMU và ground truth. Tần số tính trong khoảng báo cáo, percentile dùng tối đa 512 mẫu gần nhất; lời gọi publish gồm chi phí rclpy/RMW, không đo riêng serialization, DDS transport hay backlog. Phép đo có overhead và cần kiểm chứng Ubuntu. PID, encoder rate và QoS không đổi. Dashboard hiển thị HTTP, dữ liệu ROS/bridge, feedback, motor, control và Viewer riêng; HTTP thành công không chứng minh ROS hoạt động.

Sau build chạy `python3 run_agv.py --mode connection-test` trong Terminal 1; chờ kết thúc và đọc `REPORT.md` tại thư mục kết quả được in ra. Chỉ sau khi bốn lượt đạt và được xem xét mới kiểm tra line, square, rồi năm hình. Trong Terminal 2 có thể thu thập thông tin VM không thay đổi cấu hình: `nproc; lscpu; taskset -pc $$; free -h; swapon --show; cat /sys/fs/cgroup/cpu.max; glxinfo -B` (nếu có `glxinfo`); dùng `top -H` và `ps -eLo pid,tid,psr,pcpu,comm` khi test chạy. Kiểm tra renderer và cấu hình tăng tốc VMware thủ công; không suy ra nguyên nhân chỉ từ 2 CPU. Scheduling latency và queue DDS cần công cụ trace phù hợp trên Ubuntu.

Báo cáo ở `~/AGV_Debug/Automation/TrajectorySuite/<timestamp_uuid>/` và `MasterTest_<level>/`. Terminal 2:

```bash
LATEST=$(ls -td ~/AGV_Debug/Automation/TrajectorySuite/*/ | head -n 1)
cat "$LATEST/REPORT.md"
tar -czf "/mnt/hgfs/Mujoco_AGV/AI_MEMORY/trajectory_test_$(date +%Y%m%d_%H%M%S).tar.gz" -C "$LATEST" .
```

Lệnh tar chỉ dùng khi đã có báo cáo và Shared Folder có thể ghi.

## Serial Monitor và dữ liệu

Tab SERIAL MONITOR: START/STOP RECORDING, PAUSE/RESUME DISPLAY, CLEAR LOG, COPY LOG, AUTO SCROLL, bộ lọc nhóm/mức, tốc độ vẽ 1/5/10/20 Hz, EXPORT TXT/CSV/ALL ZIP. Pause chỉ dừng hiển thị; Clear không xóa file đã ghi. Bộ đệm trình duyệt giữ tối đa 3.000 bản ghi và vẽ 500 dòng gần nhất; xuất dùng dữ liệu trên server theo Run ID của START mới nhất, không giới hạn bởi 3.000 dòng. Trong một run, logger tiếp tục ghi kể cả đã STOP RECORDING; theo dõi dropped/write_error. Snapshot monitor 5 Hz độc lập tốc độ vẽ và không phải toàn bộ mẫu PID.

JSONL nằm tại `~/AGV_Debug/serial_monitor/`, kết quả tracking CSV tại `~/AGV_Debug/runs/`; build/demo/test log nằm dưới `~/AGV_Debug/Automation/`. EXPORT ALL tải ZIP gồm `telemetry.csv`, `motor_pid.csv`, `trajectory.csv`, `debug.log`, `summary.json`, và `first_fault.json` nếu có. First Fault gồm context và tối đa 6 giây trước lỗi, `has_five_seconds` cho biết độ dài buffer, không bảo đảm mọi mẫu nguồn đã được ghi. Sau FAULT logger tiếp tục khoảng 2 giây wall time; export chờ đuôi này. `viewer_ipc_mean_ms` đo enqueue-to-dequeue cùng steady clock trên cùng máy, bao gồm hàng đợi và scheduling, không phải latency DDS. IMU không xuất orientation; yaw IMU, encoder yaw và fused yaw hiện N/A. Không đồng nhất GT, odometry hay tần số simulation với tần số wall time.

## Cấu hình đang chạy

Launcher DEMO tạo bản sao PI9 từ `agv_controller/config/pid.yaml`: Kp=0,02; Ki=0,025; Kd=0; torque ±0,2 N·m. YAML nguồn vẫn chứa gain khác, không phải bằng chứng DEMO dùng gain đó. Physics cấu hình 500 bước/s mô phỏng, encoder/IMU 100 Hz mô phỏng, PID mục tiêu 100 Hz; tốc độ wall thực có thể thấp hơn. Encoder watchdog motor 0,1 s và command timeout 0,5 s; encoder timeout, command timeout và PID error nay được giữ đến reset tường minh, không tự phục hồi. Diagnostic `controller_encoder_gap_*` lấy tại callback motor; mean/P95/P99 tính trên tối đa 512 khoảng gần nhất, max và số quá hạn tích lũy từ lúc node khởi động. Không suy ra số mẫu mất vì JointState không có sequence. Khung 420 × 394 mm, bán kính bánh mô hình 0,05 m; kích thước tâm bánh tham khảo [ROBOT_SPEC](Docs/ROBOT_SPEC.md).

## Xử lý lỗi

- **Shared Folder/network:** kiểm tra `ls /mnt/hgfs/`, trạng thái VMware và mạng Ubuntu; tên mount là cấu hình máy, không giả định luôn có Internet.
- **Build/import:** kiểm tra ROS_DISTRO, venv, import đồng thời `rclpy,mujoco`, colcon và log build. Launcher từ chối interpreter sai hoặc thiếu install.
- **ROS/Dashboard:** xem log `~/AGV_Debug/Automation/Demo/`; xác nhận domain 71, cổng 8765 và không có stack khác. Nút chỉ cho thấy phản hồi được nhận, không chứng nhận hiệu năng.
- **Không có 3D/RTF thấp:** kiểm tra DISPLAY và VMware GPU; thử headless để so sánh. FREQUENCY đo wall-time và viewer sync, không phải FPS render.
- **Encoder/command timeout, feedback stale hoặc clock discontinuity:** xem SYSTEM/WATCHDOG và First Fault, tuổi dữ liệu và RTF; không tắt watchdog hoặc tự tăng timeout. FAULT không tự chạy lại.
- **Trajectory settling timeout:** kiểm tra sai số đích/yaw, quỹ đạo, thời gian mô phỏng, trượt và dữ liệu bánh; timeout hiện được tính bằng sim time nhưng chưa xác nhận xử lý hết lỗi thực tế.
- **Emergency Stop:** kiểm tra service xác nhận; dùng RESET qua launcher để khởi tạo lại stack. **Log cũ:** export theo Run ID mới nhất; xác nhận Run ID trong summary và dropped/write_error.
- **PID dao động/completed còn chạy:** ghi dữ liệu và kiểm tra vận tốc, mô-men và điều kiện dừng; ngưỡng settling mới chỉ là giả định, cần xác minh runtime. Không tự điều chỉnh gain.

## Graphify

Graphify lập bản đồ quan hệ mã, hỗ trợ truy vấn và HTML tương tác. Graph hiện tại được trích AST bằng Graphify 0.9.122 trên Windows; không bao phủ ngữ nghĩa docs, topic ROS, YAML, MJCF hay mesh. Sơ đồ đối chiếu source tại [Docs/Architecture](Docs/Architecture/README.md). Không xem cạnh suy diễn là sự thật nếu chưa kiểm tra code.

Trong PowerShell Windows tại thư mục dự án:

```powershell
graphify --version
graphify query "control_center pose_controller kinematics motor bridge" --budget 1000
graphify update .
graphify cluster-only . --no-label
Start-Process graphify-out/graph.html
```

Trên Ubuntu chỉ khi đã cài cùng CLI và xác nhận `graphify --help`:

```bash
graphify update .
graphify cluster-only . --no-label
xdg-open graphify-out/graph.html
```

`.graphifyignore` loại cache, build, logs, dữ liệu lớn và output. `update` là cập nhật AST, không quét ngữ nghĩa tài liệu; chạy lại khi cấu trúc code thay đổi đáng kể, không cần với sửa nhỏ. Không tự cài công cụ trên Ubuntu. Các giới hạn và cảnh báo đồ thị tại [kiến trúc](Docs/Architecture/DEPENDENCIES.md).

## Tra cứu Terminal

| Terminal | Lệnh | Điều kiện / kết quả |
|---|---|---|
| 1 | `python3 run_agv.py --mode build` | Venv + ROS đã chuẩn bị; tạo install |
| 1 | `python3 run_agv.py --mode demo` | Đã build; Viewer và Dashboard |
| 1 | `python3 run_agv.py --mode demo --headless` | Đã build; Dashboard không có Viewer |
| 1 | `python3 run_agv.py --mode trajectory-test` | Đã build; năm lượt headless và báo cáo |
| 1 | `python3 run_agv.py --mode test --level quick` | Đã build; smoke đường thẳng |
| 1 | `python3 run_agv.py --mode test --level standard` | Đã build; test ROS/unit và smoke |
| 1 | `python3 run_agv.py --mode test --level full` | Đã build; smoke năm hình, không A/B/C |
| 2 | `xdg-open http://127.0.0.1:8765/` | DEMO đang chạy trong Terminal 1 |
| 2 | `cat "$LATEST/REPORT.md"` | Đã đặt `LATEST` như trên |

Terminal 3–4 chỉ dùng khi debug chuyên sâu. Không chạy DEMO và automation đồng thời trong cùng domain.

Terminal 1 kiểm tra mount, source ROS/venv, build rồi chạy một demo hoặc test. Ctrl+C và đợi stack dừng trước phiên tiếp theo. Terminal 2 mở Dashboard, theo dõi trạng thái và xuất dữ liệu. Lệnh 3D suite: `python3 run_agv.py --mode trajectory-test --suite-viewer --viewer-fps 5`; Viewer còn hỗ trợ 30 FPS qua `--viewer-fps 30`.

YAML mô hình: wheelbase 0,330346 m, track 0,339900 m, bán kính 0,05 m. Model torque tải trên Windows có tổng khối lượng 7 kg, base 5 kg; không phải phép đo robot thật. Actuator torque, encoder joint và IMU là mô phỏng; thông số cảm biến thật chưa xác nhận. Timestep 0,002 s. Xem [thông số](Docs/ROBOT_SPEC.md), [kỹ thuật và dependency](Docs/TECHNICAL_V1.md), [sơ đồ luồng](Docs/Architecture/RELEASE_WORKFLOWS.md), [báo cáo RC](RELEASE_REPORT.md).

Nếu không tìm thấy `run_agv.py`, kiểm tra thư mục và mount. Khi Motor Not Ready, kiểm tra clock, feedback, diagnostic và First Fault; HTTP thành công không chứng minh motor ready. Sau fault latch, xuất log, dùng RESET qua launcher và chờ feedback. Khi Viewer đóng, kiểm tra trạng thái/log; để mở lại, dừng stack và chạy lại demo. Không tắt watchdog hoặc tăng timeout để che trễ.

