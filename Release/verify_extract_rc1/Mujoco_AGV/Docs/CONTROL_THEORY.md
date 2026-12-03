# Điều khiển và bám quỹ đạo

Kiến trúc dự kiến: sinh tham chiếu theo thời gian → điều khiển vị trí/yaw → động học nghịch → điều khiển tốc độ bánh → actuator. Phản hồi tiêu chuẩn từ odometry và tốc độ bánh; ground truth dùng đánh giá. Cấu trúc cụ thể phụ thuộc loại actuator; không chồng PID tốc độ lên actuator đã tự điều khiển tốc độ khi chưa phân tích.

Với tham chiếu và phản hồi cùng frame và thời điểm: `ex = x_ref - x`, `ey = y_ref - y`, `e_yaw = wrap(yaw_ref - yaw)`. PID lý tưởng `u = Kp e + Ki ∫e dt + Kd de/dt`; thiết kế rời rạc cần định nghĩa dt, khởi tạo và xử lý đạo hàm. Nếu tính vận tốc trong world/odom, chuyển sang `base_link` trước động học nghịch.

Cần giới hạn vận tốc, gia tốc, tốc độ bánh, lệnh actuator; anti-windup, timeout, xử lý dữ liệu cũ hoặc sai, dt không hợp lệ và reset. Hệ số PID và giới hạn chưa xác định.

Trajectory tracking đòi hỏi tham chiếu phụ thuộc thời gian, khác đi qua waypoint. Kiểm thử fixed yaw trước; các chế độ yaw khác là dự kiến. Các góc quỹ đạo cần khả thi theo giới hạn gia tốc. So sánh tham chiếu, odometry và ground truth sau khi đồng bộ thời gian/frame; báo RMSE, cực đại, sai số đích và yaw. Ngưỡng chính thức chưa được xác nhận.

## B38 — Thiết kế PID tốc độ bánh (đề xuất, chưa triển khai)

Với mỗi bánh `i` theo FL, FR, RL, RR: `e_i = ω_ref,i - ω_meas,i`, `ω` theo rad/s; đầu ra `τ_i` là mô men khớp bánh dự kiến theo N·m sau khi đã xác minh mapping actuator. Bốn `PIDController` có cùng loại nhưng trạng thái độc lập. Không dùng ground truth làm phản hồi. Một cấu trúc C++ dự kiến:

```text
PIDConfig: kp, ki, kd, torque_min, torque_max, derivative_filter_tau, ...
PIDState: integral_torque, filtered_d_omega_dt, previous_omega, initialized
PIDController(config): update(omega_ref, omega_meas, dt) -> torque; reset()
FourWheelSpeedController: array<PIDController,4>, validate/update/reset_all
MotorControllerNode: ROS I/O, timestamp, mode, watchdog; không chứa công thức PID
```

`update` chỉ nhận sample mới hợp lệ, `dt` tính từ timestamp mô phỏng của encoder; không gọi nhiều lần với cùng sample. Đầu ra thô `u_raw = Kp*e + I - Kd*d_filtered`; `I` lưu trực tiếp đóng góp tích phân theo N·m. Đạo hàm trên đo lường tránh derivative kick: `d_raw = (ω_k-ω_prev)/dt`, `d_filtered = α*d_prev + (1-α)*d_raw`, `α = τ_f/(τ_f+dt)`, `τ_f` theo giây. Mẫu đầu khởi tạo `ω_prev`, đặt đạo hàm bằng 0. `τ_f=0` nghĩa là không lọc nếu được phép trong cấu hình; cần xác nhận phương pháp lọc và đo nhiễu trước khi dùng.

Anti-windup đề xuất dùng conditional integration: thử `ΔI=Ki*e*dt`, giới hạn `u_raw` vào `[τ_min,τ_max]`; khi bão hòa và `ΔI` đẩy sâu hơn theo hướng bão hòa thì không tích phân, khi làm giảm bão hòa thì cho phép tích phân để thoát. Phải kiểm tra các cận, NaN/Inf, `dt` và tràn trước xuất; khi khóa/bế tắc, cần trạng thái inhibit/fault rõ ràng, không suy đoán chỉ từ tốc độ gần 0. Thuật toán cụ thể, điều kiện blocked-wheel và giới hạn tích phân là **đề xuất cần kiểm thử**, chưa được nghiệm thu.

Với rad là đơn vị góc rõ ràng: `Kp`: N·m/(rad/s) = N·m·s/rad; `Ki`: N·m/rad; `Kd`: N·m/(rad/s²) = N·m·s²/rad. `I`, `P`, `D` và `τ` đều theo N·m. Các gain, cực đại/cực tiểu mô men, giới hạn tích phân, thông số động cơ và ngưỡng encoder/timeout đều TBD; không suy ra N·m từ giới hạn ±20 rad/s.

Khi dừng có chủ đích, mất lệnh/phản hồi, dữ liệu lỗi, timeout, chuyển mode hoặc reset, chuyển trạng thái an toàn, xóa `I`, đạo hàm lọc và dữ liệu trước đó; không dùng lại lệnh/encoder cũ. Với torque mode, lệnh an toàn mặc định đề xuất 0 N·m là ngắt tác động, **không bảo đảm robot đứng yên**. Muốn giảm tốc chủ động hoặc giữ vị trí cần thiết kế/kiểm thử riêng và ngưỡng trạng thái dừng; không giả định đã có phanh. Chỉ chạy lại sau khi mode đúng và có lệnh + sample mới hợp lệ; điều kiện rearm cụ thể cần chốt.

## B40 — Thư viện PID thuần C++

`agv_controller::PIDController` nhận `PIDConfig` từ bên gọi, gồm gains, cận output, cận đóng góp tích phân, hằng số lọc đạo hàm và `max_dt_s`; không có gain, giới hạn mô men hoặc chu kỳ cố định mặc định. Gains phải hữu hạn và không âm, các cận hữu hạn phải bao gồm 0 và có khoảng khác 0, `tau >= 0`, `max_dt_s > 0`. Các giá trị trong kiểm thử là dữ liệu tổng hợp, không phải tuning hoặc thông số động cơ. `PIDTerms.integral` là **đóng góp đầu ra**, không phải tích phân sai số thô.

`update(setpoint, measurement, dt_s)` trả `{status, output}`; status phân biệt `OK`, `INVALID_INPUT`, `INVALID_DT`, `DT_TOO_LARGE`, `NUMERICAL_ERROR`. Mọi lỗi đưa output về 0 và reset toàn bộ lịch sử; caller phải kiểm tra status và quyết định trạng thái hệ thống. `dt<=0`, không hữu hạn hoặc vượt `max_dt_s` không được tích phân hay tính đạo hàm. Mẫu hợp lệ đầu sau reset khởi tạo measurement, thành phần D bằng 0. Tốc độ góc đầu vào rad/s thì output torque theo N·m khi gain/cấu hình có đơn vị tương ứng; zero torque không đồng nghĩa dừng robot.

Conditional integration B40 giới hạn phần I trong cận cấu hình và chỉ cho I tiến tới biên output nếu bước tích phân vượt bão hòa; khi P/D đã gây bão hòa, không cho I đẩy sâu thêm, nhưng cho phép I dịch ngược để thoát bão hòa. D là đạo hàm measurement sau lọc thông thấp bậc một, `tau=0` bỏ lọc; setpoint thay đổi không trực tiếp tạo derivative kick. `reset()` xóa I, D lọc, mẫu trước, error và output. `setGains`, `setOutputLimits`, `setIntegralLimits`, `setDerivativeFilter`, `setMaxDt` trả `bool`; cả thay đổi thành công lẫn cấu hình bị từ chối đều reset trạng thái, cấu hình cũ được giữ khi từ chối. Caller phải xử lý `false` trước khi enable.

Đã chạy test thư viện độc lập với g++ trên Windows; build ROS 2/CTest Ubuntu, bốn vòng PID, watchdog, node và tích hợp actuator chưa được xác minh trong B40. Thư viện không tự xác định timeout, sample cũ, pause/reset mô phỏng, mode hoặc bánh bị khóa; B42 đã viết một phần logic điều phối, chưa xác minh ROS đầu-cuối.

## B41 — WheelPIDManager (chưa tích hợp ROS)

`WheelPIDManager` sở hữu bốn `PIDController` độc lập theo FL, FR, RL, RR. `update(setpoints, measurements, dt_s, encoder_stamp_ns)` trả torque, sai số, P/I/D, trạng thái PID và `at_torque_limit` từng bánh, cờ giảm tốc độ đặt, lỗi tổng và chỉ số bánh lỗi. `at_torque_limit` nghĩa là đầu ra chạm cận, không chứng minh actuator thực sự bão hòa. Setpoint vượt giới hạn được giảm đồng tỷ lệ; không cắt tốc độ encoder.

Input phải hữu hạn, `dt>0`, timestamp encoder nanosecond không âm và tăng nghiêm ngặt trong cùng epoch. Sample cũ/lặp, input hoặc PID bất kỳ lỗi làm bốn torque về 0 và reset tất cả PID; sample mới nhưng sai vẫn được đánh dấu đã nhận để không tái sử dụng. Caller chịu trách nhiệm lấy `dt` đúng từ timestamp, kiểm tra tuổi dữ liệu, timeout, `/clock`, mode, truyền lệnh và đồng bộ luồng; manager không so sánh `dt` với hiệu timestamp và không có watchdog độc lập.

`resetWheel()` chỉ xóa PID và torque bánh được chọn, `resetAll()` xóa bốn bánh nhưng giữ mốc timestamp. `emergencyStop()` đưa kết quả về zero và khóa; `clearEmergencyStop()` không khôi phục lệnh cũ và cần update mới. Mẫu truyền khi đang khóa vẫn nâng mốc chống replay. Khi simulation time reset, chỉ gọi `resetEncoderEpoch()` lúc đang khóa và sau khi caller ngừng nguồn, xóa dữ liệu cũ trong hàng đợi. Manager không có ROS publisher: caller chịu trách nhiệm thực sự gửi zero đến actuator; **zero torque không phải phanh chủ động**.

B40 không có `pid.yaml` trong workspace; B41 tạo mẫu duy nhất `agv_controller/config/pid.yaml` với các giá trị `null` chưa xác định cho từng bánh. `loadWheelPIDConfig(pid_path, robot_path)` đọc PID và giới hạn tốc độ từ `agv_description/config/robot.yaml`. Constructor manager yêu cầu thêm bốn `TorqueLimits` do caller lấy và xác minh độc lập từ actuator; cận PID phải nằm trong các cận đó. B39 ±1 N·m chỉ là giả định mô phỏng chưa test runtime, không tự coi là giới hạn thực. Test manager và hồi quy PID độc lập đã chạy g++ Windows; YAML, ROS/CTest Ubuntu và E-stop đầu-cuối chưa kiểm thử.

## B42 — Điều phối ROS (PARTIAL)

Node gọi lại manager B41, lấy dt từ hai encoder mới và không update PID khi timestamp lặp. Watchdog command/encoder dùng steady clock; timeout hoặc input lỗi xóa PID, setpoint và feedback. Chỉ khôi phục khi nhận dữ liệu mới. Clock hoặc timestamp lùi yêu cầu reset tường minh. E-stop giữ latch cho tới khi nhả và reset; setpoint zero hoặc lỗi xuất zero torque, không chủ động phanh. Kiểm tra tĩnh XML B39 giới hạn đầu ra, không thay thế xác minh model MuJoCo đang chạy. Gain vẫn null; chưa tuning hoặc kiểm thử ROS Ubuntu.

## B43 — Tích hợp actuator (PARTIAL)

Bridge xác minh cấu hình actuator sau compile, mode velocity dùng servo còn mode torque dùng motor fixed gain không bias. Trong torque mode `ctrl = torque_joint / gear`; ctrl bị chặn theo giao `ctrlrange` và `forcerange` vì motor có gain 1. B39 dùng gear 1 và ±1 N·m, chỉ là giới hạn thử nghiệm. Watchdog steady của bridge đưa ctrl về zero khi mất torque, kể cả khi PID không còn phát; callback sai cũng xóa lệnh ngay. Dừng zero torque không chủ động phanh. Giới hạn chỉ được xử lý khi executor chạy; một message cũ không timestamp có thể đến lại từ hàng đợi. Gain chưa chọn, chưa đo đáp ứng hay nghiệm thu vòng PID.
