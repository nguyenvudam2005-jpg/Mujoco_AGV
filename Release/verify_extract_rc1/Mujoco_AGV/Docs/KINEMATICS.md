# Động học Mecanum

Động học nghịch ánh xạ vận tốc thân `[vx, vy, wz]` sang tốc độ bốn bánh; động học thuận suy ra vận tốc thân từ tốc độ bánh. Thứ tự FL, FR, RL, RR; tốc độ bánh dùng rad/s. Xem [quy ước tọa độ](COORDINATE_SYSTEM.md).

Bán kính danh nghĩa 0,05 m suy ra từ đường kính 100 mm. Người dùng cung cấp khoảng cách tâm bánh mô hình dọc 0,330346 m và ngang 0,3399 m; với bố trí đối xứng, nửa khoảng cách danh nghĩa `a = 0,165173 m`, `b = 0,16995 m`. Chúng không mặc định bằng nửa kích thước khung và chưa xác minh là thông số robot thật. Hướng/góc con lăn và quy ước dấu từng joint cần đối chiếu với mô hình và kiểm thử độc lập.

Đối chiếu `robot.xml`: tâm hình học bốn bánh lệch so với `base_link` (-0.002827, +0.000005) m; tất cả joint bánh có trục `(0, 1, 0)`, các con lăn khai báo 45° xen kẽ. Tọa độ từng tâm và giới hạn actuator xem [ROBOT_SPEC.md](ROBOT_SPEC.md). Vận tốc đầu vào/đầu ra của giao diện C++ dự kiến biểu diễn tại **gốc `base_link`**, không phải tâm bánh. Khi xây dựng ma trận, phải xét dịch chuyển giữa hai điểm, đặc biệt khi yaw khác 0.

Nguồn cấu hình ROS là `agv_description/config/robot.yaml`; `load_robot_geometry(path)` nạp bằng yaml-cpp, kiểm tra frame, thứ tự bánh và các thông số; đường dẫn do bên gọi cung cấp. `MecanumKinematics::inverse` và `forward` thực hiện IK/FK trong thư viện toán thuần, không phụ thuộc ROS hoặc MuJoCo. Node `agv_kinematics_node` đã được triển khai; YAML chưa tự động đồng bộ với MJCF.

Đổi vận tốc từ gốc `base_link` sang tâm bánh: `vx_c = vx - wz * center_y`, `vy_c = vy + wz * center_x`. Với `k = (wheelbase + track_width)/2`, `r` là bán kính, IK lần lượt là `(vx_c - vy_c - k*wz)/r`, `(vx_c + vy_c + k*wz)/r`, `(vx_c + vy_c - k*wz)/r`, `(vx_c - vy_c + k*wz)/r`. Nếu tốc độ lớn nhất vượt giới hạn, nhân cả bốn với `limit/max_abs`.

Constructor từ chối thông số không hữu hạn, bán kính/khoảng cách/giới hạn không dương và góc con lăn khác 45°; IK từ chối input NaN/Inf và báo lỗi nếu phép tính tràn. Theo yêu cầu B31, các công thức trên là quy ước toán đang dùng; tính phù hợp dấu với mô hình vật lý vẫn cần kiểm thử độc lập.

FK tại tâm bánh dùng `vx_c = r/4*(FL+FR+RL+RR)`, `vy_c = r/4*(-FL+FR+RL-RR)` và `wz = r/(4*k)*(-FL+FR-RL+RR)`. Chuyển về gốc `base_link`: `vx = vx_c + wz*center_y`, `vy = vy_c - wz*center_x`. FK không giới hạn tốc độ đo theo giới hạn actuator, từ chối NaN/Inf và báo lỗi nếu kết quả không hữu hạn.

Trong mô hình lý tưởng, `forward(inverse(twist))` khôi phục twist nếu IK không bão hòa; khi bão hòa, khôi phục twist nhân hệ số giảm chung. `inverse(forward(wheels))` chỉ khôi phục mọi bánh khi bộ tốc độ thuộc tập khả thi lý tưởng (`FL+FR = RL+RR` theo quy ước này) và không bị bão hòa; bốn tốc độ tùy ý có thể chứa thành phần không biểu diễn bằng ba bậc tự do thân xe.

Script `run_simulation.py` hiện đặt cùng pattern cho `left` và `ccw`, do đó tên pattern không đủ chứng minh hai chuyển động độc lập. Cần kiểm chứng dấu từng bánh và chuyển động trong MuJoCo; động học lý tưởng không bảo đảm mô tả được trượt hay ma sát vật lý.

Người dùng xác nhận trên Ubuntu Jazzy: build hai package thành công, CTest 5/5 PASS và colcon test-result 6 tests, 0 errors, 0 failures, 0 skipped; gồm IK, FK, Node Logic, Geometry YAML và ROS 2 Node Integration. YAML được cài đúng, executable và launch tồn tại. Chưa chạy lại trong phiên B37; B35/B36 chưa có đủ số liệu nghiệm thu. Các test phần mềm không chứng minh tính đúng đắn vật lý hoặc quy ước dấu trong MuJoCo.

Khắc phục build/cấu hình đã ghi nhận: node dùng `target_link_libraries(agv_kinematics_node ${PROJECT_NAME}_yaml)` theo cú pháp plain, thống nhất với `ament_target_dependencies`; mỗi target test dùng một kiểu liên kết. `agv_description/CMakeLists.txt` cài thư mục `config` vào `share/${PROJECT_NAME}`; build/cài `agv_description`, source workspace và kiểm tra `share/agv_description/config/robot.yaml`. Người dùng xác nhận hiện đã cài đúng; nguyên nhân cụ thể lần thiếu trước chưa được cung cấp.
