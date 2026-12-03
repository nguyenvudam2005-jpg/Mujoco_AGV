cmake_minimum_required(VERSION 3.8)
project(agv_controller)

find_package(ament_cmake REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(tinyxml2 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(${PROJECT_NAME} src/pid_controller.cpp src/wheel_pid_manager.cpp src/motor_control_logic.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(${PROJECT_NAME}_yaml src/wheel_pid_config_yaml.cpp)
target_compile_features(${PROJECT_NAME}_yaml PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME}_yaml PUBLIC ${PROJECT_NAME} yaml-cpp)

add_executable(agv_motor_controller_node src/motor_controller_node.cpp src/torque_model_limits.cpp)
target_compile_features(agv_motor_controller_node PUBLIC cxx_std_17)
target_link_libraries(agv_motor_controller_node ${PROJECT_NAME}_yaml tinyxml2::tinyxml2)
ament_target_dependencies(agv_motor_controller_node rclcpp ament_index_cpp sensor_msgs std_msgs diagnostic_msgs std_srvs)
install(TARGETS agv_motor_controller_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/pose_controller_node.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_yaml EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(yaml_cpp_vendor yaml-cpp)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_encoder_timing test/test_encoder_timing.cpp)
  target_compile_features(test_encoder_timing PRIVATE cxx_std_17)
  target_include_directories(test_encoder_timing PRIVATE include)
  add_test(NAME test_encoder_timing COMMAND test_encoder_timing)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_motor_node_ros.launch.py TIMEOUT 60)
  add_executable(test_pid_controller test/test_pid_controller.cpp)
  target_link_libraries(test_pid_controller PRIVATE ${PROJECT_NAME})
  add_test(NAME test_pid_controller COMMAND test_pid_controller)
  add_executable(test_wheel_pid_manager test/test_wheel_pid_manager.cpp)
  target_link_libraries(test_wheel_pid_manager PRIVATE ${PROJECT_NAME})
  add_test(NAME test_wheel_pid_manager COMMAND test_wheel_pid_manager)
  add_executable(test_motor_control_logic test/test_motor_control_logic.cpp)
  target_link_libraries(test_motor_control_logic PRIVATE ${PROJECT_NAME})
  add_test(NAME test_motor_control_logic COMMAND test_motor_control_logic)

  find_package(agv_description REQUIRED)
  add_executable(test_wheel_pid_config test/test_wheel_pid_config.cpp src/torque_model_limits.cpp)
  target_link_libraries(test_wheel_pid_config PRIVATE ${PROJECT_NAME}_yaml tinyxml2::tinyxml2)
  add_test(NAME test_wheel_pid_config COMMAND test_wheel_pid_config
    "${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config/pid.yaml"
    "${agv_description_DIR}/../config/robot.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../../Simulation/MuJoCo/models/robot_torque.xml")
endif()

ament_package()
