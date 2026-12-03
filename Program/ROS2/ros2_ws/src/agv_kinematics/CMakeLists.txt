cmake_minimum_required(VERSION 3.8)
project(agv_kinematics)

find_package(ament_cmake REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(${PROJECT_NAME} src/mecanum_kinematics.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(${PROJECT_NAME}_yaml src/robot_geometry_yaml.cpp)
target_compile_features(${PROJECT_NAME}_yaml PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME}_yaml PUBLIC ${PROJECT_NAME} yaml-cpp)

add_executable(agv_kinematics_node src/agv_kinematics_node.cpp src/node_logic.cpp)
target_compile_features(agv_kinematics_node PUBLIC cxx_std_17)
target_link_libraries(agv_kinematics_node ${PROJECT_NAME}_yaml)
ament_target_dependencies(agv_kinematics_node rclcpp ament_index_cpp geometry_msgs sensor_msgs std_msgs)
install(TARGETS agv_kinematics_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_yaml
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(yaml_cpp_vendor yaml-cpp)

if(BUILD_TESTING)
  enable_testing()
  find_package(agv_description REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_node_ros.launch.py TIMEOUT 45)
  add_executable(test_inverse test/test_inverse.cpp)
  target_link_libraries(test_inverse PRIVATE ${PROJECT_NAME})
  add_test(NAME test_inverse COMMAND test_inverse)

  add_executable(test_forward test/test_forward.cpp)
  target_link_libraries(test_forward PRIVATE ${PROJECT_NAME})
  add_test(NAME test_forward COMMAND test_forward)

  add_executable(test_node_logic test/test_node_logic.cpp src/node_logic.cpp)
  target_link_libraries(test_node_logic PRIVATE ${PROJECT_NAME})
  add_test(NAME test_node_logic COMMAND test_node_logic)

  add_executable(test_geometry_yaml test/test_geometry_yaml.cpp)
  target_link_libraries(test_geometry_yaml PRIVATE ${PROJECT_NAME}_yaml)
  add_test(NAME test_geometry_yaml COMMAND test_geometry_yaml
    "${agv_description_DIR}/../config/robot.yaml")
endif()

ament_package()
