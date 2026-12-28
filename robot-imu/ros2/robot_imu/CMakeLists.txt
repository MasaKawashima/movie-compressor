cmake_minimum_required(VERSION 3.16)
project(robot_imu CXX)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

add_executable(imu_node src/imu_node.cpp)
target_compile_features(imu_node PRIVATE cxx_std_17)
target_compile_options(imu_node PRIVATE -Wall -Wextra)
target_include_directories(imu_node PRIVATE ../../core/include)  # wire format shared with the firmware
target_link_libraries(imu_node PRIVATE rclcpp::rclcpp ${sensor_msgs_TARGETS} ${std_msgs_TARGETS}
  ${std_srvs_TARGETS} ${diagnostic_msgs_TARGETS} Threads::Threads)

install(TARGETS imu_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config udev DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(node test/test_node.py TIMEOUT 60 ENV IMU_NODE=$<TARGET_FILE:imu_node>)
endif()
ament_package()
