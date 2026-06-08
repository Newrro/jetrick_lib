cmake_minimum_required(VERSION 3.8)
project(jetrick_imu)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)

include_directories(
  include
)

# BNO055 Node executable
add_executable(bno055_i2c_node
  src/bno055/bno055_i2c_driver.cpp
  src/bno055/bno055_i2c_node_ros2.cpp
  src/bno055/watchdog.cpp
)

ament_target_dependencies(bno055_i2c_node
  rclcpp
  sensor_msgs
  std_msgs
  diagnostic_msgs
  std_srvs
)

# Install rules
install(TARGETS bno055_i2c_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
