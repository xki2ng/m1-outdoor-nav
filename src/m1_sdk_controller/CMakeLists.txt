cmake_minimum_required(VERSION 3.8)
project(m1_sdk_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(diagnostic_msgs REQUIRED)

set(SDK_DIR "$ENV{HOME}/genisom_robot_sdk")
include_directories(${SDK_DIR}/include)
link_directories(${SDK_DIR}/lib/aarch64)

# 自定义消息
set(msg_files
  msg/RobotState.msg
  msg/FaultInfo.msg
  msg/LuxData.msg
  msg/McData.msg
)

# 自定义服务
set(srv_files
  srv/SetMode.srv
  srv/SetSpeed.srv
  srv/ControlHead.srv
  srv/SetStance.srv
  srv/SetImuConfig.srv
  srv/CameraBitrate.srv
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES std_msgs sensor_msgs
)

# === 全功能单文件控制器 (方案B) ===
add_executable(m1_full_controller src/m1_full_controller.cpp)

ament_target_dependencies(m1_full_controller
  rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs diagnostic_msgs
)

rosidl_target_interfaces(m1_full_controller
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

target_link_libraries(m1_full_controller robot_sdk)

# 最小发现测试
add_executable(test_discovery src/test_discovery.cpp)
ament_target_dependencies(test_discovery rclcpp)
install(TARGETS test_discovery DESTINATION lib/${PROJECT_NAME})

# 简化控制器 (无SDK)
add_executable(test_simple src/test_simple.cpp)
ament_target_dependencies(test_simple rclcpp geometry_msgs std_srvs)
rosidl_target_interfaces(test_simple ${PROJECT_NAME} "rosidl_typesupport_cpp")
install(TARGETS test_simple DESTINATION lib/${PROJECT_NAME})

install(TARGETS
  m1_full_controller
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch config
  DESTINATION share/${PROJECT_NAME}
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
