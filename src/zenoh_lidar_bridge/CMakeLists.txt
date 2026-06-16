cmake_minimum_required(VERSION 3.8)
project(zenoh_lidar_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(zenoh_cpp_vendor REQUIRED)

add_executable(zenoh_lidar_bridge src/zenoh_lidar_bridge.cpp)

target_compile_definitions(zenoh_lidar_bridge PRIVATE ZENOHCXX_ZENOHC)

target_include_directories(zenoh_lidar_bridge PRIVATE
  /opt/ros/humble/opt/zenoh_cpp_vendor/include
)

target_link_directories(zenoh_lidar_bridge PRIVATE
  /opt/ros/humble/opt/zenoh_cpp_vendor/lib
)

target_link_libraries(zenoh_lidar_bridge
  zenohc
)

ament_target_dependencies(zenoh_lidar_bridge
  rclcpp
  sensor_msgs
)

install(TARGETS zenoh_lidar_bridge
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
