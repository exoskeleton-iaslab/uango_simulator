cmake_minimum_required(VERSION 3.8)
project(exoskeleton)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(gazebo REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(image_transport REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(point_cloud_transport REQUIRED)
find_package(sensor_msgs REQUIRED)

include_directories(
  include
  ${GAZEBO_INCLUDE_DIRS}
)

link_directories(${GAZEBO_LIBRARY_DIRS})

add_library(realsense_gazebo_plugin SHARED
  src/RealSensePlugin.cpp
  src/gazebo_ros_realsense.cpp
)

ament_target_dependencies(realsense_gazebo_plugin
  rclcpp
  gazebo_ros
  image_transport
  camera_info_manager
  point_cloud_transport
  sensor_msgs
)

target_link_libraries(realsense_gazebo_plugin ${GAZEBO_LIBRARIES})

install(PROGRAMS
  scripts/balance/controller.py
  scripts/balance/wrench_publisher.py
  scripts/balance/kinematics.py
  scripts/balance/dynamic_balancer.py
  scripts/balance/run_balance.py
  scripts/joints_publisher/set_joints.py
  scripts/robot_state_subscriber.py
  scripts/links.py
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS realsense_gazebo_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config worlds robot_description
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(realsense_gazebo_plugin)
ament_package()
