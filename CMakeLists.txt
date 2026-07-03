cmake_minimum_required(VERSION 3.8)
project(exoskeleton)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)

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

install(DIRECTORY launch config worlds robot_description
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
