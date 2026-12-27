cmake_minimum_required(VERSION 3.8)
project(rover_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  urdf
  meshes
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/wheel_joint_state_pub.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
