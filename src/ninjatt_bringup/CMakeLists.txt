cmake_minimum_required(VERSION 3.8)
project(ninjatt_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

install(DIRECTORY launch config systemd
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/set_initial_pose.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
