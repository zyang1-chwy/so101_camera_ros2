cmake_minimum_required(VERSION 3.8)
project(so101_camera_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/pose_estimation_overlay_test.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
