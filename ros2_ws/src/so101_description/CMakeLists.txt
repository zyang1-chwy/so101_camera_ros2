cmake_minimum_required(VERSION 3.8)
project(so101_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch meshes rviz urdf licenses
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/so101_joint_state_publisher.py
    scripts/so101_joint_state_publisher_model_space.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES scripts/so101_model_joint_mapping.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
