cmake_minimum_required(VERSION 3.8)
project(thumper_arm)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/arm_demo.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME arm_demo
)

install(
  PROGRAMS scripts/verify_model.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_model
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
