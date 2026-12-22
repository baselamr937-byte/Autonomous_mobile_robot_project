cmake_minimum_required(VERSION 3.8)
project(amr_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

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
install(
  DIRECTORY urdf meshes launch rviz config
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY scripts/esp32_cam_vision
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/ultrasonic_converter.py
  DESTINATION lib/${PROJECT_NAME}
)



# Autonomous Nodes
install(
  PROGRAMS
    scripts/lane_detection.py
    scripts/esp32_vision_node.py
    scripts/localization.py
    scripts/sensor_noise.py
    scripts/robot_driver.py
    scripts/environment_representation.py
    scripts/controller_task1.py
    scripts/controller_task2.py
    scripts/obstacle_detection.py
    scripts/decision_making.py
  DESTINATION lib/${PROJECT_NAME}
)


install(FILES scripts/amr_runtime.py scripts/complementary.py DESTINATION lib/${PROJECT_NAME})

ament_package()
