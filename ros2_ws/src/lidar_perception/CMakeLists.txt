cmake_minimum_required(VERSION 3.8)
project(lidar_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(lidar_camera_calibration QUIET)
if(NOT lidar_camera_calibration_FOUND)
  message(FATAL_ERROR
    "lidar_perception needs the lidar_camera_calibration ROS package.\n"
    "Initialize the pinned calibration submodule from the 1811 checkout on the host.\n"
    "  git submodule update --init -- ros2_ws/src/targetless-extrinsic-calibration\n"
    "Then build from ros2_ws with the ROS environment sourced.\n"
    "  colcon build --symlink-install --packages-up-to lidar_perception")
endif()

# Install the single Python file on the workspace's Python import path.
ament_python_install_module(lidar_perception_transforms.py)

install(PROGRAMS
  lidar_camera_registration.py
  corner_viewer.py
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES
  interactive_calibration.py
  lidar_camera_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # Run the vehicle profile and operator approval regression checks with colcon test.
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME calibration COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/test_calibration.py")
  add_test(NAME hub_calibration COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/test_hub_calibration.py")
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

ament_package()
