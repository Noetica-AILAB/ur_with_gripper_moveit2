cmake_minimum_required(VERSION 3.8)
project(grasp_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(grasp_control_interface REQUIRED)

add_executable(moveit_6_dof_control_node src/moveit_6_dof_control.cpp)

ament_target_dependencies(moveit_6_dof_control_node
  rclcpp
  geometry_msgs
  tf2
  moveit_ros_planning_interface
  grasp_control_interface
)

target_compile_features(moveit_6_dof_control_node PUBLIC cxx_std_17)

install(TARGETS
  moveit_6_dof_control_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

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

ament_package()
