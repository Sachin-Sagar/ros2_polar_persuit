cmake_minimum_required(VERSION 3.20)
project(cpp_tf2_demo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tutorial_interfaces REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(diff_drive_sim_node src/diff_drive_sim_node.cpp)
target_link_libraries(diff_drive_sim_node PUBLIC
rclcpp::rclcpp
tf2::tf2
tf2_ros::tf2_ros
${geometry_msgs_TARGETS}
${sensor_msgs_TARGETS}
)

add_executable(obstacle_perception_node src/obstacle_perception_node.cpp)
target_link_libraries(obstacle_perception_node PUBLIC
rclcpp::rclcpp
tf2::tf2
tf2_ros::tf2_ros
tf2_geometry_msgs::tf2_geometry_msgs
${geometry_msgs_TARGETS}
${tutorial_interfaces_TARGETS}
${visualization_msgs_TARGETS}
)

add_executable(tf2_broadcaster_node src/tf2_broadcaster_node.cpp)
target_link_libraries(tf2_broadcaster_node PUBLIC
rclcpp::rclcpp
tf2::tf2
tf2_ros::tf2_ros
${geometry_msgs_TARGETS}
)

add_executable(tf2_listener_node src/tf2_listener_node.cpp)
target_link_libraries(tf2_listener_node PUBLIC
rclcpp::rclcpp
tf2::tf2
tf2_ros::tf2_ros
tf2_geometry_msgs::tf2_geometry_msgs
${geometry_msgs_TARGETS}
)


install(TARGETS
diff_drive_sim_node
obstacle_perception_node
tf2_broadcaster_node
tf2_listener_node
DESTINATION lib/${PROJECT_NAME}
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
