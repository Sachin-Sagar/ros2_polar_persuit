cmake_minimum_required(VERSION 3.20)
# Sets ${PROJECT_NAME} to "cpp_srvcli" (must match <name> in package.xml)
project(cpp_srvcli)

# Enable strict compiler warnings for GCC and Clang
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Locate build system and package dependencies via CMAKE_PREFIX_PATH
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tutorial_interfaces REQUIRED)

# Build the service server executable and link ROS 2 + generated interface targets
add_executable(server src/add_three_ints_server.cpp)
target_link_libraries(server PUBLIC rclcpp::rclcpp ${tutorial_interfaces_TARGETS})

# Build the service client executable and link ROS 2 + generated interface targets
add_executable(client src/add_three_ints_client.cpp)
target_link_libraries(client PUBLIC rclcpp::rclcpp ${tutorial_interfaces_TARGETS})

# Install executables into install/cpp_srvcli/lib/cpp_srvcli/ so `ros2 run cpp_srvcli <name>` can find them
install(TARGETS
  server
  client
  DESTINATION lib/${PROJECT_NAME}
)

# Register linters/tests when running `colcon test` (BUILD_TESTING is ON by default)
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

# Finalize package metadata, environment hooks, and ament_index registration (must be called last)
ament_package()
