# `ros2_polar_persuit`

A ROS 2 C++ (`rclcpp`) robotics workspace (built for **ROS 2 Lyrical** on **Ubuntu 26.04**) focused on differential-drive kinematics simulation, TF2 coordinate transforms (`tf2` / `tf2_ros`), polar range/bearing obstacle perception, URDF robot modeling & RViz2 visualization, and core ROS 2 fundamentals (topics, custom `.msg`/`.srv` interfaces, services, parameters, and launch files).

> New to ROS 2? Start with [`INTRO_TO_ROS2.md`](INTRO_TO_ROS2.md) for an overview of sourcing underlays/overlays, `colcon`, `--symlink-install`, and ROS 2 workspace conventions.

---

## 📂 Workspace & Package Structure

A ROS 2 workspace is organized into four main directories:

```text
ros2_polar_persuit/
├── src/                                  # Source space: contains your ROS 2 packages
│   ├── demo_talker/                      # Minimal publisher & closed-loop Polar PI controller
│   │   ├── CMakeLists.txt                # Builds talker_node and polar_pi_controller_node
│   │   ├── package.xml                   # ROS 2 package manifest & dependencies
│   │   ├── include/demo_talker/          # C++ header files (if any)
│   │   └── src/
│   │       ├── polar_pi_controller_node.cpp # PolarPIControllerNode (/detected_obstacle -> /cmd_vel)
│   │       └── talker.cpp                # Node implementation (MinimalPublisher)
│   ├── tutorial_interfaces/              # Custom ROS 2 message & service definitions
│   │   ├── CMakeLists.txt                # Generates C++/Python code via rosidl
│   │   ├── package.xml                   # Declares rosidl_interface_packages membership
│   │   ├── msg/
│   │   │   ├── DetectedObstacle.msg      # Custom message (header, position, range, bearing, valid)
│   │   │   └── Num.msg                   # Custom message (int64 num)
│   │   └── srv/
│   │       ├── AddThreeInts.srv          # Custom service (a, b, c -> sum)
│   │       └── SetTrackingMode.srv       # Custom service (enable -> success, message)
│   ├── cpp_srvcli/                       # C++ service server & client package
│   │   ├── CMakeLists.txt                # Builds server and client executables
│   │   ├── package.xml                   # Depends on rclcpp and tutorial_interfaces
│   │   └── src/
│   │       ├── add_three_ints_server.cpp # Service server node (/add_three_ints)
│   │       └── add_three_ints_client.cpp # Service client node
│   ├── cpp_parameters/                   # ROS 2 parameters, YAML configs & launch files
│   │   ├── CMakeLists.txt                # Builds minimal_param_node & installs launch/config
│   │   ├── package.xml                   # Declares rclcpp & runtime launch/stack dependencies
│   │   ├── config/
│   │   │   ├── params.yaml               # YAML parameter overrides for minimal_param_node
│   │   │   └── robot_config.yaml         # YAML parameters for perception & Polar PI controller
│   │   ├── launch/
│   │   │   ├── cpp_parameters_launch.py  # Launches minimal_param_node with YAML & inline params
│   │   │   └── full_robot_system.launch.py # Launches full diff-drive, perception, controller & RViz2 stack
│   │   └── src/
│   │       └── cpp_parameters_node.cpp   # Parameter demo node (MinimalParam)
│   ├── cpp_tf2_demo/                     # TF2 frame broadcaster, listener, diff-drive sim & perception
│   │   ├── CMakeLists.txt                # Builds all 4 TF2/kinematics/perception executables
│   │   ├── package.xml                   # Depends on rclcpp, tf2*, geometry/sensor/visualization_msgs, tutorial_interfaces
│   │   └── src/
│   │       ├── diff_drive_sim_node.cpp   # DiffDriveSimNode (/cmd_vel -> /tf odom->base_link & /joint_states)
│   │       ├── obstacle_perception_node.cpp # ObstaclePerceptionNode (tf2 target tracking & markers)
│   │       ├── tf2_broadcaster_node.cpp  # FramePublisher (/tf_static and /tf)
│   │       └── tf2_listener_node.cpp     # FrameListener (transforms sensor_link -> odom)
│   └── urdf_tutorial_bot/                # URDF robot model & RViz2 visualization
│       ├── CMakeLists.txt                # Installs urdf/ and launch/ to share/
│       ├── package.xml                   # Package manifest
│       ├── launch/
│       │   └── display_bot.launch.py     # Starts state publishers & RViz2
│       ├── rviz/
│       │   └── trackin_view.rviz         # RViz2 layout for odom/robot/target visualization
│       └── urdf/
│           └── simple_bot.urdf           # Differential-drive style robot model
├── build/                                # Build space: intermediate build files (gitignored)
├── install/                              # Install space: compiled binaries and setup scripts (gitignored)
├── log/                                  # Log space: logs from colcon build/test runs (gitignored)
├── .gitignore                            # Ignores build/, install/, log/, IDE & generated artifacts
├── GEMINI.md                             # Project assistant rules (diagnose/explain; no unrequested edits)
├── INTRO_TO_ROS2.md                      # Beginner guide to ROS 2, colcon, and symlinks
└── README.md                             # Documentation
```

### Key Files by Package

#### 1. `demo_talker`
- **[`package.xml`](src/demo_talker/package.xml)**: Declares package metadata and dependencies (`rclcpp`, `std_msgs`, `geometry_msgs`, `tf2`, `tf2_ros`, `tutorial_interfaces`, `ament_cmake`).
- **[`CMakeLists.txt`](src/demo_talker/CMakeLists.txt)**: Defines `talker_node` and `polar_pi_controller_node`, links their ROS 2/TF2/interface targets, and installs both binaries to `lib/demo_talker`.
- **[`src/talker.cpp`](src/demo_talker/src/talker.cpp)**: Implements the `MinimalPublisher` node in C++.
- **[`src/polar_pi_controller_node.cpp`](src/demo_talker/src/polar_pi_controller_node.cpp)**: Implements `PolarPIControllerNode`, a 100 Hz closed-loop polar PI tracking controller subscribing to `/detected_obstacle`, looking up `odom` → `base_link` via TF2, publishing `/cmd_vel`, and exposing `/set_tracking_mode` (`SetTrackingMode`).

#### 2. `tutorial_interfaces` (Interface Definitions Only)
- **[`package.xml`](src/tutorial_interfaces/package.xml)**: Adds three tags beyond a normal `ament_cmake` package:
  - `<buildtool_depend>rosidl_default_generators</buildtool_depend>` — runs at **build time** to generate C++, C, and Python code from `.msg`/`.srv` files into `build/tutorial_interfaces/`.
  - `<exec_depend>rosidl_default_runtime</exec_depend>` — needed at **runtime** by any node that serializes/deserializes these custom types over DDS.
  - `<member_of_group>rosidl_interface_packages</member_of_group>` — registers the package so `ros2 interface` CLI tools and downstream packages recognize it as an interface package.
- **[`CMakeLists.txt`](src/tutorial_interfaces/CMakeLists.txt)**: Invokes `rosidl_generate_interfaces(...)` to generate bindings for `Num.msg`, `DetectedObstacle.msg`, `AddThreeInts.srv`, and `SetTrackingMode.srv` (with `std_msgs` and `geometry_msgs` dependencies). *(Note: the `.hpp`/`.cpp`/`.c` files inside `build/tutorial_interfaces/` are all **auto-generated** type-support files, not hand-written node code.)*
- **[`msg/Num.msg`](src/tutorial_interfaces/msg/Num.msg)**: Custom message containing a single `int64 num` field.
- **[`msg/DetectedObstacle.msg`](src/tutorial_interfaces/msg/DetectedObstacle.msg)**: Custom obstacle message with `std_msgs/Header header`, `geometry_msgs/Point position`, `float64 range`, `float64 bearing`, and `bool valid`.
- **[`srv/AddThreeInts.srv`](src/tutorial_interfaces/srv/AddThreeInts.srv)**: Custom service with three `int64` request fields (`a`, `b`, `c`) and an `int64 sum` response field.
- **[`srv/SetTrackingMode.srv`](src/tutorial_interfaces/srv/SetTrackingMode.srv)**: Custom service with a `bool enable` request and `bool success` / `string message` response.

#### 3. `cpp_srvcli` (C++ Service & Client)
- **What it is**: **`cpp_srvcli`** stands for **C++ Service & Client**. It is kept in a separate package from `tutorial_interfaces` so multiple C++ or Python packages can share `.msg`/`.srv` interfaces without coupling to executable node code. Rather than publishing to a topic, it uses a **service** request/response pattern on `/add_three_ints`.
- **[`package.xml`](src/cpp_srvcli/package.xml)**: Declares dependencies on `rclcpp` and `tutorial_interfaces`.
- **[`CMakeLists.txt`](src/cpp_srvcli/CMakeLists.txt)**: Builds two executables (`server` and `client`), links `rclcpp::rclcpp` and `${tutorial_interfaces_TARGETS}`, and installs both to `lib/cpp_srvcli`.
- **[`src/add_three_ints_server.cpp`](src/cpp_srvcli/src/add_three_ints_server.cpp)**: Spins the `add_three_ints_server` node offering `/add_three_ints`.
- **[`src/add_three_ints_client.cpp`](src/cpp_srvcli/src/add_three_ints_client.cpp)**: Parses three integers from CLI args, waits for `/add_three_ints`, sends an async request, and prints the sum.

#### 4. `cpp_parameters` (ROS 2 Parameters & Launch)
- **[`package.xml`](src/cpp_parameters/package.xml)**: Declares a build/run dependency on `rclcpp` plus `<exec_depend>` entries (`launch`, `launch_ros`, `ament_index_python`, `cpp_tf2_demo`, `demo_talker`, `robot_state_publisher`, `rviz2`, `urdf_tutorial_bot`) for launching the full system.
- **[`CMakeLists.txt`](src/cpp_parameters/CMakeLists.txt)**: Builds `minimal_param_node` and installs `launch/` and `config/` into `share/cpp_parameters`.
- **[`src/cpp_parameters_node.cpp`](src/cpp_parameters/src/cpp_parameters_node.cpp)**: Implements `MinimalParam`, declaring `"my_parameter"` (default `"world"`) with a `ParameterDescriptor` and logging it every `1000ms`.
- **[`config/params.yaml`](src/cpp_parameters/config/params.yaml)**: Overrides `my_parameter` to `"earth"` for `minimal_param_node`.
- **[`config/robot_config.yaml`](src/cpp_parameters/config/robot_config.yaml)**: Configures `obstacle_perception_node` (`move_target`) and `polar_pi_controller_node` (standoff distance, PI gains, speed limits, and `start_armed`).
- **[`launch/cpp_parameters_launch.py`](src/cpp_parameters/launch/cpp_parameters_launch.py)**: Launches two `minimal_param_node` instances—one configured from `params.yaml` and one with an inline parameter dictionary (`"lyrical"`).
- **[`launch/full_robot_system.launch.py`](src/cpp_parameters/launch/full_robot_system.launch.py)**: Orchestrates `robot_state_publisher`, `diff_drive_sim_node`, `obstacle_perception_node`, `polar_pi_controller_node`, and (optionally via `use_rviz`) `rviz2` using `robot_config.yaml` (overridable via `config_file`).

#### 5. `cpp_tf2_demo` (TF2, Differential-Drive Sim & Obstacle Perception)
- **[`package.xml`](src/cpp_tf2_demo/package.xml)**: Declares dependencies on `rclcpp`, `geometry_msgs`, `sensor_msgs`, `tf2`, `tf2_ros`, `tf2_geometry_msgs`, `tutorial_interfaces`, and `visualization_msgs`.
- **[`CMakeLists.txt`](src/cpp_tf2_demo/CMakeLists.txt)**: Builds four executables (`diff_drive_sim_node`, `obstacle_perception_node`, `tf2_broadcaster_node`, and `tf2_listener_node`), links their ROS 2/TF2/interface targets, and installs all binaries to `lib/cpp_tf2_demo`.
- **[`src/tf2_broadcaster_node.cpp`](src/cpp_tf2_demo/src/tf2_broadcaster_node.cpp)**: Implements `FramePublisher`, broadcasting a static sensor transform (`base_link` → `sensor_link` on `/tf_static`) and a dynamic circular odometry transform (`odom` → `base_link` on `/tf`) at 20 Hz.
- **[`src/tf2_listener_node.cpp`](src/cpp_tf2_demo/src/tf2_listener_node.cpp)**: Implements `FrameListener`, buffering `/tf` and `/tf_static` with `tf2_ros::TransformListener` and transforming a point `(2.0, 0.5, 0.0)` from `sensor_link` into `odom` at 2 Hz (`500ms`).
- **[`src/diff_drive_sim_node.cpp`](src/cpp_tf2_demo/src/diff_drive_sim_node.cpp)**: Implements `DiffDriveSimNode`, subscribing to `/cmd_vel` (`geometry_msgs::msg::Twist`), running a 50 Hz RK2 planar kinematics step with a `0.02` s command watchdog timeout, broadcasting `odom` → `base_link` on `/tf`, and publishing `left_wheel_joint`/`right_wheel_joint` states on `/joint_states`.
- **[`src/obstacle_perception_node.cpp`](src/cpp_tf2_demo/src/obstacle_perception_node.cpp)**: Implements `ObstaclePerceptionNode`, simulating a moving (or stationary via the `move_target` parameter) target in `odom`, transforming it through `sensor_link` → `odom` and `base_link` at 20 Hz, and publishing `DetectedObstacle` on `/detected_obstacle` plus an RViz2 sphere `Marker` on `/target_marker`.

#### 6. `urdf_tutorial_bot` (URDF Robot Model & RViz2 Display)
- **[`package.xml`](src/urdf_tutorial_bot/package.xml)**: Declares package metadata and `ament_cmake` build tool dependency.
- **[`CMakeLists.txt`](src/urdf_tutorial_bot/CMakeLists.txt)**: Installs `urdf/`, `launch/`, and `rviz/` into `share/urdf_tutorial_bot` so `ros2 launch` and `ament_index_python` can locate them.
- **[`urdf/simple_bot.urdf`](src/urdf_tutorial_bot/urdf/simple_bot.urdf)**: Defines the `simple_bot` kinematic tree (`base_link` chassis, continuous `left_wheel`/`right_wheel` joints, and fixed `sensor_link` mount) with `<material>` colors and `<visual>` geometries.
- **[`rviz/trackin_view.rviz`](src/urdf_tutorial_bot/rviz/trackin_view.rviz)**: Pre-configured RViz2 display config (`odom` fixed frame, `Grid`, `RobotModel` on `/robot_description`, `TF`, and `Marker` on `/target_marker`).
- **[`launch/display_bot.launch.py`](src/urdf_tutorial_bot/launch/display_bot.launch.py)**: Reads `simple_bot.urdf` into `robot_description` and launches `robot_state_publisher`, `joint_state_publisher_gui`, and `rviz2`.

---

## 📚 ROS 2 & C++ Libraries Used

### ROS 2 Packages & Libraries

| Library / Package | What It Is | How It Is Used in This Project |
| :--- | :--- | :--- |
| **`rclcpp`** | Official ROS 2 C++ client library for creating nodes, DDS pub/sub, services, timers, parameters, and executors. | Every C++ node inherits from or instantiates `rclcpp::Node`: `MinimalPublisher` publishes via `create_publisher` and `create_wall_timer` in [`talker.cpp`](src/demo_talker/src/talker.cpp); `add_three_ints_server`/`client` use `create_service`, `create_client`, `wait_for_service`, `async_send_request`, and `spin_until_future_complete`; `MinimalParam` uses `declare_parameter`/`get_parameter` in [`cpp_parameters_node.cpp`](src/cpp_parameters/src/cpp_parameters_node.cpp); and `DiffDriveSimNode`/`ObstaclePerceptionNode` drive 50 Hz/20 Hz timers and `/cmd_vel` subscriptions. |
| **`tf2`** | Core ROS 2 transform math library (quaternions, rotation matrices/RPY, timestamps, and transform exceptions). | `tf2::Quaternion::setRPY` converts yaw angles into quaternions in [`diff_drive_sim_node.cpp`](src/cpp_tf2_demo/src/diff_drive_sim_node.cpp) and [`tf2_broadcaster_node.cpp`](src/cpp_tf2_demo/src/tf2_broadcaster_node.cpp); `tf2::Matrix3x3::getRPY` extracts robot yaw in [`polar_pi_controller_node.cpp`](src/demo_talker/src/polar_pi_controller_node.cpp); `tf2::durationFromSec` and `tf2::TransformException` handle lookup timeouts and missing frames. |
| **`tf2_ros`** | ROS 2 TF2 middleware bindings for broadcasting transforms over `/tf` & `/tf_static` and buffering them in listeners. | `FramePublisher` uses `StaticTransformBroadcaster` (`base_link` → `sensor_link` on `/tf_static`) and `TransformBroadcaster` (`odom` → `base_link` on `/tf`); `DiffDriveSimNode` broadcasts simulated odometry; `FrameListener`, `ObstaclePerceptionNode`, and `PolarPIControllerNode` pair `tf2_ros::Buffer` with `tf2_ros::TransformListener` to resolve frame chains. |
| **`tf2_geometry_msgs`** | Bridge library providing TF2 conversion traits for `geometry_msgs` types. | Included in [`obstacle_perception_node.cpp`](src/cpp_tf2_demo/src/obstacle_perception_node.cpp) and [`tf2_listener_node.cpp`](src/cpp_tf2_demo/src/tf2_listener_node.cpp) so `tf_buffer_->transform(...)` can directly transform `geometry_msgs::msg::PointStamped` between `odom`, `base_link`, and `sensor_link`. |
| **`std_msgs`** | Standard primitive ROS 2 message definitions (`String`, `Header`, etc.). | [`talker.cpp`](src/demo_talker/src/talker.cpp) publishes `std_msgs::msg::String` on `/topic`; [`DetectedObstacle.msg`](src/tutorial_interfaces/msg/DetectedObstacle.msg) embeds `std_msgs/Header` for timestamp and frame ID metadata. |
| **`geometry_msgs`** | Standard ROS 2 geometric messages (points, poses, twists, transforms). | [`diff_drive_sim_node.cpp`](src/cpp_tf2_demo/src/diff_drive_sim_node.cpp) and [`polar_pi_controller_node.cpp`](src/demo_talker/src/polar_pi_controller_node.cpp) communicate via `Twist` on `/cmd_vel` and `TransformStamped` on `/tf`; [`obstacle_perception_node.cpp`](src/cpp_tf2_demo/src/obstacle_perception_node.cpp) and [`tf2_listener_node.cpp`](src/cpp_tf2_demo/src/tf2_listener_node.cpp) transform `PointStamped`; [`DetectedObstacle.msg`](src/tutorial_interfaces/msg/DetectedObstacle.msg) stores `geometry_msgs/Point`. |
| **`sensor_msgs`** | Standard ROS 2 sensor and robot joint messages. | [`diff_drive_sim_node.cpp`](src/cpp_tf2_demo/src/diff_drive_sim_node.cpp) publishes `sensor_msgs::msg::JointState` (`left_wheel_joint`, `right_wheel_joint` positions & velocities) on `/joint_states` so `robot_state_publisher` animates the URDF wheels. |
| **`visualization_msgs`** | Standard ROS 2 3D visualization messages for RViz2. | [`obstacle_perception_node.cpp`](src/cpp_tf2_demo/src/obstacle_perception_node.cpp) publishes a red/orange `visualization_msgs::msg::Marker` (`Marker::SPHERE`) on `/target_marker` in the `odom` frame. |
| **`rcl_interfaces`** | Core ROS 2 node/parameter/logging interface definitions (pulled in via `rclcpp`). | [`cpp_parameters_node.cpp`](src/cpp_parameters/src/cpp_parameters_node.cpp) populates `rcl_interfaces::msg::ParameterDescriptor` to attach documentation to `"my_parameter"`. |
| **`tutorial_interfaces`** | Workspace custom interface package generating C++/Python bindings from `.msg` and `.srv` files. | Provides `DetectedObstacle` (published by `obstacle_perception_node` and consumed by `polar_pi_controller_node` on `/detected_obstacle`), `SetTrackingMode` (served by `polar_pi_controller_node` on `/set_tracking_mode`), `AddThreeInts` (used by `cpp_srvcli`), and `Num`. |
| **`ament_cmake`** | ROS 2 CMake build system and package registration framework. | Used in every package's `CMakeLists.txt` to locate dependencies (`find_package`), compile targets, install executables/configs/URDFs, and register packages via `ament_package()`. |
| **`rosidl_default_generators`** / **`rosidl_default_runtime`** | ROS 2 interface definition compiler and DDS runtime serialization support. | Declared in [`tutorial_interfaces/package.xml`](src/tutorial_interfaces/package.xml) and invoked via `rosidl_generate_interfaces(...)` to turn `.msg`/`.srv` files into C++ headers and Python types. |
| **`launch`** & **`launch_ros`** | ROS 2 Python launch framework for orchestrating multi-node startups. | [`cpp_parameters_launch.py`](src/cpp_parameters/launch/cpp_parameters_launch.py), [`full_robot_system.launch.py`](src/cpp_parameters/launch/full_robot_system.launch.py), and [`display_bot.launch.py`](src/urdf_tutorial_bot/launch/display_bot.launch.py) use `LaunchDescription`, `Node`, `DeclareLaunchArgument`, `LaunchConfiguration`, `IfCondition`, and `ParameterValue`. |
| **`ament_index_python`** | Python utility for locating installed ROS 2 package share directories at runtime. | Launch files call `get_package_share_directory(...)` to resolve installed paths to [`params.yaml`](src/cpp_parameters/config/params.yaml), [`robot_config.yaml`](src/cpp_parameters/config/robot_config.yaml), [`simple_bot.urdf`](src/urdf_tutorial_bot/urdf/simple_bot.urdf), and [`trackin_view.rviz`](src/urdf_tutorial_bot/rviz/trackin_view.rviz). |
| **`robot_state_publisher`**, **`joint_state_publisher_gui`**, **`rviz2`** | Standard ROS 2 URDF kinematics publisher, joint slider GUI, and 3D visualizer. | [`display_bot.launch.py`](src/urdf_tutorial_bot/launch/display_bot.launch.py) and the diff-drive perception stack use `robot_state_publisher` to turn `simple_bot.urdf` + `/joint_states` into `/tf`/`/tf_static`, and `rviz2` (with [`trackin_view.rviz`](src/urdf_tutorial_bot/rviz/trackin_view.rviz)) to visualize the robot and target marker. |
| **`ament_lint_auto`** / **`ament_lint_common`** | ROS 2 automated linter/test suite integration for CMake, XML, C++, and Python. | Declared as `<test_depend>` across all workspace packages so `colcon test` runs style and manifest checks. |

### C++ Standard Library (STL) & Header Reference

Built with standard C++ (compiled via `ament_cmake` with `-Wall -Wextra -Wpedantic`), the nodes across [`src/`](src) use the following STL and ROS 2 headers:

| Header | Library | What It Provides & How It Is Used in Code |
| :--- | :--- | :--- |
| `<algorithm>` | **C++ STL** | `std::max` and `std::clamp` compute cosine line-of-sight gating, anti-windup integral clamping, and velocity saturation in [`polar_pi_controller_node.cpp`](src/demo_talker/src/polar_pi_controller_node.cpp). |
| `<chrono>` | **C++ STL** | Time and duration library (`std::chrono_literals`): powers timer intervals (`10ms`, `20ms`, `50ms`, `500ms`, `1000ms`) and service discovery polling (`1s` in `wait_for_service`). |
| `<cmath>` | **C++ STL** | Standard math functions: `std::cos`/`std::sin` compute circular trajectories and RK2 midpoint kinematics (`diff_drive_sim_node`, `tf2_broadcaster_node`, `obstacle_perception_node`); `std::atan2`/`std::hypot` normalize angles (`warp_to_pi`) and compute polar `range` and `bearing`. |
| `<cstdlib>` | **C++ STL** | C standard utilities: `std::atoll` converts CLI integer arguments (`argv[1..3]`) into 64-bit integers in [`add_three_ints_client.cpp`](src/cpp_srvcli/src/add_three_ints_client.cpp). |
| `<memory>` | **C++ STL** | Smart pointers and function binding: `std::shared_ptr`/`std::make_shared` manage node lifetimes, service requests, and `TransformListener`/`StaticTransformBroadcaster`; `std::unique_ptr`/`std::make_unique` own `tf2_ros::Buffer` and `TransformBroadcaster`; `std::bind` binds `MinimalPublisher::timer_callback`. |
| `<string>` | **C++ STL** | String handling: `std::string` stores parameter values and joint names, and `std::to_string` formats the counter message in [`talker.cpp`](src/demo_talker/src/talker.cpp). |
| `<vector>` | **C++ STL** | Contiguous dynamic array: `std::vector` populates `JointState.name`, `position`, and `velocity` arrays in [`diff_drive_sim_node.cpp`](src/cpp_tf2_demo/src/diff_drive_sim_node.cpp). |
| `"rclcpp/rclcpp.hpp"` | **ROS 2 (`rclcpp`)** | Core C++ API (`rclcpp::Node`, `create_publisher`, `create_subscription`, `create_service`, `create_client`, `create_wall_timer`, `declare_parameter`, `get_parameter`, `RCLCPP_INFO`/`WARN_THROTTLE`, `init`, `spin`, `spin_until_future_complete`, `shutdown`). |
| `"std_msgs/msg/string.hpp"` | **ROS 2 (`std_msgs`)** | Generated struct for `std_msgs::msg::String` published on `/topic` by `MinimalPublisher`. |
| `"geometry_msgs/msg/point_stamped.hpp"` | **ROS 2 (`geometry_msgs`)** | Stamped 3D point `(x, y, z)` transformed across `odom`, `base_link`, and `sensor_link` in `tf2_listener_node` and `obstacle_perception_node`. |
| `"geometry_msgs/msg/transform_stamped.hpp"` | **ROS 2 (`geometry_msgs`)** | Stamped translation + quaternion rotation broadcast on `/tf` and `/tf_static` by `tf2_broadcaster_node` and `diff_drive_sim_node`. |
| `"geometry_msgs/msg/twist.hpp"` | **ROS 2 (`geometry_msgs`)** | Planar velocity command (`linear.x`, `angular.z`) received on `/cmd_vel` by `diff_drive_sim_node`. |
| `"sensor_msgs/msg/joint_state.hpp"` | **ROS 2 (`sensor_msgs`)** | Wheel joint angles and angular velocities published on `/joint_states` by `diff_drive_sim_node`. |
| `"visualization_msgs/msg/marker.hpp"` | **ROS 2 (`visualization_msgs`)** | 3D `Marker::SPHERE` message published on `/target_marker` by `obstacle_perception_node` for RViz2. |
| `"tf2/exceptions.hpp"` | **ROS 2 (`tf2`)** | `tf2::TransformException` caught in `try`/`catch` blocks when the TF tree is not yet populated. |
| `"tf2/time.hpp"` | **ROS 2 (`tf2`)** | `tf2::durationFromSec(...)` specifying transform lookup timeouts (`0.05` s and `0.1` s). |
| `"tf2/LinearMath/Matrix3x3.hpp"` | **ROS 2 (`tf2`)** | `tf2::Matrix3x3(q).getRPY(...)` extracting robot yaw (`robot_theta`) from the `odom` → `base_link` quaternion in `polar_pi_controller_node`. |
| `"tf2/LinearMath/Quaternion.hpp"` | **ROS 2 (`tf2`)** | `tf2::Quaternion::setRPY(...)` converting planar heading `theta_` or `angle_` into `(x, y, z, w)` quaternions (and constructing quaternions for RPY extraction). |
| `"tf2_geometry_msgs/tf2_geometry_msgs.hpp"` | **ROS 2 (`tf2_geometry_msgs`)** | Template specializations enabling `tf_buffer_->transform()` on `PointStamped`. |
| `"tf2_ros/buffer.hpp"` | **ROS 2 (`tf2_ros`)** | `tf2_ros::Buffer` caching transforms and resolving multi-hop chains (`odom` → `base_link` → `sensor_link`). |
| `"tf2_ros/static_transform_broadcaster.hpp"` | **ROS 2 (`tf2_ros`)** | `tf2_ros::StaticTransformBroadcaster` publishing the fixed `base_link` → `sensor_link` mount once on `/tf_static`. |
| `"tf2_ros/transform_broadcaster.hpp"` | **ROS 2 (`tf2_ros`)** | `tf2_ros::TransformBroadcaster` streaming `odom` → `base_link` transforms on `/tf` at 20 Hz / 50 Hz. |
| `"tf2_ros/transform_listener.hpp"` | **ROS 2 (`tf2_ros`)** | `tf2_ros::TransformListener` subscribing to `/tf` and `/tf_static` to feed `tf2_ros::Buffer`. |
| `"tutorial_interfaces/msg/detected_obstacle.hpp"` | **Workspace (`tutorial_interfaces`)** | Generated C++ message from [`DetectedObstacle.msg`](src/tutorial_interfaces/msg/DetectedObstacle.msg) published on `/detected_obstacle` and subscribed to by `polar_pi_controller_node`. |
| `"tutorial_interfaces/srv/add_three_ints.hpp"` | **Workspace (`tutorial_interfaces`)** | Generated C++ `Request`/`Response` types from [`AddThreeInts.srv`](src/tutorial_interfaces/srv/AddThreeInts.srv) used on `/add_three_ints`. |
| `"tutorial_interfaces/srv/set_tracking_mode.hpp"` | **Workspace (`tutorial_interfaces`)** | Generated C++ `Request`/`Response` types from [`SetTrackingMode.srv`](src/tutorial_interfaces/srv/SetTrackingMode.srv) used to arm/disarm `polar_pi_controller_node` on `/set_tracking_mode`. |

---

## 🧠 Core ROS 2 Concepts & Architecture

### 1. Topics vs. Services
- **Topics (`demo_talker`)**: One-to-many, continuous, asynchronous data streams. A publisher emits messages onto `/topic` without knowing who (if anyone) is listening.
- **Services (`cpp_srvcli`)**: One-to-one, on-demand request/response calls. A client sends a `Request` (`a`, `b`, `c`) to `/add_three_ints` and awaits a `Response` (`sum`) from the server.

### 2. Class & Member Initialization (`demo_talker`)
In [`src/talker.cpp`](src/demo_talker/src/talker.cpp#L10-L19):
- **Base Class Initialization**: `MinimalPublisher` inherits from `rclcpp::Node`. `: Node("minimal_publisher")` registers the node in the ROS 2 graph.
- **Member Initializer List**: `count_(0)` directly initializes the sequence counter.
- **In-Constructor Factory Methods**:
  - `this->create_publisher<...>(...)` initializes the publisher handle.
  - `this->create_wall_timer(...)` registers the timer and attaches the callback.

### 3. Understanding `rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;`

```text
rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
│      │        │                     │   │         │
│      │        │                     │   │         └── Variable name (trailing '_' marks a private member)
│      │        │                     │   └──────────── Type alias for std::shared_ptr<...>
│      │        │                     └──────────────── Template argument: message type to publish
│      │        └────────────────────────────────────── C++ template class in rclcpp
│      └─────────────────────────────────────────────── Scope resolution operator
└────────────────────────────────────────────────────── ROS 2 C++ client library namespace
```

- **`::SharedPtr`**: A type alias for `std::shared_ptr<rclcpp::Publisher<std_msgs::msg::String>>`.
- **Why we need it**:
  1. **Lifetime across functions**: Storing the publisher as a member variable ensures it remains alive throughout the node's lifespan so `timer_callback()` can access it repeatedly.
  2. **Shared ownership**: ROS 2's internal middleware (DDS) and the node share ownership via reference counting (`std::shared_ptr`), preventing memory leaks and dangling pointers.

### 4. Event-Driven Callbacks (`rclcpp::spin`)

A **callback** is a function handed to ROS 2 to run whenever an event occurs—whether a timer expires (`MinimalPublisher::timer_callback`) or a service request arrives (`add` in [`add_three_ints_server.cpp`](src/cpp_srvcli/src/add_three_ints_server.cpp)).

Rather than polling in a busy loop:
```cpp
// ❌ Polling: burns CPU or blocks the thread
while (rclcpp::ok()) {
  std::this_thread::sleep_for(500ms);
  timer_callback();
}
```

ROS 2 uses an **event-driven** model:
```text
       ┌────────────────────────┐
       │     rclcpp::spin()     │ ◄─── Main thread sleeps while waiting
       └───────────┬────────────┘      (consumes ~0% CPU)
                   │
     [ Timer or Request Event ] ◄────── OS timer or DDS message arrives
                   │
                   ▼
       ┌────────────────────────┐
       │       callback()       │ ◄─── ROS 2 executes the handler
       └────────────────────────┘
```

For one-shot client calls, [`add_three_ints_client.cpp`](src/cpp_srvcli/src/add_three_ints_client.cpp#L43-L48) uses `client->async_send_request(request)` paired with `rclcpp::spin_until_future_complete(node, result)` so the node spins only until the response arrives.

### 5. Parameters & Launch Files (`cpp_parameters`)
In [`cpp_parameters_node.cpp`](src/cpp_parameters/src/cpp_parameters_node.cpp), `MinimalParam` declares `"my_parameter"` with a default value (`"world"`) and a `rcl_interfaces::msg::ParameterDescriptor` before reading it in a 1 Hz timer callback. Parameters can be overridden at startup via YAML ([`params.yaml`](src/cpp_parameters/config/params.yaml)) or inline dictionaries in [`cpp_parameters_launch.py`](src/cpp_parameters/launch/cpp_parameters_launch.py), or at runtime with `ros2 param set`.

### 6. Coordinate Transforms with TF2 (`cpp_tf2_demo`)
TF2 tracks 3D relationships between coordinate frames over time as a tree (`odom` → `base_link` → `sensor_link`):
- **Static transforms (`/tf_static`)**: `tf2_ros::StaticTransformBroadcaster` sends fixed transforms once with latched (`transient_local`) QoS so late-joining listeners still receive them (here, `sensor_link` mounted at `(0.25, 0.0, 0.15)` m relative to `base_link`).
- **Dynamic transforms (`/tf`)**: `tf2_ros::TransformBroadcaster` sends continuously changing transforms inside a timer callback (here, `base_link` orbiting `odom` at radius `1.5` m every `50ms`, with yaw `angle_ + 1.571` rad converted via `tf2::Quaternion::setRPY`).
- **Listening & transforming data**: `tf2_ros::TransformListener` populates a `tf2_ros::Buffer` from `/tf` and `/tf_static`. Using `tf2_geometry_msgs`, `tf_buffer_->transform(...)` resolves the full `odom` → `base_link` → `sensor_link` chain to express a `PointStamped` from `sensor_link` in `odom` (using `rclcpp::Time(0)` for the latest transform, a `0.1` s lookup timeout, and `try`/`catch (const tf2::TransformException &)` for startup or missing-frame handling).
- **Differential-drive simulation (`diff_drive_sim_node`)**: Integrates `/cmd_vel` (`v`, `omega`) at 50 Hz using midpoint (RK2) planar kinematics (`kWheelRadius = 0.10` m, `kTrackWidth = 0.45` m), broadcasts `odom` → `base_link` on `/tf`, and computes wheel velocities/positions for `/joint_states` (`left_wheel_joint`, `right_wheel_joint`).
- **Obstacle perception (`obstacle_perception_node`)**: Simulates a target in `odom`, transforms it into `sensor_link` and back into `odom` and `base_link` via `tf2_ros::Buffer`, and publishes `DetectedObstacle` (`position`, `range`, `bearing`, `valid`) on `/detected_obstacle` along with a sphere `Marker` on `/target_marker`.

### 7. Robot Modeling with URDF & State Publishers (`urdf_tutorial_bot`)
- **URDF (`simple_bot.urdf`)**: Describes a robot's physical links (`<link>`) and joints (`<joint>`). Here `base_link` is the root chassis, `left_wheel_joint` and `right_wheel_joint` are `continuous` joints rotating around the Y axis, and `sensor_joint` is a `fixed` mount.
- **Display pipeline (`display_bot.launch.py`)**:
  - `joint_state_publisher_gui` provides sliders for non-fixed joints and publishes angles on `/joint_states`.
  - `robot_state_publisher` reads `robot_description` + `/joint_states` and broadcasts the resulting link transforms to `/tf` and `/tf_static` (plus `/robot_description`).
  - `rviz2` subscribes to `/robot_description` and TF2 to render the 3D robot model.

### 8. Closed-Loop Polar PI Pursuit Controller (`demo_talker`)
In [`src/polar_pi_controller_node.cpp`](src/demo_talker/src/polar_pi_controller_node.cpp), `PolarPIControllerNode` closes the feedback loop between perception (`obstacle_perception_node`) and simulation (`diff_drive_sim_node`) at 100 Hz (`10ms`):
- **Safety & mode gating**: Starts in `STANDBY` unless `start_armed` is `true`, and toggles via `/set_tracking_mode` (`SetTrackingMode`). Publishes zero velocity if disarmed, if `/detected_obstacle` is invalid or older than `kObsTimeoutSec` (`0.5` s), or if `odom` → `base_link` lookup fails.
- **Polar errors & PI control**: Computes range error `e_r = range - target_standoff_dist` and wrapped heading error `e_theta = wrap_to_pi(target_bearing - robot_theta)`.
- **Gating, deadbands & anti-windup**: Scales linear velocity by `max(0.0, cos(e_theta))` so the robot turns toward the target before driving forward, applies deadbands (`kRangeDeadband = 0.03` m, `kHeadingDeadband = 0.02` rad), clamps velocity outputs to `max_linear_speed`/`max_angular_speed`, and integrates errors only when unsaturated (`kMaxRangeIntegral = 1.5`, `kMaxHeadingIntegral = 1.0`).

---

## 🛠️ Build & Run Instructions

### 1. Source the ROS 2 Underlay
```bash
source /opt/ros/lyrical/setup.bash
```
*(Replace `lyrical` with your installed ROS 2 distribution).*

### 2. Build the Workspace
From the workspace root (`ros2_polar_persuit`):

```bash
colcon build --symlink-install
```

If you have another Python (such as a `uv`-managed Python 3.11) earlier on your `PATH`, pin CMake to the system Python 3.14 so `rosidl`/`catkin_pkg` find `em` and `catkin_pkg`:
```bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DPython3_EXECUTABLE=/usr/bin/python3
```

To build a single package:
```bash
colcon build --packages-select tutorial_interfaces --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

### 3. Source the Workspace Overlay
In every terminal where you want to run workspace nodes (or after adding new packages):

```bash
source install/setup.bash
```

### 4. Run `demo_talker`
```bash
ros2 run demo_talker talker_node
```

Expected output:
```text
[INFO] [minimal_publisher]: Publishing: 'Hello from ROS2 Lyrical ! Count: 0'
[INFO] [minimal_publisher]: Publishing: 'Hello from ROS2 Lyrical ! Count: 1'
...
```

### 5. Run `cpp_srvcli` (Server & Client)
**Terminal 1 — Start the service server:**
```bash
source install/setup.bash
ros2 run cpp_srvcli server
```
Expected output:
```text
[INFO] [...] [rclcpp]: Ready to add three ints.
```

**Terminal 2 — Call the service from the client:**
```bash
source install/setup.bash
ros2 run cpp_srvcli client 4 2 5
```
Expected client output:
```text
[INFO] [...] [rclcpp]: Sum: 11
```

### 6. Run `cpp_parameters`
Run the node directly (uses the default `"world"`):
```bash
ros2 run cpp_parameters minimal_param_node
```
Or launch both configured node instances (YAML `"earth"` and inline `"lyrical"`):
```bash
ros2 launch cpp_parameters cpp_parameters_launch.py
```

### 7. Run `cpp_tf2_demo`
**Terminal 1 — Start the TF2 broadcaster:**
```bash
source install/setup.bash
ros2 run cpp_tf2_demo tf2_broadcaster_node
```
This starts `frame_publisher`, broadcasting `base_link` → `sensor_link` on `/tf_static` and `odom` → `base_link` on `/tf`.

**Terminal 2 — Start the TF2 listener:**
```bash
source install/setup.bash
ros2 run cpp_tf2_demo tf2_listener_node
```
This starts `frame_listener`, transforming the fixed point `(2.0, 0.5, 0.0)` from `sensor_link` into `odom` every `500ms`. Since `sensor_link` is fixed on `base_link` while `base_link` orbits `odom`, the `sensor_link` point stays constant at `(2.00, 0.50, 0.00)` while its coordinates in `odom` update continuously.

**Terminal 3 (Optional) — Visualize the 3D frames live in RViz2:**
```bash
source /opt/ros/lyrical/setup.bash
ros2 run rviz2 rviz2
```
In RViz2:
1. Set **Global Options → Fixed Frame** to `odom`.
2. Click **Add** (bottom-left) → **By display type** → **TF** → **OK**.
3. Expand **TF** in the left panel and enable **Show Names**, **Show Axes**, and **Show Arrows** (adjust **Marker Scale** to `0.5`–`1.0` if needed) to watch `base_link` and `sensor_link` orbit `odom` in real time.

**Optional — Inspect the node & topic graph with `rqt_graph`:**
```bash
source /opt/ros/lyrical/setup.bash
ros2 run rqt_graph rqt_graph
```
In the `rqt_graph` toolbar, switch the dropdown from **Nodes only** to **Nodes/Topics (all)** (and uncheck **Hide: Debug** if needed) to see `/frame_publisher` publishing `/tf` and `/tf_static` to `/frame_listener`.

### 7b. Run the Differential-Drive Simulator & Obstacle Perception Stack (`cpp_tf2_demo` + `urdf_tutorial_bot`)
This stack combines `diff_drive_sim_node` (`odom` → `base_link` + `/joint_states`), `robot_state_publisher` (`base_link` → `sensor_link` and wheel transforms from `simple_bot.urdf`), and `obstacle_perception_node` (`/detected_obstacle` + `/target_marker`).

**Terminal 1 — Start the differential-drive simulator:**
```bash
source install/setup.bash
ros2 run cpp_tf2_demo diff_drive_sim_node
```

**Terminal 2 — Start `robot_state_publisher` with `simple_bot.urdf`:**
```bash
source install/setup.bash
ros2 run robot_state_publisher robot_state_publisher \
  --ros-args -p "robot_description:='$(tr '\n' ' ' < src/urdf_tutorial_bot/urdf/simple_bot.urdf)'"
```
*(Quoting with `'...'` and flattening newlines via `tr '\n' ' '` ensures `rcl`'s YAML parameter parser accepts the multi-line XML and its comment colons.)*

**Terminal 3 — Start the obstacle perception node:**
```bash
source install/setup.bash
ros2 run cpp_tf2_demo obstacle_perception_node
```
*(A single startup warning while waiting ~100 ms for the initial `/tf_static` transform is normal; it stops once `robot_state_publisher` is connected.)*

**Terminal 4 — Drive the robot and inspect `/detected_obstacle`:**
```bash
source install/setup.bash
ros2 topic echo /detected_obstacle --once
```
To drive the simulated robot (note `kCmdTimeoutSec = 0.02` s, so publish at 50 Hz):
```bash
ros2 topic pub -r 50 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.4}}"
```
To pause target orbit motion at runtime:
```bash
ros2 param set /obstacle_perception_node move_target false
```

**Terminal 5 (Optional) — Visualize the robot, TF tree, and obstacle marker in RViz2:**
```bash
source install/setup.bash
ros2 run rviz2 rviz2 -d src/urdf_tutorial_bot/rviz/trackin_view.rviz
```
Or open a blank `ros2 run rviz2 rviz2` session and configure it manually:
1. Set **Global Options → Fixed Frame** to `odom`.
2. Click **Add** and add:
   - **TF** — shows `odom`, `base_link`, `sensor_link`, `left_wheel`, and `right_wheel`.
   - **RobotModel** — set **Description Topic** to `/robot_description`.
   - **Marker** — set **Topic** to `/target_marker`.

### 7c. Run Closed-Loop Polar Pursuit (`polar_pi_controller_node`)
With `diff_drive_sim_node`, `robot_state_publisher`, `obstacle_perception_node`, and (optionally) `rviz2` running from **7b**:

**Start the Polar PI controller (replaces manual `/cmd_vel` publishing):**
```bash
source install/setup.bash
ros2 run demo_talker polar_pi_controller_node
```

**Arm tracking via `/set_tracking_mode`:**
```bash
source install/setup.bash
ros2 service call /set_tracking_mode tutorial_interfaces/srv/SetTrackingMode "{enable: true}"
```

**Tune controller parameters live (e.g., standoff distance):**
```bash
ros2 param set /polar_pi_controller_node target_standoff_dist 1.8
```

**Disarm tracking:**
```bash
ros2 service call /set_tracking_mode tutorial_interfaces/srv/SetTrackingMode "{enable: false}"
```

### 7d. Launch the Full Polar Pursuit System (`full_robot_system.launch.py`)
Start `robot_state_publisher`, `diff_drive_sim_node`, `obstacle_perception_node`, `polar_pi_controller_node`, and `rviz2` together in one command:
```bash
source install/setup.bash
ros2 launch cpp_parameters full_robot_system.launch.py
```
Optional launch arguments:
```bash
# Headless mode (without RViz2) or custom YAML parameter file
ros2 launch cpp_parameters full_robot_system.launch.py use_rviz:=false
ros2 launch cpp_parameters full_robot_system.launch.py config_file:=/path/to/custom_config.yaml
```
Once launched, arm tracking from another terminal:
```bash
ros2 service call /set_tracking_mode tutorial_interfaces/srv/SetTrackingMode "{enable: true}"
```

### 8. Run `urdf_tutorial_bot`
```bash
ros2 launch urdf_tutorial_bot display_bot.launch.py
```
In RViz2 (when using the default blank config):
1. Set **Global Options → Fixed Frame** to `base_link`.
2. Click **Add → RobotModel** and set **Description Topic** to `/robot_description`.
3. Drag the wheel sliders in the `joint_state_publisher_gui` window to rotate `left_wheel` and `right_wheel`.

---

## 🔍 Useful ROS 2 CLI Commands for Introspection

In another sourced terminal while nodes are running:

- **List active nodes & visualize the computation graph:**
  ```bash
  ros2 node list
  ros2 run rqt_graph rqt_graph
  ```
- **Inspect topics (`demo_talker`):**
  ```bash
  ros2 topic list
  ros2 topic echo /topic
  ros2 topic hz /topic
  ros2 topic info /topic
  ```
- **Inspect and call services (`cpp_srvcli` & `tutorial_interfaces`):**
  ```bash
  ros2 service list
  ros2 service type /add_three_ints
  ros2 interface show tutorial_interfaces/srv/AddThreeInts
  ros2 service call /add_three_ints tutorial_interfaces/srv/AddThreeInts "{a: 4, b: 2, c: 5}"
  ```
- **Inspect and update parameters (`cpp_parameters`):**
  ```bash
  ros2 param list
  ros2 param get /minimal_param_node my_parameter
  ros2 param set /minimal_param_node my_parameter "ros2"
  ```
- **Inspect TF2 frames (`cpp_tf2_demo`):**
  ```bash
  ros2 topic echo /tf_static
  ros2 topic echo /tf
  ros2 run tf2_ros tf2_echo odom sensor_link
  ros2 run tf2_tools view_frames
  ```
- **Inspect diff-drive sim, perception & Polar PI controller (`cpp_tf2_demo` + `demo_talker` + `tutorial_interfaces`):**
  ```bash
  ros2 interface show tutorial_interfaces/msg/DetectedObstacle
  ros2 interface show tutorial_interfaces/srv/SetTrackingMode
  ros2 topic echo /detected_obstacle --once
  ros2 topic echo /target_marker --once
  ros2 topic echo /cmd_vel
  ros2 param set /obstacle_perception_node move_target false
  ros2 param list /polar_pi_controller_node
  ros2 param set /polar_pi_controller_node target_standoff_dist 1.8
  ```
- **Inspect URDF & joint states (`urdf_tutorial_bot`):**
  ```bash
  ros2 topic echo /joint_states
  ros2 topic echo /robot_description --once
  ros2 run tf2_ros tf2_echo base_link left_wheel
  ```
