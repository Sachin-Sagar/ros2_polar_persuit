/**
 * @file obstacle_perception_node.cpp
 * @brief ROS 2 tf2-based obstacle perception simulation node.
 *
 * Simulates a moving (or stationary) target in the `odom` frame, transforms it
 * into the robot's local `sensor_link` frame and back into `odom` and
 * `base_link` via `tf2_ros`, and publishes both a custom `DetectedObstacle`
 * message (including range and bearing) and an RViz2 sphere `Marker` at 20 Hz.
 */

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.hpp"
#include "tf2/time.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tutorial_interfaces/msg/detected_obstacle.hpp"
#include "visualization_msgs/msg/marker.hpp"

using namespace std::chrono_literals;

/**
 * @brief Simulates obstacle detection and frame transformations using tf2.
 *
 * Listens to TF transforms via `tf2_ros::Buffer` and `TransformListener`,
 * projects a target point through `sensor_link` -> `odom` / `base_link`, and
 * publishes `DetectedObstacle` on `detected_obstacle` and a visualization
 * marker on `target_marker`.
 */
class ObstaclePerceptionNode : public rclcpp::Node {

    public:
        ObstaclePerceptionNode() : 
        Node("obstacle_perception_node"),
        phase_(0.0){

            // Parameter controlling whether the simulated target orbits or stays fixed
            this->declare_parameter("move_target", true);

            // Initialize tf2 buffer and listener to subscribe to /tf and /tf_static
            tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            // Publishers for detected obstacle data and RViz visualization marker
            obstacle_pub_ = this->create_publisher<tutorial_interfaces::msg::DetectedObstacle>(
                "detected_obstacle", 10
            );
            marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
                "target_marker", 10
            );

            // Run obstacle detection and TF transforms every 50 ms (20 Hz)
            timer_ = this->create_wall_timer(50ms, [this](){ process_detection(); });
            RCLCPP_INFO(this->get_logger(), "tf2 obstacle perception node started.");
        
        }

    private:
        // Compute target position, transform across frames, and publish outputs
        void process_detection(){

            const rclcpp::Time now = this->get_clock()->now();
            const bool move_target = this->get_parameter("move_target").as_bool();

            // Ground truth target trajectory in odom (gentle orbit centered at x = 2.5m)
            geometry_msgs::msg::PointStamped world_truth;
            world_truth.header.frame_id = "odom";
            world_truth.header.stamp = rclcpp::Time(0); // Use latest available transform
            world_truth.point.x = 2.5 + 0.8*std::cos(phase_);
            world_truth.point.y = 0.8*std::sin(phase_);
            world_truth.point.z = 0.15;

            // Advance orbital angle each tick when motion is enabled
            if(move_target)
                phase_ += 0.015;

            try{

                // 1. Express target measurement inside local sensor_link frame
                geometry_msgs::msg::PointStamped detection_in_sensor;
                tf_buffer_->transform(
                    world_truth,
                    detection_in_sensor,
                    "sensor_link",
                    tf2::durationFromSec(0.05)
                );

                // 2. Transform sensor_link detection back into odom and base_link
                geometry_msgs::msg::PointStamped obstacle_in_odom;
                geometry_msgs::msg::PointStamped obstacle_in_base;
                tf_buffer_->transform(
                    detection_in_sensor,
                    obstacle_in_odom,
                    "odom",
                    tf2::durationFromSec(0.05)
                );
                tf_buffer_->transform(
                    detection_in_sensor,
                    obstacle_in_base,
                    "base_link",
                    tf2::durationFromSec(0.05)
                );

                // 3. Publish DetectedObstacle message in odom
                tutorial_interfaces::msg::DetectedObstacle obs_msg;
                obs_msg.header.stamp = now;
                obs_msg.header.frame_id = "odom";
                obs_msg.position = obstacle_in_odom.point;
                obs_msg.range = std::hypot(obstacle_in_base.point.x, obstacle_in_base.point.y);
                obs_msg.bearing = std::atan2(obstacle_in_base.point.y, obstacle_in_base.point.x);
                obs_msg.valid = true;
                obstacle_pub_->publish(obs_msg);

                // 4. Publish RViz2 sphere marker in odom
                visualization_msgs::msg::Marker marker;
                marker.header.stamp = now;
                marker.header.frame_id = "odom";
                marker.ns = "tracked_target";
                marker.id = 0;
                marker.type = visualization_msgs::msg::Marker::SPHERE;
                marker.action = visualization_msgs::msg::Marker::ADD;
                marker.pose.position = obstacle_in_odom.point;
                marker.pose.orientation.w = 1.0;
                marker.scale.x = 0.25;
                marker.scale.y = 0.25;
                marker.scale.z = 0.25;
                marker.color.r = 1.0f;
                marker.color.g = 0.25f;
                marker.color.b = 0.1f;
                marker.color.a = 0.95f;
                marker_pub_->publish(marker); 

            }catch(const tf2::TransformException &ex){

                // Throttle warnings while waiting for the TF tree to become available
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    2000,
                    "Waiting for tf2 chain (odom->base_link->sensor_link): %s",
                    ex.what()
                );

            }
        }

        // Current angular phase (radians) along the simulated target orbit
        double phase_;

        // tf2 buffer storing transforms and listener receiving /tf updates
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

        // ROS 2 publishers and periodic timer handle
        rclcpp::Publisher<tutorial_interfaces::msg::DetectedObstacle>::SharedPtr obstacle_pub_;
        rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
        rclcpp::TimerBase::SharedPtr timer_;

};

// Initialize ROS 2, spin the perception node, and shut down cleanly
int main(int argc, char * argv[]){

    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ObstaclePerceptionNode>());
    rclcpp::shutdown();
    return 0;

}