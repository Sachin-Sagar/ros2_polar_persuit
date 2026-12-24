/**
 * @file polar_pi_controller_node.cpp
 * @brief Closed-loop polar PI pursuit controller node for differential-drive tracking.
 *
 * Subscribes to `/detected_obstacle` (`tutorial_interfaces::msg::DetectedObstacle`),
 * looks up the robot's pose (`odom` -> `base_link`) via `tf2_ros`, computes range
 * and bearing errors relative to `target_standoff_dist`, and publishes `Twist`
 * velocity commands on `/cmd_vel` at 100 Hz when armed via `/set_tracking_mode`.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/exceptions.hpp"
#include "tf2/time.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tutorial_interfaces/msg/detected_obstacle.hpp"
#include "tutorial_interfaces/srv/set_tracking_mode.hpp"

using namespace std::chrono_literals;

namespace{

    // Fixed controller timing, safety timeout, deadbands, and anti-windup limits
    constexpr double kDt = 0.01;                  // 100 Hz control period (seconds)
    constexpr double kObsTimeoutSec = 0.5;        // Max age of obstacle detection before stopping
    constexpr double kRangeDeadband = 0.03;       // Radial error deadband (meters)
    constexpr double kHeadingDeadband = 0.02;     // Angular error deadband (radians)
    constexpr double kMaxRangeIntegral = 1.5;     // Anti-windup clamp for range integral
    constexpr double kMaxHeadingIntegral = 1.0;   // Anti-windup clamp for heading integral

    // Wrap an angle (radians) into [-pi, pi] to avoid +/-pi steering discontinuities
    double wrap_to_pi(double angle){
        return std::atan2(std::sin(angle), std::cos(angle));
    }
}

/**
 * @brief Drives a differential-drive robot to hold a target standoff distance and heading.
 */
class PolarPIControllerNode : public rclcpp::Node{

    public:
        PolarPIControllerNode() : 
        Node("polar_pi_controller_node"),
        armed_(false),
        has_obstacle_(false),
        integral_r_(0.0),
        integral_theta_(0.0),
        last_obs_time_(this->get_clock()->now()){

            // Declare runtime-tunable controller gains, speed limits, and initial arm state
            this->declare_parameter("target_standoff_dist", 1.20);
            this->declare_parameter("linear_gain", 0.80);
            this->declare_parameter("linear_integral_gain", 0.15);
            this->declare_parameter("angular_gain", 2.00);
            this->declare_parameter("angular_integral_gain", 0.10);
            this->declare_parameter("max_linear_speed", 0.80);
            this->declare_parameter("max_angular_speed", 1.80);
            this->declare_parameter("start_armed", false);

            armed_ = this->get_parameter("start_armed").as_bool();

            // Initialize TF2 buffer and listener to track odom -> base_link
            tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            // Cache latest obstacle measurement and arrival timestamp
            obs_sub_ = this->create_subscription<tutorial_interfaces::msg::DetectedObstacle>(
                "detected_obstacle",
                10,
                [this](const tutorial_interfaces::msg::DetectedObstacle &msg){
                    latest_obstacle_ = msg;
                    has_obstacle_ = true;
                    last_obs_time_ = this->get_clock()->now();
                }
            );

            cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

            // Service to arm/disarm tracking; resets integrators on mode change to avoid windup carry-over
            mode_srv_ = this->create_service<tutorial_interfaces::srv::SetTrackingMode>(
                "set_tracking_mode",
                [this](
                    const std::shared_ptr<tutorial_interfaces::srv::SetTrackingMode::Request> req,
                    std::shared_ptr<tutorial_interfaces::srv::SetTrackingMode::Response> res
                ){

                    armed_ = req->enable;
                    integral_r_ = 0.0;
                    integral_theta_ = 0.0;

                    if(!armed_){
                        publish_zero_velocity();
                        res->success = true;
                        res->message = "Tracking control DISARMED";
                    }else{
                        res->success = true;
                        res->message = "Tracking control ARMED";
                    }

                    RCLCPP_INFO(this->get_logger(), "%s", res->message.c_str());

                }
            );

            // Run the closed-loop control step every 10 ms (100 Hz)
            control_timer_ = this->create_wall_timer(10ms, [this](){control_step();});

            RCLCPP_INFO(
                this->get_logger(),
                "Polar PI controller initialized (%s). Call /set_tracking_mode to toggle",
                armed_ ? "ARMED": "STANDBY"
            );

        }

    private:
        // Publish a zeroed Twist message to keep diff_drive_sim_node watchdog fed and stopped
        void publish_zero_velocity(){

            geometry_msgs::msg::Twist stop_msg_;
            cmd_pub_->publish(stop_msg_);

        }

        // Compute polar errors from TF + obstacle state and publish /cmd_vel
        void control_step(){

            const rclcpp::Time now = this->get_clock()->now();

            // Hold zero velocity while disarmed
            if(!armed_){
                publish_zero_velocity();
                return;
            }

            // Fail-safe: reset integrators and stop if no fresh, valid obstacle detection is available
            if(!has_obstacle_ || !latest_obstacle_.valid || (now-last_obs_time_).seconds() > kObsTimeoutSec){
                integral_r_ = 0.0;
                integral_theta_ = 0.0;
                publish_zero_velocity();
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(), *this->get_clock(), 2000,
                    "No valid /detected_obstacle within window; holding zero velocity."
                );
                return;
            }

            // Fetch latest robot pose in odom
            geometry_msgs::msg::TransformStamped odom_to_base;
            try{
                odom_to_base = tf_buffer_->lookupTransform(
                    "odom", "base_link", tf2::TimePointZero, tf2::durationFromSec(0.05)
                );
            }catch(const tf2::TransformException &ex){
                publish_zero_velocity();
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(), *this->get_clock(), 2000,
                    "Waiting for odom -> base_link transform %s", ex.what()
                );
                return;
            }

            const double robot_x = odom_to_base.transform.translation.x;
            const double robot_y = odom_to_base.transform.translation.y;

            // Extract planar yaw (robot_theta) from the 3D orientation quaternion
            tf2::Quaternion q(
                odom_to_base.transform.rotation.x,
                odom_to_base.transform.rotation.y,
                odom_to_base.transform.rotation.z,
                odom_to_base.transform.rotation.w
            );
            double roll = 0.0;
            double pitch = 0.0;
            double robot_theta = 0.0;
            tf2::Matrix3x3(q).getRPY(roll, pitch, robot_theta);
            (void)roll;
            (void)pitch;

            // Read parameters each tick so live `ros2 param set` updates take effect immediately
            const double d_ref = this->get_parameter("target_standoff_dist").as_double();
            const double kp_r = this->get_parameter("linear_gain").as_double();
            const double ki_r = this->get_parameter("linear_integral_gain").as_double();
            const double kp_w = this->get_parameter("angular_gain").as_double();
            const double ki_w = this->get_parameter("angular_integral_gain").as_double();
            const double v_max = this->get_parameter("max_linear_speed").as_double();
            const double w_max = this->get_parameter("max_angular_speed").as_double();

            // Compute polar range and bearing errors from robot pose to target in odom
            const double dx = latest_obstacle_.position.x - robot_x;
            const double dy = latest_obstacle_.position.y - robot_y;
            const double range = std::hypot(dx,dy);
            const double target_bearing = std::atan2(dy,dx);

            const double e_r = range - d_ref;
            const double e_theta = wrap_to_pi(target_bearing - robot_theta);

            // Line-of-sight cosine gate: suppress forward/backward drive while misaligned > 90 deg
            const double loss_gate = std::max(0.0, std::cos(e_theta));

            const double v_raw = (kp_r*e_r + ki_r*integral_r_)*loss_gate;
            const double w_raw = (kp_w*e_theta + ki_w*integral_theta_);

            // Apply deadbands near setpoint and clamp to configured speed limits
            const double v_cmd = (std::abs(e_r)<=kRangeDeadband)?0.0:std::clamp(v_raw, -v_max, v_max);
            const double w_cmd = (std::abs(e_theta)<=kHeadingDeadband)?0.0:std::clamp(w_raw, -w_max, w_max);

            // Conditional integration (anti-windup): integrate only when aligned, unsaturated, and outside deadband
            if(loss_gate>0.2 && std::abs(v_raw)<v_max && std::abs(e_r)>kRangeDeadband)
                integral_r_ = std::clamp(integral_r_ + e_r*kDt, -kMaxRangeIntegral, kMaxRangeIntegral);
            
            if(std::abs(w_raw)<w_max && std::abs(e_theta)>kHeadingDeadband)
                integral_theta_ = std::clamp(integral_theta_ + e_theta*kDt, -kMaxHeadingIntegral, kMaxHeadingIntegral);

            geometry_msgs::msg::Twist cmd_msg;
            cmd_msg.linear.x = v_cmd;
            cmd_msg.angular.z = w_cmd;
            cmd_pub_->publish(cmd_msg);

        }

        // Controller arming state, obstacle reception flag, and PI integral accumulators
        bool armed_;
        bool has_obstacle_;
        double integral_r_;
        double integral_theta_;
        
        rclcpp::Time last_obs_time_;
        tutorial_interfaces::msg::DetectedObstacle latest_obstacle_;

        // TF2 transform cache and subscriber listener
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

        // ROS 2 topic/service/timer handles
        rclcpp::Subscription<tutorial_interfaces::msg::DetectedObstacle>::SharedPtr obs_sub_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
        rclcpp::Service<tutorial_interfaces::srv::SetTrackingMode>::SharedPtr mode_srv_;
        rclcpp::TimerBase::SharedPtr control_timer_;

};

// Initialize ROS 2, spin the controller node, and shut down cleanly
int main(int argc, char *argv[]){

    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PolarPIControllerNode>());
    rclcpp::shutdown();
    
    return 0;

}