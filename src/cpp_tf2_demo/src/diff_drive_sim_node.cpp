/**
 * @file diff_drive_sim_node.cpp
 * @brief ROS 2 differential-drive robot kinematics simulator node.
 *
 * Reads planar velocity commands (`geometry_msgs::msg::Twist`) from the `cmd_vel`
 * topic and steps a 50 Hz kinematic simulation (with a command watchdog timeout)
 * using midpoint (RK2) integration. At each step, it broadcasts the `odom` ->
 * `base_link` transform over `/tf` and publishes simulated wheel positions and
 * angular velocities (`sensor_msgs::msg::JointState`) on `joint_state`.
 */

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

using namespace std::chrono_literals;

namespace{

    // Physical robot dimensions and simulation timing constants
    constexpr double kWheelRadius = 0.10;   // Wheel radius in meters
    constexpr double kTrackWidth = 0.45;    // Distance between left and right wheels in meters
    constexpr double kDt = 0.02;            // Fixed simulation time step (20 ms -> 50 Hz)
    constexpr double kCmdTimeoutSec = 0.02; // Watchdog timeout before zeroing velocity commands


    // Normalize an angle (in radians) to the [-pi, pi] range
    double warp_to_pi(double angle){
        return std::atan2(std::sin(angle), std::cos(angle));
    }

}

/**
 * @brief Simulates a differential-drive robot's planar kinematics.
 *
 * Subscribes to /cmd_vel (geometry_msgs::msg::Twist), integrates robot pose
 * and wheel angles at 50 Hz, broadcasts the odom -> base_link TF transform,
 * and publishes wheel joint states.
 */
class DiffDriveSimNode : public rclcpp::Node {

    public: 
        DiffDriveSimNode() : 
        Node("diff_drive_sim_node"), 
        x_(0.0), y_(0.0), theta_(0.0),
        left_wheel_pos_(0.0),
        right_wheel_pos_(0.0),
        linear_vel_(0.0),
        angular_vel_(0.0),
        last_cmd_time_(this->get_clock()->now()) {

            // Set up TF broadcaster and joint state publisher
            tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
            joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states",10);

            // Subscribe to incoming velocity commands and record the arrival timestamp
            cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
                "cmd_vel",
                10,
                [this](const geometry_msgs::msg::Twist &msg){
                    linear_vel_ = msg.linear.x;
                    angular_vel_ = msg.angular.z;
                    last_cmd_time_ = this->get_clock()->now();
                }
            );

            // Run the kinematics simulation step every 20 ms (50 Hz)
            timer_ = this->create_wall_timer(20ms, [this](){update_kinematics();});
            RCLCPP_INFO(this->get_logger(), "Differential-drive simulator ready on /cmd_vel.");

        }

    private:
        // Advance the simulation by one kDt step, broadcast TF, and publish JointState
        void update_kinematics(){

            const rclcpp::Time now = this->get_clock()->now();
            double v = linear_vel_;
            double omega = angular_vel_;

            // Stop the robot if no /cmd_vel message was received within the timeout window
            if((now-last_cmd_time_).seconds()>kCmdTimeoutSec){
                v = 0.0;
                omega = 0.0;
            }

            // Midpoint (rk2) planar pose integration in odom
            const double mid_theta = theta_ + omega*0.5*kDt;
            x_ += v*std::cos(mid_theta)*kDt;
            y_ += v*std::sin(mid_theta)*kDt;
            theta_ = warp_to_pi(theta_ + omega*kDt);

            // Broadcast odom->base_link on /tf
            geometry_msgs::msg::TransformStamped tf_msg;
            tf_msg.header.stamp = now;
            tf_msg.header.frame_id = "odom";
            tf_msg.child_frame_id = "base_link";
            tf_msg.transform.translation.x = x_;
            tf_msg.transform.translation.y = y_;
            tf_msg.transform.translation.z = 0.0;

            // Convert planar yaw (theta_) into a 3D quaternion rotation around Z
            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, theta_);
            tf_msg.transform.rotation.x = q.x();
            tf_msg.transform.rotation.y = q.y();
            tf_msg.transform.rotation.z = q.z();
            tf_msg.transform.rotation.w = q.w();
            tf_broadcaster_->sendTransform(tf_msg);

            // Inverse wheel kinematics for /joint_states
            const double left_vel = (v - 0.5*kTrackWidth*omega)/kWheelRadius;
            const double right_vel = (v + 0.5*kTrackWidth*omega)/kWheelRadius;
            left_wheel_pos_ = warp_to_pi(left_wheel_pos_ + left_vel*kDt);
            right_wheel_pos_ = warp_to_pi(right_wheel_pos_ + right_vel*kDt);

            // Populate and publish wheel positions and angular velocities
            sensor_msgs::msg::JointState js_msg;
            js_msg.header.stamp = now;
            js_msg.name = {"left_wheel_joint", "right_wheel_joint"};
            js_msg.position = {left_wheel_pos_, right_wheel_pos_};
            js_msg.velocity = {left_vel, right_vel};
            joint_pub_ -> publish(js_msg);

        }

        // Robot pose in the odom frame (x, y in meters; theta in radians)
        double x_;
        double y_;
        double theta_;

        // Integrated wheel angles in radians
        double left_wheel_pos_;
        double right_wheel_pos_;

        // Latest commanded linear (m/s) and angular (rad/s) velocities and timestamp
        double linear_vel_;
        double angular_vel_;
        rclcpp::Time last_cmd_time_;

        // ROS 2 communication handles
        std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
        rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
        rclcpp::TimerBase::SharedPtr timer_;

};

// Initialize ROS 2, spin the simulator node, and clean up on shutdown
int main(int argc, char *argv[]){

    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DiffDriveSimNode>());
    rclcpp::shutdown();
    return 0;
    
}