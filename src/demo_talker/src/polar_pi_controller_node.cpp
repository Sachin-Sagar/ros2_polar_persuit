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

    constexpr double kDt = 0.01;
    constexpr double kObsTimeoutSec = 0.5;
    constexpr double kRangeDeadband = 0.03;
    constexpr double kHeadingDeadband = 0.02;
    constexpr double kMaxRangeIntegral = 1.5;
    constexpr double kMaxHeadingIntegral = 1.0;

    double wrap_to_pi(double angle){
        return std::atan2(std::sin(angle), std::cos(angle));
    }
}

class PolarPIControllerNode : public rclcpp::Node{

    public:
        PolarPIControllerNode() : 
        Node("polar_pi_controller_node"),
        armed_(false),
        has_obstacle_(false),
        integral_r_(0.0),
        integral_theta_(0.0),
        last_obs_time_(this->get_clock()->now()){

            this->declare_parameter("target_standoff_dist", 1.20);
            this->declare_parameter("linear_gain", 0.80);
            this->declare_parameter("linear_integral_gain", 0.15);
            this->declare_parameter("angular_gain", 2.00);
            this->declare_parameter("angular_integral_gain", 0.10);
            this->declare_parameter("max_linear_speed", 0.80);
            this->declare_parameter("max_angular_speed", 1.80);
            this->declare_parameter("start_armed", false);

            armed_ = this->get_parameter("start_armed").as_bool();

            tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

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

            control_timer_ = this->create_wall_timer(10ms, [this](){control_step();});

            RCLCPP_INFO(
                this->get_logger(),
                "Polar PI controller initialized (%s). Call /set_tracking_mode to toggle",
                armed_ ? "ARMED": "STANDBY"
            );

        }

    private:
        void publish_zero_velocity(){

            geometry_msgs::msg::Twist stop_msg_;
            cmd_pub_->publish(stop_msg_);

        }

        void control_step(){

            const rclcpp::Time now = this->get_clock()->now();

            if(!armed_){
                publish_zero_velocity();
                return;
            }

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

            const double d_ref = this->get_parameter("target_standoff_dist").as_double();
            const double kp_r = this->get_parameter("linear_gain").as_double();
            const double ki_r = this->get_parameter("linear_integral_gain").as_double();
            const double kp_w = this->get_parameter("angular_gain").as_double();
            const double ki_w = this->get_parameter("angular_integral_gain").as_double();
            const double v_max = this->get_parameter("max_linear_speed").as_double();
            const double w_max = this->get_parameter("max_angular_speed").as_double();

            const double dx = latest_obstacle_.position.x - robot_x;
            const double dy = latest_obstacle_.position.y - robot_y;
            const double range = std::hypot(dx,dy);
            const double target_bearing = std::atan2(dy,dx);

            const double e_r = range - d_ref;
            const double e_theta = wrap_to_pi(target_bearing - robot_theta);

            const double loss_gate = std::max(0.0, std::cos(e_theta));

            const double v_raw = (kp_r*e_r + ki_r*integral_r_)*loss_gate;
            const double w_raw = (kp_w*e_theta + ki_w*integral_theta_);

            const double v_cmd = (std::abs(e_r)<=kRangeDeadband)?0.0:std::clamp(v_raw, -v_max, v_max);
            const double w_cmd = (std::abs(e_theta)<=kHeadingDeadband)?0.0:std::clamp(w_raw, -w_max, w_max);

            if(loss_gate>0.2 && std::abs(v_raw)<v_max && std::abs(e_r)>kRangeDeadband)
                integral_r_ = std::clamp(integral_r_ + e_r*kDt, -kMaxRangeIntegral, kMaxRangeIntegral);
            
            if(std::abs(w_raw)<w_max && std::abs(e_theta)>kHeadingDeadband)
                integral_theta_ = std::clamp(integral_theta_ + e_theta*kDt, -kMaxHeadingIntegral, kMaxHeadingIntegral);

            geometry_msgs::msg::Twist cmd_msg;
            cmd_msg.linear.x = v_cmd;
            cmd_msg.angular.z = w_cmd;
            cmd_pub_->publish(cmd_msg);

        }

        bool armed_;
        bool has_obstacle_;
        double integral_r_;
        double integral_theta_;
        
        rclcpp::Time last_obs_time_;
        tutorial_interfaces::msg::DetectedObstacle latest_obstacle_;

        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

        rclcpp::Subscription<tutorial_interfaces::msg::DetectedObstacle>::SharedPtr obs_sub_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
        rclcpp::Service<tutorial_interfaces::srv::SetTrackingMode>::SharedPtr mode_srv_;
        rclcpp::TimerBase::SharedPtr control_timer_;

};

int main(int argc, char *argv[]){

    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PolarPIControllerNode>());
    rclcpp::shutdown();
    
    return 0;

}