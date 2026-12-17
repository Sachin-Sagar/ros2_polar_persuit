#include <chrono>
#include <cmath>
#include <memory>

// Message type used to represent a stamped 3D transform between two coordinate frames
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
// TF2 quaternion utility for converting Roll-Pitch-Yaw (RPY) angles into orientation quaternions
#include "tf2/LinearMath/Quaternion.hpp"
// Broadcasters for latched static transforms (/tf_static) and periodic dynamic transforms (/tf)
#include "tf2_ros/static_transform_broadcaster.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

// Enables duration literals such as 50ms
using namespace std::chrono_literals;

// Node that publishes two coordinate transforms:
// 1. A static transform from "base_link" to "sensor_link" (published once on /tf_static).
// 2. A dynamic transform from "odom" to "base_link" (published every 50 ms on /tf)
//    moving in a circle of radius 1.5 m.
class FramePublisher : public rclcpp::Node {

    public:
        FramePublisher() : Node("frame_publisher"), angle_(0.0){

            // StaticTransformBroadcaster publishes once on /tf_static (transient_local QoS)
            static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
            // TransformBroadcaster publishes continuously on /tf
            dynamic_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
            
            // Publish the fixed sensor mounting offset once at startup
            publish_static_sensor_mount();

            // Update and broadcast the moving robot pose at 20 Hz (every 50 ms)
            timer_ = this->create_wall_timer(
                50ms,
                [this](){publish_dynamic_odom();}
            );

        }

    private: 
        // Publishes the fixed transform from base_link (parent) to sensor_link (child).
        void publish_static_sensor_mount(){

            geometry_msgs::msg::TransformStamped t;
            t.header.stamp = this->get_clock()->now();
            t.header.frame_id = "base_link";
            t.child_frame_id = "sensor_link";

            // Fixed mount position: 0.25 m forward (X), 0.0 m sideways (Y), 0.15 m up (Z)
            t.transform.translation.x = 0.25;
            t.transform.translation.y = 0.0;
            t.transform.translation.z = 0.15;

            // Zero rotation (identity orientation) converted from Roll, Pitch, Yaw
            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, 0.0);
            t.transform.rotation.x = q.x();
            t.transform.rotation.y = q.y();
            t.transform.rotation.z = q.z();
            t.transform.rotation.w = q.w();

            static_broadcaster_->sendTransform(t);

        }

        // Computes and publishes the time-varying transform from odom (parent) to base_link (child).
        void publish_dynamic_odom(){

            geometry_msgs::msg::TransformStamped t;
            t.header.stamp = this->get_clock()->now();
            t.header.frame_id = "odom";
            t.child_frame_id = "base_link";

            // Move base_link along a circle of radius 1.5 m centered at the odom origin
            const double radius = 1.5;
            t.transform.translation.x = radius*std::cos(angle_);
            t.transform.translation.y = radius*std::sin(angle_);
            t.transform.translation.z = 0.0;

            // Orient base_link tangent to the circle (+pi/2 rad ahead of the radial angle)
            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, angle_ + 1.571);
            t.transform.rotation.x = q.x();
            t.transform.rotation.y = q.y();
            t.transform.rotation.z = q.z();
            t.transform.rotation.w = q.w();

            dynamic_broadcaster_->sendTransform(t);

            // Advance the angular position by 0.02 rad per 50 ms step (~0.4 rad/s)
            angle_+= 0.02;

        }

        // Broadcaster handles, timer, and current orbital angle (radians)
        std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
        std::unique_ptr<tf2_ros::TransformBroadcaster> dynamic_broadcaster_;
        rclcpp::TimerBase::SharedPtr timer_;
        double angle_;

};

int main(int argc, char* argv[]){
    
    rclcpp::init(argc, argv);
    // Spin the FramePublisher node so timer callbacks fire until shutdown (e.g., Ctrl+C)
    rclcpp::spin(std::make_shared<FramePublisher>());
    rclcpp::shutdown();

    return 0;

}