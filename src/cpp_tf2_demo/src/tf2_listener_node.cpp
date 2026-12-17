#include<chrono>
#include<memory>
#include<string>

// Message type representing a 3D point with a frame_id and timestamp header
#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
// TF2 exception types and time/duration helpers
#include "tf2/exceptions.hpp"
#include "tf2/time.hpp"
// Enables tf2_ros::Buffer::transform() to convert geometry_msgs types like PointStamped
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
// Buffer stores received transforms; TransformListener subscribes to /tf and /tf_static
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

// Enables duration literals such as 500ms
using namespace std::chrono_literals;

// Node that listens to TF2 transforms and periodically converts a fixed point
// from the "sensor_link" frame into the "odom" frame every 500 ms.
class FrameListener : public rclcpp::Node {

    public:
        FrameListener() : Node("frame_listener"){

            // Buffer caches incoming transforms using the node's clock
            tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
            // TransformListener automatically subscribes to /tf and /tf_static and populates tf_buffer_
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            // Query and transform the sensor point at 2 Hz (every 500 ms)
            timer_ = this->create_wall_timer(500ms, [this](){transform_sensor_point(); });

        }

    private:
        // Transforms a sample 3D point from "sensor_link" into the "odom" coordinate frame.
        void transform_sensor_point(){

            // Define a point in the sensor's local frame; Time(0) requests the latest available transform
            geometry_msgs::msg::PointStamped point_in_sensor;
            point_in_sensor.header.frame_id = "sensor_link";
            point_in_sensor.header.stamp = rclcpp::Time(0);
            point_in_sensor.point.x = 2.0;
            point_in_sensor.point.y = 0.5;
            point_in_sensor.point.z = 0.0;

            try{
                // Look up the chain odom -> base_link -> sensor_link (waiting up to 0.1 s if needed)
                geometry_msgs::msg::PointStamped point_in_odom;
                tf_buffer_->transform(
                    point_in_sensor,
                    point_in_odom,
                    "odom",
                    tf2::durationFromSec(0.1)
                );

                RCLCPP_INFO(
                    this->get_logger(),
                    "sensor_link (%.2f, %.2f, %.2f) -> odomn (%.2f, %.2f, %.2f)",
                    point_in_sensor.point.x, point_in_sensor.point.y, point_in_sensor.point.z,
                    point_in_odom.point.x, point_in_odom.point.y, point_in_odom.point.z
                );

            }catch(const tf2::TransformException &ex){

                // Handle missing, extrapolated, or timed-out transforms gracefully
                RCLCPP_WARN(
                    this->get_logger(),
                    "Could not transform sensor_link to odom: %s",
                    ex.what()
                );

            }

        }

        // TF2 buffer, listener handle, and periodic query timer
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        rclcpp::TimerBase::SharedPtr timer_;

};

int main(int argc, char *argv[]){

    rclcpp::init(argc, argv);
    // Spin the FrameListener node so TF callbacks and the timer run until shutdown
    rclcpp::spin(std::make_shared<FrameListener>());
    rclcpp::shutdown();
    return 0;

}