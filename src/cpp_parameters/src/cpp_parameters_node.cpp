#include <chrono>
#include <string>

#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class MinimalParam : public rclcpp::Node{

    public:
        MinimalParam() : Node("minimal_param_node"){
            
            auto param_desc = rcl_interfaces::msg::ParameterDescriptor{};
            param_desc.description = "Target greeting string printed by the timer callback.";

            this->declare_parameter("my_parameter", "world", param_desc);

            timer_ = this->create_wall_timer(
                1000ms,
                [this](){
                    std::string my_param = this->get_parameter("my_parameter").as_string();
                    RCLCPP_INFO(this->get_logger(), "Hello %s!", my_param.c_str());
                }
            );
        }
    

    private:
        rclcpp::TimerBase::SharedPtr timer_;

};

int main(int argc, char ** argv){

    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MinimalParam>());
    rclcpp::shutdown();

    return 0;

}