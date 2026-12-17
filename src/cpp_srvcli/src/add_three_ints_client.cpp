#include <chrono>
#include <cstdlib>
#include <memory>

#include "rclcpp/rclcpp.hpp"
// Generated header from tutorial_interfaces/srv/AddThreeInts.srv
#include "tutorial_interfaces/srv/add_three_ints.hpp"

// Enables duration literals such as 1s
using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // Expect executable name + 3 integer arguments (a, b, c)
  if (argc != 4) {
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "usage: add_three_ints_client X Y Z");
    return 1;
  }

  // Create the client node and a client handle for the "add_three_ints" service
  auto node = rclcpp::Node::make_shared("add_three_ints_client");
  auto client = node->create_client<tutorial_interfaces::srv::AddThreeInts>("add_three_ints");

  // Populate the service request payload from CLI arguments
  auto request = std::make_shared<tutorial_interfaces::srv::AddThreeInts::Request>();
  request->a = std::atoll(argv[1]);
  request->b = std::atoll(argv[2]);
  request->c = std::atoll(argv[3]);

  // Poll every 1s until the service server is discovered on the ROS 2 graph
  while (!client->wait_for_service(1s)) {
    if (!rclcpp::ok()) {
      // ROS 2 was interrupted (e.g., Ctrl+C) while waiting
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the service.");
      return 0;
    }
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Service not available, waiting again...");
  }

  // Send the request asynchronously and spin the node until the future resolves
  auto result = client->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node, result) == rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Sum: %ld", result.get()->sum);
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to call service add_three_ints");
  }

  rclcpp::shutdown();
  return 0;
}