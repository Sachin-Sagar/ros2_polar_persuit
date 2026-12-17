#include <memory>

#include "rclcpp/rclcpp.hpp"
// Generated header from tutorial_interfaces/srv/AddThreeInts.srv
#include "tutorial_interfaces/srv/add_three_ints.hpp"

// Service callback executed whenever a client sends a request to /add_three_ints.
// Populates response->sum with the sum of the three 64-bit integers in request.
void add(
  const std::shared_ptr<tutorial_interfaces::srv::AddThreeInts::Request> request,
  std::shared_ptr<tutorial_interfaces::srv::AddThreeInts::Response> response)
{
  response->sum = request->a + request->b + request->c;

  RCLCPP_INFO(
    rclcpp::get_logger("rclcpp"),
    "Incoming request\na: %ld b: %ld c: %ld",
    request->a, request->b, request->c);
  RCLCPP_INFO(
    rclcpp::get_logger("rclcpp"),
    "Sending back response: [%ld]",
    static_cast<long int>(response->sum));
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // Create the server node and register the "add_three_ints" service.
  // Keep `service` alive in scope for as long as the node is spinning.
  auto node = rclcpp::Node::make_shared("add_three_ints_server");
  auto service = node->create_service<tutorial_interfaces::srv::AddThreeInts>(
    "add_three_ints", &add);

  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Ready to add three ints.");

  // Block and process incoming service requests until shutdown (e.g., Ctrl+C).
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}