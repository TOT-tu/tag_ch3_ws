// Jazzy rclpy omits per-message GIDs. Observe the original topic without remapping it.
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <string>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ch3_command_source");
  const std::string topic = "/cmd_vel_nav";
  auto publishers = node->get_publishers_info_by_topic(topic);
  auto refresh = [&]() {publishers = node->get_publishers_info_by_topic(topic);};
  auto timer = node->create_wall_timer(std::chrono::seconds(1), refresh);
  auto receive = [&](const geometry_msgs::msg::Twist & msg, const rclcpp::MessageInfo & info) {
      const auto & meta = info.get_rmw_message_info();
      const auto & id = meta.publisher_gid.data;
      auto identify = [&]() {
          std::string name;
          for (const auto & ep : publishers) {
            const auto & gid = ep.endpoint_gid();
            if (std::equal(gid.begin(), gid.end(), id)) {
              if (!name.empty()) {return std::string("UNKNOWN");}
              name = ep.node_name();
            }
          }
          return name;
        };
      auto name = identify();
      if (name.empty() || name == "_NODE_NAME_UNKNOWN_") {refresh(); name = identify();}
      if (name.empty() || name == "_NODE_NAME_UNKNOWN_") {name = "UNKNOWN";}
      std::cout << "{\"gid\":\"" << std::hex << std::setfill('0');
      for (auto b : id) {std::cout << std::setw(2) << static_cast<unsigned>(b);}
      std::cout << std::dec << "\",\"source\":\"" << name << "\",\"sim_ns\":"
                << node->now().nanoseconds() << ",\"source_timestamp\":" << meta.source_timestamp
                << ",\"sequence\":" << meta.publication_sequence_number
                << ",\"vx\":" << std::setprecision(17) << msg.linear.x
                << ",\"wz\":" << msg.angular.z << "}" << std::endl;
    };
  auto sub = node->create_subscription<geometry_msgs::msg::Twist>(
    topic, rclcpp::SensorDataQoS().keep_last(100), receive);
  // Create the reader before discovery. Require matching endpoints and resolved names.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(45);
  while (rclcpp::ok()) {
    refresh();
    const bool named = std::all_of(publishers.begin(), publishers.end(), [](const auto & ep) {
        return !ep.node_name().empty() && ep.node_name() != "_NODE_NAME_UNKNOWN_";
      });
    const bool controller = std::any_of(publishers.begin(), publishers.end(),
      [](const auto & ep) {return ep.node_name() == "controller_server";});
    if (controller && named && sub->get_publisher_count() == publishers.size()) {
      std::cerr << "COMMAND_SOURCE_READY publishers=" << publishers.size() << std::endl;
      rclcpp::spin(node);
      rclcpp::shutdown();
      return 0;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      std::cerr << "COMMAND_SOURCE_DISCOVERY_TIMEOUT" << std::endl;
      rclcpp::shutdown();
      return 1;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(50));
  }
  return 1;
}
