// Reads the CAN bus and publishes every frame.
#include <atomic>
#include <thread>

#include "cell/can.hpp"
#include "cell_interfaces/msg/can_frame.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("can_bridge");
  auto name = node->declare_parameter<std::string>("interface", "vcan0");
  auto out = node->create_publisher<cell_interfaces::msg::CanFrame>("/can/frames", 100);
  std::atomic<bool> run{true};
  std::thread reader;
  try {
    auto bus = std::make_shared<cell::CanBus>(name);
    RCLCPP_INFO(node->get_logger(), "reading %s", name.c_str());
    reader = std::thread([&, bus] {
      while (run && rclcpp::ok()) {
        auto f = bus->read();
        if (!f) continue;
        cell_interfaces::msg::CanFrame m;
        m.stamp = node->now();
        m.id = f->can_id & CAN_EFF_MASK;
        m.dlc = f->can_dlc;
        std::copy(std::begin(f->data), std::end(f->data), m.data.begin());
        out->publish(m);
      }
    });
  } catch (const std::exception& e) {
    RCLCPP_FATAL(node->get_logger(), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  run = false;
  reader.join();
  rclcpp::shutdown();
}
