// Publishes the health of the cell, 20 times per second.
#include "cell/monitor.hpp"
#include "cell_interfaces/msg/can_frame.hpp"
#include "cell_interfaces/msg/health.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

class Health : public rclcpp::Node {
 public:
  Health() : Node("health") {
    out_ = create_publisher<cell_interfaces::msg::Health>("/health", 10);
    can_ = create_subscription<cell_interfaces::msg::CanFrame>(
        "/can/frames", 100, [this](cell_interfaces::msg::CanFrame::ConstSharedPtr m) {
          monitor_.frame(now().seconds(), m->id, m->dlc, m->data);
        });
    block_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/block/sensed", 10,
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr) { monitor_.sensor(now().seconds()); });
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.05), [this] { tell(); });
  }

 private:
  void tell() {
    double t = now().seconds();
    cell_interfaces::msg::Health m;
    m.stamp = now();
    m.heartbeat_ok = monitor_.heartbeat_ok(t);
    m.heartbeat_age = monitor_.heartbeat_age(t);
    m.sensor_ok = monitor_.sensor_ok(t);
    m.sensor_age = monitor_.sensor_age(t);
    m.device_state = monitor_.device_state;
    m.position = monitor_.position;
    m.velocity = monitor_.velocity;
    m.temperature = monitor_.temperature;
    m.frames = monitor_.frames;
    m.bad_frames = monitor_.bad_frames;
    out_->publish(m);
    if (m.heartbeat_ok != heartbeat_ || m.sensor_ok != sensor_)
      RCLCPP_INFO(get_logger(), "heartbeat %s, sensor %s", m.heartbeat_ok ? "ok" : "LOST", m.sensor_ok ? "ok" : "LOST");
    heartbeat_ = m.heartbeat_ok, sensor_ = m.sensor_ok;
  }
  cell::Monitor monitor_;
  bool heartbeat_ = false, sensor_ = false;
  rclcpp::Publisher<cell_interfaces::msg::Health>::SharedPtr out_;
  rclcpp::Subscription<cell_interfaces::msg::CanFrame>::SharedPtr can_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr block_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Health>());
  rclcpp::shutdown();
}
