// Picks the block and places it in the bin. With `recovery` it watches the health of the cell
// and handles four problems; without it, it takes one step after the other and hopes.
//
//   problem              noticed by                       then
//   sensor silent        no reading for 0.5 s             stand still, wait up to 10 s, measure again
//   block not held       the cup's state after lifting    open, lift, measure again; at most 3 times
//   arm server gone      no feedback for 1 s              stop the controller, wait up to 25 s
//   heartbeat lost       none for 0.35 s                  stop at once, wait up to 10 s
//
// What doesn't come back in time ends in a safe stop: the arm stands still and keeps what it holds.
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>

#include "cell_interfaces/action/grip.hpp"
#include "cell_interfaces/action/move_to.hpp"
#include "cell_interfaces/action/pick_place.hpp"
#include "cell_interfaces/msg/health.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;
using MoveTo = cell_interfaces::action::MoveTo;
using Grip = cell_interfaces::action::Grip;
using PickPlace = cell_interfaces::action::PickPlace;
using Follow = control_msgs::action::FollowJointTrajectory;
using Goal = rclcpp_action::ServerGoalHandle<PickPlace>;
using geometry_msgs::msg::Point;

enum class Problem { none, refused, server, heartbeat, sensor, canceled };

struct Stop {  // ends the task
  std::string outcome, why;
};

static Point point(double x, double y, double z) {
  Point p;
  p.x = x, p.y = y, p.z = z;
  return p;
}

class Task : public rclcpp::Node {
 public:
  Task() : Node("task") {
    recovery_ = declare_parameter("recovery", true);
    bin_ = {declare_parameter("bin_x", 0.35), declare_parameter("bin_y", 0.42)};
    group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    // One request at a time; see arm_server.cpp.
    requests_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions o;
    o.callback_group = group_;
    health_ = create_subscription<cell_interfaces::msg::Health>(
        "/health", 10,
        [this](cell_interfaces::msg::Health::ConstSharedPtr m) {
          std::lock_guard lock(mutex_);
          last_health_ = *m;
          health_seen_ = Clock::now();
        },
        o);
    block_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/block/sensed", 10,
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {
          std::lock_guard lock(mutex_);
          last_block_ = m->pose.position;
        },
        o);
    holding_ = create_subscription<std_msgs::msg::Bool>(
        "/cup/holding", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) { holds_ = m->data; }, o);
    step_out_ = create_publisher<std_msgs::msg::String>("/task/step", rclcpp::QoS(20));
    arm_ = rclcpp_action::create_client<MoveTo>(this, "/arm/move_to", group_);
    cup_ = rclcpp_action::create_client<Grip>(this, "/cup/grip", group_);
    controller_ = rclcpp_action::create_client<Follow>(this, "/joint_trajectory_controller/follow_joint_trajectory", group_);
    server_ = rclcpp_action::create_server<PickPlace>(
        this, "/pick_place",
        [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const PickPlace::Goal>) {
          return busy_.exchange(true) ? rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](std::shared_ptr<Goal>) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](std::shared_ptr<Goal> g) { std::thread([this, g] { run(g); }).detach(); },
        rcl_action_server_get_default_options(), requests_);
  }

 private:
  using Clock = std::chrono::steady_clock;

  void run(std::shared_ptr<Goal> goal) {
    goal_ = goal;
    result_ = std::make_shared<PickPlace::Result>();
    try {
      pick_and_place();
      result_->outcome = PickPlace::Result::PLACED;
    } catch (const Stop& s) {
      stop_arm();
      result_->outcome = s.outcome, result_->why = s.why;
    }
    step(result_->outcome);
    RCLCPP_INFO(get_logger(), "%s %s", result_->outcome.c_str(), result_->why.c_str());
    if (goal->is_canceling()) goal->canceled(result_);
    else goal->succeed(result_);
    busy_ = false;
  }

  void pick_and_place() {
    const double up = 0.28;
    for (int attempt = 0;; ++attempt) {
      if (attempt > 3) throw Stop{PickPlace::Result::STOPPED, "the block can't be picked up"};
      if (attempt > 0) ++result_->retries;
      Point b = sense();
      step("approach");
      // While the arm looks for the block it needs the sensor; later it doesn't.
      if (!move(point(b.x, b.y, up), 1.0, true)) continue;
      if (recovery_) b = sense();
      step("descend");
      if (!move(point(b.x, b.y, b.z + 0.027), 0.5, true)) continue;
      step("grip");
      grip(true);
      step("lift");
      move(point(b.x, b.y, up), 0.7, false);
      if (!recovery_ || holds_) break;
      problem("the block isn't held");
      auto noticed = now();
      grip(false);
      recovered(noticed);
    }
    step("carry");
    move(point(bin_.first, bin_.second, up), 1.0, false);
    if (recovery_ && !holds_) throw Stop{PickPlace::Result::STOPPED, "the block was lost on the way"};
    step("place");
    move(point(bin_.first, bin_.second, 0.11), 0.5, false);
    step("release");
    grip(false);
    step("retreat");
    move(point(bin_.first, bin_.second, up), 0.7, false);
  }

  Point sense() {
    step("sense");
    if (!recovery_) {  // takes the last reading, however old
      for (int i = 0; i < 40; ++i, rclcpp::sleep_for(50ms)) {
        std::lock_guard lock(mutex_);
        if (last_block_) return *last_block_;
      }
      throw Stop{PickPlace::Result::FAILED, "no reading of the block"};
    }
    if (check(true) != Problem::none) wait_until_healthy(true);
    rclcpp::sleep_for(100ms);
    std::lock_guard lock(mutex_);
    return *last_block_;
  }

  Problem check(bool need_sensor) {
    if (goal_->is_canceling()) return Problem::canceled;
    if (!recovery_) return Problem::none;
    std::lock_guard lock(mutex_);
    // If the health node itself is silent, nothing is known, so nothing is fine.
    if (Clock::now() - health_seen_ > 700ms || !last_health_.heartbeat_ok) return Problem::heartbeat;
    if (need_sensor && (!last_health_.sensor_ok || !last_block_)) return Problem::sensor;
    return Problem::none;
  }

  // Moves there, whatever it takes. False: the arm stands still, but the block has to be
  // measured again, because the sensor was away.
  bool move(Point to, double speed, bool need_sensor) {
    for (;;) {
      std::string why;
      Problem p = move_once(to, speed, need_sensor, why);
      if (p == Problem::none) return true;
      if (p == Problem::canceled) throw Stop{PickPlace::Result::STOPPED, "canceled"};
      if (!recovery_ || p == Problem::refused) throw Stop{PickPlace::Result::FAILED, why};
      auto noticed = now();
      stop_arm();
      if (p == Problem::server) {
        problem("the arm server doesn't answer");
        // An old server may still look alive for a while, so only an answer counts.
        if (!wait(25s, [&] { return answers(); })) throw Stop{PickPlace::Result::STOPPED, "the arm server didn't come back"};
      } else {
        wait_until_healthy(need_sensor);
      }
      recovered(noticed);
      if (p == Problem::sensor) return false;
    }
  }

  Problem move_once(Point to, double speed, bool need_sensor, std::string& why) {
    if (auto p = check(need_sensor); p != Problem::none) return p;
    auto heard = std::make_shared<std::atomic<Clock::rep>>(Clock::now().time_since_epoch().count());
    rclcpp_action::Client<MoveTo>::SendGoalOptions o;
    o.feedback_callback = [heard](auto, auto) { *heard = Clock::now().time_since_epoch().count(); };
    MoveTo::Goal g;
    g.target = to, g.speed = speed;
    why = "the arm server doesn't answer";
    if (!arm_->wait_for_action_server(recovery_ ? 1s : 10s)) return Problem::server;
    auto sent = arm_->async_send_goal(g, o);
    if (sent.wait_for(recovery_ ? 2s : 10s) != std::future_status::ready) return Problem::server;
    auto handle = sent.get();
    if (!handle) return why = "the arm server refused the goal", Problem::refused;
    auto done = arm_->async_get_result(handle);
    *heard = Clock::now().time_since_epoch().count();
    while (done.wait_for(20ms) != std::future_status::ready) {
      if (auto p = check(need_sensor); p != Problem::none) return p;
      auto quiet = Clock::now().time_since_epoch() - Clock::duration(heard->load());
      if (quiet > (recovery_ ? 1s : 15s)) return Problem::server;
    }
    auto r = done.get();
    if (r.code == rclcpp_action::ResultCode::SUCCEEDED) return Problem::none;
    why = "the move ended with code " + std::to_string(static_cast<int>(r.code)) +
          (r.result && !r.result->why.empty() ? ": " + r.result->why : "");
    RCLCPP_WARN(get_logger(), "%s", why.c_str());
    // A new server doesn't know the goal that the old one accepted.
    return r.code == rclcpp_action::ResultCode::UNKNOWN ? Problem::server : Problem::refused;
  }

  bool answers() {
    // A goal that the server must refuse: the arm doesn't move, but an answer comes back.
    if (!arm_->action_server_is_ready()) return false;
    MoveTo::Goal g;
    g.speed = -1;
    return arm_->async_send_goal(g).wait_for(500ms) == std::future_status::ready;
  }

  void grip(bool hold) {
    Grip::Goal g;
    g.hold = hold;
    if (cup_->wait_for_action_server(5s)) {
      auto sent = cup_->async_send_goal(g);
      if (sent.wait_for(3s) == std::future_status::ready && sent.get() &&
          cup_->async_get_result(sent.get()).wait_for(3s) == std::future_status::ready) {
        rclcpp::sleep_for(100ms);  // the cup's state arrives on another topic
        return;
      }
    }
    throw Stop{PickPlace::Result::FAILED, "the cup doesn't answer"};
  }

  void wait_until_healthy(bool need_sensor) {
    for (;;) {
      Problem p = check(need_sensor);
      if (p == Problem::none) return;
      if (p == Problem::canceled) throw Stop{PickPlace::Result::STOPPED, "canceled"};
      std::string what = p == Problem::heartbeat ? "the device's heartbeat is lost" : "the block's sensor is silent";
      problem(what);
      if (!wait(10s, [&] { return check(need_sensor) != p; })) throw Stop{PickPlace::Result::STOPPED, what};
    }
  }

  template <class F>
  bool wait(std::chrono::seconds most, F ok) {
    double until = now().seconds() + static_cast<double>(most.count());
    while (now().seconds() < until) {
      if (goal_->is_canceling()) throw Stop{PickPlace::Result::STOPPED, "canceled"};
      if (ok()) return true;
      rclcpp::sleep_for(50ms);
    }
    return false;
  }

  // Goes straight to the controller, so it works without the arm server too.
  void stop_arm() {
    if (controller_->action_server_is_ready()) controller_->async_cancel_all_goals().wait_for(500ms);
  }

  void step(const std::string& name) {
    std_msgs::msg::String m;
    m.data = name;
    step_out_->publish(m);
    feedback_.step = name;
    feedback_.problem = "";
    tell();
  }
  void problem(const std::string& what) {
    RCLCPP_WARN(get_logger(), "%s: %s", feedback_.step.c_str(), what.c_str());
    feedback_.problem = what;
    tell();
  }
  void recovered(rclcpp::Time noticed) {
    ++result_->recoveries;
    double s = (now() - noticed).seconds();
    result_->recovery_seconds += s;
    RCLCPP_INFO(get_logger(), "going on after %.1f s", s);
    feedback_.problem = "";
    tell();
  }
  void tell() { goal_->publish_feedback(std::make_shared<PickPlace::Feedback>(feedback_)); }

  bool recovery_;
  std::pair<double, double> bin_;
  std::mutex mutex_;
  cell_interfaces::msg::Health last_health_;
  Clock::time_point health_seen_{};
  std::optional<Point> last_block_;
  std::atomic<bool> holds_{false}, busy_{false};
  std::shared_ptr<Goal> goal_;
  PickPlace::Result::SharedPtr result_;
  PickPlace::Feedback feedback_;
  rclcpp::CallbackGroup::SharedPtr group_, requests_;
  rclcpp::Subscription<cell_interfaces::msg::Health>::SharedPtr health_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr block_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr holding_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr step_out_;
  rclcpp_action::Client<MoveTo>::SharedPtr arm_;
  rclcpp_action::Client<Grip>::SharedPtr cup_;
  rclcpp_action::Client<Follow>::SharedPtr controller_;
  rclcpp_action::Server<PickPlace>::SharedPtr server_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  auto node = std::make_shared<Task>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
}
