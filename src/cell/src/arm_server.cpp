// The action server that moves the suction cup to a point. It finds the joint angles and gives
// them to the trajectory controller.
#include <algorithm>
#include <chrono>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <map>
#include <mutex>
#include <thread>

#include "cell_interfaces/action/move_to.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;
using MoveTo = cell_interfaces::action::MoveTo;
using Follow = control_msgs::action::FollowJointTrajectory;
using Goal = rclcpp_action::ServerGoalHandle<MoveTo>;

const std::vector<std::string> kJoints{"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                                       "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};

class ArmServer : public rclcpp::Node {
 public:
  ArmServer() : Node("arm_server") {
    group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    // One request at a time. With several threads, a request for the result can overtake the goal
    // that it belongs to, and the client gets "unknown" as its answer.
    requests_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    description_ = create_subscription<std_msgs::msg::String>(
        "/robot_description", rclcpp::QoS(1).transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr m) { model(m->data); });
    joints_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
          std::lock_guard lock(mutex_);
          for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) now_[m->name[i]] = m->position[i];
        });
    controller_ = rclcpp_action::create_client<Follow>(this, "/joint_trajectory_controller/follow_joint_trajectory", group_);
    start_ = create_wall_timer(50ms, [this] { offer_when_ready(); });
  }

 private:
  // Offers the action only when a move can really start. A new process knows no joints, and its
  // simulated clock reads 0 until the first message, so a move would seem to take minutes.
  void offer_when_ready() {
    {
      std::lock_guard lock(mutex_);
      if (chain_.getNrOfJoints() != 6 || now().nanoseconds() == 0) return;
      for (auto& name : kJoints)
        if (!now_.count(name)) return;
    }
    if (!controller_->action_server_is_ready()) return;
    start_->cancel();
    server_ = rclcpp_action::create_server<MoveTo>(
        this, "/arm/move_to",
        [](const rclcpp_action::GoalUUID&, std::shared_ptr<const MoveTo::Goal> g) {
          bool ok = g->speed > 0 && g->speed <= 2 && std::isfinite(g->target.x + g->target.y + g->target.z);
          return ok ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
        },
        [](std::shared_ptr<Goal>) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](std::shared_ptr<Goal> g) { std::thread([this, g] { run(g); }).detach(); },
        rcl_action_server_get_default_options(), requests_);
    RCLCPP_INFO(get_logger(), "ready");
  }

  void model(const std::string& xml) {
    KDL::Tree tree;
    std::lock_guard lock(mutex_);
    if (!kdl_parser::treeFromString(xml, tree) || !tree.getChain("world", "cup", chain_))
      RCLCPP_ERROR(get_logger(), "the robot model can't be used");
  }

  // The nearest joint angles that put the cup there, pointing down.
  bool solve(const geometry_msgs::msg::Point& p, const KDL::JntArray& from, KDL::JntArray& best) {
    KDL::ChainIkSolverPos_LMA ik(chain_);
    KDL::Frame want(KDL::Rotation::RotX(M_PI), KDL::Vector(p.x, p.y, p.z));
    double nearest = 1e9;
    for (double pan : {0.0, 1.57, 3.14, -1.57})
      for (double lift : {-1.0, -1.8})
        for (int same = 0; same < 2; ++same) {
          KDL::JntArray seed(6), out(6);
          if (same) {
            seed = from;
          } else {
            seed(0) = pan, seed(1) = lift, seed(2) = 1.6, seed(3) = -1.57, seed(4) = -1.57, seed(5) = 0;
          }
          if (ik.CartToJnt(seed, want, out) < 0) continue;
          double far = 0;
          for (unsigned i = 0; i < 6; ++i) {
            out(i) = std::remainder(out(i), 2 * M_PI);
            far = std::max(far, std::abs(out(i) - from(i)));
          }
          // Elbow up, so that the arm stays away from the floor.
          if (out(1) > 0 || out(1) < -M_PI || out(2) < 0) continue;
          if (far < nearest) nearest = far, best = out;
        }
    return nearest < 1e9;
  }

  void run(std::shared_ptr<Goal> goal) {
    auto result = std::make_shared<MoveTo::Result>();
    auto end = [&](bool ok, const std::string& why) {
      result->ok = ok, result->why = why;
      if (!rclcpp::ok()) return;
      if (goal->is_canceling()) goal->canceled(result);
      else if (ok) goal->succeed(result);
      else goal->abort(result);
    };
    KDL::JntArray from(6), to(6);
    {
      std::lock_guard lock(mutex_);
      for (unsigned i = 0; i < 6; ++i) from(i) = now_[kJoints[i]];
      if (!solve(goal->get_goal()->target, from, to)) return end(false, "the arm can't reach this point");
    }
    double far = 0;
    for (unsigned i = 0; i < 6; ++i) far = std::max(far, std::abs(to(i) - from(i)));
    double seconds = std::max(0.4, far / goal->get_goal()->speed);
    if (!controller_->wait_for_action_server(3s)) return end(false, "the controller isn't running");

    Follow::Goal f;
    f.trajectory.joint_names = kJoints;
    f.trajectory.points.resize(1);
    for (unsigned i = 0; i < 6; ++i) f.trajectory.points[0].positions.push_back(to(i));
    f.trajectory.points[0].velocities.assign(6, 0.0);
    f.trajectory.points[0].time_from_start = rclcpp::Duration::from_seconds(seconds);
    auto sent = controller_->async_send_goal(f);
    if (sent.wait_for(3s) != std::future_status::ready || !sent.get()) return end(false, "the controller refused");
    auto handle = sent.get();
    auto done = controller_->async_get_result(handle);
    auto start = now();
    while (done.wait_for(50ms) != std::future_status::ready) {
      if (!rclcpp::ok()) return;
      if (goal->is_canceling()) {
        controller_->async_cancel_goal(handle);
        done.wait_for(1s);
        return end(false, "canceled");
      }
      double left = seconds - (now() - start).seconds();
      if (left < -5) {
        controller_->async_cancel_goal(handle);
        return end(false, "the arm didn't arrive");
      }
      auto feedback = std::make_shared<MoveTo::Feedback>();
      feedback->seconds_left = std::max(0.0, left);
      goal->publish_feedback(feedback);
    }
    auto got = done.get();
    bool ok = got.code == rclcpp_action::ResultCode::SUCCEEDED;
    end(ok, ok ? "" : "the controller stopped: " + got.result->error_string);
  }

  std::mutex mutex_;
  KDL::Chain chain_;
  std::map<std::string, double> now_;
  rclcpp::CallbackGroup::SharedPtr group_, requests_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp_action::Client<Follow>::SharedPtr controller_;
  rclcpp_action::Server<MoveTo>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr start_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  auto node = std::make_shared<ArmServer>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
}
