// safety_gate: the only node allowed to publish on the final command topics.
//
//   /helene/cmd_twist_raw  (TwistStamped)       -> /servo_node/delta_twist_cmds     (to MoveIt Servo)
//   /helene/cmd_joint_raw  (Float64MultiArray)  -> /helene_velocity_controller/commands
//   /helene/force_monitor/ok (SafetyStatus)     heartbeat of the force sensor monitor
//
// Both outputs are published EVERY cycle (default 100 Hz): the command when the gate is armed and
// everything is fresh, zeros otherwise. Silence is never the way to stop: the velocity controller
// keeps the last value it received. Logic in controller_helene/safety_gate.hpp (unit tested).
//
// A guard also checks the publishers actually present on the final topics: anything that is not
// in the allowed list locks the gate. That is a detector, not an access control (needs SROS2).
#include <chrono>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <mutex>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "helene_msgs/msg/safety_status.hpp"

#include "controller_helene/safety_gate.hpp"

using namespace controller_helene;
using namespace std::chrono_literals;

class SafetyGateNode : public rclcpp::Node
{
public:
  SafetyGateNode() : Node("safety_gate")
  {
    GateParams p;
    p.heartbeat_timeout = declare_parameter<double>("heartbeat_timeout", p.heartbeat_timeout);
    p.command_timeout = declare_parameter<double>("command_timeout", p.command_timeout);
    p.rearm_ok_time = declare_parameter<double>("rearm_ok_time", p.rearm_ok_time);
    p.max_linear = declare_parameter<double>("max_linear", p.max_linear);
    p.max_angular = declare_parameter<double>("max_angular", p.max_angular);
    p.max_joint = declare_parameter<double>("max_joint", p.max_joint);
    p.joint_count = static_cast<size_t>(declare_parameter<int>("joint_count", static_cast<int>(p.joint_count)));
    const std::string bad = p.validate();
    if (!bad.empty()) {
      RCLCPP_FATAL(get_logger(), "invalid gate parameters: %s", bad.c_str());
      throw std::invalid_argument(bad);
    }
    core_ = std::make_unique<SafetyGateCore>(p);

    const auto hb_topic = declare_parameter<std::string>("heartbeat_topic", "/helene/force_monitor/ok");
    const auto twist_in = declare_parameter<std::string>("twist_in_topic", "/helene/cmd_twist_raw");
    const auto joint_in = declare_parameter<std::string>("joint_in_topic", "/helene/cmd_joint_raw");
    twist_out_topic_ = declare_parameter<std::string>("twist_out_topic", "/servo_node/delta_twist_cmds");
    joint_out_topic_ = declare_parameter<std::string>("joint_out_topic", "/helene_velocity_controller/commands");
    default_frame_ = declare_parameter<std::string>("command_frame", "base_link");
    const double rate = declare_parameter<double>("rate", 100.0);
    const double guard_period = declare_parameter<double>("guard_period", 0.5);

    // guard: parallel arrays, allowed[i] = comma separated node names allowed to publish guard_topics[i]
    guard_topics_ = declare_parameter<std::vector<std::string>>(
      "guard_topics", {twist_out_topic_, joint_out_topic_});
    guard_allowed_ = declare_parameter<std::vector<std::string>>("guard_allowed", {"safety_gate", "safety_gate"});
    if (guard_topics_.size() != guard_allowed_.size()) {
      RCLCPP_FATAL(get_logger(), "guard_topics and guard_allowed must have the same length");
      throw std::invalid_argument("guard arrays");
    }

    twist_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(twist_out_topic_, 10);
    joint_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(joint_out_topic_, 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("~/status", 10);
    // Liveness for the hardware interface (F2a): the counter moves only when this tick runs
    alive_pub_ = create_publisher<std_msgs::msg::UInt32>("/helene/gate_alive", 10);

    hb_sub_ = create_subscription<helene_msgs::msg::SafetyStatus>(
      hb_topic, 10, [this](helene_msgs::msg::SafetyStatus::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mu_);
        core_->onHeartbeat(nowS(), m->seq, m->state, m->reason);
      });
    twist_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      twist_in, 10, [this](geometry_msgs::msg::TwistStamped::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mu_);
        core_->onTwist(nowS(), {m->twist.linear.x, m->twist.linear.y, m->twist.linear.z,
                                m->twist.angular.x, m->twist.angular.y, m->twist.angular.z},
                       m->header.frame_id);
      });
    joint_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      joint_in, 10, [this](std_msgs::msg::Float64MultiArray::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mu_);
        core_->onJoint(nowS(), m->data);
      });

    rearm_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/rearm", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        std::lock_guard<std::mutex> lk(mu_);
        const auto r = core_->rearm(nowS());
        res->success = r.ok;
        res->message = r.message;
        RCLCPP_INFO(get_logger(), "rearm: %s (%s)", r.ok ? "armed" : "refused", r.message.c_str());
      });
    lock_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/lock", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                       std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        std::lock_guard<std::mutex> lk(mu_);
        core_->lock("locked by operator");
        res->success = true;
        res->message = "locked";
      });

    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]() { tick(); });
    if (guard_period > 0.0) {
      guard_timer_ = create_wall_timer(std::chrono::duration<double>(guard_period), [this]() { guard(); });
    }
    RCLCPP_INFO(get_logger(),
      "safety_gate started LOCKED: %s -> %s and %s -> %s. Arm with ~/rearm once the monitor heartbeat "
      "has been OK for %.1f s.", twist_in.c_str(), twist_out_topic_.c_str(), joint_in.c_str(),
      joint_out_topic_.c_str(), p.rearm_ok_time);
  }

  // Best effort on shutdown: leave zeros behind (the velocity controller keeps the last value)
  void publishZerosNow()
  {
    std::lock_guard<std::mutex> lk(mu_);
    for (int i = 0; i < 3; ++i) publishZeros();
    std::this_thread::sleep_for(30ms);   // let the middleware put them on the wire before exiting
  }

private:
  double nowS() const
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void publishZeros()
  {
    geometry_msgs::msg::TwistStamped t;
    t.header.stamp = now();
    t.header.frame_id = core_->frame().empty() ? default_frame_ : core_->frame();
    twist_pub_->publish(t);
    std_msgs::msg::Float64MultiArray j;
    j.data.assign(core_->params().joint_count, 0.0);
    joint_pub_->publish(j);
  }

  void tick()
  {
    std::lock_guard<std::mutex> lk(mu_);
    const GateOutput o = core_->tick(nowS());
    geometry_msgs::msg::TwistStamped t;
    t.header.stamp = now();   // MoveIt Servo judges staleness by this stamp
    t.header.frame_id = core_->frame().empty() ? default_frame_ : core_->frame();
    t.twist.linear.x = o.twist[0];
    t.twist.linear.y = o.twist[1];
    t.twist.linear.z = o.twist[2];
    t.twist.angular.x = o.twist[3];
    t.twist.angular.y = o.twist[4];
    t.twist.angular.z = o.twist[5];
    twist_pub_->publish(t);
    std_msgs::msg::Float64MultiArray j;
    j.data = o.joint;
    joint_pub_->publish(j);
    std_msgs::msg::UInt32 alive;
    alive.data = ++alive_seq_;
    alive_pub_->publish(alive);

    if (o.state != last_state_) {
      RCLCPP_WARN(get_logger(), "gate %s -> %s %s", gateStateName(last_state_), gateStateName(o.state),
                  o.reason.c_str());
      last_state_ = o.state;
    }
    if (++status_div_ >= 10) {
      status_div_ = 0;
      std_msgs::msg::String s;
      s.data = std::string(gateStateName(o.state)) + (o.reason.empty() ? "" : ": " + o.reason) +
               (o.twist_clamped || o.joint_clamped ? " [clamping]" : "");
      status_pub_->publish(s);
    }
  }

  void guard()
  {
    for (size_t i = 0; i < guard_topics_.size(); ++i) {
      std::set<std::string> allowed;
      std::stringstream ss(guard_allowed_[i]);
      for (std::string n; std::getline(ss, n, ',');) {
        if (!n.empty()) allowed.insert(n);
      }
      std::vector<std::string> found;
      for (const auto & e : get_publishers_info_by_topic(guard_topics_[i])) found.push_back(e.node_name());
      const auto extra = SafetyGateCore::unexpectedPublishers(allowed, found);
      if (!extra.empty()) {
        std::lock_guard<std::mutex> lk(mu_);
        core_->lock("unexpected publisher '" + extra.front() + "' on " + guard_topics_[i]);
      }
    }
  }

  std::mutex mu_;
  std::unique_ptr<SafetyGateCore> core_;
  std::string twist_out_topic_, joint_out_topic_, default_frame_;
  std::vector<std::string> guard_topics_, guard_allowed_;
  GateState last_state_{GateState::LOCKED};
  int status_div_{0};
  uint32_t alive_seq_{0};
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr alive_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr joint_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<helene_msgs::msg::SafetyStatus>::SharedPtr hb_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr joint_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr rearm_srv_, lock_srv_;
  rclcpp::TimerBase::SharedPtr timer_, guard_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SafetyGateNode>();
  // BEFORE the context is shut down, otherwise the publishers are already invalid
  rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback(
    [node]() { node->publishZerosNow(); });
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
