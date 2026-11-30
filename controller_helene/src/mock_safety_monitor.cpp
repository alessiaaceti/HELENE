// MOCK of the force sensor monitor, for tests and simulation ONLY (F4 is not implemented yet).
// It publishes a SafetyStatus heartbeat; it looks at no sensor, so it protects nothing.
// Never launch it with the real robot: it would arm the gate without any real check.
//   ~/trip   -> state TRIP, ~/clear -> OK, ~/warn -> WARN
//   ~/freeze -> keep publishing but with a frozen sequence number (a stuck monitor)
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "helene_msgs/msg/safety_status.hpp"

class MockSafetyMonitor : public rclcpp::Node
{
public:
  MockSafetyMonitor() : Node("mock_safety_monitor")
  {
    const double rate = declare_parameter<double>("rate", 50.0);
    const auto topic = declare_parameter<std::string>("heartbeat_topic", "/helene/force_monitor/ok");
    pub_ = create_publisher<helene_msgs::msg::SafetyStatus>(topic, 10);
    auto svc = [this](const std::string & name, std::function<void()> f) {
      return create_service<std_srvs::srv::Trigger>(
        name, [f](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                  std::shared_ptr<std_srvs::srv::Trigger::Response> r) { f(); r->success = true; });
    };
    srv_.push_back(svc("~/trip", [this]() { state_ = helene_msgs::msg::SafetyStatus::STATE_TRIP; reason_ = "mock trip"; }));
    srv_.push_back(svc("~/clear", [this]() { state_ = helene_msgs::msg::SafetyStatus::STATE_OK; reason_.clear(); }));
    srv_.push_back(svc("~/warn", [this]() { state_ = helene_msgs::msg::SafetyStatus::STATE_WARN; reason_ = "mock warn"; }));
    srv_.push_back(svc("~/freeze", [this]() { frozen_ = true; }));
    srv_.push_back(svc("~/unfreeze", [this]() { frozen_ = false; }));
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]() {
      helene_msgs::msg::SafetyStatus m;
      m.stamp = now();
      if (!frozen_) ++seq_;
      m.seq = seq_;
      m.state = state_;
      m.reason = reason_;
      pub_->publish(m);
    });
    RCLCPP_WARN(get_logger(), "MOCK safety monitor running: it checks NOTHING. Simulation and tests only.");
  }

private:
  rclcpp::Publisher<helene_msgs::msg::SafetyStatus>::SharedPtr pub_;
  std::vector<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr> srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  uint32_t seq_{0};
  uint8_t state_{helene_msgs::msg::SafetyStatus::STATE_OK};
  std::string reason_;
  bool frozen_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MockSafetyMonitor>());
  rclcpp::shutdown();
  return 0;
}
