#include <chrono>
#include <memory>
#include <cmath>
#include <random>
#include <string>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"

using namespace std::chrono_literals;

// Fake force sensor for testing without hardware.
//
// Publishes a WrenchStamped on the same topic as raw_meas_to_wrench
// (/force_torque_sensor by default), so every consumer can be tested unchanged.
//
// Simulated profile on Z (after the first subscriber connects):
//   0 .. t_contact            : no contact, noise only
//   t_contact .. t_drop       : contact force + creep  F0 + dF * (1 - exp(-t/tau))
//   > t_drop                  : the peg drops into the hole, force collapses
class MockForceSensor : public rclcpp::Node {
public:
    MockForceSensor() : Node("mock_force_sensor"), rng_(std::random_device{}()) {
        this->declare_parameter<std::string>("topic", "/force_torque_sensor");
        this->declare_parameter<std::string>("frame_id", "axis_6");
        this->declare_parameter<double>("rate", 50.0);              // Hz, like the real sensor
        this->declare_parameter<double>("t_contact", 5.0);          // s
        this->declare_parameter<double>("t_drop", 20.0);            // s
        this->declare_parameter<double>("contact_force", 5.0);      // N
        this->declare_parameter<double>("creep_amplitude", 2.5);    // N
        this->declare_parameter<double>("creep_tau", 3.0);          // s
        this->declare_parameter<double>("residual_force", 0.5);     // N, after the drop
        this->declare_parameter<double>("noise_std", 0.05);         // N (real sensor at rest: 0.02-0.10 N)

        frame_id_ = this->get_parameter("frame_id").as_string();
        t_contact_ = this->get_parameter("t_contact").as_double();
        t_drop_ = this->get_parameter("t_drop").as_double();
        contact_force_ = this->get_parameter("contact_force").as_double();
        creep_amplitude_ = this->get_parameter("creep_amplitude").as_double();
        creep_tau_ = std::max(this->get_parameter("creep_tau").as_double(), 1e-3);
        residual_force_ = this->get_parameter("residual_force").as_double();
        noise_ = std::normal_distribution<double>(
            0.0, std::max(this->get_parameter("noise_std").as_double(), 0.0));

        // Publisher created ONCE (the old version re-created it on every tick
        // and never published the message).
        publisher_ = this->create_publisher<geometry_msgs::msg::WrenchStamped>(
            this->get_parameter("topic").as_string(), 10);

        double rate = std::max(this->get_parameter("rate").as_double(), 1.0);
        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0 / rate),
            std::bind(&MockForceSensor::timer_callback, this));

        RCLCPP_INFO(this->get_logger(), "Mock force sensor on '%s' at %.0f Hz (creep simulation).",
            publisher_->get_topic_name(), rate);
    }

private:
    void timer_callback() {
        // Start the profile only when someone is listening, so the contact
        // phase is not missed while the consumers are still starting.
        if (!started_) {
            if (publisher_->get_subscription_count() == 0) return;
            started_ = true;
            start_time_ = this->now();
            RCLCPP_INFO(this->get_logger(), "Subscriber connected, starting force profile.");
        }

        double t = (this->now() - start_time_).seconds();
        double fz = 0.0;
        if (t >= t_contact_ && t < t_drop_) {
            double tc = t - t_contact_;
            fz = contact_force_ + creep_amplitude_ * (1.0 - std::exp(-tc / creep_tau_));
        } else if (t >= t_drop_) {
            fz = residual_force_;
        }

        geometry_msgs::msg::WrenchStamped msg;
        msg.header.stamp = this->now();
        msg.header.frame_id = frame_id_;
        msg.wrench.force.x = noise_(rng_);
        msg.wrench.force.y = noise_(rng_);
        msg.wrench.force.z = fz + noise_(rng_);
        publisher_->publish(msg);
    }

    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Time start_time_;
    bool started_ = false;

    std::string frame_id_;
    double t_contact_, t_drop_, contact_force_, creep_amplitude_, creep_tau_, residual_force_;
    std::mt19937 rng_;
    std::normal_distribution<double> noise_;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MockForceSensor>());
    rclcpp::shutdown();
    return 0;
}
