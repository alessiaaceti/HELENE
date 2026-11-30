#include "helene_hardware_interface.hpp"
#include <algorithm> // Required for std::clamp
#include <limits>
#include <chrono>
#include <cmath>
#include <vector>
#include <string>

#include "pluginlib/class_list_macros.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float32.hpp"

namespace controller_helene 
{
namespace
{
constexpr int kLostZeros = 3;     // zero messages sent when the gate is lost, before going silent
constexpr int kResumeZeros = 5;   // cycles of forced zero after the gate comes back
}

hardware_interface::CallbackReturn HeleneHardwareInterface::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Initialize internal state vectors and command buffers
  hw_states_position_.assign(6, 0.0);
  hw_states_velocity_.assign(6, 0.0);
  hw_commands_velocity_.assign(6, 0.0);
  hw_sensor_states_.fill(0.0);

  // Load velocity limits safely from URDF with fallback defaults
  max_velocity_.assign(6, 2.0); // Conservative default fallback (2.0 rad/s)
  for (size_t i = 0; i < info_.joints.size() && i < 6; i++) {
    auto it = info_.joints[i].parameters.find("max_velocity");
    if (it != info_.joints[i].parameters.end()) {
      try {
        max_velocity_[i] = std::stod(it->second);
      } catch (const std::exception & e) {
        RCLCPP_WARN(rclcpp::get_logger("HeleneHardwareInterface"),
          "Joint %s: invalid max_velocity string (%s), using fallback %.2f",
          info_.joints[i].name.c_str(), it->second.c_str(), max_velocity_[i]);
      }
    } else {
      RCLCPP_WARN(rclcpp::get_logger("HeleneHardwareInterface"),
        "Joint %s: max_velocity not defined in URDF/ros2_control tag, using fallback %.2f",
        info_.joints[i].name.c_str(), max_velocity_[i]);
    }
  }

  // F2a: gate liveness. Optional hardware parameter from the URDF (see hw_description).
  {
    auto it = info_.hardware_parameters.find("gate_alive_timeout");
    if (it != info_.hardware_parameters.end()) {
      try {
        gate_alive_timeout_ = std::stod(it->second);
      } catch (const std::exception &) {
        RCLCPP_ERROR(rclcpp::get_logger("HeleneHardwareInterface"),
          "invalid gate_alive_timeout '%s'", it->second.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
    if (!std::isfinite(gate_alive_timeout_)) {
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (gate_alive_timeout_ <= 0.0) {
      RCLCPP_WARN(rclcpp::get_logger("HeleneHardwareInterface"),
        "gate_alive_timeout disabled: a dead safety gate will NOT stop the command stream");
    }
  }

  // Instantiate background node for asynchronous ROS 2 topic communications
  node_ = std::make_shared<rclcpp::Node>("helene_hw_internal_node");

  // Publisher: Stream joint command profiles directly down to the micro-ROS agent link
  array_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>("helene_trajectory_controller/joint_commands", 10);
    
  // Unified Subscriber: Intercept real-time telemetry array streamed by the ESP32 firmware
  sub_joint_states_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "esp_joint_states", 10,
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
      if (msg->velocity.size() < 6 || msg->position.size() < 6) return;
      
      for (size_t i = 0; i < 6; i++) {
        this->hw_states_position_[i] = msg->position[i];
        this->hw_states_velocity_[i] = msg->velocity[i];
      }

      this->last_telemetry_stamp_ = this->node_->get_clock()->now();
      this->telemetry_stale_ = false;
      this->initial_state_received_ = true;
    });

  // The counter of the safety gate: only a CHANGE counts as life.
  sub_gate_alive_ = node_->create_subscription<std_msgs::msg::UInt32>(
    "/helene/gate_alive", 10,
    [this](const std_msgs::msg::UInt32::SharedPtr msg) {
      if (!this->gate_seq_ || *this->gate_seq_ != msg->data) {
        this->gate_seq_ = msg->data;
        this->gate_change_ = std::chrono::steady_clock::now();
      }
    });

  // Subscriber 3: Force-Torque sensor telemetry processing
  sub_meas_ = node_->create_subscription<std_msgs::msg::Float32>(
    "raw_meas", 10,
    [this](const std_msgs::msg::Float32::SharedPtr msg) {
      this->hw_sensor_states_[2] = msg->data; 
    });

  RCLCPP_INFO(rclcpp::get_logger("HeleneHardwareInterface"), "Waiting for initial telemetry from ESP32 (60s timeout for homing sequence)...");
  
  // Wait for initial telemetry frame (60s timeout to allow ESP32 homing)
  auto start_time = std::chrono::steady_clock::now();
  while (!initial_state_received_ && rclcpp::ok()) {
    rclcpp::spin_some(node_);
    
    auto current_time = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::seconds>(current_time - start_time).count() > 60) {
      RCLCPP_ERROR(rclcpp::get_logger("HeleneHardwareInterface"), "Timeout (60s): No telemetry data received from ESP32.");
      return hardware_interface::CallbackReturn::ERROR;
    }
    
    rclcpp::sleep_for(std::chrono::milliseconds(10));
  }

  last_telemetry_stamp_ = node_->get_clock()->now();
  
  RCLCPP_INFO(rclcpp::get_logger("HeleneHardwareInterface"), "Telemetry received! Hardware interface initialization completed.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn HeleneHardwareInterface::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Reset watchdog timestamp on activation to prevent immediate false positive timeouts
  last_telemetry_stamp_ = node_->get_clock()->now();
  telemetry_stale_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> HeleneHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_states_position_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_states_velocity_[i]));
  }
  
  const std::string sensor_name = "tcp_force_torque_sensor";
  std::vector<std::string> axes = {"force.x", "force.y", "force.z", "torque.x", "torque.y", "torque.z"};
  for (size_t i = 0; i < axes.size(); ++i) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(sensor_name, axes[i], &hw_sensor_states_[i]));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> HeleneHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++) {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_velocity_[i]));
  }
  return command_interfaces;
}

hardware_interface::return_type HeleneHardwareInterface::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  rclcpp::spin_some(node_);

  // Telemetry watchdog: 1.0s tolerance to absorb micro-ROS serial latency jitter
  auto age = node_->get_clock()->now() - last_telemetry_stamp_;
  if (age > telemetry_timeout_) {
    telemetry_stale_ = true;
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("HeleneHardwareInterface"),
      *node_->get_clock(), 1000,
      "ESP32 telemetry delayed (%.3fs), zeroing output commands for safety", age.seconds());
    // Return OK while flagging telemetry_stale_ to prevent crashing ros2_control_node
    return hardware_interface::return_type::OK;
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type HeleneHardwareInterface::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // F2a. Never renew the stream from a command whose producer chain is dead: the velocity
  // controller holds the last value forever and this function would republish it at 100 Hz,
  // feeding the firmware watchdog.
  if (gate_alive_timeout_ > 0.0) {
    const double age = gate_seq_
      ? std::chrono::duration<double>(std::chrono::steady_clock::now() - gate_change_).count()
      : std::numeric_limits<double>::infinity();
    const bool gate_ok = age <= gate_alive_timeout_;
    if (!gate_ok) {
      gate_was_ok_ = false;
      resume_zero_left_ = kResumeZeros;
      if (!gate_lost_logged_) {
        gate_lost_logged_ = true;
        RCLCPP_ERROR(rclcpp::get_logger("HeleneHardwareInterface"),
          "safety gate not alive (%s): zero burst, then NO more commands (firmware watchdog will stop the motors)",
          gate_seq_ ? "counter frozen" : "never seen");
      }
      if (zero_burst_left_ > 0) {
        --zero_burst_left_;
        auto zero_msg = sensor_msgs::msg::JointState();
        zero_msg.header.stamp = node_->get_clock()->now();
        zero_msg.velocity.assign(6, 0.0);
        array_pub_->publish(zero_msg);
      }
      return hardware_interface::return_type::OK;
    }
    if (!gate_was_ok_) {
      gate_was_ok_ = true;
      gate_lost_logged_ = false;
      RCLCPP_WARN(rclcpp::get_logger("HeleneHardwareInterface"), "safety gate alive again");
    }
    zero_burst_left_ = kLostZeros;
  }
  const bool resume_zero = resume_zero_left_ > 0;
  if (resume_zero) --resume_zero_left_;

  auto command_msg = sensor_msgs::msg::JointState();
  command_msg.header.stamp = node_->get_clock()->now();
  command_msg.velocity.resize(6);

  for (size_t i = 0; i < 6; i++) {
    double v = resume_zero ? 0.0 : hw_commands_velocity_[i];   // right after a gate loss the held command is stale

    // If telemetry is stale, send zero velocity safely without killing the controller
    if (telemetry_stale_) {
      v = 0.0;
    } else {
      // Check for non-finite values (NaN/Inf) and clamp within hardware bounds
      if (!std::isfinite(v)) {
        RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("HeleneHardwareInterface"),
          *node_->get_clock(), 1000, "Non-finite command (NaN/Inf) detected on joint %zu, zeroed out", i);
        v = 0.0;
      }
      v = std::clamp(v, -max_velocity_[i], max_velocity_[i]);
    }

    command_msg.velocity[i] = v;
  }
  
  array_pub_->publish(command_msg);
  return hardware_interface::return_type::OK;
}

} // namespace controller_helene

PLUGINLIB_EXPORT_CLASS(controller_helene::HeleneHardwareInterface, hardware_interface::SystemInterface)