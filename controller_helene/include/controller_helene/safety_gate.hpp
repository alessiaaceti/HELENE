// Dead-man safety gate (ROS independent, header only).
//
// Every motion command (Cartesian twist for MoveIt Servo, joint velocities for the velocity
// controller) goes in through onTwist()/onJoint() and comes out of tick() only when ALL of this
// holds, otherwise tick() returns zeros (the node publishes them every cycle, never silence):
//   * the gate is ARMED (it starts LOCKED and is armed only by rearm());
//   * the monitor heartbeat is fresh (a NEW sequence number within heartbeat_timeout) and not TRIP;
//   * the command itself is fresh (younger than command_timeout);
//   * the command is finite and has the expected size.
// Any violation while ARMED latches LOCKED: the gate does not re-open by itself.
// The output is clamped by limits owned by the gate, whatever the producers think their limits are.
//
// All times are seconds of a monotonic clock chosen by the caller.
//
// This is software on the PC: it stops with the PC. It does not replace F2 (firmware watchdog).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace controller_helene
{

struct GateParams
{
  double heartbeat_timeout{0.10};   // s without a NEW heartbeat sequence number
  double command_timeout{0.10};     // s: a producer that goes quiet is a zero command
  double rearm_ok_time{2.0};        // s of continuous OK heartbeat before rearm() is accepted
  double max_linear{0.10};          // m/s, norm of the Cartesian linear velocity
  double max_angular{0.50};         // rad/s, norm of the Cartesian angular velocity
  double max_joint{0.50};           // rad/s, largest absolute joint velocity
  size_t joint_count{6};

  std::string validate() const
  {
    auto pos = [](double v) { return std::isfinite(v) && v > 0.0; };
    if (!pos(heartbeat_timeout)) return "heartbeat_timeout must be > 0";
    if (!pos(command_timeout)) return "command_timeout must be > 0";
    if (!pos(rearm_ok_time)) return "rearm_ok_time must be > 0";
    if (!pos(max_linear)) return "max_linear must be > 0";
    if (!pos(max_angular)) return "max_angular must be > 0";
    if (!pos(max_joint)) return "max_joint must be > 0";
    if (joint_count == 0 || joint_count > 16) return "joint_count must be in 1..16";
    return "";
  }
};

enum class GateState : uint8_t { LOCKED = 0, ARMED = 1 };

inline const char * gateStateName(GateState s) { return s == GateState::ARMED ? "ARMED" : "LOCKED"; }

// Same numbers as helene_msgs/msg/SafetyStatus
constexpr uint8_t kMonitorOk = 0;
constexpr uint8_t kMonitorWarn = 1;
constexpr uint8_t kMonitorTrip = 2;

struct GateOutput
{
  std::array<double, 6> twist{0, 0, 0, 0, 0, 0};   // linear xyz, angular xyz
  std::vector<double> joint;                        // always joint_count values
  bool twist_live{false};                           // false = zeros because of the gate
  bool joint_live{false};
  bool twist_clamped{false};
  bool joint_clamped{false};
  GateState state{GateState::LOCKED};
  std::string reason;                               // why it is LOCKED (empty when ARMED)
};

struct RearmResult
{
  bool ok{false};
  std::string message;
};

class SafetyGateCore
{
public:
  explicit SafetyGateCore(const GateParams & p = GateParams()) : p_(p)
  {
    const std::string err = p.validate();
    if (!err.empty()) throw std::invalid_argument("GateParams: " + err);
    reason_ = "start-up: not armed";
  }

  const GateParams & params() const { return p_; }
  GateState state() const { return state_; }
  const std::string & reason() const { return reason_; }
  uint64_t lockCount() const { return lock_count_; }

  // Heartbeat of the monitor. `seq` must change for the heartbeat to count as alive.
  void onHeartbeat(double t, uint32_t seq, uint8_t monitor_state, const std::string & why = "")
  {
    const bool is_new = !hb_seq_ || *hb_seq_ != seq;
    if (is_new) {
      hb_seq_ = seq;
      hb_t_ = t;
    }
    if (monitor_state == kMonitorTrip) {
      lock("monitor TRIP" + (why.empty() ? std::string() : ": " + why));
      ok_since_.reset();
      return;
    }
    if (!is_new) return;   // a repeated sequence number proves nothing
    if (monitor_state == kMonitorOk) {
      if (!ok_since_) ok_since_ = t;
    } else {
      ok_since_.reset();   // WARN keeps the gate open but does not count towards a rearm
    }
  }

  // Cartesian command: linear xyz then angular xyz.
  void onTwist(double t, const std::array<double, 6> & v, const std::string & frame = "")
  {
    for (double x : v) {
      if (!std::isfinite(x)) {
        lock("non finite twist command");
        twist_.reset();
        return;
      }
    }
    twist_ = v;
    twist_t_ = t;
    if (!frame.empty()) frame_ = frame;
  }

  void onJoint(double t, const std::vector<double> & v)
  {
    if (v.size() != p_.joint_count) {
      lock("joint command with " + std::to_string(v.size()) + " values, expected " +
           std::to_string(p_.joint_count));
      joint_.reset();
      return;
    }
    for (double x : v) {
      if (!std::isfinite(x)) {
        lock("non finite joint command");
        joint_.reset();
        return;
      }
    }
    joint_ = v;
    joint_t_ = t;
  }

  // External reasons to lock (unexpected publisher, operator request, ...)
  void lock(const std::string & why)
  {
    if (state_ == GateState::ARMED) {
      state_ = GateState::LOCKED;
      reason_ = why;
      ++lock_count_;
    }
    // keep the FIRST reason while locked
    twist_.reset();
    joint_.reset();
  }

  RearmResult rearm(double t)
  {
    if (state_ == GateState::ARMED) return {true, "already armed"};
    if (!heartbeatFresh(t)) return {false, "no fresh monitor heartbeat"};
    if (!ok_since_) return {false, "monitor is not reporting OK"};
    const double ok_for = t - *ok_since_;
    if (ok_for < p_.rearm_ok_time) {
      return {false, "monitor OK for only " + num(ok_for) + " s, need " + num(p_.rearm_ok_time) + " s"};
    }
    twist_.reset();   // nothing recorded before the rearm may move the robot
    joint_.reset();
    state_ = GateState::ARMED;
    reason_.clear();
    return {true, "armed"};
  }

  GateOutput tick(double t)
  {
    if (state_ == GateState::ARMED && !heartbeatFresh(t)) {
      lock(hb_t_ ? "monitor heartbeat lost (" + num(t - *hb_t_, 3) + " s)" : "no monitor heartbeat");
    }
    if (!heartbeatFresh(t)) ok_since_.reset();

    GateOutput out;
    out.joint.assign(p_.joint_count, 0.0);
    out.state = state_;
    out.reason = reason_;
    if (state_ != GateState::ARMED) return out;

    if (twist_ && t - twist_t_ <= p_.command_timeout) {
      out.twist = *twist_;
      out.twist_clamped = clampTwist(out.twist);
      out.twist_live = true;
    }
    if (joint_ && t - joint_t_ <= p_.command_timeout) {
      out.joint = *joint_;
      out.joint_clamped = clampJoint(out.joint);
      out.joint_live = true;
    }
    return out;
  }

  const std::string & frame() const { return frame_; }

  // Publishers found on a guarded topic that are not in the allowed set.
  static std::vector<std::string> unexpectedPublishers(const std::set<std::string> & allowed,
                                                       const std::vector<std::string> & found)
  {
    std::vector<std::string> bad;
    for (const auto & n : found) {
      if (!allowed.count(n)) bad.push_back(n);
    }
    return bad;
  }

private:
  static std::string num(double v, int prec = 1)
  {
    char buf[48];
    std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
    return buf;
  }

  bool heartbeatFresh(double t) const { return hb_t_ && (t - *hb_t_) <= p_.heartbeat_timeout; }

  bool clampTwist(std::array<double, 6> & v) const
  {
    bool clamped = false;
    const double nl = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (nl > p_.max_linear) {
      for (int i = 0; i < 3; ++i) v[i] *= p_.max_linear / nl;
      clamped = true;
    }
    const double na = std::sqrt(v[3] * v[3] + v[4] * v[4] + v[5] * v[5]);
    if (na > p_.max_angular) {
      for (int i = 3; i < 6; ++i) v[i] *= p_.max_angular / na;
      clamped = true;
    }
    return clamped;
  }

  bool clampJoint(std::vector<double> & v) const
  {
    double m = 0.0;
    for (double x : v) m = std::max(m, std::fabs(x));
    if (m <= p_.max_joint) return false;
    for (double & x : v) x *= p_.max_joint / m;   // same direction, largest joint at the limit
    return true;
  }

  GateParams p_;
  GateState state_{GateState::LOCKED};
  std::string reason_;
  uint64_t lock_count_{0};
  std::optional<uint32_t> hb_seq_;
  std::optional<double> hb_t_;
  std::optional<double> ok_since_;
  std::optional<std::array<double, 6>> twist_;
  double twist_t_{0.0};
  std::optional<std::vector<double>> joint_;
  double joint_t_{0.0};
  std::string frame_{"base_link"};
};

}  // namespace controller_helene
