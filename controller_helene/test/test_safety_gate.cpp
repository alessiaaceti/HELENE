// Unit tests of the dead-man gate logic (no ROS, fake clock).
#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <limits>

#include "controller_helene/safety_gate.hpp"

using namespace controller_helene;

namespace
{
constexpr std::array<double, 6> kZero{0, 0, 0, 0, 0, 0};

// Drives the core like the node: heartbeats and commands at 100 Hz, tick every 10 ms.
struct Rig
{
  explicit Rig(GateParams p = GateParams()) : g(p) {}
  SafetyGateCore g;
  double t{100.0};
  uint32_t seq{0};
  uint8_t mon{kMonitorOk};
  bool hb{true};
  bool send_twist{false}, send_joint{false};
  std::array<double, 6> twist{0, 0, 0, 0, 0, 0};
  std::vector<double> joint{0, 0, 0, 0, 0, 0};
  GateOutput last;

  void run(double dur)
  {
    const double end = t + dur;
    while (t < end - 1e-9) {
      if (hb) g.onHeartbeat(t, ++seq, mon);
      if (send_twist) g.onTwist(t, twist, "base_link");
      if (send_joint) g.onJoint(t, joint);
      last = g.tick(t);
      t += 0.01;
    }
  }
  // arm with a healthy monitor
  void arm()
  {
    run(2.1);
    ASSERT_TRUE(g.rearm(t).ok);
  }
};

bool allZero(const GateOutput & o)
{
  for (double x : o.twist) {
    if (x != 0.0) return false;
  }
  for (double x : o.joint) {
    if (x != 0.0) return false;
  }
  return !o.twist_live && !o.joint_live;
}
}  // namespace

TEST(Gate, StartsLockedAndOutputsZeroWhateverComesIn)
{
  Rig r;
  r.send_twist = r.send_joint = true;
  r.twist = {0.05, 0, 0, 0, 0, 0};
  r.joint = {0.3, 0, 0, 0, 0, 0};
  r.run(1.0);
  EXPECT_EQ(r.last.state, GateState::LOCKED);
  EXPECT_TRUE(allZero(r.last));
  EXPECT_EQ(r.last.joint.size(), 6u);
}

TEST(Gate, RearmNeedsAHeartbeatThatHasBeenOkLongEnough)
{
  Rig a;
  EXPECT_FALSE(a.g.rearm(a.t).ok);              // nothing received
  a.run(1.0);
  const auto early = a.g.rearm(a.t);
  EXPECT_FALSE(early.ok) << early.message;      // only 1 s of OK
  a.run(1.2);
  EXPECT_TRUE(a.g.rearm(a.t).ok);
  EXPECT_EQ(a.g.state(), GateState::ARMED);

  Rig b;
  b.hb = false;                                  // monitor silent
  b.run(3.0);
  EXPECT_FALSE(b.g.rearm(b.t).ok);

  Rig c;
  c.mon = kMonitorWarn;                          // WARN never counts towards a rearm
  c.run(5.0);
  EXPECT_FALSE(c.g.rearm(c.t).ok);
}

TEST(Gate, RearmIsRefusedWhenTheHeartbeatWentStaleEvenWithoutATickInBetween)
{
  Rig r;
  r.run(3.0);                                   // 3 s of healthy heartbeat
  EXPECT_FALSE(r.g.rearm(r.t + 0.5).ok);        // ... but nothing for the last 0.5 s
}

TEST(Gate, AWarnHeartbeatBreaksTheOkRunNeededForARearm)
{
  Rig r;
  r.run(3.0);
  r.g.onHeartbeat(r.t, ++r.seq, kMonitorWarn);
  EXPECT_FALSE(r.g.rearm(r.t).ok);
}

TEST(Gate, CommandsRecordedBeforeTheRearmAreForgotten)
{
  Rig r;
  r.send_twist = true;
  r.twist = {0.05, 0, 0, 0, 0, 0};
  r.run(2.1);
  r.send_twist = false;                          // producer stops exactly now
  ASSERT_TRUE(r.g.rearm(r.t).ok);
  const GateOutput o = r.g.tick(r.t);
  EXPECT_TRUE(allZero(o));
}

TEST(Gate, ArmedForwardsFreshCommands)
{
  Rig r;
  r.arm();
  r.send_twist = r.send_joint = true;
  r.twist = {0.03, -0.02, 0.01, 0.0, 0.1, 0.0};
  r.joint = {0.1, -0.2, 0.0, 0.0, 0.05, 0.0};
  r.run(0.1);
  EXPECT_EQ(r.last.state, GateState::ARMED);
  EXPECT_TRUE(r.last.twist_live);
  EXPECT_TRUE(r.last.joint_live);
  EXPECT_EQ(r.last.twist, r.twist);
  EXPECT_EQ(r.last.joint, r.joint);
  EXPECT_FALSE(r.last.twist_clamped);
}

TEST(Gate, ClampsAreOwnedByTheGateAndKeepTheDirection)
{
  Rig r;
  r.arm();
  r.send_twist = r.send_joint = true;
  r.twist = {3.0, 4.0, 0.0, 0.0, 6.0, 8.0};      // |lin| = 5 m/s, |ang| = 10 rad/s
  r.joint = {4.0, -2.0, 0, 0, 0, 1.0};
  r.run(0.05);
  const auto & o = r.last;
  ASSERT_TRUE(o.twist_live);
  EXPECT_TRUE(o.twist_clamped);
  EXPECT_NEAR(std::hypot(o.twist[0], o.twist[1], o.twist[2]), 0.10, 1e-12);
  EXPECT_NEAR(std::hypot(o.twist[3], o.twist[4], o.twist[5]), 0.50, 1e-12);
  EXPECT_NEAR(o.twist[1] / o.twist[0], 4.0 / 3.0, 1e-9);   // direction kept
  EXPECT_TRUE(o.joint_clamped);
  EXPECT_NEAR(o.joint[0], 0.5, 1e-12);                       // largest joint at the limit
  EXPECT_NEAR(o.joint[1], -0.25, 1e-12);
  EXPECT_NEAR(o.joint[5], 0.125, 1e-12);
}

TEST(Gate, JustUnderTheLimitIsNotTouched)
{
  Rig r;
  r.arm();
  r.send_joint = true;
  r.joint = {0.5, -0.5, 0, 0, 0, 0};
  r.run(0.05);
  EXPECT_FALSE(r.last.joint_clamped);
  EXPECT_EQ(r.last.joint, r.joint);
}

TEST(Gate, AProducerThatGoesQuietBecomesZeroWithinTheTimeoutButStaysArmed)
{
  Rig r;
  r.arm();
  r.send_twist = r.send_joint = true;
  r.twist = {0.05, 0, 0, 0, 0, 0};
  r.joint = {0.2, 0, 0, 0, 0, 0};
  r.run(0.2);
  ASSERT_TRUE(r.last.twist_live);
  r.send_twist = r.send_joint = false;
  const double t_quiet = r.t - 0.01;             // time of the last command
  double t_zero = -1;
  for (int i = 0; i < 50 && t_zero < 0; ++i) {
    r.run(0.01);
    if (!r.last.twist_live && !r.last.joint_live) t_zero = r.t - 0.01;
  }
  ASSERT_GT(t_zero, 0);
  EXPECT_LE(t_zero - t_quiet, 0.12);             // command_timeout 0.1 + one tick
  EXPECT_GE(t_zero - t_quiet, 0.10);
  EXPECT_EQ(r.last.state, GateState::ARMED);     // a quiet producer is not a fault
  r.send_twist = true;                           // and it can resume by itself
  r.run(0.05);
  EXPECT_TRUE(r.last.twist_live);
}

TEST(Gate, TwistAndJointAreIndependent)
{
  Rig r;
  r.arm();
  r.send_twist = true;
  r.twist = {0.02, 0, 0, 0, 0, 0};
  r.run(0.3);
  EXPECT_TRUE(r.last.twist_live);
  EXPECT_FALSE(r.last.joint_live);
  for (double x : r.last.joint) EXPECT_EQ(x, 0.0);
}

TEST(Gate, LostHeartbeatLocksAndDoesNotReopenByItself)
{
  Rig r;
  r.arm();
  r.send_twist = r.send_joint = true;
  r.twist = {0.05, 0, 0, 0, 0, 0};
  r.joint = {0.2, 0, 0, 0, 0, 0};
  r.run(0.2);
  ASSERT_TRUE(r.last.twist_live);
  r.hb = false;                                  // the monitor dies
  const double t_dead = r.t - 0.01;
  double t_zero = -1;
  for (int i = 0; i < 50 && t_zero < 0; ++i) {
    r.run(0.01);
    if (allZero(r.last)) t_zero = r.t - 0.01;
  }
  ASSERT_GT(t_zero, 0);
  EXPECT_LE(t_zero - t_dead, 0.12);
  EXPECT_EQ(r.g.state(), GateState::LOCKED);
  EXPECT_NE(r.g.reason().find("heartbeat"), std::string::npos);
  r.hb = true;                                   // monitor comes back, producers still talking
  r.run(5.0);
  EXPECT_EQ(r.g.state(), GateState::LOCKED);     // latched
  EXPECT_TRUE(allZero(r.last));
  ASSERT_TRUE(r.g.rearm(r.t).ok);                // only an explicit rearm re-opens it
  r.run(0.05);
  EXPECT_TRUE(r.last.twist_live);
}

TEST(Gate, AHeartbeatWithAFrozenSequenceCountsAsDead)
{
  Rig r;
  r.arm();
  r.send_twist = true;
  r.twist = {0.05, 0, 0, 0, 0, 0};
  r.run(0.1);
  ASSERT_TRUE(r.last.twist_live);
  // the monitor keeps publishing but the sequence number does not move
  const double t0 = r.t;
  while (r.t < t0 + 0.5) {
    r.g.onHeartbeat(r.t, r.seq, kMonitorOk);
    r.g.onTwist(r.t, r.twist);
    r.last = r.g.tick(r.t);
    r.t += 0.01;
  }
  EXPECT_EQ(r.g.state(), GateState::LOCKED);
  EXPECT_TRUE(allZero(r.last));
}

TEST(Gate, MonitorTripLocksImmediately)
{
  Rig r;
  r.arm();
  r.send_twist = true;
  r.twist = {0.05, 0, 0, 0, 0, 0};
  r.run(0.1);
  ASSERT_TRUE(r.last.twist_live);
  r.g.onHeartbeat(r.t, ++r.seq, kMonitorTrip, "frozen vector");
  const GateOutput o = r.g.tick(r.t);
  EXPECT_EQ(o.state, GateState::LOCKED);
  EXPECT_TRUE(allZero(o));
  EXPECT_NE(r.g.reason().find("frozen vector"), std::string::npos);
  // a TRIP that keeps being repeated (same sequence) still keeps it locked
  r.g.onHeartbeat(r.t, r.seq, kMonitorTrip);
  EXPECT_EQ(r.g.state(), GateState::LOCKED);
}

TEST(Gate, AfterATripRearmWaitsForAFreshTwoSecondsOfOk)
{
  Rig r;
  r.arm();
  r.g.onHeartbeat(r.t, ++r.seq, kMonitorTrip);
  r.mon = kMonitorOk;
  r.run(1.0);
  EXPECT_FALSE(r.g.rearm(r.t).ok);
  r.run(1.2);
  EXPECT_TRUE(r.g.rearm(r.t).ok);
}

TEST(Gate, WarnKeepsForwardingButDoesNotPrepareARearm)
{
  Rig r;
  r.arm();
  r.send_twist = true;
  r.twist = {0.05, 0, 0, 0, 0, 0};
  r.mon = kMonitorWarn;
  r.run(0.5);
  EXPECT_EQ(r.g.state(), GateState::ARMED);
  EXPECT_TRUE(r.last.twist_live);
}

TEST(Gate, NonFiniteOrMalformedCommandsLock)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  {
    Rig r;
    r.arm();
    r.g.onTwist(r.t, {0, nan, 0, 0, 0, 0});
    EXPECT_EQ(r.g.state(), GateState::LOCKED);
    EXPECT_TRUE(allZero(r.g.tick(r.t)));
  }
  {
    Rig r;
    r.arm();
    r.g.onTwist(r.t, {std::numeric_limits<double>::infinity(), 0, 0, 0, 0, 0});
    EXPECT_EQ(r.g.state(), GateState::LOCKED);
  }
  {
    Rig r;
    r.arm();
    r.g.onJoint(r.t, {0, 0, nan, 0, 0, 0});
    EXPECT_EQ(r.g.state(), GateState::LOCKED);
  }
  {
    Rig r;
    r.arm();
    r.g.onJoint(r.t, {0.1, 0.1, 0.1});   // 3 values, 6 expected
    EXPECT_EQ(r.g.state(), GateState::LOCKED);
    EXPECT_NE(r.g.reason().find("expected 6"), std::string::npos);
  }
}

TEST(Gate, ExternalLockAndTheFirstReasonIsKept)
{
  Rig r;
  r.arm();
  r.g.lock("unexpected publisher 'x' on /servo_node/delta_twist_cmds");
  r.g.lock("second reason");
  EXPECT_EQ(r.g.state(), GateState::LOCKED);
  EXPECT_NE(r.g.reason().find("unexpected publisher"), std::string::npos);
  EXPECT_EQ(r.g.lockCount(), 1u);
}

TEST(Gate, LockedGateIgnoresCommandsEvenIfTheyAreStillComing)
{
  Rig r;
  r.arm();
  r.send_twist = r.send_joint = true;
  r.twist = {0.05, 0, 0, 0, 0, 0};
  r.joint = {0.2, 0, 0, 0, 0, 0};
  r.run(0.1);
  r.g.lock("test");
  r.run(1.0);
  EXPECT_TRUE(allZero(r.last));
}

TEST(Gate, OutputsAreAlwaysFullSizeZerosNeverEmpty)
{
  Rig r;
  const GateOutput o = r.g.tick(r.t);
  EXPECT_EQ(o.joint.size(), 6u);
  EXPECT_EQ(o.twist, kZero);
}

TEST(Gate, PublisherGuardFlagsAnythingNotAllowed)
{
  const std::set<std::string> allowed{"safety_gate"};
  EXPECT_TRUE(SafetyGateCore::unexpectedPublishers(allowed, {"safety_gate"}).empty());
  EXPECT_TRUE(SafetyGateCore::unexpectedPublishers(allowed, {}).empty());
  const auto bad = SafetyGateCore::unexpectedPublishers(allowed, {"safety_gate", "esp32_command_bridge", "_ros2cli_123"});
  ASSERT_EQ(bad.size(), 2u);
  EXPECT_EQ(bad[0], "esp32_command_bridge");
}

TEST(Gate, ParameterValidation)
{
  EXPECT_EQ(GateParams().validate(), "");
  auto bad = [](std::function<void(GateParams &)> f) {
    GateParams p;
    f(p);
    return !p.validate().empty();
  };
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(bad([](GateParams & p) { p.heartbeat_timeout = 0.0; }));
  EXPECT_TRUE(bad([&](GateParams & p) { p.command_timeout = nan; }));
  EXPECT_TRUE(bad([](GateParams & p) { p.max_linear = -1.0; }));
  EXPECT_TRUE(bad([](GateParams & p) { p.max_joint = std::numeric_limits<double>::infinity(); }));
  EXPECT_TRUE(bad([](GateParams & p) { p.joint_count = 0; }));
  GateParams p;
  p.max_angular = 0.0;
  EXPECT_THROW(SafetyGateCore g(p), std::invalid_argument);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
