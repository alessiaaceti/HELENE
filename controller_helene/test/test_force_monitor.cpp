// Unit tests of the blind sensor detectors (no ROS). Time is synthetic: nothing here sleeps.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "controller_helene/force_monitor.hpp"

using namespace controller_helene;
namespace d = controller_helene::detector;

namespace
{
// Deterministic, always changing "noise" (a healthy sensor never repeats a vector for long)
struct Noise
{
  uint32_t s{12345};
  double next(double amp)
  {
    s = s * 1664525u + 1013904223u;
    return amp * (static_cast<double>((s >> 8) & 0xFFFF) / 65535.0 - 0.5) * 2.0;
  }
};

// Drives the monitor like the node would: samples at 50 Hz, ticks at 100 Hz.
struct Rig
{
  explicit Rig(ForceMonitorParams p = ForceMonitorParams()) : m(p) {}
  ForceMonitor m;
  Noise n;
  double t{0.0};
  double first_trip{-1.0};

  void advance(double dur, const ForceVec & mean, double amp = 0.003, bool deliver = true)
  {
    const double t_end = t + dur;
    int k = 0;
    while (t < t_end) {
      if (deliver && (k % 2 == 0)) {
        ForceMonitor::Sample s;
        s.t_rx = t;
        s.force = {mean[0] + n.next(amp), mean[1] + n.next(amp), mean[2] + n.next(amp)};
        m.feed(s);
      }
      m.tick(t);
      if (first_trip < 0 && m.state() == SafetyState::TRIP) first_trip = t;
      t += 0.01;
      ++k;
    }
  }
};
}  // namespace

TEST(ForceMonitor, HealthyStreamStaysOk)
{
  Rig r;
  r.advance(20.0, {0.1, -0.2, 0.3});
  EXPECT_EQ(r.m.state(), SafetyState::OK);
  EXPECT_EQ(r.m.mask(), 0u);
  EXPECT_TRUE(r.m.tareDone());
}

TEST(ForceMonitor, HealthyFreeAirStaysOkUnderTareAge)
{
  Rig r;
  r.m.setFreeAir(true);
  r.advance(25.0, {0.1, -0.2, 0.3});
  EXPECT_EQ(r.m.state(), SafetyState::OK);
}

// D1 -----------------------------------------------------------------------------------------
TEST(D1Watchdog, TripsAfterTheTimeout)
{
  Rig r;
  r.advance(3.0, {0, 0, 0});
  ASSERT_EQ(r.m.state(), SafetyState::OK);
  const double t_stop = r.t;
  r.advance(1.0, {0, 0, 0}, 0.003, /*deliver=*/false);
  EXPECT_EQ(r.m.state(), SafetyState::TRIP);
  EXPECT_TRUE(r.m.tripMask() & d::D1_WATCHDOG);
  EXPECT_GT(r.first_trip - t_stop, 0.08);   // last sample was up to 20 ms before t_stop
  EXPECT_LT(r.first_trip - t_stop, 0.13);
}

TEST(D1Watchdog, NoSampleEverTripsAfterGrace)
{
  Rig r;
  r.advance(1.5, {0, 0, 0}, 0.003, false);
  EXPECT_EQ(r.m.state(), SafetyState::OK);
  r.advance(1.0, {0, 0, 0}, 0.003, false);
  EXPECT_TRUE(r.m.tripMask() & d::D1_WATCHDOG);
}

TEST(D1Watchdog, SlowestObservedGapDoesNotTrip)
{
  Rig r;
  r.advance(2.0, {0, 0, 0});
  // 37.9 ms is the largest gap of the 17 bags
  ForceMonitor::Sample s;
  for (int i = 0; i < 50; ++i) {
    s.t_rx = r.t;
    s.force = {r.n.next(0.003), r.n.next(0.003), r.n.next(0.003)};
    r.m.feed(s);
    for (int k = 0; k < 4; ++k) { r.m.tick(r.t); r.t += 0.0095; }
  }
  EXPECT_EQ(r.m.state(), SafetyState::OK);
}

// D2 -----------------------------------------------------------------------------------------
TEST(D2Frozen, VectorFrozenTripsAfterHalfSecond)
{
  Rig r;
  r.advance(3.0, {0, 0, 0});
  ASSERT_EQ(r.m.state(), SafetyState::OK);
  ForceMonitor::Sample s;
  s.force = {0.05, 0.02, -0.01};
  const double t_freeze = r.t;
  while (r.t < t_freeze + 1.0) {
    s.t_rx = r.t;
    r.m.feed(s);   // messages keep coming, the value does not move
    r.m.tick(r.t);
    if (r.first_trip < 0 && r.m.state() == SafetyState::TRIP) r.first_trip = r.t;
    r.t += 0.02;
  }
  EXPECT_TRUE(r.m.tripMask() & d::D2_FROZEN_VECTOR);
  EXPECT_NEAR(r.first_trip - t_freeze, 0.5, 0.08);
}

TEST(D2Frozen, AxisFrozenTripsAfterOneAndAHalfSeconds)
{
  Rig r;
  r.advance(3.0, {0, 0, 0});
  const double t0 = r.t;
  ForceMonitor::Sample s;
  while (r.t < t0 + 2.5) {
    s.t_rx = r.t;
    s.force = {r.n.next(0.003), r.n.next(0.003), 0.123};   // Fz stuck
    r.m.feed(s);
    r.m.tick(r.t);
    if (r.first_trip < 0 && r.m.state() == SafetyState::TRIP) r.first_trip = r.t;
    r.t += 0.02;
  }
  EXPECT_TRUE(r.m.tripMask() & d::D2_FROZEN_AXIS);
  EXPECT_FALSE(r.m.tripMask() & d::D2_FROZEN_VECTOR);
  EXPECT_NEAR(r.first_trip - t0, 1.5, 0.08);
}

TEST(D2Frozen, LongestObservedPausesDoNotTrip)
{
  // vector 223 ms, single axis 791 ms identical while the sensor is healthy (17 bags)
  Rig r;
  r.advance(3.0, {0, 0, 0});
  ForceMonitor::Sample s;
  const double t0 = r.t;
  while (r.t < t0 + 0.791) {
    s.t_rx = r.t;
    s.force = {r.n.next(0.003), r.n.next(0.003), 0.2};   // Fz repeated for 0.79 s
    r.m.feed(s);
    r.m.tick(r.t);
    r.t += 0.02;
  }
  const double t1 = r.t;
  s.force = {0.01, 0.02, 0.03};
  while (r.t < t1 + 0.223) {
    s.t_rx = r.t;
    r.m.feed(s);
    r.m.tick(r.t);
    r.t += 0.02;
  }
  r.advance(1.0, {0, 0, 0});
  EXPECT_EQ(r.m.state(), SafetyState::OK);
}

// D3 -----------------------------------------------------------------------------------------
TEST(D3Tare, MovingDuringTheTareIsRejectedThenRetried)
{
  Rig r;
  // first second: the arm is moving (±1 N)
  r.advance(1.05, {0, 0, 0}, 1.0);
  EXPECT_FALSE(r.m.tareDone());
  EXPECT_EQ(r.m.state(), SafetyState::WARN);
  EXPECT_TRUE(r.m.mask() & d::D3_TARE_QUALITY);
  // then quiet: a clean window is eventually accepted and the warning goes away
  r.advance(3.5, {0, 0, 0}, 0.003);
  EXPECT_TRUE(r.m.tareDone());
  EXPECT_EQ(r.m.state(), SafetyState::OK);
}

TEST(D3Tare, BiasFarFromTheReferenceIsRejected)
{
  Rig r;
  r.m.setReferenceBias({0, 0, 0});
  r.advance(1.2, {0, 0, 1.5});   // tip already pressing: steady but 1.5 N away from the unloaded bias
  EXPECT_FALSE(r.m.tareDone());
  EXPECT_TRUE(r.m.mask() & d::D3_TARE_QUALITY);
}

TEST(D3Tare, AxisThatNeverChangesIsRejected)
{
  Rig r;
  ForceMonitor::Sample s;
  while (r.t < 1.2) {   // single axis firmware: Fx = Fy = 0
    s.t_rx = r.t;
    s.force = {0.0, 0.0, r.n.next(0.003)};
    r.m.feed(s);
    r.m.tick(r.t);
    r.t += 0.02;
  }
  EXPECT_FALSE(r.m.tareDone());
  EXPECT_TRUE(r.m.mask() & d::D3_TARE_QUALITY);
}

TEST(D3Drift, FreeAirStepAfterTareTrips)
{
  Rig r;
  r.m.setFreeAir(true);
  r.advance(3.0, {0, 0, 0});
  ASSERT_EQ(r.m.state(), SafetyState::OK);
  r.advance(2.5, {0, 0, -0.6});   // -0.6 N step
  EXPECT_TRUE(r.m.tripMask() & d::D3_FREE_AIR_BAND);
}

TEST(D3Drift, SameStepInContactIsNotJudged)
{
  Rig r;
  r.m.setFreeAir(false);
  r.advance(3.0, {0, 0, 0});
  r.advance(2.5, {0, 0, -0.6});   // could be a real force
  EXPECT_EQ(r.m.state(), SafetyState::OK);
}

TEST(D3Drift, SmallDriftInsideTheBandIsTolerated)
{
  Rig r;
  r.m.setFreeAir(true);
  r.advance(3.0, {0, 0, 0});
  r.advance(5.0, {0, 0, 0.22});   // largest drift within 30 s of the bags
  EXPECT_EQ(r.m.state(), SafetyState::OK);
}

TEST(D3Drift, OldTareTripsInFreeAirOnly)
{
  Rig a;
  a.m.setFreeAir(true);
  a.advance(32.0, {0, 0, 0});
  EXPECT_TRUE(a.m.tripMask() & d::D3_TARE_AGE);
  Rig b;
  b.advance(32.0, {0, 0, 0});
  EXPECT_FALSE(b.m.tripMask() & d::D3_TARE_AGE);
}

// D4 -----------------------------------------------------------------------------------------
TEST(D4Plausibility, NanTripsOnTheFirstSample)
{
  Rig r;
  r.advance(2.0, {0, 0, 0});
  ForceMonitor::Sample s;
  s.t_rx = r.t;
  s.force = {0, std::numeric_limits<double>::quiet_NaN(), 0};
  r.m.feed(s);
  EXPECT_TRUE(r.m.tripMask() & d::D4_NON_FINITE);
}

TEST(D4Plausibility, InfTrips)
{
  Rig r;
  ForceMonitor::Sample s;
  s.force = {std::numeric_limits<double>::infinity(), 0, 0};
  r.m.feed(s);
  EXPECT_TRUE(r.m.tripMask() & d::D4_NON_FINITE);
}

TEST(D4Plausibility, TorqueAndFrame)
{
  Rig r;
  ForceMonitor::Sample s;
  s.torque = {0, 0.1, 0};
  r.m.feed(s);
  EXPECT_TRUE(r.m.tripMask() & d::D4_TORQUE);
  Rig r2;
  ForceMonitor::Sample s2;
  s2.frame_ok = false;
  r2.m.feed(s2);
  EXPECT_TRUE(r2.m.tripMask() & d::D4_FRAME);
}

TEST(D4Plausibility, JumpAboveTwoNewtonsTrips)
{
  Rig r;
  r.advance(2.0, {0, 0, 0});
  ForceMonitor::Sample s;
  s.t_rx = r.t;
  s.force = {0, 0, 5.0};
  r.m.feed(s);
  EXPECT_TRUE(r.m.tripMask() & d::D4_SPIKE);
}

TEST(D4Plausibility, LargestObservedStepDoesNotTrip)
{
  Rig r;
  r.advance(2.0, {0, 0, 0});
  ForceMonitor::Sample s;
  s.t_rx = r.t;
  s.force = {0, 0, 0.6};   // 0.598 N is the largest step of the bags
  r.m.feed(s);
  EXPECT_FALSE(r.m.tripMask() & d::D4_SPIKE);
}

TEST(D4Plausibility, StampProblemsOnlyWarn)
{
  Rig r;
  ForceMonitor::Sample s;
  s.t_rx = 1.0;
  s.stamp = 0.5;   // 0.5 s behind the receive time
  s.force = {0.1, 0.1, 0.1};
  r.m.feed(s);
  EXPECT_EQ(r.m.state(), SafetyState::WARN);
  EXPECT_TRUE(r.m.mask() & d::D4_STAMP);
  EXPECT_EQ(r.m.tripMask(), 0u);
}

// D5 -----------------------------------------------------------------------------------------
TEST(D5RawWrench, ConsistentPairsPass)
{
  ForceMonitor m;
  for (int i = 0; i < 100; ++i) m.feedRaw({123.0 + i, -2000.0, 3946.0}, {(123.0 + i) / 1000, -2.0, 3.946});
  EXPECT_EQ(m.mask(), 0u);
}

TEST(D5RawWrench, ScaleOffByTenOnlyWarnsDuringTheWarmupThenTrips)
{
  ForceMonitor m;
  // helene_servo.launch.py: raw_meas_to_wrench left at 100 -> forces 10x too large
  for (int i = 0; i < 100; ++i) m.feedRaw({1000.0, 0, 0}, {10.0, 0, 0});
  EXPECT_EQ(m.state(), SafetyState::WARN);
  EXPECT_TRUE(m.mask() & d::D5_RAW_WRENCH);
  for (int i = 0; i < 100; ++i) m.feedRaw({1000.0, 0, 0}, {10.0, 0, 0});
  EXPECT_EQ(m.state(), SafetyState::TRIP);
  EXPECT_TRUE(m.tripMask() & d::D5_RAW_WRENCH);
}

TEST(D5RawWrench, ASettlingFilterAtStartIsOnlyAWarning)
{
  ForceMonitor m;
  // the wrench lags the raw for the first 80 pairs (bag baseline_clean), then agrees
  for (int i = 0; i < 80; ++i) m.feedRaw({21000.0, 0, 0}, {0.001 * i, 0, 0});
  for (int i = 0; i < 500; ++i) m.feedRaw({21000.0, 0, 0}, {21.0, 0, 0});
  EXPECT_EQ(m.tripMask(), 0u);
}

TEST(D5RawWrench, MismatchAfterTheWarmupTripsAfterThreeSamples)
{
  ForceMonitor m;
  for (int i = 0; i < 200; ++i) m.feedRaw({1000.0, 0, 0}, {1.0, 0, 0});
  ASSERT_EQ(m.state(), SafetyState::OK);
  m.feedRaw({1000.0, 0, 0}, {10.0, 0, 0});
  m.feedRaw({1000.0, 0, 0}, {10.0, 0, 0});
  EXPECT_EQ(m.state(), SafetyState::OK);
  m.feedRaw({1000.0, 0, 0}, {10.0, 0, 0});
  EXPECT_TRUE(m.tripMask() & d::D5_RAW_WRENCH);
}

TEST(D5RawWrench, ASingleBadPairDoesNotTrip)
{
  ForceMonitor m;
  for (int i = 0; i < 200; ++i) m.feedRaw({1000.0, 0, 0}, {1.0, 0, 0});
  m.feedRaw({1000.0, 0, 0}, {10.0, 0, 0});
  for (int i = 0; i < 50; ++i) m.feedRaw({1000.0, 0, 0}, {1.0, 0, 0});
  EXPECT_EQ(m.state(), SafetyState::OK);
}

TEST(D5RawWrench, ScaleParameterMustBeThousand)
{
  ForceMonitor ok;
  ok.checkScaleParam(1000.0);
  EXPECT_EQ(ok.state(), SafetyState::OK);
  ForceMonitor bad;
  bad.checkScaleParam(100.0);
  EXPECT_TRUE(bad.tripMask() & d::D5_SCALE_PARAM);
}

// D6 -----------------------------------------------------------------------------------------
TEST(D6Progress, DescendingBelowTheSurfaceWithoutForceTrips)
{
  ForceMonitor m;
  const double z_surface = 0.05;
  double z = z_surface - 0.005;   // already 5 mm below the expected contact
  for (double t = 0; t < 12.0; t += 0.01) {
    z -= 0.001 * 0.01;   // 1 mm/s
    m.updateProgress(t, -0.001, 0.0, z, z_surface);
    if (m.state() == SafetyState::TRIP) break;
  }
  EXPECT_TRUE(m.tripMask() & d::D6_PROGRESS);
}

TEST(D6Progress, FreeApproachAboveTheSurfaceIsFine)
{
  ForceMonitor m;
  for (double t = 0; t < 30.0; t += 0.01) m.updateProgress(t, -0.001, 0.0, 0.12 - 0.001 * t, 0.05);
  EXPECT_EQ(m.state(), SafetyState::OK);
}

TEST(D6Progress, ForceRiseResetsTheTimer)
{
  ForceMonitor m;
  for (double t = 0; t < 5.0; t += 0.01) {
    const double fz = std::fmod(t, 0.4) < 0.2 ? 0.0 : 2.0;   // never 0.5 s without force
    m.updateProgress(t, -0.001, fz, 0.045, 0.05);
  }
  EXPECT_EQ(m.state(), SafetyState::OK);
}

TEST(D6Progress, UnknownContactHeightIsSilent)
{
  ForceMonitor m;
  for (double t = 0; t < 5.0; t += 0.01) m.updateProgress(t, -0.001, 0.0, 0.01, std::nullopt);
  EXPECT_EQ(m.state(), SafetyState::OK);
}

TEST(D6Progress, NonFiniteInputTrips)
{
  ForceMonitor m;
  m.updateProgress(0.0, -0.001, std::numeric_limits<double>::quiet_NaN(), 0.05, 0.05);
  EXPECT_TRUE(m.tripMask() & d::D6_PROGRESS);
}

// Latch ---------------------------------------------------------------------------------------
TEST(Latch, TripSurvivesHealthyDataAndTareRestart)
{
  Rig r;
  r.advance(2.0, {0, 0, 0});
  ForceMonitor::Sample s;
  s.t_rx = r.t;
  s.force = {0, 0, 5.0};
  r.m.feed(s);
  ASSERT_EQ(r.m.state(), SafetyState::TRIP);
  r.advance(5.0, {0, 0, 0});
  EXPECT_EQ(r.m.state(), SafetyState::TRIP);
  r.m.restartTare();
  EXPECT_EQ(r.m.state(), SafetyState::TRIP);
}

TEST(Latch, ResetClearsEverything)
{
  Rig r;
  r.advance(2.0, {0, 0, 0});
  r.advance(1.0, {0, 0, 0}, 0.003, false);
  ASSERT_EQ(r.m.state(), SafetyState::TRIP);
  r.m.reset();
  EXPECT_EQ(r.m.state(), SafetyState::OK);
  EXPECT_TRUE(r.m.reason().empty());
  EXPECT_FALSE(r.m.tareDone());
}

TEST(Latch, ReasonKeepsTheFirstTrip)
{
  ForceMonitor m;
  ForceMonitor::Sample s;
  s.force = {std::numeric_limits<double>::quiet_NaN(), 0, 0};
  m.feed(s);
  const std::string first = m.reason();
  s.torque = {1, 0, 0};
  s.force = {0, 0, 0};
  m.feed(s);
  EXPECT_EQ(m.reason(), first);
  EXPECT_TRUE(m.tripMask() & d::D4_TORQUE);
}

TEST(Latch, SeveralDetectorsAccumulateInTheMask)
{
  ForceMonitor m;
  ForceMonitor::Sample s;
  s.force = {std::numeric_limits<double>::quiet_NaN(), 0, 0};
  m.feed(s);
  s.force = {0, 0, 0};
  s.torque = {1, 0, 0};
  m.feed(s);
  s.frame_ok = false;
  m.feed(s);
  EXPECT_EQ(m.tripMask(), d::D4_NON_FINITE | d::D4_TORQUE | d::D4_FRAME);
}

TEST(SafetyStatusContract, BitsAndStatesMatchTheMessage)
{
  EXPECT_EQ(static_cast<int>(SafetyState::OK), 0);
  EXPECT_EQ(static_cast<int>(SafetyState::WARN), 1);
  EXPECT_EQ(static_cast<int>(SafetyState::TRIP), 2);
  EXPECT_EQ(d::D1_WATCHDOG, 1u);
  EXPECT_EQ(d::D6_PROGRESS, 8192u);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
