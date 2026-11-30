// Offline tests of the force-independent limits of ScrewInsertion (height floor, travel and time
// limits of APPROACH/SEARCH, input freshness) plus a regression of the normal insertion on a
// simple contact model. No ROS, no Gazebo: the plant below is NOT the Gazebo model, it only
// checks that the limits do not break the case that used to work.
#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <limits>

#include "controller_helene/insertion_controller.hpp"

using namespace controller_helene;

namespace
{
constexpr double kDt = 0.01;

// Rigid-ish plate (k_env = 20 N/mm) at z = surface with a round hole of depth 20 mm.
struct Plant
{
  double surface{0.05};
  double k{20000.0};
  double hole_r{0.001};
  Vec3 hole{0.0015, 0.0, 0.0};
  double hole_depth{0.020};

  double fz(const Vec3 & p) const
  {
    const bool in = std::hypot(p[0] - hole[0], p[1] - hole[1]) < hole_r;
    const double zs = in ? surface - hole_depth : surface;
    return p[2] < zs ? k * (zs - p[2]) : 0.0;
  }
};

struct Result
{
  State state;
  std::string message;
  double t;
  Vec3 pos;
};

// Runs the controller against `force_of` (given the tip position) until DONE/FAILED or t_max.
Result run(ScrewInsertion & c, Vec3 pos, const std::function<double(const Vec3 &)> & force_of,
           double t_max, const Freshness & fresh = Freshness())
{
  double t = 0.0;
  while (t < t_max) {
    const Vec3 v = c.step({0, 0, force_of(pos)}, pos, kDt, fresh);
    for (int i = 0; i < 3; ++i) pos[i] += v[i] * kDt;
    t += kDt;
    const State s = c.status().state;
    if (s == State::DONE || s == State::FAILED) break;
  }
  return {c.status().state, c.status().message, t, pos};
}
}  // namespace

// Regression ----------------------------------------------------------------------------------
TEST(Regression, NormalInsertionStillSucceedsWithTheDefaultLimits)
{
  Plant plant;
  InsertionParams p;
  p.expected_surface_z = plant.surface;
  ScrewInsertion c(p);
  const auto r = run(c, {0.0, 0.0, 0.056}, [&](const Vec3 & x) { return plant.fz(x); }, 120.0);
  EXPECT_EQ(r.state, State::DONE) << r.message;
}

TEST(Regression, SameWithoutAKnownSurface)
{
  Plant plant;
  InsertionParams p;   // expected_surface_z unknown: only the travel/time limits apply
  ScrewInsertion c(p);
  const auto r = run(c, {0.0, 0.0, 0.056}, [&](const Vec3 & x) { return plant.fz(x); }, 120.0);
  EXPECT_EQ(r.state, State::DONE) << r.message;
}

// APPROACH ------------------------------------------------------------------------------------
TEST(Approach, BlindSensorStopsOnTheTravelLimit)
{
  InsertionParams p;
  p.approach_max_travel = 0.02;
  ScrewInsertion c(p);
  const auto r = run(c, {0, 0, 0.5}, [](const Vec3 &) { return 0.0; }, 100.0);
  ASSERT_EQ(r.state, State::FAILED);
  EXPECT_NE(r.message.find("travel"), std::string::npos) << r.message;
  EXPECT_NEAR(0.5 - r.pos[2], 0.02, 0.0015);   // at 1 mm/s: 20 mm in about 20 s, not more
  EXPECT_LT(r.t, 25.0);
}

TEST(Approach, BlindSensorStopsOnTheTimeout)
{
  InsertionParams p;
  p.approach_max_travel = 1.0;
  p.approach_timeout = 5.0;
  ScrewInsertion c(p);
  const auto r = run(c, {0, 0, 0.5}, [](const Vec3 &) { return 0.0; }, 100.0);
  ASSERT_EQ(r.state, State::FAILED);
  EXPECT_NE(r.message.find(" s"), std::string::npos);
  EXPECT_NEAR(r.t, 5.0 + 1.0 /*tare*/, 0.3);
}

TEST(Approach, DefaultTimeoutIsDerivedFromTravelAndSpeed)
{
  InsertionParams p;
  EXPECT_DOUBLE_EQ(p.effectiveApproachTimeout(), 1.5 * 0.10 / 0.001);
  p.approach_timeout = 7.0;
  EXPECT_DOUBLE_EQ(p.effectiveApproachTimeout(), 7.0);
}

TEST(Approach, BlindSensorStopsAtTheFloorBeforeTheTravelLimit)
{
  InsertionParams p;
  p.expected_surface_z = 0.05;   // floor = 0.05 - 0.004 - 0.002 = 0.044
  // the 'already in the hole' shortcut needs a force; without one the tip just keeps descending
  ScrewInsertion c(p);
  const auto r = run(c, {0, 0, 0.056}, [](const Vec3 &) { return 0.0; }, 100.0);
  ASSERT_EQ(r.state, State::FAILED);
  EXPECT_NE(r.message.find("floor"), std::string::npos) << r.message;
  EXPECT_GT(r.pos[2], 0.0435);
}

TEST(Approach, ExplicitFloorWorksWithoutASurface)
{
  InsertionParams p;
  p.z_floor = 0.10;
  ScrewInsertion c(p);
  const auto r = run(c, {0, 0, 0.105}, [](const Vec3 &) { return 0.0; }, 100.0);
  ASSERT_EQ(r.state, State::FAILED);
  EXPECT_NE(r.message.find("floor"), std::string::npos);
  EXPECT_GT(r.pos[2], 0.0985);
}

TEST(Approach, TimeDoesNotRunDuringTheTare)
{
  InsertionParams p;
  p.approach_timeout = 2.0;
  ScrewInsertion c(p);
  // 100 tare samples = 1 s at 100 Hz, then 2 s of approach
  const auto r = run(c, {0, 0, 0.5}, [](const Vec3 &) { return 0.0; }, 100.0);
  EXPECT_NEAR(r.t, 3.0, 0.3);
}

// SEARCH --------------------------------------------------------------------------------------
namespace
{
// Contact, then a force that stays at `frozen` N whatever the tip does (a frozen sensor).
Result searchWithFrozenForce(InsertionParams p, double frozen, double t_max)
{
  ScrewInsertion c(p);
  Vec3 pos{0, 0, 0.056};
  bool contact = false;
  double t = 0.0;
  while (t < t_max) {
    const double f = contact ? frozen : (pos[2] < 0.0501 ? 3.0 : 0.0);
    const Vec3 v = c.step({0, 0, f}, pos, kDt);
    for (int i = 0; i < 3; ++i) pos[i] += v[i] * kDt;
    if (c.status().state == State::SEARCH) contact = true;
    t += kDt;
    if (c.status().state == State::DONE || c.status().state == State::FAILED) break;
  }
  return {c.status().state, c.status().message, t, pos};
}
}  // namespace

TEST(Search, FrozenForceInsideTheBandStopsOnTheTimeout)
{
  InsertionParams p;
  p.search_timeout = 10.0;
  const auto r = searchWithFrozenForce(p, 1.5, 100.0);   // 1.5 N: not 'dropped', not enough pressure
  ASSERT_EQ(r.state, State::FAILED);
  EXPECT_NE(r.message.find("search"), std::string::npos) << r.message;
}

TEST(Search, FrozenForceWithAFastGainStopsOnTheDescentLimit)
{
  InsertionParams p;
  p.force_gain = 0.005;       // aggressive: the frozen error drives the tip down at max_z_speed
  p.search_timeout = 100.0;
  const auto r = searchWithFrozenForce(p, 1.5, 100.0);
  ASSERT_EQ(r.state, State::FAILED);
  EXPECT_NE(r.message.find("below the contact"), std::string::npos) << r.message;
}

TEST(Search, DefaultTimeoutCoversTheWholeSpiral)
{
  // the spiral from r_min to r_max at spiral_speed
  InsertionParams p;
  const double arc = M_PI * p.spiral_max_radius * p.spiral_max_radius / p.spiral_pitch;
  EXPECT_LT(arc / p.spiral_speed, p.search_timeout);
}

// Floor in every state ------------------------------------------------------------------------
TEST(Floor, AnyStateFailsWhenTheTipIsBelowIt)
{
  InsertionParams p;
  p.z_floor = 0.04;
  ScrewInsertion c(p);
  for (int i = 0; i < 100; ++i) c.step({0, 0, 0}, {0, 0, 0.06}, kDt);   // tare
  ASSERT_EQ(c.status().state, State::APPROACH);
  c.step({0, 0, 0}, {0, 0, 0.039}, kDt);
  EXPECT_EQ(c.status().state, State::FAILED);
}

TEST(Floor, ContactHeightRaisesTheFloor)
{
  InsertionParams p;   // no surface, no explicit floor
  ScrewInsertion c(p);
  Vec3 pos{0, 0, 0.056};
  bool contact = false;
  for (int i = 0; i < 20000 && c.status().state != State::FAILED; ++i) {
    const double f = contact ? 2.0 : (pos[2] < 0.0501 ? 3.0 : 0.0);
    const Vec3 v = c.step({0, 0, f}, pos, kDt);
    for (int k = 0; k < 3; ++k) pos[k] += v[k] * kDt;
    if (c.status().state == State::SEARCH && !contact) {
      contact = true;
      pos[2] = c.status().contact_xyz[2] - 0.0065;   // dropped 6.5 mm below the contact at once
    }
    if (c.status().state == State::DONE) break;
  }
  EXPECT_EQ(c.status().state, State::FAILED);
  EXPECT_NE(c.status().message.find("floor"), std::string::npos) << c.status().message;
}

// Freshness and bad inputs --------------------------------------------------------------------
namespace
{
ScrewInsertion tared(const InsertionParams & p = InsertionParams())
{
  ScrewInsertion c(p);
  for (int i = 0; i < 100; ++i) c.step({0, 0, 0}, {0, 0, 0.06}, kDt);
  return c;
}
}  // namespace

TEST(Freshness, StalePositionFails)
{
  auto c = tared();
  ASSERT_EQ(c.status().state, State::APPROACH);
  Freshness f;
  f.position_age = 0.5;
  const Vec3 v = c.step({0, 0, 0}, {0, 0, 0.06}, kDt, f);
  EXPECT_EQ(c.status().state, State::FAILED);
  EXPECT_NE(c.status().message.find("position"), std::string::npos);
  EXPECT_EQ(v, (Vec3{0, 0, 0}));
}

TEST(Freshness, StaleJointStatesFail)
{
  auto c = tared();
  Freshness f;
  f.joint_age = 0.4;
  c.step({0, 0, 0}, {0, 0, 0.06}, kDt, f);
  EXPECT_EQ(c.status().state, State::FAILED);
  EXPECT_NE(c.status().message.find("joint"), std::string::npos);
}

TEST(Freshness, StaleInputsAlsoFailDuringTheTare)
{
  ScrewInsertion c{InsertionParams()};
  Freshness f;
  f.position_age = 1.0;
  c.step({0, 0, 0}, {0, 0, 0.06}, kDt, f);
  EXPECT_EQ(c.status().state, State::FAILED);
}

TEST(Freshness, FreshOrUnmeasuredInputsPass)
{
  auto c = tared();
  Freshness f;
  f.position_age = 0.02;
  f.joint_age = 0.05;
  c.step({0, 0, 0}, {0, 0, 0.06}, kDt, f);
  EXPECT_EQ(c.status().state, State::APPROACH);
  c.step({0, 0, 0}, {0, 0, 0.06}, kDt, Freshness());   // -1: not measured
  EXPECT_EQ(c.status().state, State::APPROACH);
}

TEST(Freshness, NanAgeFailsInsteadOfPassing)
{
  auto c = tared();
  Freshness f;
  f.position_age = std::numeric_limits<double>::quiet_NaN();
  // a NaN age is "not negative" and "not <= limit": it must not be read as fresh
  c.step({0, 0, 0}, {0, 0, 0.06}, kDt, f);
  EXPECT_EQ(c.status().state, State::FAILED);
}

TEST(BadInput, NonFiniteForcePositionOrDtFail)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  {
    auto c = tared();
    c.step({0, nan, 0}, {0, 0, 0.06}, kDt);
    EXPECT_EQ(c.status().state, State::FAILED);
  }
  {
    auto c = tared();
    c.step({0, 0, 0}, {0, 0, std::numeric_limits<double>::infinity()}, kDt);
    EXPECT_EQ(c.status().state, State::FAILED);
  }
  {
    auto c = tared();
    c.step({0, 0, 0}, {0, 0, 0.06}, 0.0);
    EXPECT_EQ(c.status().state, State::FAILED);
  }
}

TEST(BadInput, NanForceDuringTheTareDoesNotPoisonTheBias)
{
  ScrewInsertion c{InsertionParams()};
  c.step({0, std::numeric_limits<double>::quiet_NaN(), 0}, {0, 0, 0.06}, kDt);
  EXPECT_EQ(c.status().state, State::FAILED);
}

TEST(BadInput, FailedStaysFailedAndReturnsZero)
{
  auto c = tared();
  c.fail("test");
  const Vec3 v = c.step({0, 0, 5}, {0, 0, 0.06}, kDt);
  EXPECT_EQ(v, (Vec3{0, 0, 0}));
  EXPECT_EQ(c.status().state, State::FAILED);
}

// Parameter validation ------------------------------------------------------------------------
TEST(Validate, DefaultsAreConsistent)
{
  EXPECT_EQ(InsertionParams().validate(), "");
}

TEST(Validate, RejectsValuesThatWouldDisableALimit)
{
  auto bad = [](std::function<void(InsertionParams &)> f) {
    InsertionParams p;
    f(p);
    return !p.validate().empty();
  };
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(bad([](InsertionParams & p) { p.approach_max_travel = 0.0; }));
  EXPECT_TRUE(bad([&](InsertionParams & p) { p.approach_max_travel = nan; }));
  EXPECT_TRUE(bad([](InsertionParams & p) { p.approach_max_travel = std::numeric_limits<double>::infinity(); }));
  EXPECT_TRUE(bad([](InsertionParams & p) { p.search_timeout = -1.0; }));
  EXPECT_TRUE(bad([](InsertionParams & p) { p.search_max_descent = 0.0; }));
  EXPECT_TRUE(bad([](InsertionParams & p) { p.max_position_age = 0.0; }));
  EXPECT_TRUE(bad([&](InsertionParams & p) { p.max_joint_age = nan; }));
  EXPECT_TRUE(bad([](InsertionParams & p) { p.approach_speed = 0.0; }));
  EXPECT_TRUE(bad([](InsertionParams & p) { p.floor_margin = -0.001; }));
  EXPECT_TRUE(bad([&](InsertionParams & p) { p.z_floor = nan; }));
  EXPECT_TRUE(bad([](InsertionParams & p) { p.expected_surface_z = 0.05; p.z_floor = 0.06; }));
}

TEST(Validate, ConstructorRefusesAnInconsistentSet)
{
  InsertionParams p;
  p.approach_max_travel = 0.0;
  EXPECT_THROW(ScrewInsertion c(p), std::invalid_argument);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
