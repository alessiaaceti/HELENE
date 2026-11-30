// Blind force sensor detectors D1-D6 (ROS independent, header only, no heap use in the hot path
// beyond the tare/drift windows).
//
// The library only decides: it takes samples with a receive time (seconds, any monotonic clock) and
// reports a latched state. Publishing, gating and the heartbeat are NOT done here (F1/F4).
//
//  D1  watchdog          no sample for wd_timeout
//  D2  frozen signal     3-axis vector bit-identical for freeze_vec / one axis for freeze_axis
//  D3  offset drift      tare quality (a), tare age (d), free-air band (c, only when free_air is set)
//  D4  plausibility      NaN/Inf, torque != 0, wrong frame, jump between samples, time warnings
//  D5  raw/wrench        wrench must equal raw * (1/scale) and the scale parameter must be pinned
//  D6  progress          commanded descent below the expected contact height without any force
//
// Thresholds come from ~/helene_blind_sensor_detectors_20261128 (17 bags, hand guiding and static
// only, in-sample): they are starting values, not validated on insertion cycles.
//
// What this cannot see: a sensor that is alive but blind (mechanical decoupling, soft saturation,
// drift while in contact). D6 and the height limits of ScrewInsertion are the only partial defences.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace controller_helene
{

// Same values as helene_msgs/msg/SafetyStatus
enum class SafetyState : uint8_t { OK = 0, WARN = 1, TRIP = 2 };

inline const char * safetyStateName(SafetyState s)
{
  switch (s) {
    case SafetyState::OK: return "OK";
    case SafetyState::WARN: return "WARN";
    case SafetyState::TRIP: return "TRIP";
  }
  return "?";
}

// Same bit positions as the detector_mask field of helene_msgs/msg/SafetyStatus
namespace detector
{
constexpr uint32_t D1_WATCHDOG = 1u << 0;
constexpr uint32_t D2_FROZEN_VECTOR = 1u << 1;
constexpr uint32_t D2_FROZEN_AXIS = 1u << 2;
constexpr uint32_t D3_TARE_QUALITY = 1u << 3;
constexpr uint32_t D3_FREE_AIR_BAND = 1u << 4;
constexpr uint32_t D3_TARE_AGE = 1u << 5;
constexpr uint32_t D4_NON_FINITE = 1u << 6;
constexpr uint32_t D4_TORQUE = 1u << 7;
constexpr uint32_t D4_FRAME = 1u << 8;
constexpr uint32_t D4_SPIKE = 1u << 9;
constexpr uint32_t D4_STAMP = 1u << 10;
constexpr uint32_t D5_RAW_WRENCH = 1u << 11;
constexpr uint32_t D5_SCALE_PARAM = 1u << 12;
constexpr uint32_t D6_PROGRESS = 1u << 13;
}  // namespace detector

using ForceVec = std::array<double, 3>;

struct ForceMonitorParams
{
  // D1
  double wd_timeout{0.100};        // s without a sample
  double startup_grace{2.0};       // s from the first tick to the first sample
  // D2
  double freeze_vec{0.500};        // s, 3 axes bit-identical
  double freeze_axis{1.500};       // s, one axis bit-identical
  // D3
  double tare_win{1.0};            // s
  double tare_ptp{0.20};           // N, peak to peak per axis inside the window
  double tare_std{0.05};           // N
  double tare_bias_max{1.0};       // N, distance from the reference bias (if one is set)
  double drift_band{0.30};         // N, |mean over drift_win| in free air
  double drift_win{1.0};           // s
  double tare_max_age{30.0};       // s, only checked in free air
  // D4
  double spike{2.0};               // N between consecutive samples
  double stamp_lag{0.050};         // s, |receive - header stamp|: warning only
  // D5
  double scale_expected{1000.0};   // raw counts per N, must match raw_meas_to_wrench scale_factor
  double raw_wrench_tol{0.001};    // N
  int raw_wrench_samples{3};       // consecutive mismatches
  // Pairs at the start during which a mismatch is only a warning. In 2 of the 8 bags that have
  // /raw_meas_vector the wrench differs from raw/1000 for the first 49 and 80 pairs (1.4 and 1.6 s)
  // while an upstream filter settles. A wrong scale from the start is still caught: by
  // checkScaleParam() immediately, and by the mismatch itself once the warm-up is over.
  int raw_wrench_warmup_pairs{150};
  // D6
  double progress_min_force{0.5};  // N: below this the force has not "risen"
  double progress_cmd_speed{0.0002};  // m/s, commanded descent considered a real command
  double progress_margin{0.002};   // m below the expected contact height before D6 can act
  double progress_hold{0.5};       // s of commanded descent without force below the margin
};

class ForceMonitor
{
public:
  struct Sample
  {
    double t_rx{0.0};               // receive time [s]
    ForceVec force{0, 0, 0};        // N, as published (bias not removed)
    ForceVec torque{0, 0, 0};
    std::optional<double> stamp;    // header stamp [s], if trustworthy
    bool frame_ok{true};
  };

  explicit ForceMonitor(const ForceMonitorParams & p = ForceMonitorParams()) : p_(p) {}

  const ForceMonitorParams & params() const { return p_; }

  // In free air the drift band and the tare age are enforced (APPROACH before contact).
  void setFreeAir(bool v)
  {
    free_air_ = v;
    win_.clear();
  }
  // Bias recorded with the robot unloaded; the new tare must stay within tare_bias_max of it.
  void setReferenceBias(const ForceVec & b) { ref_bias_ = b; }

  // Restart the tare and forget the drift window. Does NOT clear a latched trip.
  void restartTare()
  {
    tare_.clear();
    bias_.reset();
    win_.clear();
    warn_mask_ &= ~(detector::D3_TARE_QUALITY | detector::D3_FREE_AIR_BAND | detector::D3_TARE_AGE);
  }

  // Clear every latch and all history. Only for an explicit operator re-arm.
  void reset()
  {
    trip_mask_ = 0;
    warn_mask_ = 0;
    reason_.clear();
    events_.clear();
    last_rx_.reset();
    prev_.reset();
    same_since_.reset();
    ax_since_ = {std::nullopt, std::nullopt, std::nullopt};
    last_stamp_.reset();
    t_arm_.reset();
    restartTare();
    t_tare_.reset();
    raw_mismatch_ = 0;
    raw_pairs_ = 0;
    prog_since_.reset();
  }

  // D4/D2/D3: a /force_torque_sensor sample
  void feed(const Sample & s)
  {
    const double t = s.t_rx;
    if (!std::isfinite(t)) return;
    last_rx_ = t;
    const ForceVec & F = s.force;
    if (!std::isfinite(F[0]) || !std::isfinite(F[1]) || !std::isfinite(F[2]) ||
        !std::isfinite(s.torque[0]) || !std::isfinite(s.torque[1]) || !std::isfinite(s.torque[2])) {
      trip(detector::D4_NON_FINITE, "NaN/Inf in the force sample");
      prev_.reset();
      return;
    }
    if (s.torque[0] != 0.0 || s.torque[1] != 0.0 || s.torque[2] != 0.0) {
      trip(detector::D4_TORQUE, "non zero torque on a 3-axis sensor");
    }
    if (!s.frame_ok) trip(detector::D4_FRAME, "unexpected frame_id");
    if (s.stamp) {
      if (last_stamp_ && *s.stamp < *last_stamp_) warn(detector::D4_STAMP, "non monotonic stamp");
      if (std::fabs(t - *s.stamp) > p_.stamp_lag) warn(detector::D4_STAMP, "stamp lag");
      last_stamp_ = *s.stamp;
    }
    if (prev_) {
      double jump = 0.0;
      for (int i = 0; i < 3; ++i) jump = std::max(jump, std::fabs(F[i] - (*prev_)[i]));
      if (jump > p_.spike) trip(detector::D4_SPIKE, "jump of " + num(jump) + " N between samples");
      // D2: start of a run of identical values = time of the last different sample
      if (F == *prev_) {
        if (!same_since_) same_since_ = prev_t_;
      } else {
        same_since_.reset();
      }
      for (int i = 0; i < 3; ++i) {
        if (F[i] == (*prev_)[i]) {
          if (!ax_since_[i]) ax_since_[i] = prev_t_;
        } else {
          ax_since_[i].reset();
        }
      }
    }
    prev_ = F;
    prev_t_ = t;
    updateTare(t, F);
    updateDrift(t, F);
  }

  // D5: a wrench together with the raw message it was converted from
  void feedRaw(const ForceVec & raw, const ForceVec & wrench)
  {
    bool bad = false;
    for (int i = 0; i < 3; ++i) {
      if (!std::isfinite(raw[i]) || !std::isfinite(wrench[i]) ||
          std::fabs(wrench[i] - raw[i] / p_.scale_expected) > p_.raw_wrench_tol) {
        bad = true;
      }
    }
    raw_mismatch_ = bad ? raw_mismatch_ + 1 : 0;
    if (raw_pairs_ < 1000000) ++raw_pairs_;
    if (raw_mismatch_ >= p_.raw_wrench_samples) {
      const std::string what = "wrench != raw/" + num(p_.scale_expected, 0) + " (wrong scale?)";
      if (raw_pairs_ <= p_.raw_wrench_warmup_pairs) {
        warn(detector::D5_RAW_WRENCH, what + " during the warm-up");
      } else {
        trip(detector::D5_RAW_WRENCH, what);
      }
    }
  }

  // D5: the scale_factor parameter of raw_meas_to_wrench, to be checked once at start-up
  void checkScaleParam(double scale_factor)
  {
    if (!(std::fabs(scale_factor - p_.scale_expected) < 1e-9)) {
      trip(detector::D5_SCALE_PARAM, "scale_factor=" + num(scale_factor, 1) + " expected " +
           num(p_.scale_expected, 0));
    }
  }

  // D6: commanded vertical velocity (m/s, + up), measured fz (N, + up), tip height (m) and the
  // height of the expected contact (nullopt = unknown: D6 stays silent).
  void updateProgress(double t, double cmd_vz, double fz, double z, std::optional<double> z_contact)
  {
    if (!std::isfinite(t) || !std::isfinite(cmd_vz) || !std::isfinite(fz) || !std::isfinite(z)) {
      trip(detector::D6_PROGRESS, "non finite progress input");
      return;
    }
    const bool below = z_contact && z < *z_contact - p_.progress_margin;
    const bool bad = below && cmd_vz < -p_.progress_cmd_speed && fz < p_.progress_min_force;
    if (!bad) {
      prog_since_.reset();
      return;
    }
    if (!prog_since_) prog_since_ = t;
    if (t - *prog_since_ > p_.progress_hold) {
      trip(detector::D6_PROGRESS, "descending " + num(1e3 * (*z_contact - z)) +
           " mm below the expected contact with no force");
    }
  }

  // D1, D2 and the tare age: call at the control rate with the same clock as t_rx
  void tick(double t)
  {
    if (!std::isfinite(t)) return;
    if (!t_arm_) t_arm_ = t;
    // D1. Before the first sample the clock starts at the first tick, so that a sensor that never
    // publishes also trips (after startup_grace) instead of leaving the monitor silent.
    if (last_rx_) {
      if (t - *last_rx_ > p_.wd_timeout) {
        trip(detector::D1_WATCHDOG, "no sample for " + num(1e3 * (t - *last_rx_), 0) + " ms");
      }
    } else if (t - *t_arm_ > p_.startup_grace) {
      trip(detector::D1_WATCHDOG, "no sample since start-up");
    }
    if (same_since_ && t - *same_since_ > p_.freeze_vec) {
      trip(detector::D2_FROZEN_VECTOR, "3 axes unchanged for " + num(t - *same_since_, 2) + " s");
    }
    for (int i = 0; i < 3; ++i) {
      if (ax_since_[i] && t - *ax_since_[i] > p_.freeze_axis) {
        trip(detector::D2_FROZEN_AXIS, "axis " + std::to_string(i) + " unchanged for " +
             num(t - *ax_since_[i], 2) + " s");
      }
    }
    if (free_air_ && t_tare_ && t - *t_tare_ > p_.tare_max_age) {
      trip(detector::D3_TARE_AGE, "tare older than " + num(p_.tare_max_age, 0) + " s");
    }
  }

  SafetyState state() const
  {
    if (trip_mask_ != 0) return SafetyState::TRIP;
    if (warn_mask_ != 0) return SafetyState::WARN;
    return SafetyState::OK;
  }
  uint32_t mask() const { return trip_mask_ | warn_mask_; }
  uint32_t tripMask() const { return trip_mask_; }
  const std::string & reason() const { return reason_; }            // first trip, or latest warning
  const std::vector<std::string> & events() const { return events_; }
  bool tareDone() const { return bias_.has_value(); }
  std::optional<ForceVec> bias() const { return bias_; }

private:
  static std::string num(double v, int prec = 1)
  {
    char buf[48];
    std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
    return buf;
  }

  void note(const std::string & what)
  {
    if (events_.size() < 32) events_.push_back(what);
  }
  void trip(uint32_t bit, const std::string & what)
  {
    if (!(trip_mask_ & bit)) note(what);
    if (trip_mask_ == 0) reason_ = what;   // keep the cause of the FIRST trip
    trip_mask_ |= bit;
  }
  void warn(uint32_t bit, const std::string & what)
  {
    if (!(warn_mask_ & bit)) note(what);
    if (trip_mask_ == 0) reason_ = what;
    warn_mask_ |= bit;
  }

  void updateTare(double t, const ForceVec & F)
  {
    if (bias_) return;
    tare_.push_back({t, F});
    if (t - tare_.front().first < p_.tare_win) return;
    ForceVec mean{0, 0, 0}, lo = F, hi = F;
    for (const auto & s : tare_) {
      for (int i = 0; i < 3; ++i) {
        mean[i] += s.second[i];
        lo[i] = std::min(lo[i], s.second[i]);
        hi[i] = std::max(hi[i], s.second[i]);
      }
    }
    const double n = static_cast<double>(tare_.size());
    double ptp = 0.0, sd = 0.0;
    bool all_active = true;
    for (int i = 0; i < 3; ++i) {
      mean[i] /= n;
      double ss = 0.0;
      for (const auto & s : tare_) ss += (s.second[i] - mean[i]) * (s.second[i] - mean[i]);
      sd = std::max(sd, std::sqrt(ss / n));
      ptp = std::max(ptp, hi[i] - lo[i]);
      if (hi[i] == lo[i]) all_active = false;   // an axis that never changed in the window
    }
    tare_.clear();
    if (ptp > p_.tare_ptp || sd > p_.tare_std) {
      warn(detector::D3_TARE_QUALITY, "tare rejected: ptp " + num(ptp, 3) + " N, sd " + num(sd, 3) + " N");
      return;   // a new window starts with the next sample
    }
    if (ref_bias_) {
      double d = 0.0;
      for (int i = 0; i < 3; ++i) d = std::max(d, std::fabs(mean[i] - (*ref_bias_)[i]));
      if (d > p_.tare_bias_max) {
        warn(detector::D3_TARE_QUALITY, "tare bias " + num(d, 2) + " N from the reference");
        return;
      }
    }
    if (!all_active) {
      warn(detector::D3_TARE_QUALITY, "an axis did not change during the tare (single axis firmware?)");
      return;
    }
    bias_ = mean;
    t_tare_ = t;
    warn_mask_ &= ~detector::D3_TARE_QUALITY;
  }

  void updateDrift(double t, const ForceVec & F)
  {
    if (!bias_ || !free_air_) return;
    win_.push_back({t, {F[0] - (*bias_)[0], F[1] - (*bias_)[1], F[2] - (*bias_)[2]}});
    while (!win_.empty() && t - win_.front().first > p_.drift_win) win_.pop_front();
    // Only judge a full window: right after the start the mean of one sample is just noise
    if (win_.size() < 2 || t - win_.front().first < 0.9 * p_.drift_win) return;
    ForceVec m{0, 0, 0};
    for (const auto & s : win_) for (int i = 0; i < 3; ++i) m[i] += s.second[i];
    double worst = 0.0;
    for (int i = 0; i < 3; ++i) worst = std::max(worst, std::fabs(m[i] / static_cast<double>(win_.size())));
    if (worst > p_.drift_band) trip(detector::D3_FREE_AIR_BAND, "|mean| " + num(worst, 2) + " N in free air");
  }

  ForceMonitorParams p_;
  bool free_air_{false};
  std::optional<ForceVec> ref_bias_;
  uint32_t trip_mask_{0}, warn_mask_{0};
  std::string reason_;
  std::vector<std::string> events_;

  std::optional<double> last_rx_, t_arm_, last_stamp_;
  std::optional<ForceVec> prev_;
  double prev_t_{0.0};
  std::optional<double> same_since_;
  std::array<std::optional<double>, 3> ax_since_{std::nullopt, std::nullopt, std::nullopt};

  std::vector<std::pair<double, ForceVec>> tare_;
  std::optional<ForceVec> bias_;
  std::optional<double> t_tare_;
  std::deque<std::pair<double, ForceVec>> win_;
  int raw_mismatch_{0};
  int raw_pairs_{0};
  std::optional<double> prog_since_;
};

}  // namespace controller_helene
