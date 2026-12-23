#include "quintic_trajectory.hpp"

#include <algorithm>
#include <cmath>

#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
constexpr double MIN_DURATION = 1e-6;

bool finite_state(const TrajectoryState & state)
{
  return std::isfinite(state.yaw) && std::isfinite(state.yaw_vel) &&
         std::isfinite(state.yaw_acc);
}
}  // namespace

bool QuinticPolynomial::generate(
  double p0, double v0, double acc0, double p1, double v1, double acc1, double duration)
{
  reset();

  if (
    !std::isfinite(p0) || !std::isfinite(v0) || !std::isfinite(acc0) ||
    !std::isfinite(p1) || !std::isfinite(v1) || !std::isfinite(acc1) ||
    !std::isfinite(duration) || duration <= MIN_DURATION) {
    return false;
  }

  // Express the terminal yaw near the start yaw so +179 deg -> -179 deg moves about +2 deg.
  p1 = p0 + tools::limit_rad(p1 - p0);

  const double t2 = duration * duration;
  const double t3 = t2 * duration;
  const double t4 = t3 * duration;
  const double t5 = t4 * duration;

  coefficients_[0] = p0;
  coefficients_[1] = v0;
  coefficients_[2] = 0.5 * acc0;

  const double delta_p = p1 - (p0 + v0 * duration + 0.5 * acc0 * t2);
  const double delta_v = v1 - (v0 + acc0 * duration);
  const double delta_acc = acc1 - acc0;

  coefficients_[3] =
    10.0 * delta_p / t3 - 4.0 * delta_v / t2 + 0.5 * delta_acc / duration;
  coefficients_[4] =
    -15.0 * delta_p / t4 + 7.0 * delta_v / t3 - delta_acc / t2;
  coefficients_[5] =
    6.0 * delta_p / t5 - 3.0 * delta_v / t4 + 0.5 * delta_acc / t3;

  for (double coefficient : coefficients_) {
    if (!std::isfinite(coefficient)) {
      reset();
      return false;
    }
  }

  duration_ = duration;
  valid_ = true;
  return true;
}

double QuinticPolynomial::clamp_time(double t) const
{
  if (!valid_ || !std::isfinite(t)) return 0.0;
  return std::clamp(t, 0.0, duration_);
}

double QuinticPolynomial::position(double t) const
{
  if (!valid_) return 0.0;
  t = clamp_time(t);
  return coefficients_[0] +
         t * (coefficients_[1] +
              t * (coefficients_[2] +
                   t * (coefficients_[3] + t * (coefficients_[4] + t * coefficients_[5]))));
}

double QuinticPolynomial::velocity(double t) const
{
  if (!valid_) return 0.0;
  t = clamp_time(t);
  return coefficients_[1] +
         t * (2.0 * coefficients_[2] +
              t * (3.0 * coefficients_[3] +
                   t * (4.0 * coefficients_[4] + t * 5.0 * coefficients_[5])));
}

double QuinticPolynomial::acceleration(double t) const
{
  if (!valid_) return 0.0;
  t = clamp_time(t);
  return 2.0 * coefficients_[2] +
         t * (6.0 * coefficients_[3] +
              t * (12.0 * coefficients_[4] + t * 20.0 * coefficients_[5]));
}

double QuinticPolynomial::jerk(double t) const
{
  if (!valid_) return 0.0;
  t = clamp_time(t);
  return 6.0 * coefficients_[3] +
         t * (24.0 * coefficients_[4] + t * 60.0 * coefficients_[5]);
}

double QuinticPolynomial::duration() const { return duration_; }

bool QuinticPolynomial::valid() const { return valid_; }

void QuinticPolynomial::reset()
{
  coefficients_.fill(0.0);
  duration_ = 0.0;
  valid_ = false;
}

bool QuinticTrajectoryPlanner::generate(
  const TrajectoryState & start, const TrajectoryState & end, double duration)
{
  reset();
  if (!finite_state(start) || !finite_state(end)) return false;

  active_ = polynomial_.generate(
    start.yaw, start.yaw_vel, start.yaw_acc, end.yaw, end.yaw_vel, end.yaw_acc, duration);
  return active_;
}

TrajectoryState QuinticTrajectoryPlanner::sample(double elapsed) const
{
  if (!active_) return {};

  TrajectoryState state{
    polynomial_.position(elapsed),
    polynomial_.velocity(elapsed),
    polynomial_.acceleration(elapsed)};
  if (!finite_state(state)) return {};
  return state;
}

bool QuinticTrajectoryPlanner::satisfies_limits(
  double sample_dt, double max_yaw_vel, double max_yaw_acc) const
{
  if (
    !active_ || !std::isfinite(sample_dt) || sample_dt <= 0.0 ||
    !std::isfinite(max_yaw_vel) || max_yaw_vel <= 0.0 ||
    !std::isfinite(max_yaw_acc) || max_yaw_acc <= 0.0) {
    return false;
  }

  for (double t = 0.0; t < duration(); t += sample_dt) {
    const auto state = sample(t);
    if (
      !finite_state(state) || std::abs(state.yaw_vel) > max_yaw_vel ||
      std::abs(state.yaw_acc) > max_yaw_acc) {
      return false;
    }
  }

  const auto end = sample(duration());
  return finite_state(end) && std::abs(end.yaw_vel) <= max_yaw_vel &&
         std::abs(end.yaw_acc) <= max_yaw_acc;
}

bool QuinticTrajectoryPlanner::active() const { return active_; }

bool QuinticTrajectoryPlanner::finished(double elapsed) const
{
  return active_ && std::isfinite(elapsed) && elapsed >= duration();
}

double QuinticTrajectoryPlanner::duration() const { return polynomial_.duration(); }

void QuinticTrajectoryPlanner::reset()
{
  polynomial_.reset();
  active_ = false;
}

}  // namespace auto_aim
