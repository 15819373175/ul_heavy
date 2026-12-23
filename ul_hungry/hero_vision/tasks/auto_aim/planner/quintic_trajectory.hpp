#ifndef AUTO_AIM__QUINTIC_TRAJECTORY_HPP
#define AUTO_AIM__QUINTIC_TRAJECTORY_HPP

#include <array>

namespace auto_aim
{

struct TrajectoryState
{
  double yaw = 0.0;
  double yaw_vel = 0.0;
  double yaw_acc = 0.0;
};

class QuinticPolynomial
{
public:
  bool generate(
    double p0, double v0, double acc0, double p1, double v1, double acc1, double duration);

  double position(double t) const;
  double velocity(double t) const;
  double acceleration(double t) const;
  double jerk(double t) const;
  double duration() const;
  bool valid() const;
  void reset();

private:
  double clamp_time(double t) const;

  std::array<double, 6> coefficients_{};
  double duration_ = 0.0;
  bool valid_ = false;
};

class QuinticTrajectoryPlanner
{
public:
  bool generate(
    const TrajectoryState & start, const TrajectoryState & end, double duration);

  TrajectoryState sample(double elapsed) const;
  bool satisfies_limits(double sample_dt, double max_yaw_vel, double max_yaw_acc) const;

  bool active() const;
  bool finished(double elapsed) const;
  double duration() const;
  void reset();

private:
  QuinticPolynomial polynomial_;
  bool active_ = false;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__QUINTIC_TRAJECTORY_HPP
