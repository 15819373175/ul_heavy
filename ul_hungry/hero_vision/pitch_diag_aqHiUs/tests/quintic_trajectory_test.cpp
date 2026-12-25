#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

#include "tasks/auto_aim/planner/quintic_trajectory.hpp"

namespace
{
constexpr double EPS = 1e-8;

bool near(double actual, double expected, double tolerance = EPS)
{
  return std::abs(actual - expected) <= tolerance;
}

void check_finite(const auto_aim::TrajectoryState & state)
{
  assert(std::isfinite(state.yaw));
  assert(std::isfinite(state.yaw_vel));
  assert(std::isfinite(state.yaw_acc));
}
}  // namespace

int main()
{
  using auto_aim::QuinticPolynomial;
  using auto_aim::QuinticTrajectoryPlanner;
  using auto_aim::TrajectoryState;

  {
    QuinticPolynomial polynomial;
    assert(polynomial.generate(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0));
    assert(polynomial.valid());
    assert(near(polynomial.duration(), 1.0));
    assert(std::isfinite(polynomial.jerk(0.5)));
    assert(near(polynomial.position(-1.0), 0.0));
    assert(near(polynomial.position(2.0), 1.0));
  }

  {
    QuinticTrajectoryPlanner planner;
    assert(planner.generate({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 1.0));
    const auto start = planner.sample(0.0);
    const auto end = planner.sample(1.0);
    assert(near(start.yaw, 0.0));
    assert(near(start.yaw_vel, 0.0));
    assert(near(start.yaw_acc, 0.0));
    assert(near(end.yaw, 1.0));
    assert(near(end.yaw_vel, 0.0));
    assert(near(end.yaw_acc, 0.0));
    assert(near(planner.sample(-1.0).yaw, 0.0));
    assert(near(planner.sample(2.0).yaw, 1.0));
    assert(!planner.finished(0.5));
    assert(planner.finished(1.0));
    planner.reset();
    assert(!planner.active());
  }

  {
    QuinticTrajectoryPlanner planner;
    const TrajectoryState start{0.2, 0.7, -0.3};
    const TrajectoryState end{1.1, -0.4, 0.2};
    assert(planner.generate(start, end, 0.8));
    const auto actual_start = planner.sample(0.0);
    const auto actual_end = planner.sample(0.8);
    assert(near(actual_start.yaw, start.yaw));
    assert(near(actual_start.yaw_vel, start.yaw_vel));
    assert(near(actual_start.yaw_acc, start.yaw_acc));
    assert(near(actual_end.yaw, end.yaw));
    assert(near(actual_end.yaw_vel, end.yaw_vel));
    assert(near(actual_end.yaw_acc, end.yaw_acc));
  }

  {
    constexpr double pi = 3.14159265358979323846;
    const double start_yaw = 179.0 * pi / 180.0;
    const double end_yaw = -179.0 * pi / 180.0;
    QuinticTrajectoryPlanner planner;
    assert(planner.generate({start_yaw, 0.0, 0.0}, {end_yaw, 0.0, 0.0}, 1.0));
    const auto end = planner.sample(1.0);
    assert(near(end.yaw - start_yaw, 2.0 * pi / 180.0, 1e-7));
  }

  {
    const TrajectoryState start{0.0, 0.0, 0.0};
    const TrajectoryState end{1.0, 0.0, 0.0};
    constexpr double max_yaw_vel = 5.0;
    constexpr double max_yaw_acc = 20.0;
    constexpr double sample_dt = 0.001;

    QuinticTrajectoryPlanner short_planner;
    assert(short_planner.generate(start, end, 0.05));
    assert(!short_planner.satisfies_limits(sample_dt, max_yaw_vel, max_yaw_acc));

    QuinticTrajectoryPlanner selected;
    double selected_duration = 0.0;
    for (double duration = 0.05; duration <= 1.0 + 1e-9; duration += 0.05) {
      QuinticTrajectoryPlanner candidate;
      assert(candidate.generate(start, end, duration));
      if (candidate.satisfies_limits(sample_dt, max_yaw_vel, max_yaw_acc)) {
        selected = candidate;
        selected_duration = duration;
        break;
      }
    }
    assert(selected.active());
    assert(selected_duration > 0.05);
    assert(selected.satisfies_limits(sample_dt, max_yaw_vel, max_yaw_acc));
  }

  {
    QuinticTrajectoryPlanner planner;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    assert(!planner.generate({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.0));
    assert(!planner.generate({nan, 0.0, 0.0}, {1.0, 0.0, 0.0}, 1.0));
    assert(!planner.generate({0.0, 0.0, 0.0}, {inf, 0.0, 0.0}, 1.0));
    check_finite(planner.sample(0.5));
  }

  std::cout << "quintic_trajectory_test passed\n";
  return 0;
}
