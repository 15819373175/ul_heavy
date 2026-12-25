#include "spin_intercept.hpp"
#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include <algorithm>
#include <cmath>
#include <utility>

namespace auto_aim::spin {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kOmegaEpsilon = 1e-6;       // rad/s：低于该值视为不旋转
constexpr double kMinCenterDistance = 1e-3;  // m

// 映射到 [0, 2π)
double wrap_positive(double angle)
{
  double a = std::fmod(angle, kTwoPi);
  if (a < 0.0) a += kTwoPi;
  return a;
}

InterceptResult fail(InterceptResult result, const char * status)
{
  result.valid = false;
  result.status = status;
  return result;
}

}  // namespace

InterceptResult intercept(const InterceptInput & in, const InterceptConfig & cfg)
{
  InterceptResult r;
  r.state_age_s = in.state_age_s;

  // ── 1. 输入合法性（fail-closed）──
  const auto & x = in.x;
  if (x.size() != 11) return fail(std::move(r), "BAD EKF SHAPE");
  if (!x.allFinite()) return fail(std::move(r), "NONFINITE EKF");
  if (in.armor_count != 4) return fail(std::move(r), "MODEL MISMATCH");
  if (in.diverged) return fail(std::move(r), "DIVERGED");
  if (!in.converged) return fail(std::move(r), "WARMUP");
  if (
    !std::isfinite(in.state_age_s) || in.state_age_s < -0.05 ||
    in.state_age_s > cfg.max_state_age_s) {
    return fail(std::move(r), "STATE AGE");
  }

  // x = [cx, vx, cy, vy, cz, vz, phase, omega, r, dr, dh]
  const Eigen::Vector3d position(x[0], x[2], x[4]);
  const Eigen::Vector3d velocity(x[1], x[3], x[5]);
  const double phase = x[6];
  const double omega = x[7];
  const double radius = x[8];
  const double radius_2 = x[8] + x[9];
  const double delta_height = x[10];
  r.omega = omega;
  r.radius = radius;
  r.radius_2 = radius_2;
  r.delta_height = delta_height;

  if (!(radius > 0.05 && radius < 0.5) || !(radius_2 > 0.05 && radius_2 < 0.5)) {
    return fail(std::move(r), "BAD RADIUS");
  }
  if (std::abs(delta_height) > cfg.height_tolerance_m) {
    return fail(std::move(r), "HEIGHT MISMATCH");
  }
  if (!std::isfinite(in.bullet_speed) || in.bullet_speed <= 0.0) {
    return fail(std::move(r), "BULLET SPEED");
  }
  if (
    !std::isfinite(cfg.armor_width_m) || cfg.armor_width_m <= 0.0 ||
    !std::isfinite(cfg.fire_lead_latency_s) || cfg.fire_lead_latency_s < 0.0) {
    return fail(std::move(r), "BAD CONFIG");
  }

  // ── 2. 求正前方拦截点（与弹丸飞行时间耦合，固定点迭代）──
  const double lead = in.state_age_s + cfg.fire_lead_latency_s;
  const Eigen::Vector2d center_xy(position.x(), position.y());
  const Eigen::Vector2d muzzle_xy(in.muzzle.x(), in.muzzle.y());

  // 几何 + 弹道：给定飞行时间，返回该时刻的拦截点与瞄准角
  auto solve_geometry = [&](
                          double fly_time, Eigen::Vector3d & front, double & theta_front,
                          double & yaw, double & pitch, double & out_fly_time) -> const char * {
    const double meet_delay = lead + fly_time;
    const Eigen::Vector3d center_arr = position + velocity * meet_delay;
    const Eigen::Vector2d u(center_arr.x() - in.muzzle.x(), center_arr.y() - in.muzzle.y());
    const double horizontal = u.norm();
    if (!(horizontal > radius + kMinCenterDistance)) return "TOO CLOSE";
    // 正前方拦截点：圆周上“面向枪口”的点（枪口 -> 中心连线与圆周的近端交点）
    front = Eigen::Vector3d(
      center_arr.x() - radius * u.x() / horizontal, center_arr.y() - radius * u.y() / horizontal,
      center_arr.z());
    // 板 i 的外法线 = -[cos θ_i, sin θ_i]；正对枪口时 θ_i = 中心相对枪口的方位角
    theta_front = std::atan2(u.y(), u.x());

    const Eigen::Vector2d front_xy(front.x(), front.y());
    const double ballistic_distance = (front_xy - muzzle_xy).norm();
    const double ballistic_height = front.z() - in.muzzle.z();
    tools::Trajectory trajectory(in.bullet_speed, ballistic_distance, ballistic_height);
    if (trajectory.unsolvable) return "BALLISTIC UNSOLVABLE";
    yaw = std::atan2(front.y() - in.muzzle.y(), front.x() - in.muzzle.x());
    pitch = trajectory.pitch;
    out_fly_time = trajectory.fly_time;
    return nullptr;
  };

  double flight = 0.0;
  {
    // 初值：按“中心水平距离 - 半径”估计飞行时间，仅作迭代起点
    const double guess_distance = std::max(0.05, (center_xy - muzzle_xy).norm() - radius);
    tools::Trajectory guess(in.bullet_speed, guess_distance, position.z() - in.muzzle.z());
    flight = guess.unsolvable ? 0.0 : guess.fly_time;
  }

  Eigen::Vector3d front = Eigen::Vector3d::Zero();
  double theta_front = 0.0;
  double front_yaw = 0.0;
  double front_pitch = 0.0;
  double next_flight = flight;
  const char * error = nullptr;
  for (int iter = 0; iter < 4; ++iter) {
    error = solve_geometry(flight, front, theta_front, front_yaw, front_pitch, next_flight);
    if (error != nullptr) return fail(std::move(r), error);
    if (std::abs(next_flight - flight) < 1e-9) break;
    flight = next_flight;
  }
  // 用收敛后的飞行时间再做一次最终计算，保证结果与 flight 严格自洽
  error = solve_geometry(flight, front, theta_front, front_yaw, front_pitch, next_flight);
  if (error != nullptr) return fail(std::move(r), error);
  flight = next_flight;

  const double meet_delay = lead + flight;
  const Eigen::Vector3d center_arr = position + velocity * meet_delay;

  r.valid = true;
  r.status = "OK";
  r.center = center_arr;
  r.front_point = front;
  r.front_yaw = front_yaw;
  r.front_pitch = front_pitch;
  r.theta_front = theta_front;
  r.flight_time_s = flight;
  r.meet_delay_s = meet_delay;

  // ── 3. 预测弹丸到达时四块板的位置 / 朝向 / 命中窗口 ──
  const double half_width = cfg.armor_width_m * 0.5;
  const double lead_after_now = cfg.fire_lead_latency_s + flight;  // now -> 到达
  int best = -1;
  double best_abs_error = std::numeric_limits<double>::infinity();
  double next_window = std::numeric_limits<double>::infinity();

  for (int i = 0; i < 4; ++i) {
    InterceptPlate plate;
    plate.id = i;
    const bool side = (i % 2 == 1);  // 板 1/3 用半径 r2 与侧板高度
    const double ri = side ? radius_2 : radius;
    const double zi = center_arr.z() + (side ? delta_height : 0.0);

    const double theta = tools::limit_rad(phase + i * kPi / 2.0 + omega * meet_delay);
    plate.yaw = theta;
    plate.xyz = Eigen::Vector3d(
      center_arr.x() - ri * std::cos(theta), center_arr.y() - ri * std::sin(theta), zi);
    plate.angular_error = tools::limit_rad(theta - theta_front);
    // 切向偏差（垂直于枪口->中心连线的横向偏移）与朝向一致性
    plate.lateral_error = ri * std::sin(plate.angular_error);
    plate.facing = std::cos(plate.angular_error);
    plate.hit_angle = std::asin(std::min(1.0, half_width / ri));
    plate.in_window = plate.facing > 0.0 && std::abs(plate.lateral_error) <= half_width;
    r.plates[i] = plate;

    if (std::abs(plate.angular_error) < best_abs_error) {
      best_abs_error = std::abs(plate.angular_error);
      best = i;
    }

    // 从现在起，该板下一次进入“发射窗口”的等待时间：
    //   板到达正前方的时刻 t_front -> 窗口 [t_front - hit/|ω|, t_front + hit/|ω|]
    //   -> 发射窗口还要再提前 (latency + flight)
    double wait = 0.0;
    if (std::abs(omega) > kOmegaEpsilon) {
      const double theta_now = phase + i * kPi / 2.0 + omega * in.state_age_s;
      const double to_front =
        (omega > 0.0) ? wrap_positive(theta_front - theta_now) / omega
                      : wrap_positive(theta_now - theta_front) / (-omega);
      const double entry = to_front - plate.hit_angle / std::abs(omega) - lead_after_now;
      if (plate.in_window) {
        wait = 0.0;
      } else if (entry > 0.0) {
        wait = entry;
      } else {
        // 该板本次窗口已过去：下次要等一整圈
        wait = entry + kTwoPi / std::abs(omega);
      }
    } else {
      // 不旋转（或角速度不可分辨）：只有当前正对枪口才可能命中
      wait = plate.in_window ? 0.0 : std::numeric_limits<double>::infinity();
    }
    next_window = std::min(next_window, wait);
  }

  r.best_plate = best;
  if (best >= 0) {
    const auto & plate = r.plates[best];
    r.best_angular_error = plate.angular_error;
    r.best_lateral_error = plate.lateral_error;
    r.hit_angle = plate.hit_angle;
    r.in_window = plate.in_window;
    r.window_duration_s = std::abs(omega) > kOmegaEpsilon
                            ? 2.0 * plate.hit_angle / std::abs(omega)
                            : std::numeric_limits<double>::infinity();
  }
  r.time_to_window_s = r.in_window ? 0.0 : next_window;
  return r;
}

nlohmann::json InterceptResult::telemetry() const
{
  using J = nlohmann::json;
  auto num = [this](double value) { return valid && std::isfinite(value) ? J(value) : J(nullptr); };
  auto integer = [this](long long value) { return valid ? J(value) : J(nullptr); };

  J data = {
    {"spin_aim_valid", int(valid)},
    {"spin_aim_status", status},
    {"spin_aim_window_open", int(valid && in_window)},
    {"spin_aim_front_x_m", num(front_point.x())},
    {"spin_aim_front_y_m", num(front_point.y())},
    {"spin_aim_front_z_m", num(front_point.z())},
    {"spin_aim_center_x_m", num(center.x())},
    {"spin_aim_center_y_m", num(center.y())},
    {"spin_aim_center_z_m", num(center.z())},
    {"spin_aim_yaw_rad", num(front_yaw)},
    {"spin_aim_pitch_rad", num(front_pitch)},
    {"spin_aim_theta_front_rad", num(theta_front)},
    {"spin_aim_omega_rad_s", num(omega)},
    {"spin_aim_radius_m", num(radius)},
    {"spin_aim_flight_time_s", num(flight_time_s)},
    {"spin_aim_meet_delay_s", num(meet_delay_s)},
    {"spin_aim_state_age_s", num(state_age_s)},
    {"spin_aim_best_plate", integer(best_plate)},
    {"spin_aim_best_error_deg", valid ? num(best_angular_error * 180.0 / kPi) : J(nullptr)},
    {"spin_aim_best_lateral_m", num(best_lateral_error)},
    {"spin_aim_hit_angle_deg", valid ? num(hit_angle * 180.0 / kPi) : J(nullptr)},
    {"spin_aim_window_duration_s", num(window_duration_s)},
    {"spin_aim_time_to_window_s", num(time_to_window_s)}};

  for (int i = 0; i < 4; ++i) {
    const auto & p = plates[i];
    const std::string prefix = "spin_aim_p" + std::to_string(i) + "_";
    const bool ok = valid && p.id == i;
    data[prefix + "x_m"] = ok && std::isfinite(p.xyz.x()) ? J(p.xyz.x()) : J(nullptr);
    data[prefix + "y_m"] = ok && std::isfinite(p.xyz.y()) ? J(p.xyz.y()) : J(nullptr);
    data[prefix + "z_m"] = ok && std::isfinite(p.xyz.z()) ? J(p.xyz.z()) : J(nullptr);
    data[prefix + "yaw_rad"] = ok && std::isfinite(p.yaw) ? J(p.yaw) : J(nullptr);
    data[prefix + "error_deg"] =
      ok && std::isfinite(p.angular_error) ? J(p.angular_error * 180.0 / kPi) : J(nullptr);
    data[prefix + "lateral_m"] =
      ok && std::isfinite(p.lateral_error) ? J(p.lateral_error) : J(nullptr);
    data[prefix + "facing"] = ok && std::isfinite(p.facing) ? J(p.facing) : J(nullptr);
    data[prefix + "in_window"] = ok ? J(int(p.in_window)) : J(nullptr);
  }
  return data;
}

}  // namespace auto_aim::spin
