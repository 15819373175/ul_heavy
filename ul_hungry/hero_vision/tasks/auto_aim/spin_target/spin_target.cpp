#include "spin_target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tools/pitch_diag.hpp"
#include <fmt/format.h>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <numeric>

namespace auto_aim::spin {
Snapshot Diagnostics::capture(
  const Tracker & tracker, std::uint64_t id, Time t, bool paused, bool pose)
{
  Frame input{id, t, tracker.state()};
  input.paused = paused;
  input.pose_available = pose;
  if (!paused) {
    // pd::row is reset at camera read. set_target records init_x even on a
    // same-frame reset after a long gap. A rejected target is not in targets.
    input.initialized = pd::row.contains("init_x");
    input.diverged = pd::row.value("diverged", false);
    if (input.state != "lost" || input.initialized || pd::row.contains("predict_x"))
      input.target = &tracker.diagnostic_target();
    if (input.target && tracker.has_observation())
      input.observed = tracker.last_observation_time();
  }
  return inspect(input);
}

Snapshot Diagnostics::inspect(const Frame & f)
{
  Snapshot s;
  s.frame_id = f.id;
  s.stamp = f.stamp;
  s.tracker = f.state;
  s.pose_available = f.pose_available;
  s.initialized = f.initialized;
  s.diagnostics_only = config_.diagnostics_only;
  if (f.initialized) ++generation_;
  s.generation = generation_;
  s.reinitialized = f.initialized && generation_ > 1;
  s.diverged = f.diverged;
  if (f.paused || !f.target) {
    s.status = f.paused ? "ROI PAUSED" : (f.diverged ? "DIVERGED" : "NO TARGET");
    return s;
  }
  const auto & target = *f.target;
  const auto & ekf = target.ekf();
  s.count = target.armor_count();
  s.last_id = target.last_id;
  s.converged = target.convergence_latched();
  if (f.observed) {
    s.age_ms = std::chrono::duration<double, std::milli>(f.stamp - *f.observed).count();
    s.observed = f.stamp == *f.observed;
  }
  if (ekf.x.size() != 11 || ekf.P.rows() != 11 || ekf.P.cols() != 11) {
    s.status = "BAD EKF SHAPE";
    return s;
  }
  s.finite = ekf.x.allFinite() && ekf.P.allFinite();
  if (!s.finite) {
    s.status = "NONFINITE EKF";
    s.diverged = true;
    return s;
  }
  s.x = ekf.x;
  s.diverged = s.diverged || target.diverged();
  const auto & failures = ekf.recent_nis_failures;
  const bool nis_rejected = std::accumulate(failures.begin(), failures.end(), 0) >=
    0.4 * ekf.window_size;
  if (s.count != config_.armor_count) s.status = "MODEL MISMATCH";
  else if (s.diverged) s.status = "DIVERGED";
  else if (nis_rejected) s.status = "NIS REJECTED";
  else if (s.tracker == "lost") s.status = "LOST";
  else if (std::abs(s.x[10]) > config_.height_tolerance_m) s.status = "HEIGHT MISMATCH";
  else {
    // Reuse the original model, including alternating radii and heights.
    // The stored phase points from plate toward centre. The outward radial
    // vector therefore has the opposite sign, independent of camera pose.
    s.plates = target.armor_xyza_list();
    s.model_match = s.plates.size() == 4;
    for (std::size_t i = 0; i < s.plates.size(); ++i) {
      const auto & p = s.plates[i];
      const double theta = s.x[6] + i * CV_PI / 2;
      const double r = i % 2 ? s.radius2() : s.x[8];
      const Eigen::Vector2d outward(-std::cos(theta), -std::sin(theta));
      const Eigen::Vector2d offset(p[0] - s.x[0], p[1] - s.x[2]);
      if (!p.allFinite() || (offset - r * outward).norm() > 1e-6 ||
          std::abs(std::remainder(p[3] - theta, 2 * CV_PI)) > 1e-6)
        s.model_match = false;
    }
    if (!s.model_match) s.status = "GEOMETRY MISMATCH";
    else if (!s.age_ms) s.status = "NO OBSERVATION";
    else if (*s.age_ms < 0) s.status = "CLOCK ERROR";
    else if (!s.observed) s.status = "PREDICT ONLY";
    else if (s.initialized) s.status = s.reinitialized ? "REINITIALIZED" : "INITIALIZED";
    else if (!s.converged || f.state != "tracking") s.status = "WARMUP";
    else if (!s.pose_available) s.status = "POSE UNAVAILABLE";
    else {
      s.status = "TRACKING";
      s.valid = true;
    }
  }
  return s;
}

nlohmann::json Snapshot::telemetry() const
{
  using J = nlohmann::json;
  J data = {
    {"t_mono_ns", pd::ns(stamp)}, {"camera_frame_id", frame_id},
    {"spin_frame_id", frame_id}, {"spin_diagnostics_only", int(diagnostics_only)},
    {"spin_tracker_state", tracker}, {"spin_ekf_status", status},
    {"spin_model_match", int(model_match)}, {"spin_armor_count", count},
    {"spin_last_armor_id", last_id}, {"spin_finite", int(finite)},
    {"spin_diverged", int(diverged)}, {"spin_converged", int(converged)},
    {"spin_valid", int(valid)}, {"spin_pose_available", int(pose_available)},
    {"spin_initialized", int(initialized)}, {"spin_reinitialized", int(reinitialized)},
    {"spin_generation", generation}, {"spin_observed_this_frame", int(observed)},
    {"spin_has_observation", int(age_ms.has_value())},
    {"spin_observation_age_ms", age_ms ? J(*age_ms) : J(nullptr)}};
  constexpr const char * names[] = {"center_x_m", "vx_m_s", "center_y_m", "vy_m_s",
    "center_z_m", "vz_m_s", "phase_rad", "omega_rad_s", "radius_1_m", "delta_radius_m",
    "delta_height_m"};
  for (int i = 0; i < 11; ++i)
    data[std::string("spin_") + names[i]] = finite ? J(x[i]) : J(nullptr);
  data["spin_radius_2_m"] = finite && count == 4 ? J(radius2()) : J(nullptr);
  data["spin_phase_deg"] = finite ? J(phase_deg()) : J(nullptr);
  data["spin_omega_rpm"] = finite ? J(rpm()) : J(nullptr);
  return data;
}

void Diagnostics::overlay(
  cv::Mat & image, const Snapshot & s, Solver & solver, double scale,
  const InterceptResult * intercept) const
{
  if (!config_.enabled || !config_.debug_overlay || image.empty()) return;
  const cv::Scalar accent(230, 202, 75), green(148, 225, 100), amber(78, 182, 255);
  const auto color = s.valid ? green : amber;
  auto marker = [&](double x, double y, double z, int id) {
    const bool center = id < 0;
    const auto text = center ? std::string("C") : fmt::format("A{}", id);
    // world2pixel drops points behind the camera. Project one at a time to retain IDs.
    const auto p = solver.world2pixel({cv::Point3f(x, y, z)});
    if (p.empty()) return;
    const double u = p[0].x * scale, v = p[0].y * scale;
    if (!(u >= 0 && v >= 0 && u < image.cols && v < image.rows)) return;
    const cv::Point pixel(cvRound(u), cvRound(v));
    cv::drawMarker(image, pixel, accent, center ? cv::MARKER_DIAMOND : cv::MARKER_TILTED_CROSS,
                   center ? 18 : 10, 2, cv::LINE_AA);
    // Opposite plates often project onto the same pixel. Keep the anchor
    // exact and put the labels in separate quadrants around the centre.
    const cv::Point offsets[] = {{-29, 19}, {9, -8}, {9, 19}, {-29, -8}};
    cv::Point label = pixel + (center ? cv::Point(-5, -22) : offsets[id]);
    label.x = std::clamp(label.x, 0, std::max(0, image.cols - 22));
    label.y = std::clamp(label.y, std::min(12, image.rows - 1), image.rows - 1);
    cv::putText(image, text, label, cv::FONT_HERSHEY_SIMPLEX, 0.45, accent, 1, cv::LINE_AA);
  };
  if (s.model_match) {
    if (config_.show_rotation_center) marker(s.x[0], s.x[2], s.x[4], -1);
    if (config_.show_estimated_armors) {
      int i = 0;
      for (const auto & p : s.plates) marker(p[0], p[1], p[2], i++);
    }
  }

  // 正前方拦截点（F）与弹丸到达时刻的预测板位（P0..P3）：仅在拦截预测有效时绘制。
  if (intercept != nullptr && intercept->valid) {
    auto label_marker = [&](const Eigen::Vector3d & xyz, const std::string & text,
                            cv::Scalar ink, int type) {
      if (!xyz.allFinite()) return;
      const auto p =
        solver.world2pixel({cv::Point3f(float(xyz.x()), float(xyz.y()), float(xyz.z()))});
      if (p.empty()) return;
      const double u = p[0].x * scale, v = p[0].y * scale;
      if (!(u >= 0 && v >= 0 && u < image.cols && v < image.rows)) return;
      const cv::Point pixel(cvRound(u), cvRound(v));
      cv::drawMarker(image, pixel, ink, type, 12, 2, cv::LINE_AA);
      cv::Point label = pixel + cv::Point(7, -7);
      label.x = std::clamp(label.x, 0, std::max(0, image.cols - 22));
      label.y = std::clamp(label.y, std::min(12, image.rows - 1), image.rows - 1);
      cv::putText(image, text, label, cv::FONT_HERSHEY_SIMPLEX, 0.45, ink, 1, cv::LINE_AA);
    };
    label_marker(
      intercept->front_point, "F", intercept->in_window ? green : amber,
      cv::MARKER_TRIANGLE_UP);
    for (int i = 0; i < 4; ++i) {
      const auto & plate = intercept->plates[i];
      if (plate.id != i) continue;
      label_marker(
        plate.xyz, fmt::format("P{}", i), plate.in_window ? green : cv::Scalar(170, 180, 190),
        cv::MARKER_SQUARE);
    }
  }

  // Append after resize. The original HUD, tracking boxes and ROI stay at their original pixels.
  const int left = image.cols;
  cv::Mat canvas;
  cv::copyMakeBorder(image, canvas, 0, std::max(0, 780 - image.rows), 0, 390,
                     cv::BORDER_CONSTANT | cv::BORDER_ISOLATED, cv::Scalar(30, 25, 18));
  image = canvas;
  int row = 27;
  auto line = [&](const std::string & text, cv::Scalar ink = cv::Scalar(233, 231, 225)) {
    const int width = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 1, 1, nullptr).width;
    cv::putText(image, text, {left + 15, row}, cv::FONT_HERSHEY_SIMPLEX,
                std::min(0.53, 356.0 / std::max(1, width)), ink, 1, cv::LINE_AA);
    row += 24;
  };
  auto number = [&](int i) { return s.finite ? fmt::format("{:.4f}", s.x[i]) : "--"; };
  line("MODE: SPIN TARGET", accent);
  // 诊断模式与跟随+开火模式共用同一套 EKF/叠加层，只在此处区分标题。
  line(config_.diagnostics_only ? "DIAGNOSTICS ONLY  /  NO TX"
                                : "FOLLOW + FIRE  /  UL AIM PIPELINE",
       config_.diagnostics_only ? amber : green);
  line(fmt::format("FRAME ID: {}", s.frame_id));
  line("TRACKER STATE: " + s.tracker);
  if (config_.show_ekf_status) {
    line("EKF STATUS: " + s.status, color);
    line(fmt::format("FINITE {}   CONVERGED {}   VALID {}", s.finite, s.converged, s.valid), color);
    line(fmt::format("GEN {}   INIT {}   REINIT {}", s.generation, s.initialized, s.reinitialized));
  }
  line(fmt::format("ARMOR COUNT: {} / 4  {}", s.count,
       s.count && s.count != 4 ? "MODEL MISMATCH" : ""), color);
  line(fmt::format("LAST ARMOR ID: {}", s.last_id < 0 ? "--" : std::to_string(s.last_id)));
  line("OBSERVATION AGE: " + (s.age_ms ? fmt::format("{:.1f} ms", *s.age_ms) : "--"));
  line(fmt::format("POSE {}   OBSERVED {}", s.pose_available ? "OK" : "N/A", s.observed), color);
  line(fmt::format("CENTER XYZ (m): {} {} {}", number(0), number(2), number(4)));
  line("RADIUS 1 (m): " + number(8));
  line("RADIUS 2 (m): " + (s.finite && s.count == 4 ? fmt::format("{:.4f}", s.radius2()) : "--"));
  line("DELTA RADIUS (m): " + number(9));
  line("DELTA HEIGHT (m): " + number(10));
  line("OMEGA RAD/S: " + number(7));
  line("OMEGA RPM: " + (s.finite ? fmt::format("{:.2f}", s.rpm()) : "--"));
  line("PHASE DEG: " + (s.finite ? fmt::format("{:.2f}", s.phase_deg()) : "--"));
  if (!config_.show_ekf_status && !s.model_match) line("MODEL: " + s.status, amber);

  // ── 正前方拦截 / 等待 / 命中窗口（跟随+开火模式的瞄准依据）──
  if (intercept != nullptr) {
    const bool ok = intercept->valid;
    line(
      "INTERCEPT: " + intercept->status,
      ok ? (intercept->in_window ? green : accent) : amber);
    if (ok) {
      line(
        fmt::format(
          "FRONT XYZ (m): {:.3f} {:.3f} {:.3f}", intercept->front_point.x(),
          intercept->front_point.y(), intercept->front_point.z()),
        accent);
      line(
        fmt::format(
          "FLIGHT: {:.3f} s   MEET: {:.3f} s", intercept->flight_time_s,
          intercept->meet_delay_s));
      line(
        fmt::format(
          "AIM PLATE: {}   ERR: {:+.2f} deg   LATERAL: {:+.3f} m", intercept->best_plate,
          intercept->best_angular_error * 180.0 / CV_PI, intercept->best_lateral_error));
      line(
        fmt::format(
          "HIT WINDOW: {}   HALF: {:.2f} deg   DUR: {:.3f} s",
          intercept->in_window ? "OPEN" : "CLOSED", intercept->hit_angle * 180.0 / CV_PI,
          intercept->window_duration_s),
        intercept->in_window ? green : amber);
      line(
        fmt::format("NEXT WINDOW IN: {:.3f} s", intercept->time_to_window_s),
        intercept->in_window ? green : cv::Scalar(233, 231, 225));
      for (int i = 0; i < 4; ++i) {
        const auto & plate = intercept->plates[i];
        if (plate.id != i) continue;
        line(
          fmt::format(
            "P{}  err: {:+.1f} deg  face: {:+.2f}  {}", i,
            plate.angular_error * 180.0 / CV_PI, plate.facing,
            plate.in_window ? "HIT" : "--"),
          plate.in_window ? green : cv::Scalar(233, 231, 225));
      }
    }
  }
}
}  // namespace auto_aim::spin
