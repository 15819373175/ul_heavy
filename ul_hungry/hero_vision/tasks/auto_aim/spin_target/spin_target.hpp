#pragma once
#include "spin_target_config.hpp"
#include "spin_intercept.hpp"
#include "tasks/auto_aim/target.hpp"
#include <chrono>
#include <cstdint>
#include <optional>
#include <nlohmann/json.hpp>

namespace auto_aim {
class Solver;
class Tracker;

namespace spin {
using Time = std::chrono::steady_clock::time_point;

struct Frame {
  std::uint64_t id{};
  Time stamp{};
  std::string state;
  const Target * target = nullptr;  // borrow during inspect() only
  std::optional<Time> observed;
  bool initialized = false;
  bool diverged = false;
  bool paused = false;
  bool pose_available = false;
};

struct Snapshot {
  std::uint64_t frame_id{}, generation{};
  Time stamp{};
  std::string tracker, status;
  int count = 0, last_id = -1;
  bool finite = false, converged = false, diverged = false;
  bool observed = false, initialized = false, reinitialized = false, valid = false;
  bool model_match = false, pose_available = false;
  bool diagnostics_only = true;  // true=原诊断模式；false=跟随+开火模式
  std::optional<double> age_ms;
  Eigen::VectorXd x;
  std::vector<Eigen::Vector4d> plates;
  double radius2() const { return x[8] + x[9]; }
  double rpm() const { return x[7] * 30.0 / CV_PI; }
  double phase_deg() const { return x[6] * 180.0 / CV_PI; }
  nlohmann::json telemetry() const;
};

class Diagnostics {
public:
  explicit Diagnostics(Config config) : config_(config) {}
  Snapshot inspect(const Frame & input);
  Snapshot capture(const Tracker & tracker, std::uint64_t id, Time t, bool paused, bool pose);
  void overlay(cv::Mat & image, const Snapshot & snap, Solver & solver, double scale = 1.0,
               const InterceptResult * intercept = nullptr) const;
private:
  Config config_;
  std::uint64_t generation_ = 0;
};
}  // namespace spin
}  // namespace auto_aim
