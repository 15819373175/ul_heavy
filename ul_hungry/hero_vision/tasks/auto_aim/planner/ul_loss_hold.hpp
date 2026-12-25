#pragma once
#include <chrono>
#include <cmath>
#include "tasks/auto_aim/planner/planner.hpp"

namespace auto_aim::ul {
// Planning thread only. A packet may be read several times between exposures.
class LossHold {
 public:
  using Time = std::chrono::steady_clock::time_point;
  enum class Output { Idle, Live, Hold };

  void reset() { ready_ = holding_ = false; }

  Output apply(Plan & plan, Time now, Time frame, Time observed,
               bool have_observation, bool target_valid, bool online,
               float yaw, float pitch, double timeout_s) {
    const auto age = std::chrono::duration<double>(now - frame).count();
    if (!online || !target_valid || !have_observation ||
        observed == Time{} || observed > frame || frame > now ||
        !(age >= 0 && age <= timeout_s) ||
        !std::isfinite(yaw) || !std::isfinite(pitch)) {
      reset();
      plan = Plan{};
      return Output::Idle;
    }
    // mark_observation(t) uses this exact frame timestamp only on a real match.
    if (observed == frame) {
      holding_ = false;
      ready_ = plan.control;
      return Output::Live;
    }
    plan = Plan{};  // discard all predicted angles, derivatives and fire flags
    if (!ready_) return Output::Idle;
    if (!holding_) {
      yaw_ = yaw;
      pitch_ = pitch;
      holding_ = true;
    }
    plan.control = true;
    plan.target_yaw = plan.yaw = yaw_;
    plan.target_pitch = plan.pitch = pitch_;
    plan.current_yaw = yaw;
    plan.current_pitch = pitch;
    return Output::Hold;
  }

 private:
  bool ready_ = false, holding_ = false;
  float yaw_ = 0, pitch_ = 0;
};
}  // namespace auto_aim::ul
