#include "ul_bcp_bridge/chassis_control_mux.hpp"

#include <algorithm>
#include <cmath>

namespace ul_bcp
{
namespace
{
bool finite_nonnegative(double value) {return std::isfinite(value) && value >= 0.0;}
bool finite_positive(double value) {return std::isfinite(value) && value > 0.0;}
}

ChassisControlMux::ChassisControlMux(ChassisMuxConfig config)
: config_(config)
{
  valid_configuration_ =
    finite_positive(config_.navigation.timeout_s) && finite_positive(config_.voice.timeout_s) &&
    finite_positive(config_.keyboard.timeout_s) && finite_nonnegative(config_.switch_debounce_s) &&
    finite_nonnegative(config_.max_abs_linear_x) &&
    finite_nonnegative(config_.max_abs_linear_y) && finite_nonnegative(config_.max_abs_linear_z) &&
    finite_nonnegative(config_.max_abs_angular_x) && finite_nonnegative(config_.max_abs_angular_y) &&
    finite_nonnegative(config_.max_abs_angular_z);
}

bool ChassisControlMux::valid_configuration() const noexcept {return valid_configuration_;}

std::size_t ChassisControlMux::index(ChassisControlSource source)
{
  return static_cast<std::size_t>(source);
}

const ChassisSourceConfig & ChassisControlMux::source_config(
  ChassisControlSource source) const
{
  switch (source) {
    case ChassisControlSource::kNavigation: return config_.navigation;
    case ChassisControlSource::kVoice: return config_.voice;
    case ChassisControlSource::kKeyboard: return config_.keyboard;
    default: return config_.navigation;
  }
}

ChassisCommand ChassisControlMux::limited_command(
  const ChassisCommand & input, bool & limited) const
{
  ChassisCommand output = input;
  auto clamp = [&limited](double value, double limit) {
      const double result = std::clamp(value, -limit, limit);
      limited = limited || result != value;
      return result;
    };
  output.linear_x = clamp(input.linear_x, config_.max_abs_linear_x);
  output.linear_y = clamp(input.linear_y, config_.max_abs_linear_y);
  output.linear_z = clamp(input.linear_z, config_.max_abs_linear_z);
  output.angular_x = clamp(input.angular_x, config_.max_abs_angular_x);
  output.angular_y = clamp(input.angular_y, config_.max_abs_angular_y);
  output.angular_z = clamp(input.angular_z, config_.max_abs_angular_z);
  return output;
}

bool ChassisControlMux::update(
  ChassisControlSource source, const ChassisCommand & command, double now_s)
{
  if (!valid_configuration_ || source == ChassisControlSource::kNone ||
    !std::isfinite(now_s) || !std::isfinite(command.linear_x) ||
    !std::isfinite(command.linear_y) || !std::isfinite(command.linear_z) ||
    !std::isfinite(command.angular_x) || !std::isfinite(command.angular_y) ||
    !std::isfinite(command.angular_z))
  {
    return false;
  }
  auto & state = states_.at(index(source));
  state.limited = false;
  state.command = limited_command(command, state.limited);
  state.update_time_s = now_s;
  state.received = true;
  return true;
}

bool ChassisControlMux::source_active(ChassisControlSource source, double now_s) const
{
  if (source == ChassisControlSource::kNone) return false;
  const auto & config = source_config(source);
  const auto & state = states_.at(index(source));
  return config.enabled && state.received && now_s >= state.update_time_s &&
         now_s - state.update_time_s <= config.timeout_s;
}

ChassisControlSource ChassisControlMux::best_source(double now_s) const
{
  ChassisControlSource best = ChassisControlSource::kNone;
  int best_priority = 0;
  for (const auto source : {ChassisControlSource::kNavigation,
      ChassisControlSource::kVoice, ChassisControlSource::kKeyboard})
  {
    if (source_active(source, now_s) &&
      (best == ChassisControlSource::kNone || source_config(source).priority > best_priority))
    {
      best = source;
      best_priority = source_config(source).priority;
    }
  }
  return best;
}

ChassisMuxDecision ChassisControlMux::select(double now_s)
{
  ChassisMuxDecision decision;
  if (!valid_configuration_ || !std::isfinite(now_s)) return decision;

  const auto desired = best_source(now_s);
  if (desired != candidate_) {
    candidate_ = desired;
    candidate_since_s_ = now_s;
  }

  if (stop_cycles_remaining_ > 0U) {
    if (pending_owner_ != ChassisControlSource::kNone &&
      !source_active(pending_owner_, now_s))
    {
      pending_owner_ = ChassisControlSource::kNone;
    }
    --stop_cycles_remaining_;
    decision.stopped_for_switch = true;
    if (stop_cycles_remaining_ == 0U) owner_ = pending_owner_;
    return decision;
  }

  if (desired != owner_) {
    const bool debounce_complete = desired == ChassisControlSource::kNone ||
      now_s - candidate_since_s_ >= config_.switch_debounce_s;
    if (debounce_complete) {
      pending_owner_ = desired;
      owner_ = ChassisControlSource::kNone;
      stop_cycles_remaining_ = config_.switch_stop_cycles;
      if (stop_cycles_remaining_ > 0U) {
        --stop_cycles_remaining_;
        if (stop_cycles_remaining_ == 0U) owner_ = pending_owner_;
        decision.stopped_for_switch = true;
        return decision;
      }
      owner_ = pending_owner_;
    } else if (source_active(owner_, now_s)) {
      const auto & state = states_.at(index(owner_));
      decision.owner = owner_;
      decision.command = state.command;
      decision.valid_source = true;
      decision.input_was_limited = state.limited;
      return decision;
    } else {
      return decision;
    }
  }

  if (source_active(owner_, now_s)) {
    const auto & state = states_.at(index(owner_));
    decision.owner = owner_;
    decision.command = state.command;
    decision.valid_source = true;
    decision.input_was_limited = state.limited;
  }
  return decision;
}

void ChassisControlMux::reset()
{
  states_ = {};
  owner_ = ChassisControlSource::kNone;
  candidate_ = ChassisControlSource::kNone;
  pending_owner_ = ChassisControlSource::kNone;
  candidate_since_s_ = 0.0;
  stop_cycles_remaining_ = 0;
}

ChassisControlSource ChassisControlMux::owner() const noexcept {return owner_;}

const char * chassis_control_source_name(ChassisControlSource source) noexcept
{
  switch (source) {
    case ChassisControlSource::kNavigation: return "navigation";
    case ChassisControlSource::kVoice: return "voice";
    case ChassisControlSource::kKeyboard: return "keyboard";
    default: return "none";
  }
}

}  // namespace ul_bcp
