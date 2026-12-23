#include "ul_bcp_bridge/realtime_command_slots.hpp"

#include <utility>

namespace ul_bcp
{

bool RealtimeCommandSlots::set(
  RealtimeChannel channel, std::vector<std::uint8_t> frame, bool safety)
{
  auto & slot = channel == RealtimeChannel::kChassis ? chassis_ : vision_;
  if (!safety && slot.safety) return false;
  slot.frame = std::move(frame);
  slot.safety = safety;
  return true;
}

std::optional<std::vector<std::uint8_t>> RealtimeCommandSlots::pop()
{
  Slot * selected = nullptr;
  if (chassis_.safety && chassis_.frame) selected = &chassis_;
  else if (vision_.safety && vision_.frame) selected = &vision_;
  else if (chassis_.frame) selected = &chassis_;
  else if (vision_.frame) selected = &vision_;
  if (!selected) return std::nullopt;
  auto frame = std::move(selected->frame);
  selected->frame.reset();
  selected->safety = false;
  return frame;
}

void RealtimeCommandSlots::clear()
{
  chassis_ = {};
  vision_ = {};
}

}  // namespace ul_bcp
