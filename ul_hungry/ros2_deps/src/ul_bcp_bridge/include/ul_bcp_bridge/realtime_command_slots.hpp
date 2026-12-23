#ifndef UL_BCP_BRIDGE__REALTIME_COMMAND_SLOTS_HPP_
#define UL_BCP_BRIDGE__REALTIME_COMMAND_SLOTS_HPP_

#include <cstdint>
#include <optional>
#include <vector>

namespace ul_bcp
{

enum class RealtimeChannel {kChassis, kVision};

// Two latest-value slots for 0x12 and 0x22. A queued safety value cannot be
// replaced by a normal command before it is popped.
class RealtimeCommandSlots
{
public:
  bool set(RealtimeChannel channel, std::vector<std::uint8_t> frame, bool safety);
  std::optional<std::vector<std::uint8_t>> pop();
  void clear();

private:
  struct Slot
  {
    std::optional<std::vector<std::uint8_t>> frame;
    bool safety{false};
  };
  Slot chassis_;
  Slot vision_;
};

}  // namespace ul_bcp

#endif
