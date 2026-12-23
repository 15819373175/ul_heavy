#ifndef UL_BCP_BRIDGE__CHASSIS_CONTROL_MUX_HPP_
#define UL_BCP_BRIDGE__CHASSIS_CONTROL_MUX_HPP_

#include <array>
#include <cstddef>

#include "ul_bcp_bridge/bcp_codec.hpp"

namespace ul_bcp
{

enum class ChassisControlSource : std::size_t
{
  kNone = 0,
  kNavigation = 1,
  kVoice = 2,
  kKeyboard = 3,
};

struct ChassisSourceConfig
{
  bool enabled{false};
  int priority{0};
  double timeout_s{0.2};
};

struct ChassisMuxConfig
{
  ChassisSourceConfig navigation{true, 10, 0.2};
  ChassisSourceConfig voice{true, 20, 0.3};
  ChassisSourceConfig keyboard{true, 30, 0.2};
  double switch_debounce_s{0.04};
  std::size_t switch_stop_cycles{1};
  double max_abs_linear_x{2.0};
  double max_abs_linear_y{2.0};
  double max_abs_linear_z{0.0};
  double max_abs_angular_x{0.0};
  double max_abs_angular_y{0.0};
  double max_abs_angular_z{4.0};
};

struct ChassisMuxDecision
{
  ChassisControlSource owner{ChassisControlSource::kNone};
  ChassisCommand command;
  bool valid_source{false};
  bool stopped_for_switch{false};
  bool input_was_limited{false};
};

class ChassisControlMux
{
public:
  explicit ChassisControlMux(ChassisMuxConfig config = {});
  bool valid_configuration() const noexcept;

  bool update(ChassisControlSource source, const ChassisCommand & command, double now_s);
  ChassisMuxDecision select(double now_s);
  void reset();

  ChassisControlSource owner() const noexcept;

private:
  struct SourceState
  {
    ChassisCommand command;
    double update_time_s{0.0};
    bool received{false};
    bool limited{false};
  };

  static std::size_t index(ChassisControlSource source);
  const ChassisSourceConfig & source_config(ChassisControlSource source) const;
  ChassisControlSource best_source(double now_s) const;
  bool source_active(ChassisControlSource source, double now_s) const;
  ChassisCommand limited_command(const ChassisCommand & input, bool & limited) const;

  ChassisMuxConfig config_;
  bool valid_configuration_{false};
  std::array<SourceState, 4> states_{};
  ChassisControlSource owner_{ChassisControlSource::kNone};
  ChassisControlSource candidate_{ChassisControlSource::kNone};
  ChassisControlSource pending_owner_{ChassisControlSource::kNone};
  double candidate_since_s_{0.0};
  std::size_t stop_cycles_remaining_{0};
};

const char * chassis_control_source_name(ChassisControlSource source) noexcept;

}  // namespace ul_bcp

#endif
