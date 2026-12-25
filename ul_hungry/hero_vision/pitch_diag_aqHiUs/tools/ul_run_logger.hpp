#ifndef TOOLS__UL_RUN_LOGGER_HPP
#define TOOLS__UL_RUN_LOGGER_HPP

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "tools/ul_comm.hpp"

namespace tools
{

struct RunOptions
{
  std::string output_root{"runs"};
  std::string config_path;
  std::string ul_config_path;
  std::string layout_path{"mpc_layout.xml"};
  std::string invocation;
  bool record_video{false};
};

// 一次标准的 standard_mpc_ul 运行对应一个独立目录。
//
// 目录内容：
//   configs/                  本次使用的标准配置与 UL 通信配置副本
//   plotjuggler_layout.xml    本次 PlotJuggler 布局
//   logs/0x22_tx.jsonl        视觉实际下发的 0x22（单调时钟、字段/单位）
//   logs/0x23_rx.jsonl        收到的 0x23 云台反馈
//   logs/0x24_rx.jsonl        收到的 0x24 发射许可状态（含 reject_reason 原始值与名称）
//   logs/events.jsonl         电控模式 / reject_reason / can_fire / vision_mode 变化事件
//   logs/telemetry.jsonl      主程序调试数据（与实时 PlotJuggler JSON 同源）
//   logs/system.log           spdlog 运行日志
//   video.avi / video.txt  仅 --record=true 时生成
//   manifest.json             运行元信息
//
// 所有原始日志使用同一台机器的 std::chrono::steady_clock（CLOCK_MONOTONIC）。
// 不改变任何控制 / 火控判定，只做旁路记录。
class RunLogger
{
public:
  explicit RunLogger(const RunOptions & options);
  ~RunLogger();

  RunLogger(const RunLogger &) = delete;
  RunLogger & operator=(const RunLogger &) = delete;

  const std::filesystem::path & run_dir() const noexcept { return run_dir_; }

  void log_command_tx(const ul::CommandTxSample & sample);
  void log_feedback_rx(const ul::FeedbackRxSample & sample);
  void log_shoot_status_rx(const ul::ShootStatusRxSample & sample);
  void log_telemetry(const nlohmann::json & data);

private:
  static std::filesystem::path make_run_dir(const std::string & output_root);
  static std::string wall_time_string(bool file_safe);
  static std::int64_t now_mono_ns();

  void copy_file_if_exists(
    const std::string & source, const std::filesystem::path & target,
    std::vector<std::string> & notes) const;
  void write_manifest(const RunOptions & options, const std::vector<std::string> & notes);

  void write_json_line_locked(std::ofstream & stream, const nlohmann::json & value);
  nlohmann::json base_event_locked(const char * event, std::int64_t mono_ns) const;
  void write_event_locked(const char * event, std::int64_t mono_ns, nlohmann::json extra);
  void write_mode_change_locked(
    const char * source, const char * field, std::int64_t mono_ns, std::uint8_t old_raw,
    std::uint8_t new_raw, const char * old_name, const char * new_name);
  void write_reject_change_locked(std::int64_t mono_ns, std::uint8_t old_raw, std::uint8_t new_raw);

  std::filesystem::path run_dir_;
  std::int64_t start_mono_ns_{0};

  std::mutex mutex_;
  std::ofstream tx_0x22_;
  std::ofstream rx_0x23_;
  std::ofstream rx_0x24_;
  std::ofstream events_;
  std::ofstream telemetry_;

  bool has_last_vision_mode_{false};
  std::uint8_t last_vision_mode_{0};
  bool has_last_gimbal_mode_{false};
  std::uint8_t last_gimbal_mode_{0};
  bool has_last_reject_reason_{false};
  std::uint8_t last_reject_reason_{0};
  bool has_last_can_fire_{false};
  bool last_can_fire_{false};
  bool has_last_launcher_state_{false};
  std::uint8_t last_launcher_state_{255};
};

}  // namespace tools

#endif  // TOOLS__UL_RUN_LOGGER_HPP
