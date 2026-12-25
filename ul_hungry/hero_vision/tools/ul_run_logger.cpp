#include "tools/ul_run_logger.hpp"

#include <algorithm>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <system_error>

#include "tools/logger.hpp"

namespace tools
{
namespace
{

constexpr double kRadToDeg = 57.29577951308232;

double rad_to_deg(double rad) noexcept { return rad * kRadToDeg; }

}  // namespace

RunLogger::RunLogger(const RunOptions & options)
{
  run_dir_ = make_run_dir(options.output_root);
  std::filesystem::create_directories(run_dir_ / "logs");
  std::filesystem::create_directories(run_dir_ / "configs");

  // 让 spdlog 也写入本次运行目录，而不是全局 logs/。
  set_log_file((run_dir_ / "logs" / "system.log").string());

  std::vector<std::string> notes;
  if (!options.config_path.empty()) {
    copy_file_if_exists(
      options.config_path,
      run_dir_ / "configs" / std::filesystem::path(options.config_path).filename(), notes);
  }
  if (!options.ul_config_path.empty()) {
    copy_file_if_exists(
      options.ul_config_path,
      run_dir_ / "configs" / std::filesystem::path(options.ul_config_path).filename(), notes);
  }
  if (!options.layout_path.empty()) {
    copy_file_if_exists(options.layout_path, run_dir_ / "plotjuggler_layout.xml", notes);
  }

  tx_0x22_.open(run_dir_ / "logs" / "0x22_tx.jsonl", std::ios::out | std::ios::trunc);
  rx_0x23_.open(run_dir_ / "logs" / "0x23_rx.jsonl", std::ios::out | std::ios::trunc);
  rx_0x24_.open(run_dir_ / "logs" / "0x24_rx.jsonl", std::ios::out | std::ios::trunc);
  events_.open(run_dir_ / "logs" / "events.jsonl", std::ios::out | std::ios::trunc);
  telemetry_.open(run_dir_ / "logs" / "telemetry.jsonl", std::ios::out | std::ios::trunc);

  start_mono_ns_ = now_mono_ns();
  write_manifest(options, notes);
}

RunLogger::~RunLogger()
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto * stream : {&tx_0x22_, &rx_0x23_, &rx_0x24_, &events_, &telemetry_}) {
    if (stream->is_open()) {
      stream->flush();
      stream->close();
    }
  }
}

std::int64_t RunLogger::now_mono_ns()
{
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
}

std::string RunLogger::wall_time_string(bool file_safe)
{
  const auto now = std::chrono::system_clock::now();
  const auto now_c = std::chrono::system_clock::to_time_t(now);
  std::tm now_tm{};
#ifdef _WIN32
  localtime_s(&now_tm, &now_c);
#else
  localtime_r(&now_c, &now_tm);
#endif
  char buffer[64];
  std::strftime(buffer, sizeof(buffer), file_safe ? "%Y%m%d_%H%M%S" : "%Y-%m-%d %H:%M:%S", &now_tm);
  return buffer;
}

std::filesystem::path RunLogger::make_run_dir(const std::string & output_root)
{
  const std::string root = output_root.empty() ? "runs" : output_root;
  std::filesystem::create_directories(root);

  const auto now = std::chrono::system_clock::now();
  const auto now_c = std::chrono::system_clock::to_time_t(now);
  std::tm now_tm{};
#ifdef _WIN32
  localtime_s(&now_tm, &now_c);
#else
  localtime_r(&now_c, &now_tm);
#endif
  char base[64];
  std::strftime(base, sizeof(base), "%Y%m%d_%H%M%S", &now_tm);
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    now.time_since_epoch()).count() % 1000;
  std::ostringstream name;
  name << base << '_' << std::setw(3) << std::setfill('0') << ms;

  std::filesystem::path candidate = std::filesystem::path(root) / name.str();
  int suffix = 1;
  while (std::filesystem::exists(candidate)) {
    candidate = std::filesystem::path(root) / (name.str() + "_" + std::to_string(suffix++));
  }
  std::filesystem::create_directories(candidate);
  return candidate;
}

void RunLogger::copy_file_if_exists(
  const std::string & source, const std::filesystem::path & target,
  std::vector<std::string> & notes) const
{
  if (source.empty()) return;
  std::error_code ec;
  const auto source_path = std::filesystem::path(source);
  if (!std::filesystem::exists(source_path, ec)) {
    notes.push_back("config not found: " + source);
    return;
  }
  std::filesystem::create_directories(target.parent_path(), ec);
  std::filesystem::copy_file(
    source_path, target, std::filesystem::copy_options::overwrite_existing, ec);
  if (ec) {
    notes.push_back("copy failed: " + source + " -> " + target.string() + ": " + ec.message());
  }
}

void RunLogger::write_manifest(const RunOptions & options, const std::vector<std::string> & notes)
{
  nlohmann::json manifest;
  manifest["run_dir"] = run_dir_.string();
  manifest["start_wall_time"] = wall_time_string(false);
  manifest["start_mono_ns"] = start_mono_ns_;
  manifest["clock"] = "std::chrono::steady_clock (CLOCK_MONOTONIC)";
  manifest["config_path"] = options.config_path;
  manifest["ul_config_path"] = options.ul_config_path;
  manifest["layout_path"] = options.layout_path;
  manifest["record_video"] = options.record_video;
  manifest["invocation"] = options.invocation;
  manifest["files"] = nlohmann::json::array({
    "logs/0x22_tx.jsonl", "logs/0x23_rx.jsonl", "logs/0x24_rx.jsonl",
    "logs/events.jsonl", "logs/telemetry.jsonl", "logs/system.log",
    "plotjuggler_layout.xml", "configs"});
  if (options.invocation.find("standard_mpc_ul")!=std::string::npos) manifest["files"].push_back("logs/vision_diag.jsonl");
  if (options.record_video) {
    manifest["files"].push_back("video.avi");
    manifest["files"].push_back("video.txt");
  }
  manifest["notes"] = notes;

  std::ofstream out(run_dir_ / "manifest.json", std::ios::out | std::ios::trunc);
  if (out) out << manifest.dump(2) << '\n';
}

void RunLogger::write_json_line_locked(std::ofstream & stream, const nlohmann::json & value)
{
  if (!stream.is_open()) return;
  stream << value.dump() << '\n';
  stream.flush();
}

nlohmann::json RunLogger::base_event_locked(const char * event, std::int64_t mono_ns) const
{
  nlohmann::json value;
  value["event"] = event;
  value["t_mono_ns"] = mono_ns;
  value["t_rel_s"] = static_cast<double>(mono_ns - start_mono_ns_) / 1.0e9;
  return value;
}

void RunLogger::write_event_locked(
  const char * event, std::int64_t mono_ns, nlohmann::json extra)
{
  auto value = base_event_locked(event, mono_ns);
  if (extra.is_object()) {
    for (auto it = extra.begin(); it != extra.end(); ++it) {
      value[it.key()] = it.value();
    }
  }
  write_json_line_locked(events_, value);
}

void RunLogger::write_mode_change_locked(
  const char * source, const char * field, std::int64_t mono_ns, std::uint8_t old_raw,
  std::uint8_t new_raw, const char * old_name, const char * new_name)
{
  nlohmann::json extra;
  extra["source"] = source;
  extra["field"] = field;
  extra["old_raw"] = static_cast<int>(old_raw);
  extra["new_raw"] = static_cast<int>(new_raw);
  extra["old_name"] = old_name;
  extra["new_name"] = new_name;
  write_event_locked("mode_change", mono_ns, std::move(extra));
}

void RunLogger::write_reject_change_locked(
  std::int64_t mono_ns, std::uint8_t old_raw, std::uint8_t new_raw)
{
  nlohmann::json extra;
  extra["source"] = "0x24_rx";
  extra["field"] = "reject_reason";
  extra["old_raw"] = static_cast<int>(old_raw);
  extra["new_raw"] = static_cast<int>(new_raw);
  extra["old_name"] = ul::reject_reason_name(old_raw);
  extra["new_name"] = ul::reject_reason_name(new_raw);
  write_event_locked("reject_reason_change", mono_ns, std::move(extra));
}

void RunLogger::log_command_tx(const ul::CommandTxSample & sample)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto value = base_event_locked("0x22_tx", sample.mono_ns);
  value["seq"] = sample.seq;
  value["interval_ms"] = sample.interval_ms;
  value["vision_mode"] = static_cast<int>(sample.vision_mode);
  value["vision_mode_name"] = ul::vision_mode_name(sample.vision_mode);
  value["spin_target"] = sample.spin_target;

  value["yaw_rad"] = sample.yaw_rad;
  value["yaw_deg"] = rad_to_deg(sample.yaw_rad);
  value["yaw_velocity_rad_s"] = sample.yaw_velocity_rad_s;
  value["yaw_velocity_deg_s"] = rad_to_deg(sample.yaw_velocity_rad_s);
  value["yaw_acceleration_rad_s2"] = sample.yaw_acceleration_rad_s2;
  value["yaw_acceleration_deg_s2"] = rad_to_deg(sample.yaw_acceleration_rad_s2);
  value["pitch_rad"] = sample.pitch_rad;
  value["pitch_deg"] = rad_to_deg(sample.pitch_rad);

  value["control_requested"] = sample.control_requested;
  value["fire_requested"] = sample.fire_requested;
  value["can_fire_snapshot"] = sample.can_fire_permitted;
  value["launcher_installed"] = sample.launcher_installed;
  value["frame_id"] = sample.frame_id;

  write_json_line_locked(tx_0x22_, value);

  if (has_last_vision_mode_ && last_vision_mode_ != sample.vision_mode) {
    write_mode_change_locked(
      "0x22_tx", "vision_mode", sample.mono_ns, last_vision_mode_, sample.vision_mode,
      ul::vision_mode_name(last_vision_mode_), ul::vision_mode_name(sample.vision_mode));
  }
  has_last_vision_mode_ = true;
  last_vision_mode_ = sample.vision_mode;
}

void RunLogger::log_feedback_rx(const ul::FeedbackRxSample & sample)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto value = base_event_locked("0x23_rx", sample.mono_ns);
  value["ros_stamp_ns"]=sample.ros_stamp_ns;
  value["ros_received_ns"]=sample.ros_received_ns;
  value["seq"] = sample.seq;
  value["interval_ms"] = sample.interval_ms;
  value["accepted"] = sample.accepted;
  value["online"] = sample.online;
  value["gimbal_mode"] = static_cast<int>(sample.gimbal_mode);
  value["gimbal_mode_name"] = ul::gimbal_mode_name(sample.gimbal_mode);

  value["yaw_rad"] = sample.yaw_rad;
  value["yaw_deg"] = rad_to_deg(sample.yaw_rad);
  value["pitch_rad"] = sample.pitch_rad;
  value["pitch_deg"] = rad_to_deg(sample.pitch_rad);
  value["yaw_velocity_rad_s"] = sample.yaw_velocity_rad_s;
  value["yaw_velocity_deg_s"] = rad_to_deg(sample.yaw_velocity_rad_s);
  value["yaw_acceleration_rad_s2"] = sample.yaw_acceleration_rad_s2;
  value["yaw_acceleration_deg_s2"] = rad_to_deg(sample.yaw_acceleration_rad_s2);
  value["frame_id"] = sample.frame_id;

  write_json_line_locked(rx_0x23_, value);

  if (sample.accepted) {
    if (has_last_gimbal_mode_ && last_gimbal_mode_ != sample.gimbal_mode) {
      write_mode_change_locked(
        "0x23_rx", "gimbal_mode", sample.mono_ns, last_gimbal_mode_, sample.gimbal_mode,
        ul::gimbal_mode_name(last_gimbal_mode_), ul::gimbal_mode_name(sample.gimbal_mode));
    }
    has_last_gimbal_mode_ = true;
    last_gimbal_mode_ = sample.gimbal_mode;
  }
}

void RunLogger::log_shoot_status_rx(const ul::ShootStatusRxSample & sample)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto value = base_event_locked("0x24_rx", sample.mono_ns);
  value["seq"] = sample.seq;
  value["interval_ms"] = sample.interval_ms;
  value["trusted"] = sample.trusted;
  value["can_fire"] = sample.can_fire;
  value["reject_reason_raw"] = static_cast<int>(sample.reject_reason);
  value["reject_reason_name"] = ul::reject_reason_name(sample.reject_reason);
  value["bullet_speed_mmps"] = sample.bullet_speed_mmps;
  value["bullet_speed_mps"] = static_cast<double>(sample.bullet_speed_mmps) / 1000.0;
  value["launcher_state"] = static_cast<int>(sample.launcher_state);
  value["launcher_state_name"] = ul::launcher_state_name(sample.launcher_state);
  value["frame_id"] = sample.frame_id;

  write_json_line_locked(rx_0x24_, value);

  if (has_last_reject_reason_ && last_reject_reason_ != sample.reject_reason) {
    write_reject_change_locked(sample.mono_ns, last_reject_reason_, sample.reject_reason);
  }
  has_last_reject_reason_ = true;
  last_reject_reason_ = sample.reject_reason;

  if (has_last_can_fire_ && last_can_fire_ != sample.can_fire) {
    nlohmann::json extra;
    extra["source"] = "0x24_rx";
    extra["field"] = "can_fire";
    extra["old_value"] = last_can_fire_;
    extra["new_value"] = sample.can_fire;
    write_event_locked("can_fire_change", sample.mono_ns, std::move(extra));
  }
  has_last_can_fire_ = true;
  last_can_fire_ = sample.can_fire;

  if (has_last_launcher_state_ && last_launcher_state_ != sample.launcher_state) {
    nlohmann::json extra;
    extra["source"] = "0x24_rx";
    extra["field"] = "launcher_state";
    extra["old_raw"] = static_cast<int>(last_launcher_state_);
    extra["new_raw"] = static_cast<int>(sample.launcher_state);
    extra["old_name"] = ul::launcher_state_name(last_launcher_state_);
    extra["new_name"] = ul::launcher_state_name(sample.launcher_state);
    write_event_locked("launcher_state_change", sample.mono_ns, std::move(extra));
  }
  has_last_launcher_state_ = true;
  last_launcher_state_ = sample.launcher_state;
}

void RunLogger::log_telemetry(const nlohmann::json & data)
{
  if (!data.is_object()) return;
  const std::int64_t mono_ns = data.contains("t_mono_ns") && data["t_mono_ns"].is_number() ?
    data["t_mono_ns"].get<std::int64_t>() : now_mono_ns();
  nlohmann::json value = data;
  value["t_mono_ns"] = mono_ns;
  value["t_rel_s"] = static_cast<double>(mono_ns - start_mono_ns_) / 1.0e9;

  std::lock_guard<std::mutex> lock(mutex_);
  write_json_line_locked(telemetry_, value);
}

}  // namespace tools
