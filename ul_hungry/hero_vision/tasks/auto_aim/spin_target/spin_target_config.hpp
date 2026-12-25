#pragma once
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <yaml-cpp/yaml.h>
#include "spin_intercept.hpp"

namespace auto_aim::spin
{
// 旋转靶两种模式（同一份 4 板等高等外法线 EKF 模型）：
//   diagnostics_only = true  : 原诊断模式（只跟踪 + 诊断叠加层，不发控制 / 不开火）
//   diagnostics_only = false : 新增的跟随+开火模式，复用 standard3 的 UL 自瞄/火控链路
//                              （TargetPacket / Planner MPC / LossHold / 输出安全 / 火控门控），
//                              仅在下发的 0x22 mode 字节置 spin_target(bit7) 标志；
//                              瞄准改为“旋转中心方向 / 正前方拦截点”并等待装甲板转到正前方
//                              再提前请求开火（见 spin_intercept.hpp）。
struct Config
{
  bool enabled = false;
  int armor_count = 4;
  bool equal_height = true, outward_facing = true;
  bool use_original_ekf = true, estimate_radius = true, estimate_omega = true;
  bool debug_overlay = true, show_rotation_center = true, show_estimated_armors = true;
  bool show_ekf_status = true, enable_plotjuggler = true, enable_diagnostics_log = true;
  bool diagnostics_only = true;
  double height_tolerance_m = 0.03;
  // 跟随+开火：正前方拦截 / 提前开火时序参数（仅用于 spin::intercept）
  double fire_lead_latency_s = 0.0;  // 视觉决策 -> 弹丸实际出膛的额外延迟补偿（s）
  double armor_width_m = 0.135;      // 装甲板有效宽度（m），命中窗口半宽 = 该值 / 2

  InterceptConfig intercept_config() const
  {
    InterceptConfig cfg;
    cfg.fire_lead_latency_s = fire_lead_latency_s;
    cfg.armor_width_m = armor_width_m;
    cfg.height_tolerance_m = height_tolerance_m;
    return cfg;
  }

  static Config load(const std::string & path)
  {
    const auto root = YAML::LoadFile(path);
    const auto node = root["spin_target"];
    Config c;
    if (!node.IsDefined()) return c;
    if (!node.IsMap()) throw std::invalid_argument("spin_target must be a mapping");
    std::set<std::string> seen;
    const std::map<std::string, bool *> flags = {
      {"enabled", &c.enabled}, {"equal_height", &c.equal_height},
      {"outward_facing", &c.outward_facing}, {"use_original_ekf", &c.use_original_ekf},
      {"estimate_radius", &c.estimate_radius}, {"estimate_omega", &c.estimate_omega},
      {"debug_overlay", &c.debug_overlay}, {"show_rotation_center", &c.show_rotation_center},
      {"show_estimated_armors", &c.show_estimated_armors}, {"show_ekf_status", &c.show_ekf_status},
      {"enable_plotjuggler", &c.enable_plotjuggler},
      {"enable_diagnostics_log", &c.enable_diagnostics_log}, {"diagnostics_only", &c.diagnostics_only}};
    for (const auto & item : node) {
      const auto key = item.first.as<std::string>();
      if (!seen.insert(key).second) throw std::invalid_argument("duplicate spin_target." + key);
      if (key == "armor_count") c.armor_count = item.second.as<int>();
      else if (key == "height_tolerance_m") c.height_tolerance_m = item.second.as<double>();
      else if (key == "fire_lead_latency_s") c.fire_lead_latency_s = item.second.as<double>();
      else if (key == "armor_width_m") c.armor_width_m = item.second.as<double>();
      else if (flags.count(key)) *flags.at(key) = item.second.as<bool>();
      else throw std::invalid_argument("unknown spin_target." + key);
    }
    if (!seen.count("enabled")) throw std::invalid_argument("spin_target.enabled required");
    if (c.armor_count != 4) throw std::invalid_argument("spin_target.armor_count must be 4");
    // diagnostics_only 允许为 false（新增的跟随+开火模式）；几何模型约束不受模式影响。
    for (const auto & key : {"equal_height","outward_facing","use_original_ekf",
                             "estimate_radius","estimate_omega"}) {
      if (!*flags.at(key)) throw std::invalid_argument(std::string("unsupported spin_target.") + key + "=false");
    }
    if (!std::isfinite(c.height_tolerance_m) || c.height_tolerance_m < 0)
      throw std::invalid_argument("spin_target.height_tolerance_m must be finite and nonnegative");
    if (!std::isfinite(c.fire_lead_latency_s) || c.fire_lead_latency_s < 0.0 ||
        c.fire_lead_latency_s > 0.5)
      throw std::invalid_argument("spin_target.fire_lead_latency_s must be finite and in [0, 0.5]");
    if (!std::isfinite(c.armor_width_m) || c.armor_width_m <= 0.0 || c.armor_width_m > 0.5)
      throw std::invalid_argument("spin_target.armor_width_m must be finite and in (0, 0.5]");
    return c;
  }
};
}  // namespace auto_aim::spin
