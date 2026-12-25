#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>
#include <string>

#include "armor.hpp"
#include "solver.hpp"
#include "target.hpp"
#include "tasks/omniperception/perceptron.hpp"
#include "tools/thread_safe_queue.hpp"

namespace auto_aim
{
class Tracker
{
public:
  Tracker(const std::string & config_path, Solver & solver);

  std::string state() const;
  // Only inspect on the camera thread, before the next track() call.
  const Target & diagnostic_target() const { return target_; }

  std::list<Target> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    bool use_enemy_color = true);

  std::tuple<omniperception::DetectionResult, std::list<Target>> track(
    const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
    std::chrono::steady_clock::time_point t, bool use_enemy_color = true);

  // ─────────────────────────────────────────────────────────────────────
  // 真实观测时效（只读，不改变 EKF 模型 / 跟踪状态机 / 匹配策略）
  //
  // last_timestamp_ 是“本帧处理时间”，每帧都会被刷新，因此**不能**用它判断
  // 目标是否还在被真实观测：目标丢失后 EKF 仍在预测，last_timestamp_ 仍在走。
  //
  // last_observation_time_ 只在 Tracker::set_target()（成功初始化）和
  // Tracker::update_target()（成功关联到同名同型真实装甲板并 target_.update()）
  // 时刷新；单独 predict、目标切换中的空匹配、丢目标都不会刷新它。
  // 目标丢失 / 发散 / 状态机回到 lost 时立即清空，杜绝“沿用旧观测”开火。
  //
  // 时间来源与 track() 的 t 完全一致（相机采集时刻，steady_clock 族），
  // 调用方必须用同一时钟的 now 来做差。
  // ─────────────────────────────────────────────────────────────────────
  struct ObservationStatus
  {
    bool has_observation{false};
    double age_s{0.0};
    bool fresh{false};
  };

  ObservationStatus observation_status(
    std::chrono::steady_clock::time_point now, double max_age_s) const;
  bool has_fresh_observation(std::chrono::steady_clock::time_point now, double max_age_s) const;
  bool has_observation() const { return has_observation_; }
  std::chrono::steady_clock::time_point last_observation_time() const
  {
    return last_observation_time_;
  }

private:
  Solver & solver_;
  Color enemy_color_;
  int min_detect_count_;
  int max_temp_lost_count_;
  int detect_count_;
  int detect_miss_count_;
  int detect_miss_tolerance_;
  int temp_lost_count_;
  int outpost_max_temp_lost_count_;
  int normal_temp_lost_count_;
  int spin_max_temp_lost_count_;
  double spin_w_threshold_;
  std::string state_, pre_state_;
  Target target_;
  std::chrono::steady_clock::time_point last_timestamp_;
  ArmorPriority omni_target_priority_;

  // 最近一次“真实关联到装甲板观测”的时间（见 observation_status 注释）
  std::chrono::steady_clock::time_point last_observation_time_{};
  bool has_observation_{false};

  void mark_observation(std::chrono::steady_clock::time_point t);
  void clear_observation();

  void state_machine(bool found);

  bool set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);

  bool update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP