#ifndef UL_STAGE1_DIAG_HPP
#define UL_STAGE1_DIAG_HPP

// =============================================================================
// UL MPC Stage-1 离线诊断工具（header-only）
//
// 只被 tests/ul_offline_link_test.cpp 在 --diag-dir 指定时使用。
// 生产目标（standard_mpc_ul）不包含本文件，也不会因此产生任何行为变化。
//
// 内容：
//   1. 诊断窗口解析（"35-65,75-100"）
//   2. 录像时间轴分段（recorded_t 非有限 / 倒退 / 超阈值 → 新片段）
//   3. 逻辑时间轴：段内按 recorded_t 差值推进，跨段按 clamp(Δt, 0, gap) 推进，
//      绝不把 26 s 断档灌进 Tracker/Target 的预测 dt
//   4. 全精度（%.17g）CSV 写入封装
// =============================================================================

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

namespace ul_stage1
{

/// 闭区间窗口，使用原始全局帧号
struct Window
{
  int lo = 0;
  int hi = 0;
  bool contains(int frame) const { return frame >= lo && frame <= hi; }
};

/// 解析 "35-65,75,218-228"；非法片段被忽略，返回空表示未启用。
inline std::vector<Window> parse_windows(const std::string & spec)
{
  std::vector<Window> windows;
  std::string token;
  auto flush = [&windows](const std::string & text) {
    if (text.empty()) return;
    const auto dash = text.find('-');
    try {
      if (dash == std::string::npos) {
        const int v = std::stoi(text);
        windows.push_back({v, v});
      } else {
        const int lo = std::stoi(text.substr(0, dash));
        const int hi = std::stoi(text.substr(dash + 1));
        windows.push_back({std::min(lo, hi), std::max(lo, hi)});
      }
    } catch (...) {
      // 非法片段直接忽略，不影响其它窗口
    }
  };
  for (const char c : spec) {
    if (c == ',' || c == ' ' || c == ';') {
      flush(token);
      token.clear();
    } else {
      token.push_back(c);
    }
  }
  flush(token);
  return windows;
}

inline bool in_windows(const std::vector<Window> & windows, int frame)
{
  for (const auto & w : windows) {
    if (w.contains(frame)) return true;
  }
  return false;
}

inline std::string num(double v)
{
  char buffer[48];
  std::snprintf(buffer, sizeof(buffer), "%.17g", v);
  return std::string(buffer);
}

inline std::string num6(double v)
{
  char buffer[48];
  std::snprintf(buffer, sizeof(buffer), "%.6f", v);
  return std::string(buffer);
}

/// 原始姿态文件的一行
struct PoseRow
{
  double t = 0.0;
  double qw = 0.0;
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
};

struct SegmentInfo
{
  int segment_id = 0;
  int frame_in_segment = 0;
  double algo_t = 0.0;         // 逻辑时间（秒，测试内统一时基）
  double dt_algo = 0.0;        // 本帧相对上一帧的逻辑时间增量（跨段被 clamp）
  bool segment_start = false;  // 本帧是否开启新片段（需要重置 Tracker/Planner）
  bool gap = false;            // 本帧之前是否存在断档 / 时间异常
  bool time_valid = true;      // recorded_t 是否有限
  double raw_dt = 0.0;         // 原始 recorded_t 差值
};

/// 时间轴诊断结果
struct TimeIndex
{
  std::vector<SegmentInfo> frames;  // 与 poses 一一对应（下标 = 全局帧号）
  std::vector<int> segment_first_frame;
  std::vector<double> segment_first_recorded_t;
  std::vector<double> segment_last_recorded_t;
  int segment_count = 0;
  int gap_count = 0;
  double nominal_dt = 0.0;  // 段内 dt 中位数（用于 pacing）
};

/// 依据 recorded_t 切分片段并构造逻辑时间轴。
///
/// 判据（任一成立即开新片段）：
///   - recorded_t 非有限
///   - recorded_t 不再严格递增（时间倒退或重复）
///   - recorded_t 间隔 > gap_threshold
///
/// 逻辑时间：段内 algo_t = 段首 algo_t + (t - 段首 t)；
///           跨段 algo_t = 上一帧 algo_t + clamp(Δt, 0, gap_threshold)。
/// 这样跨段只推进一个受控小步（默认上限 0.2 s），不会把几十秒断档
/// 灌进 Tracker / Target 的预测 dt。
inline TimeIndex build_time_index(const std::vector<PoseRow> & poses, double gap_threshold)
{
  TimeIndex index;
  index.frames.resize(poses.size());
  if (poses.empty()) return index;
  if (!(gap_threshold > 0.0) || !std::isfinite(gap_threshold)) gap_threshold = 0.2;

  std::vector<double> in_segment_dt;
  double algo_base = 0.0;   // 当前段起始逻辑时间
  double seg_first_t = 0.0; // 当前段首个 recorded_t

  for (std::size_t i = 0; i < poses.size(); ++i) {
    SegmentInfo info;
    const auto & pose = poses[i];
    bool start_new = (i == 0);

    if (i > 0) {
      const double dt = pose.t - poses[i - 1].t;
      info.raw_dt = dt;
      if (!std::isfinite(pose.t) || !std::isfinite(poses[i - 1].t) || !(dt > 0.0) ||
          dt > gap_threshold) {
        start_new = true;
        info.gap = true;
      }
    }

    if (start_new) {
      if (i > 0) {
        ++index.gap_count;
        double dt = poses[i].t - poses[i - 1].t;
        if (!std::isfinite(dt) || dt < 0.0) dt = 0.0;
        dt = std::min(dt, gap_threshold);
        info.dt_algo = dt;
        algo_base = index.frames[i - 1].algo_t + dt;
      } else {
        info.dt_algo = 0.0;
        algo_base = 0.0;
      }
      info.segment_id = index.segment_count;
      info.frame_in_segment = 0;
      info.segment_start = true;
      info.algo_t = algo_base;
      seg_first_t = pose.t;
      index.segment_first_frame.push_back(static_cast<int>(i));
      index.segment_first_recorded_t.push_back(pose.t);
      index.segment_last_recorded_t.push_back(pose.t);
      ++index.segment_count;
    } else {
      const SegmentInfo & prev = index.frames[i - 1];
      info.segment_id = prev.segment_id;
      info.frame_in_segment = prev.frame_in_segment + 1;
      info.algo_t = algo_base + (pose.t - seg_first_t);
      info.dt_algo = info.algo_t - prev.algo_t;
      index.segment_last_recorded_t.back() = pose.t;
      if (info.dt_algo > 0.0 && info.dt_algo <= gap_threshold) {
        in_segment_dt.push_back(info.dt_algo);
      }
    }

    info.time_valid = std::isfinite(pose.t);
    index.frames[i] = info;
  }

  if (!in_segment_dt.empty()) {
    std::sort(in_segment_dt.begin(), in_segment_dt.end());
    index.nominal_dt = in_segment_dt[in_segment_dt.size() / 2];
  }
  return index;
}

/// 极简 CSV 写入器：打开失败时静默降级（诊断不得影响测试本身）
class CsvWriter
{
public:
  bool open(const std::string & path, const std::string & header)
  {
    stream_.open(path);
    if (!stream_.is_open()) return false;
    stream_ << header << '\n';
    return true;
  }
  void write(const std::string & line)
  {
    if (stream_.is_open()) stream_ << line << '\n';
  }
  bool is_open() const { return stream_.is_open(); }
  void flush()
  {
    if (stream_.is_open()) stream_.flush();
  }

private:
  std::ofstream stream_;
};

}  // namespace ul_stage1

#endif  // UL_STAGE1_DIAG_HPP
