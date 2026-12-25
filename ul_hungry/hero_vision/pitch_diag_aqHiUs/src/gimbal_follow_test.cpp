#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <list>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include <fmt/core.h>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include "io/camera.hpp"
#ifdef SP_VISION_UL_ROS2
#include "io/gimbal/gimbal_bridge_client.hpp"
#else
#include "io/gimbal/gimbal.hpp"
#endif
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/thread_safe_queue.hpp"

using namespace std::chrono_literals;

namespace
{

constexpr double kRadToDeg = 57.29577951308232;
constexpr double kDegToRad = 0.017453292519943295;

enum class ControlMode : int
{
  kVision = 0,
  kSweep = 1,
  kManual = 2
};

const char * mode_name(ControlMode mode)
{
  switch (mode) {
    case ControlMode::kVision: return "vision";
    case ControlMode::kSweep: return "sweep";
    case ControlMode::kManual: return "manual";
    default: return "unknown";
  }
}

ControlMode parse_mode(const std::string & text)
{
  if (text == "vision") return ControlMode::kVision;
  if (text == "sweep") return ControlMode::kSweep;
  if (text == "manual") return ControlMode::kManual;
  throw std::runtime_error("unknown --mode: " + text + " (expect vision/sweep/manual)");
}

struct DetectionFrame
{
  cv::Mat img;
  std::list<auto_aim::Armor> armors;
  std::chrono::steady_clock::time_point t;
};

struct FollowHud
{
  std::atomic<float> target_yaw_deg{0.0F};
  std::atomic<float> target_pitch_deg{0.0F};
  std::atomic<float> plan_yaw_deg{0.0F};
  std::atomic<float> plan_pitch_deg{0.0F};
  std::atomic<float> cmd_yaw_error_deg{0.0F};
  std::atomic<float> cmd_pitch_error_deg{0.0F};
  std::atomic<float> aim_yaw_error_deg{0.0F};
  std::atomic<float> aim_pitch_error_deg{0.0F};
  std::atomic<bool> has_target{false};
  std::atomic<bool> plan_control{false};
  std::atomic<int> target_armor_id{-1};
  std::atomic<int> armor_count{0};
};

cv::Rect armor_box(const auto_aim::Armor & armor)
{
  // YOLO+ROI 构造函数会把 offset 加到 points，但不会修正 box；统一以 points 为准。
  if (!armor.points.empty()) return cv::boundingRect(armor.points);
  if (armor.box.width > 0 && armor.box.height > 0) return armor.box;
  return {};
}

double overlap_ratio(const cv::Rect & a, const cv::Rect & b)
{
  const auto intersection = a & b;
  const int inter_area = intersection.width * intersection.height;
  if (inter_area <= 0) return 0.0;
  const int min_area = std::max(1, std::min(a.width * a.height, b.width * b.height));
  return static_cast<double>(inter_area) / static_cast<double>(min_area);
}

int choose_target_armor_index(
  const std::vector<cv::Rect> & target_boxes, const std::vector<cv::Rect> & detected_boxes,
  const cv::Size & image_size)
{
  if (target_boxes.empty()) return -1;

  int best_index = 0;
  double best_score = -1.0;
  for (std::size_t i = 0; i < target_boxes.size(); ++i) {
    double score = 0.0;
    for (const auto & detected : detected_boxes) {
      score = std::max(score, overlap_ratio(target_boxes[i], detected));
    }
    if (score <= 0.0) {
      const cv::Point center(target_boxes[i].x + target_boxes[i].width / 2,
                             target_boxes[i].y + target_boxes[i].height / 2);
      const double dx = center.x - image_size.width / 2.0;
      const double dy = center.y - image_size.height / 2.0;
      score = -std::hypot(dx, dy);
    }
    if (score > best_score) {
      best_score = score;
      best_index = static_cast<int>(i);
    }
  }
  return best_index;
}

}  // namespace

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | configs/standard3.yaml | 视觉 yaml 配置文件路径}"
  "{ul-config      | configs/ul_bridge_client.yaml | UL ROS2 bridge 配置}"
  "{mode m         | vision | 控制模式：vision=跟随识别目标；sweep=正弦摆动；manual=键盘给目标角}"
  "{enable e       | | 兼容保留：云台/摩擦轮启停由电控决定，视觉只持续发送 0x22 数据}"
  "{sweep-yaw-amp  | 10.0 | sweep 模式 yaw 摆幅（度）}"
  "{sweep-pitch-amp| 3.0 | sweep 模式 pitch 摆幅（度）}"
  "{sweep-hz       | 0.10 | sweep 模式频率（Hz）}"
  "{key-step-deg   | 2.0 | manual 模式每次按键步进（度）}"
  "{record r       | | 保存带 HUD 画面视频路径（.avi，如 records/follow.avi）；留空不录制}"
  "{raw-record     | | 保存原始相机 BGR 帧到文件（宽高与帧数写入同名 .txt）；留空不录制}"
  "{debug-csv      | | 输出逐帧检测框/预测框诊断 CSV；留空不写}"
  "{record-fps     | 30.0 | 录制视频帧率（fps）}";

int main(int argc, char * argv[])
{
  // OpenCV CommandLineParser 对 `--key value`（空格形式）只把 key 记成 true。
  // 这里先统一归一化成 `--key=value`，让 `--mode sweep` 与 `--mode=sweep` 都能用。
  std::vector<std::string> normalized;
  normalized.reserve(static_cast<std::size_t>(argc) * 2);
  normalized.emplace_back(argv[0]);
  const auto takes_value = [](const std::string & arg) {
    return arg == "--mode" || arg == "-m" || arg == "--ul-config" ||
           arg == "--sweep-yaw-amp" || arg == "--sweep-pitch-amp" ||
           arg == "--sweep-hz" || arg == "--key-step-deg" ||
           arg == "--record" || arg == "-r" || arg == "--record-fps" ||
           arg == "--raw-record" || arg == "--debug-csv";
  };
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (takes_value(arg) && i + 1 < argc) {
      const std::string value = argv[++i];
      if (arg == "-m") arg = "--mode";
      if (arg == "-r") arg = "--record";
      normalized.push_back(arg + "=" + value);
    } else {
      normalized.push_back(arg);
    }
  }
  std::vector<char *> normalized_argv;
  normalized_argv.reserve(normalized.size());
  for (auto & arg : normalized) normalized_argv.push_back(arg.data());

  cv::CommandLineParser cli(
    static_cast<int>(normalized_argv.size()), normalized_argv.data(), keys);
  const auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  double spin_w_threshold = 0.8;
  try {
    auto yaml = YAML::LoadFile(config_path);
    if (yaml["spin_w_threshold"]) spin_w_threshold = yaml["spin_w_threshold"].as<double>();
  } catch (const std::exception & e) {
    tools::logger()->warn("[FollowTest] spin_w_threshold load failed: {}", e.what());
  }

  ControlMode initial_mode;
  try {
    initial_mode = parse_mode(cli.get<std::string>("mode"));
  } catch (const std::exception & e) {
    tools::logger()->error("[FollowTest] {}", e.what());
    return 2;
  }

  tools::Exiter exiter;
  tools::Plotter plotter;

  io::Camera camera(config_path);
#ifndef SP_VISION_UL_ROS2
  io::Gimbal gimbal(config_path);
#else
  const auto ul_config_path = cli.get<std::string>("ul-config");
  io::GimbalBridgeClient gimbal(ul_config_path);
#endif
  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);

  // 相机线程只负责采集 + 推理；检测结果覆盖式入队，显示/跟踪始终用最新帧。
  tools::ThreadSafeQueue<DetectionFrame, true> detection_queue(1);
  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  std::atomic<bool> quit{false};
  std::atomic<ControlMode> mode{initial_mode};
  std::atomic<float> manual_yaw_rad{0.0F};
  std::atomic<float> manual_pitch_rad{0.0F};
  std::atomic<bool> manual_initialized{false};
  FollowHud hud;

  const float sweep_yaw_amp = static_cast<float>(cli.get<double>("sweep-yaw-amp") * kDegToRad);
  const float sweep_pitch_amp = static_cast<float>(cli.get<double>("sweep-pitch-amp") * kDegToRad);
  const double sweep_hz = cli.get<double>("sweep-hz");
  const float key_step_rad = static_cast<float>(cli.get<double>("key-step-deg") * kDegToRad);

  const std::string record_path = cli.get<std::string>("record");
  double record_fps = cli.get<double>("record-fps");
  if (!std::isfinite(record_fps) || record_fps < 1.0 || record_fps > 120.0) {
    tools::logger()->warn(
      "[FollowTest] 非法 --record-fps={}，回退到 30.0", record_fps);
    record_fps = 30.0;
  }

  bool recording = !record_path.empty();
  cv::VideoWriter video_writer;
  int recorded_frames = 0;
  if (recording) {
    const auto parent = std::filesystem::path(record_path).parent_path();
    if (!parent.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(parent, ec);
    }
    tools::logger()->info(
      "[FollowTest] 录制带 HUD 视频: {} (fps={:.1f})", record_path, record_fps);
  }

  const std::string debug_csv_path = cli.get<std::string>("debug-csv");
  FILE * debug_csv = nullptr;
  if (!debug_csv_path.empty()) {
    const auto parent = std::filesystem::path(debug_csv_path).parent_path();
    if (!parent.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(parent, ec);
    }
    debug_csv = std::fopen(debug_csv_path.c_str(), "w");
    if (debug_csv != nullptr) {
      std::fprintf(
        debug_csv,
        "frame_t,armor_count,det_count,planner_id,draw_id,matched_id,ekf_angle_deg,"
        "ekf_w_dps,ekf_r,ekf_l,red_cx,red_cy,red_w,red_h,det_cx,det_cy,det_w,det_h,dx,dy,"
        "gimbal_yaw_deg,plan_yaw_deg,target_yaw_deg\n");
    } else {
      tools::logger()->error("[FollowTest] 无法打开诊断 CSV: {}", debug_csv_path);
    }
  }

  const std::string raw_record_path = cli.get<std::string>("raw-record");
  FILE * raw_fp = nullptr;
  int raw_width = 0;
  int raw_height = 0;
  unsigned long long raw_frames = 0;
  if (!raw_record_path.empty()) {
    const auto parent = std::filesystem::path(raw_record_path).parent_path();
    if (!parent.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(parent, ec);
    }
    raw_fp = std::fopen(raw_record_path.c_str(), "wb");
    if (!raw_fp) {
      tools::logger()->error("[FollowTest] 无法打开原始帧文件: {}", raw_record_path);
    } else {
      tools::logger()->info("[FollowTest] 录制原始相机帧: {}", raw_record_path);
    }
  }

  auto detect_thread = std::thread([&]() {
    cv::Mat img;
    std::chrono::steady_clock::time_point t;
    while (!quit.load() && !exiter.exit()) {
      camera.read(img, t);
      if (raw_fp != nullptr && !img.empty() && img.isContinuous()) {
        if (raw_width == 0) {
          raw_width = img.cols;
          raw_height = img.rows;
        }
        if (img.cols == raw_width && img.rows == raw_height &&
            img.elemSize() == 3U) {
          const std::size_t bytes =
            static_cast<std::size_t>(raw_width) * static_cast<std::size_t>(raw_height) * 3U;
          if (std::fwrite(img.data, 1U, bytes, raw_fp) == bytes) {
            ++raw_frames;
            if ((raw_frames % 30ULL) == 0ULL) std::fflush(raw_fp);
          }
        }
      }
      auto armors = yolo.detect(img);
      DetectionFrame frame;
      frame.img = img.clone();
      frame.armors = std::move(armors);
      frame.t = t;
      detection_queue.push(frame);
    }
  });

  auto plan_thread = std::thread([&]() {
    auto_aim::Planner planner(config_path);
    const auto t0 = std::chrono::steady_clock::now();
    auto last_mode = mode.load();

    bool sweep_initialized = false;
    std::chrono::steady_clock::time_point sweep_start;
    float sweep_yaw0 = 0.0F;
    float sweep_pitch0 = 0.0F;

    while (!quit.load()) {
      const auto now = std::chrono::steady_clock::now();
      const auto gs = gimbal.state();
      const bool alive = gimbal.is_gimbal_alive();
      const auto current_mode = mode.load();

      if (current_mode != last_mode) {
        sweep_initialized = false;
        manual_initialized.store(false);
        last_mode = current_mode;
        tools::logger()->info("[FollowTest] control mode -> {}", mode_name(current_mode));
      }

      float cmd_yaw = gs.yaw;
      float cmd_yaw_vel = 0.0F;
      float cmd_yaw_acc = 0.0F;
      float cmd_pitch = gs.pitch;
      float target_yaw = gs.yaw;
      float target_pitch = gs.pitch;
      bool has_control = false;
      bool has_target = false;
      bool spin_target = false;
      int armor_id = -1;
      std::optional<auto_aim::Target> planning_target;

      if (current_mode == ControlMode::kVision) {
        auto target = target_queue.empty() ? std::optional<auto_aim::Target>{} :
                                             target_queue.front();
        has_target = target.has_value();
        planning_target = target;

#ifdef SP_VISION_UL_ROS2
        const double bullet_speed = gimbal.bullet_speed_status().mps;
#else
        const double bullet_speed = gs.bullet_speed;
#endif
        auto plan = planner.plan(target, bullet_speed, gs.yaw, gs.yaw_vel, gs.pitch);
        if (target.has_value()) armor_id = planner.debug_armor_id;
        if (planning_target.has_value()) {
          const auto x = planning_target->ekf_x();
          spin_target = (planning_target->name == auto_aim::ArmorName::outpost) ||
                        (x.size() >= 8 && std::isfinite(x[7]) &&
                         std::abs(x[7]) > spin_w_threshold);
        }
        if (plan.control) {
          target_yaw = plan.target_yaw;
          target_pitch = plan.target_pitch;
          cmd_yaw = plan.yaw;
          cmd_yaw_vel = plan.yaw_vel;
          cmd_yaw_acc = plan.yaw_acc;
          cmd_pitch = plan.pitch;
          has_control = true;
        }
      } else if (current_mode == ControlMode::kSweep) {
        if (!sweep_initialized && alive) {
          sweep_yaw0 = gs.yaw;
          sweep_pitch0 = gs.pitch;
          sweep_start = now;
          sweep_initialized = true;
        }
        if (sweep_initialized) {
          const double omega = 2.0 * M_PI * sweep_hz;
          const double elapsed = tools::delta_time(now, sweep_start);
          const double s = std::sin(omega * elapsed);
          const double c = std::cos(omega * elapsed);
          cmd_yaw = static_cast<float>(sweep_yaw0 + sweep_yaw_amp * s);
          cmd_yaw_vel = static_cast<float>(sweep_yaw_amp * omega * c);
          cmd_yaw_acc = static_cast<float>(-sweep_yaw_amp * omega * omega * s);
          cmd_pitch = sweep_pitch0 + sweep_pitch_amp * static_cast<float>(s);
          target_yaw = cmd_yaw;
          target_pitch = cmd_pitch;
          has_control = true;
        }
      } else {  // manual
        if (!manual_initialized.load() && alive) {
          manual_yaw_rad.store(gs.yaw);
          manual_pitch_rad.store(gs.pitch);
          manual_initialized.store(true);
        }
        if (manual_initialized.load()) {
          cmd_yaw = manual_yaw_rad.load();
          cmd_pitch = manual_pitch_rad.load();
          target_yaw = cmd_yaw;
          target_pitch = cmd_pitch;
          has_control = true;
        }
      }

      // 绝对 pitch 保护：Bridge/UL 配置上限为 60°，这里先压到 55°，避免被适配层拒绝。
      cmd_pitch = std::clamp(
        cmd_pitch, static_cast<float>(-55.0 * kDegToRad), static_cast<float>(55.0 * kDegToRad));
      target_pitch = std::clamp(
        target_pitch, static_cast<float>(-55.0 * kDegToRad),
        static_cast<float>(55.0 * kDegToRad));

      // 启停由电控（遥控器）决定；视觉只在有有效目标/轨迹时持续发送 0x22 数据。
      const bool control = alive && has_control;
      if (control) {
        // 只发 mode=1（控制、不请求开火）；fire 恒为 false。
        // 上板参数暂不参与调优，spin_target 不下发（保持上板默认增益）。
        gimbal.send(true, false, cmd_yaw, cmd_yaw_vel, cmd_yaw_acc, cmd_pitch, false);
      } else {
        gimbal.send(false, false, 0, 0, 0, 0);
      }

      const float cmd_yaw_err = static_cast<float>(tools::limit_rad(cmd_yaw - gs.yaw));
      const float cmd_pitch_err = cmd_pitch - gs.pitch;
      const float aim_yaw_err = static_cast<float>(tools::limit_rad(target_yaw - gs.yaw));
      const float aim_pitch_err = target_pitch - gs.pitch;

      hud.target_yaw_deg.store(target_yaw * kRadToDeg);
      hud.target_pitch_deg.store(target_pitch * kRadToDeg);
      hud.plan_yaw_deg.store(cmd_yaw * kRadToDeg);
      hud.plan_pitch_deg.store(cmd_pitch * kRadToDeg);
      hud.cmd_yaw_error_deg.store(cmd_yaw_err * kRadToDeg);
      hud.cmd_pitch_error_deg.store(cmd_pitch_err * kRadToDeg);
      hud.aim_yaw_error_deg.store(aim_yaw_err * kRadToDeg);
      hud.aim_pitch_error_deg.store(aim_pitch_err * kRadToDeg);
      hud.has_target.store(has_target);
      hud.plan_control.store(control);
      hud.target_armor_id.store(armor_id);

      nlohmann::json data;
      data["t"] = tools::delta_time(now, t0);
      data["gimbal_yaw"] = gs.yaw;
      data["gimbal_yaw_vel"] = gs.yaw_vel;
      data["gimbal_yaw_acc"] = gs.yaw_acc;
      data["gimbal_pitch"] = gs.pitch;
      data["gimbal_pitch_vel"] = gs.pitch_vel;
      data["target_yaw"] = target_yaw;
      data["target_pitch"] = target_pitch;
      data["plan_yaw"] = cmd_yaw;
      data["plan_yaw_vel"] = cmd_yaw_vel;
      data["plan_yaw_acc"] = cmd_yaw_acc;
      data["plan_pitch"] = cmd_pitch;
      data["cmd_yaw_error"] = cmd_yaw_err;
      data["cmd_pitch_error"] = cmd_pitch_err;
      data["aim_yaw_error"] = aim_yaw_err;
      data["aim_pitch_error"] = aim_pitch_err;
      data["control"] = control ? 1 : 0;
      data["spin_target"] = spin_target ? 1 : 0;
      data["spin_sent"] = 0;
      // 保留原 PlotJuggler 字段名，反映视觉当前是否在下发控制数据；实际启停由电控决定。
      data["armed"] = control ? 1 : 0;
      data["fire"] = 0;
      data["mode"] = static_cast<int>(current_mode);
      data["gimbal_mode"] = static_cast<int>(gimbal.mode());
      data["alive"] = alive ? 1 : 0;
      data["has_target"] = has_target ? 1 : 0;
      data["armor_count"] = hud.armor_count.load();
      data["armor_id"] = armor_id;
      if (planning_target.has_value()) {
        const auto x = planning_target->ekf_x();
        if (x.size() >= 11) {
          data["ekf_z"] = x[4];
          data["ekf_vz"] = x[5];
          data["ekf_yaw"] = x[6];
          data["ekf_w"] = x[7];
          data["ekf_r"] = x[8];
          data["ekf_l"] = x[9];
          data["ekf_h"] = x[10];
        }
        data["target_last_id"] = planning_target->last_id;
      }
      plotter.plot(data);

      std::this_thread::sleep_for(10ms);
    }
  });

  while (!quit.load() && !exiter.exit()) {
    if (detection_queue.empty()) {
      std::this_thread::sleep_for(2ms);
      continue;
    }
    const auto frame = detection_queue.pop();
    const auto q = gimbal.q(frame.t);
    solver.set_R_gimbal2world(q);
    auto armors = frame.armors;  // Tracker 会过滤/改写列表，保留副本用于调试显示
    auto targets = tracker.track(armors, frame.t);

    if (!targets.empty())
      target_queue.push(targets.front());
    else
      target_queue.push(std::nullopt);
    hud.armor_count.store(static_cast<int>(armors.size()));

    cv::Mat display = frame.img.clone();
    std::vector<cv::Rect> detected_boxes;
    detected_boxes.reserve(armors.size());
    for (const auto & armor : armors) {
      const auto box = armor_box(armor);
      if (box.width <= 0 || box.height <= 0) continue;
      detected_boxes.push_back(box);
      // 绿色框：所有检测到的装甲板
      cv::rectangle(display, box, cv::Scalar(0, 255, 0), 2);
      tools::draw_text(
        display,
        fmt::format("{:.2f} {} {}", armor.confidence, auto_aim::COLORS[armor.color],
                    auto_aim::ARMOR_NAMES[armor.name]),
        box.tl() + cv::Point(2, -4), cv::Scalar(0, 255, 0), 0.5, 1);
    }

    const std::string tracker_state = tracker.state();
    int debug_planner_id = hud.target_armor_id.load();
    int debug_draw_id = -1;
    cv::Rect debug_red_box;
    if (!targets.empty()) {
      const auto & target = targets.front();
      const auto xyza_list = target.armor_xyza_list();
      std::vector<cv::Rect> target_boxes;
      target_boxes.reserve(xyza_list.size());
      for (const auto & xyza : xyza_list) {
        auto points =
          solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
        if (points.empty()) {
          target_boxes.emplace_back();
          continue;
        }
        target_boxes.push_back(cv::boundingRect(points));
      }

      int armor_id = hud.target_armor_id.load();
      if (armor_id < 0 || armor_id >= static_cast<int>(target_boxes.size())) {
        armor_id = choose_target_armor_index(target_boxes, detected_boxes, display.size());
      }
      if (armor_id >= 0 && armor_id < static_cast<int>(target_boxes.size())) {
        const auto & box = target_boxes[armor_id];
        if (box.width > 0 && box.height > 0) {
          debug_draw_id = armor_id;
          debug_red_box = box;
          // 红色框：当前跟踪/瞄准的装甲板（由 Planner 选板；无 Planner 时按重叠/画幅中心匹配）
          cv::rectangle(display, box, cv::Scalar(0, 0, 255), 3);
          tools::draw_text(
            display, fmt::format("TARGET {}", armor_id), box.tl() + cv::Point(2, -6),
            cv::Scalar(0, 0, 255), 0.6, 2);
          const cv::Point center(box.x + box.width / 2, box.y + box.height / 2);
          cv::drawMarker(display, center, cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 18, 2);
        }
      }
    }

    // 画面中心准星
    cv::drawMarker(
      display, cv::Point(display.cols / 2, display.rows / 2), cv::Scalar(255, 255, 0),
      cv::MARKER_CROSS, 24, 2);

    const auto current_mode = mode.load();
    const auto gs = gimbal.state();
    const bool alive = gimbal.is_gimbal_alive();
    const auto gimbal_mode = gimbal.mode();

    if (debug_csv != nullptr) {
      int matched_id = -1;
      double ekf_angle_deg = 0.0;
      double ekf_w_dps = 0.0;
      double ekf_r = 0.0;
      double ekf_l = 0.0;
      if (!targets.empty()) {
        matched_id = targets.front().last_id;
        const auto x = targets.front().ekf_x();
        if (x.size() >= 11) {
          ekf_angle_deg = x[6] * kRadToDeg;
          ekf_w_dps = x[7] * kRadToDeg;
          ekf_r = x[8];
          ekf_l = x[9];
        }
      }
      double red_cx = -1.0;
      double red_cy = -1.0;
      double det_cx = -1.0;
      double det_cy = -1.0;
      double det_w = 0.0;
      double det_h = 0.0;
      double dx = 0.0;
      double dy = 0.0;
      if (debug_red_box.width > 0 && debug_red_box.height > 0) {
        red_cx = debug_red_box.x + debug_red_box.width / 2.0;
        red_cy = debug_red_box.y + debug_red_box.height / 2.0;
        double best_d = 1e18;
        for (const auto & db : detected_boxes) {
          if (db.width <= 0 || db.height <= 0) continue;
          const double cx = db.x + db.width / 2.0;
          const double cy = db.y + db.height / 2.0;
          const double d = std::hypot(cx - red_cx, cy - red_cy);
          if (d < best_d) {
            best_d = d;
            det_cx = cx;
            det_cy = cy;
            det_w = db.width;
            det_h = db.height;
          }
        }
        if (det_cx >= 0.0) {
          dx = red_cx - det_cx;
          dy = red_cy - det_cy;
        }
      }
      std::fprintf(
        debug_csv,
        "%.6f,%zu,%zu,%d,%d,%d,%.3f,%.3f,%.4f,%.4f,%.2f,%.2f,%d,%d,%.2f,%.2f,%.0f,%.0f,"
        "%.2f,%.2f,%.3f,%.3f,%.3f\n",
        std::chrono::duration<double>(frame.t.time_since_epoch()).count(),
        armors.size(), detected_boxes.size(), debug_planner_id, debug_draw_id, matched_id,
        ekf_angle_deg, ekf_w_dps, ekf_r, ekf_l, red_cx, red_cy, debug_red_box.width,
        debug_red_box.height, det_cx, det_cy, det_w, det_h, dx, dy, gs.yaw * kRadToDeg,
        hud.plan_yaw_deg.load(), hud.target_yaw_deg.load());
      std::fflush(debug_csv);
    }

    const int y = 28;
    tools::draw_text(
      display,
      fmt::format("MODE:{}  GIMBAL:{}", mode_name(current_mode), gimbal.str(gimbal_mode)),
      {10, y}, alive ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 0.9, 2);
    tools::draw_text(
      display,
      fmt::format(
        "LINK:{}  TARGET:{}  ARMORS:{}  STATE:{}", alive ? "ONLINE" : "OFFLINE",
        targets.empty() ? "NO" : "YES", hud.armor_count.load(), tracker_state),
      {10, y + 32}, alive ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 0.7, 2);
    tools::draw_text(
      display,
      fmt::format(
        "YAW  g:{:.1f}  p:{:.1f}  t:{:.1f}  err:{:.1f} deg", gs.yaw * kRadToDeg,
        hud.plan_yaw_deg.load(), hud.target_yaw_deg.load(), hud.cmd_yaw_error_deg.load()),
      {10, y + 64}, cv::Scalar(255, 255, 255), 0.65, 2);
    tools::draw_text(
      display,
      fmt::format(
        "PIT  g:{:.1f}  p:{:.1f}  t:{:.1f}  err:{:.1f} deg", gs.pitch * kRadToDeg,
        hud.plan_pitch_deg.load(), hud.target_pitch_deg.load(), hud.cmd_pitch_error_deg.load()),
      {10, y + 94}, cv::Scalar(255, 255, 255), 0.65, 2);
    tools::draw_text(
      display,
      recording
        ? fmt::format(
            "M mode | WASD manual | R reset | Q/ESC quit | REC {}", 
            std::filesystem::path(record_path).filename().string())
        : "M mode | WASD manual | R reset | Q/ESC quit  (start/stop by MCU)",
      {10, y + 124}, recording ? cv::Scalar(0, 0, 255) : cv::Scalar(200, 200, 200), 0.55, 1);

    if (display.cols > 1400) cv::resize(display, display, {}, 0.5, 0.5);

    if (recording) {
      if (!video_writer.isOpened()) {
        video_writer.open(
          record_path, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), record_fps, display.size(),
          true);
        if (!video_writer.isOpened()) {
          tools::logger()->error(
            "[FollowTest] 无法打开录制文件: {}（建议使用 .avi）", record_path);
          recording = false;
        } else {
          tools::logger()->info("[FollowTest] 开始录制: {}", record_path);
        }
      }
      if (recording) {
        video_writer.write(display);
        ++recorded_frames;
      }
    }

    cv::imshow("gimbal_follow_test", display);
    const int key = cv::waitKey(1);
    if (key == 'q' || key == 27) {
      break;
    } else if (key == 'm' || key == 'M') {
      const auto next = static_cast<ControlMode>((static_cast<int>(mode.load()) + 1) % 3);
      mode.store(next);
    } else if (key == 'r' || key == 'R') {
      manual_initialized.store(false);
    } else if (current_mode == ControlMode::kManual && manual_initialized.load()) {
      float yaw = manual_yaw_rad.load();
      float pitch = manual_pitch_rad.load();
      bool changed = false;
      if (key == 'a' || key == 'A' || key == 81 || key == 65361) {
        yaw = static_cast<float>(tools::limit_rad(yaw - key_step_rad));
        changed = true;
      } else if (key == 'd' || key == 'D' || key == 83 || key == 65363) {
        yaw = static_cast<float>(tools::limit_rad(yaw + key_step_rad));
        changed = true;
      } else if (key == 'w' || key == 'W' || key == 82 || key == 65362) {
        pitch += key_step_rad;
        changed = true;
      } else if (key == 's' || key == 'S' || key == 84 || key == 65364) {
        pitch -= key_step_rad;
        changed = true;
      }
      if (changed) {
        pitch = std::clamp(
          pitch, static_cast<float>(-55.0 * kDegToRad), static_cast<float>(55.0 * kDegToRad));
        manual_yaw_rad.store(yaw);
        manual_pitch_rad.store(pitch);
      }
    }
  }

  quit.store(true);
  if (video_writer.isOpened()) video_writer.release();
  if (!record_path.empty()) {
    tools::logger()->info(
      "[FollowTest] 录制结束: {}  frames={}  saved={}", record_path, recorded_frames,
      recorded_frames > 0 ? "yes" : "no");
  }
  if (debug_csv != nullptr) {
    std::fclose(debug_csv);
    debug_csv = nullptr;
  }
  if (detect_thread.joinable()) detect_thread.join();
  if (raw_fp != nullptr) {
    std::fclose(raw_fp);
    raw_fp = nullptr;
    const std::string meta_path = raw_record_path + ".txt";
    FILE * meta_fp = std::fopen(meta_path.c_str(), "w");
    if (meta_fp != nullptr) {
      std::fprintf(meta_fp, "width=%d\nheight=%d\nchannels=3\ndtype=uint8\nframes=%llu\n",
                   raw_width, raw_height, raw_frames);
      std::fclose(meta_fp);
    }
    tools::logger()->info(
      "[FollowTest] 原始相机帧录制结束: {}  frames={}  size={}x{}",
      raw_record_path, raw_frames, raw_width, raw_height);
  }
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0);
  return 0;
}


