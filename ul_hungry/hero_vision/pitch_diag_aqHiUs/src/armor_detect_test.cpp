#include <fmt/core.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>

#include "io/camera.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace
{

const std::string keys =
  "{help h usage ? |                   | 输出命令行参数说明 }"
  "{c config       | configs/mvs.yaml | 视觉 yaml 配置路径 }"
  "{r record       |                   | 保存带框视频路径（.avi，如 /tmp/armor_detect.avi） }"
  "{d save-dir     | imgs              | 按 s 保存截图的目录 }"
  "{raw-file       |                   | 离线回放原始 BGR 帧文件；非空时不开相机 }"
  "{raw-stride     | 1                 | 离线回放帧步长 }"
  "{raw-limit      | 0                 | 离线回放最多处理帧数，0=不限 }"
  "{raw-csv        |                   | 离线回放逐帧结果 CSV 路径 }"
  "{@config-path   |                   | 位置参数，yaml 配置路径（会覆盖 --config） }";

cv::Rect armor_box(const auto_aim::Armor & armor)
{
  // YOLO+ROI 构造函数只把 offset 加到 points，不修正 box；统一以 points 为准。
  if (!armor.points.empty()) return cv::boundingRect(armor.points);
  if (armor.box.width > 0 && armor.box.height > 0) return armor.box;
  return {};
}

std::string time_suffix()
{
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  return fmt::format("{}", std::chrono::duration_cast<std::chrono::milliseconds>(now).count());
}

int run_raw_replay(
  const std::string & config_path, const std::string & raw_path, int stride, int limit,
  const std::string & csv_path, auto_aim::Color enemy, double min_confidence,
  double score_threshold)
{
  int width = 0;
  int height = 0;
  long long total_frames = 0;
  std::ifstream meta(raw_path + ".txt");
  if (!meta) {
    tools::logger()->error("[Replay] 无法读取元数据: {}.txt", raw_path);
    return 1;
  }
  std::string line;
  while (std::getline(meta, line)) {
    if (line.rfind("width=", 0) == 0) {
      width = std::stoi(line.substr(6));
    } else if (line.rfind("height=", 0) == 0) {
      height = std::stoi(line.substr(7));
    } else if (line.rfind("frames=", 0) == 0) {
      total_frames = std::stoll(line.substr(7));
    }
  }
  if (width <= 0 || height <= 0) {
    tools::logger()->error("[Replay] 元数据宽高无效: {}x{}", width, height);
    return 1;
  }
  const std::size_t frame_bytes =
    static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3U;
  FILE * fp = std::fopen(raw_path.c_str(), "rb");
  if (fp == nullptr) {
    tools::logger()->error("[Replay] 无法打开原始帧文件: {}", raw_path);
    return 1;
  }
  FILE * csv = nullptr;
  if (!csv_path.empty()) {
    csv = std::fopen(csv_path.c_str(), "w");
    if (csv != nullptr) std::fprintf(csv, "frame,armors,enemy_count,max_conf,min_conf\n");
  }

  auto_aim::YOLO yolo(config_path, false);
  cv::Mat img(height, width, CV_8UC3);
  std::vector<unsigned char> buf(frame_bytes);
  int processed = 0;
  int with_any = 0;
  int with_enemy = 0;
  int max_armors = 0;
  long long total_armors = 0;
  long long total_enemies = 0;
  const auto t_start = std::chrono::steady_clock::now();
  tools::logger()->info(
    "[Replay] start raw={} {}x{} frames={} stride={} limit={} enemy={} min_conf={:.2f} score={:.2f}",
    raw_path, width, height, total_frames, stride, limit, (int)enemy, min_confidence,
    score_threshold);

  for (long long fi = 0; (limit <= 0 || processed < limit) &&
                         (total_frames <= 0 || fi < total_frames);
       fi += stride) {
    if (std::fseek(fp, static_cast<long>(fi) * static_cast<long>(frame_bytes), SEEK_SET) != 0) {
      break;
    }
    if (std::fread(buf.data(), 1U, frame_bytes, fp) != frame_bytes) break;
    std::memcpy(img.data, buf.data(), frame_bytes);

    auto armors = yolo.detect(img, processed);
    int enemy_count = 0;
    double max_conf = 0.0;
    double min_conf = 1.0;
    for (const auto & a : armors) {
      max_conf = std::max(max_conf, a.confidence);
      min_conf = std::min(min_conf, a.confidence);
      if (a.color == enemy || a.color == auto_aim::Color::extinguish) ++enemy_count;
    }
    if (!armors.empty()) {
      ++with_any;
      total_armors += static_cast<long long>(armors.size());
    }
    if (enemy_count > 0) {
      ++with_enemy;
      total_enemies += enemy_count;
    }
    max_armors = std::max(max_armors, static_cast<int>(armors.size()));
    if (csv != nullptr) {
      std::fprintf(
        csv, "%lld,%zu,%d,%.4f,%.4f\n", fi, armors.size(), enemy_count,
        armors.empty() ? 0.0 : max_conf, armors.empty() ? 0.0 : min_conf);
    }
    ++processed;
  }
  const auto t_end = std::chrono::steady_clock::now();
  const double elapsed_s = tools::delta_time(t_end, t_start);
  const double frames = processed > 0 ? static_cast<double>(processed) : 1.0;
  tools::logger()->info(
    "[Replay] done frames={} any={}/{} ({:.1f}%) enemy={}/{} ({:.1f}%) max_armors={} "
    "avg_armors={:.2f} avg_enemy={:.2f} elapsed={:.2f}s avg={:.1f}ms",
    processed, with_any, processed, 100.0 * with_any / frames, with_enemy, processed,
    100.0 * with_enemy / frames, max_armors, total_armors / frames, total_enemies / frames,
    elapsed_s, 1000.0 * elapsed_s / frames);
  if (csv != nullptr) std::fclose(csv);
  std::fclose(fp);
  return 0;
}

}  // namespace

int main(int argc, char * argv[])
{
  // OpenCV CommandLineParser 对 `--key value`（空格形式）只把 key 记成 true。
  // 这里先统一归一化成 `--key=value`，让 `--config mvs.yaml` 与 `--config=mvs.yaml` 都能用。
  std::vector<std::string> normalized;
  normalized.reserve(static_cast<std::size_t>(argc) * 2);
  normalized.emplace_back(argv[0]);
  const auto takes_value = [](const std::string & arg) {
    return arg == "-c" || arg == "--config" || arg == "-r" || arg == "--record" ||
           arg == "-d" || arg == "--save-dir" || arg == "--raw-file" ||
           arg == "--raw-stride" || arg == "--raw-limit" || arg == "--raw-csv";
  };
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (takes_value(arg) && i + 1 < argc) {
      const std::string value = argv[++i];
      if (arg == "-c") arg = "--config";
      if (arg == "-r") arg = "--record";
      if (arg == "-d") arg = "--save-dir";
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
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  std::string config_path = cli.get<std::string>("@config-path");
  if (config_path.empty()) config_path = cli.get<std::string>("config");
  const std::string record_path = cli.get<std::string>("record");
  const std::string save_dir = cli.get<std::string>("save-dir");

  auto yaml = tools::load(config_path);
  const std::string enemy_color =
    yaml["enemy_color"] ? yaml["enemy_color"].as<std::string>() : std::string("blue");
  const auto_aim::Color enemy =
    (enemy_color == "red") ? auto_aim::Color::red : auto_aim::Color::blue;
  const bool use_roi = yaml["use_roi"] ? yaml["use_roi"].as<bool>() : false;
  const double min_confidence =
    yaml["min_confidence"] ? yaml["min_confidence"].as<double>() : 0.0;
  const double score_threshold =
    yaml["score_threshold"] ? yaml["score_threshold"].as<double>() : 0.7;
  const std::string raw_file = cli.get<std::string>("raw-file");
  const int raw_stride = std::max(1, cli.get<int>("raw-stride"));
  const int raw_limit = std::max(0, cli.get<int>("raw-limit"));
  const std::string raw_csv = cli.get<std::string>("raw-csv");

  if (!raw_file.empty()) {
    return run_raw_replay(
      config_path, raw_file, raw_stride, raw_limit, raw_csv, enemy, min_confidence,
      score_threshold);
  }

  if (!save_dir.empty()) {
    std::error_code ec;
    std::filesystem::create_directories(save_dir, ec);
  }
  if (!record_path.empty()) {
    const auto parent = std::filesystem::path(record_path).parent_path();
    if (!parent.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(parent, ec);
    }
  }

  tools::Exiter exiter;
  tools::Plotter plotter;
  io::Camera camera(config_path);
  auto_aim::YOLO yolo(config_path, false);

  cv::VideoWriter writer;
  bool recording = !record_path.empty();
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;
  auto last_time = std::chrono::steady_clock::now();
  const auto start_time = last_time;
  double fps = 0.0;
  double detect_ms = 0.0;
  int frame_id = 0;
  int frames_with_armor = 0;
  int frames_with_enemy = 0;
  int total_armors = 0;
  int total_enemies = 0;
  int max_armors = 0;

  tools::logger()->info(
    "[ArmorDetect] 纯识别测试：不打开云台串口、不启动 ROS2、不发送任何控制/开火指令");
  tools::logger()->info(
    "[ArmorDetect] config={} enemy_color={} use_roi={} min_confidence={:.2f} "
    "score_threshold={:.2f} (accepts enemy_color + extinguish)",
    config_path, enemy_color, use_roi, min_confidence, score_threshold);
  if (recording) {
    tools::logger()->info("[ArmorDetect] 录制带框视频: {}", record_path);
  }

  while (!exiter.exit()) {
    camera.read(img, timestamp);
    if (img.empty()) {
      std::this_thread::sleep_for(1ms);
      continue;
    }

    const auto detect_start = std::chrono::steady_clock::now();
    auto armors = yolo.detect(img);
    const auto detect_end = std::chrono::steady_clock::now();
    detect_ms = tools::delta_time(detect_end, detect_start) * 1000.0;

    const auto now = std::chrono::steady_clock::now();
    const double dt = tools::delta_time(now, last_time);
    last_time = now;
    if (dt > 1e-6) {
      const double inst_fps = 1.0 / dt;
      fps = (fps <= 0.0) ? inst_fps : (0.9 * fps + 0.1 * inst_fps);
    }

    const cv::Scalar mean_bgr = cv::mean(img);
    const double brightness = (mean_bgr[0] + mean_bgr[1] + mean_bgr[2]) / 3.0;

    cv::Mat annotated = img.clone();
    int enemy_count = 0;
    for (const auto & armor : armors) {
      const auto box = armor_box(armor);
      if (box.width <= 0 || box.height <= 0) continue;

      const bool is_enemy =
        armor.color == enemy || armor.color == auto_aim::Color::extinguish;
      if (is_enemy) ++enemy_count;
      // 绿色框：符合 enemy_color 或熄灭/无灯条（extinguish）的装甲板；
      // 黄色框：识别到但既非敌方颜色也非 extinguish 的装甲板
      const cv::Scalar color =
        is_enemy ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 255, 255);
      cv::rectangle(annotated, box, color, 2);
      if (armor.points.size() >= 4) {
        tools::draw_points(annotated, armor.points, color, 1);
      }
      const auto label = fmt::format(
        "{:.2f} {} {} {}", armor.confidence, auto_aim::COLORS[armor.color],
        auto_aim::ARMOR_NAMES[armor.name], auto_aim::ARMOR_TYPES[armor.type]);
      tools::draw_text(annotated, label, box.tl() + cv::Point(2, -4), color, 0.55, 1);
    }

    cv::rectangle(
      annotated, cv::Point(0, 0), cv::Point(std::min(annotated.cols, 900), 118),
      cv::Scalar(0, 0, 0), cv::FILLED);
    tools::draw_text(
      annotated, "ARMOR DETECT ONLY (no gimbal / no serial / no fire)", {10, 26},
      cv::Scalar(0, 255, 255), 0.7, 2);
    tools::draw_text(
      annotated,
      fmt::format(
        "ARMORS:{}  TARGET({}+ext):{}  FPS:{:.1f}  YOLO:{:.1f}ms", armors.size(), enemy_color,
        enemy_count, fps, detect_ms),
      {10, 58}, cv::Scalar(255, 255, 255), 0.7, 2);
    tools::draw_text(
      annotated,
      fmt::format(
        "config:{}  roi:{}  min_conf:{:.2f}  score:{:.2f}  BRIGHT:{:.0f}", config_path,
        use_roi ? 1 : 0, min_confidence, score_threshold, brightness),
      {10, 88}, cv::Scalar(200, 200, 200), 0.55, 1);
    tools::draw_text(
      annotated,
      recording ? "Q/ESC quit | S snapshot | REC" : "Q/ESC quit | S snapshot", {10, 110},
      recording ? cv::Scalar(0, 0, 255) : cv::Scalar(200, 200, 200), 0.55, 1);

    ++frame_id;
    if (!armors.empty()) ++frames_with_armor;
    if (enemy_count > 0) ++frames_with_enemy;
    total_armors += static_cast<int>(armors.size());
    total_enemies += enemy_count;
    max_armors = std::max(max_armors, static_cast<int>(armors.size()));
    if (frame_id % 60 == 0) {
      tools::logger()->info(
        "[ArmorDetect] frame={} bright={:.1f} fps={:.1f} yolo={:.1f}ms armors={} target={}",
        frame_id, brightness, fps, detect_ms, armors.size(), enemy_count);
    }

    nlohmann::json data;
    data["t"] = tools::delta_time(now, start_time);
    data["frame_id"] = frame_id;
    data["armor_count"] = armors.size();
    data["enemy_count"] = enemy_count;
    data["detect_ms"] = detect_ms;
    data["fps"] = fps;
    data["mean_brightness"] = brightness;
    plotter.plot(data);

    cv::Mat display = annotated;
    if (display.cols > 1400) cv::resize(display, display, {}, 0.5, 0.5);

    if (recording) {
      if (!writer.isOpened()) {
        writer.open(
          record_path, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 30.0, display.size(),
          true);
        if (!writer.isOpened()) {
          tools::logger()->error("[ArmorDetect] 无法打开录制文件: {}", record_path);
          recording = false;
        }
      }
      if (recording) writer.write(display);
    }

    cv::imshow("armor_detect_test", display);
    const int key = cv::waitKey(1);
    if (key == 'q' || key == 27) break;
    if (key == 's' || key == 'S') {
      if (save_dir.empty()) {
        tools::logger()->warn("[ArmorDetect] --save-dir 为空，跳过截图");
      } else {
        const auto path =
          fmt::format("{}/armor_detect_{}_{}.jpg", save_dir, frame_id, time_suffix());
        if (cv::imwrite(path, annotated)) {
          tools::logger()->info("[ArmorDetect] 已保存截图: {}", path);
        } else {
          tools::logger()->error("[ArmorDetect] 保存截图失败: {}", path);
        }
      }
    }
  }

  if (writer.isOpened()) writer.release();
  const double frames = frame_id > 0 ? static_cast<double>(frame_id) : 1.0;
  tools::logger()->info("[ArmorDetect] 退出，共处理 {} 帧", frame_id);
  tools::logger()->info(
    "[ArmorDetect] 统计: 检出帧={}/{} ({:.1f}%) 敌方颜色帧={}/{} ({:.1f}%) "
    "max_armors={} avg_armors={:.2f} avg_enemy={:.2f}",
    frames_with_armor, frame_id, 100.0 * frames_with_armor / frames, frames_with_enemy, frame_id,
    100.0 * frames_with_enemy / frames, max_armors, total_armors / frames,
    total_enemies / frames);
  return 0;
}
