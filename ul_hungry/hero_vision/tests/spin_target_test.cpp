#include "tasks/auto_aim/spin_target/spin_target.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tools/pitch_diag.hpp"
#include "tools/trajectory.hpp"
#include <opencv2/imgcodecs.hpp>
#include <iostream>
#include <fstream>
#include <algorithm>
#include <filesystem>
#include <limits>
#include <stdexcept>

using namespace std::chrono_literals;
using namespace auto_aim;
using namespace auto_aim::spin;

namespace {
int checks = 0;
void check(bool test, const char * description)
{
  if (!test) throw std::runtime_error(description);
  ++checks;
}

void reset_row()
{
  pd::row = {{"updates",pd::J::array()}, {"pnp",pd::J::array()}, {"diverged",false}};
}

// Exercise the original association, PnP, initialisation and lost/reinit transitions
// with projected synthetic corners. No camera, ROS node, command path or display.
Snapshot run(Tracker & tracker, Solver & solver, Diagnostics & monitor,
             Time now, int id, int cls, bool present = true)
{
  reset_row();
  std::list<Armor> detections;
  if (present) {
    const auto [color, name, type] = armor_properties.at(cls);
    auto points = solver.reproject_armor({3.0,0.1,0.12}, 0.05, type, name);
    detections.emplace_back(cls,0.99f,cv::boundingRect(points),points);
    detections.back().priority = ArmorPriority::first;
  }
  auto targets = tracker.track(detections,now,false);
  auto before = targets.empty() ? Eigen::VectorXd{} : targets.front().ekf_x();
  auto snap = monitor.capture(tracker,id,now,false,true);
  if (!targets.empty()) check(tracker.diagnostic_target().ekf_x() == before, "EKF modified");
  return snap;
}

// A prior vision_diag.jsonl contains image corners and pose. Feed them to
// a single Tracker in the test process, without opening a video or running YOLO.
void replay(const std::string & path, const std::string & yaml, Config cfg)
{
  std::ifstream stream(path);
  check(bool(stream), "cannot open vision log");
  Solver solver(yaml);
  Tracker tracker(yaml,solver);
  Diagnostics monitor(cfg);
  std::string line;
  std::map<std::string,int> statuses;
  int frames=0, compared=0, identical=0, transitions=0;
  while (std::getline(stream,line)) {
    const auto row = pd::J::parse(line);
    if (!row.contains("state")) continue;
    const auto & q = row.at("q_wxyz");
    solver.set_R_gimbal2world(Eigen::Quaterniond(q.at(0).get<double>(),q.at(1).get<double>(),q.at(2).get<double>(),q.at(3).get<double>()));
    const Time t(std::chrono::nanoseconds(row.at("t_mono_ns").get<long long>()));
    std::list<Armor> armors;
    for (const auto & a : row.at("detections")) {
      std::vector<cv::Point2f> pts;
      for (const auto & p : a.at("corners_px"))
        pts.emplace_back(p.at(0).get<float>(),p.at(1).get<float>());
      if (pts.size()!=4) continue;
      armors.emplace_back(0,a.at("confidence").get<float>(),cv::boundingRect(pts),pts);
      auto & det = armors.back();
      det.name = static_cast<ArmorName>(a.at("name").get<int>());
      det.type = static_cast<ArmorType>(a.at("type").get<int>());
      det.color = static_cast<Color>(a.at("color").get<int>());
      // Detection priority and the pre-refinement center are not stored.
      // Recover only the association order from corner IDs in the historical
      // PnP list. Never copy solved poses, EKF data or convergence flags.
      const auto & ordered = row.at("pnp");
      det.priority = ArmorPriority::fifth;
      for (std::size_t j=0; j<ordered.size() && j<4; ++j) {
        if (ordered[j].at("corners_px")==a.at("corners_px")) {
          det.priority = static_cast<ArmorPriority>(j+1);
          break;
        }
      }
    }
    reset_row();
    const auto results = tracker.track(armors,t);
    const auto s = monitor.capture(tracker,row.at("camera_frame_id").get<std::uint64_t>(),
      t,false,row.at("online").get<bool>() && row.at("q_source")!="identity");
    if (!results.empty() && results.front().ekf_x()!=tracker.diagnostic_target().ekf_x())
      throw std::runtime_error("diagnostics mutated the tracker");
    ++frames;
    ++statuses[s.status];
    transitions += s.reinitialized;
    if (s.valid && (!s.model_match || !s.observed || !s.finite || !s.converged ||
                    s.diverged || s.count!=4 || !s.pose_available || results.empty()))
      throw std::runtime_error("invalid snapshot accepted");
    if (!results.empty() && s.finite && row.contains("track_x")) {
      ++compared;
      double peak=0;
      for(int i=0;i<11;++i)
        peak=std::max(peak,std::abs(s.x[i]-row["track_x"].at(i).get<double>()));
      if (peak>=1e-6 && compared==identical+1)
        std::cerr << "first deviation at seq " << row.at("seq") << " peak " << peak << "\n";
      identical += peak<1e-6;
    }
  }
  check(frames>0 && compared>0, "no usable rows for replay");
  std::cout << "Replay frames=" << frames << " reinitializations=" << transitions
            << " state_vectors_within_1e-6=" << identical << "/" << compared << "\n";
  for (const auto & item : statuses) std::cout << item.first << " " << item.second << "\n";
  check(identical==compared, "EKF replay differs from reference");
}
}

int main(int argc, char ** argv) try
{
  const std::string config = argc > 1 ? argv[1] : "configs/spin_target.yaml";
  const std::string ordinary = argc > 2 ? argv[2] : "configs/standard3.yaml";
  check(!Config::load(ordinary).enabled, "ordinary config must stay off");
  const auto cfg = Config::load(config);
  check(cfg.enabled && cfg.diagnostics_only && cfg.armor_count == 4, "diagnostic config");
  Solver solver(config);
  Diagnostics monitor(cfg);
  pd::active = true;
  const auto t = std::chrono::steady_clock::now();
  for (auto [name, type, expected] : {
      std::tuple{ArmorName::three, ArmorType::big, 2},
      {ArmorName::outpost, ArmorType::small, 3},
      {ArmorName::base, ArmorType::big, 3},
      {ArmorName::two, ArmorType::small, 4}}) {
    const auto wanted = std::make_tuple(Color::blue, name, type);
    auto it = std::find(armor_properties.begin(), armor_properties.end(), wanted);
    check(it != armor_properties.end(), "missing armor class");
    const int cls = static_cast<int>(it - armor_properties.begin());
    Tracker tracker(config,solver);
    Diagnostics tmp(cfg);
    auto sample = run(tracker,solver,tmp,t,1,cls);
    check(sample.count == expected, "actual Tracker::set_target count");
    check(sample.initialized && !sample.reinitialized && sample.observed, "init");
    check(!sample.valid && !sample.converged, "no false convergence");
    if (expected != 4) {
      check(!sample.model_match && sample.status == "MODEL MISMATCH", "model mismatch");
      check(sample.telemetry().at("spin_radius_2_m").is_null(), "absent second group");
    }
  }
  Tracker tracker(config,solver);
  Snapshot s;
  for (int i = 0; i < 12; ++i) s = run(tracker,solver,monitor,t+i*20ms,i,6);
  check(s.tracker == "tracking" && s.valid && s.converged, "real tracker convergence");
  check(s.model_match && s.plates.size()==4 && s.last_id>=0 && s.last_id<4, "plate geometry");
  check(s.observed && *s.age_ms == 0 && s.frame_id == 11, "observed time");
  check(s.telemetry().at("spin_radius_2_m")==s.x[8]+s.x[9], "r2");
  check(!monitor.capture(tracker,11,t+220ms,false,false).valid, "no pose");
  check(!monitor.capture(tracker,12,t+240ms,true,true).finite, "pause clears snapshot");
  cv::Mat image(620,812,CV_8UC3,cv::Scalar(26,21,16));
  monitor.overlay(image,s,solver,0.5);
  check(image.cols==812+390, "single canvas");
  if (argc>3) check(cv::imwrite(argv[3],image), "write offline HUD example");
  auto no_hud = cfg;
  no_hud.debug_overlay = false;
  Diagnostics(no_hud).overlay(image,s,solver);
  check(image.cols==812+390, "disabled overlay");
  auto no_markers = cfg;
  no_markers.show_rotation_center = no_markers.show_estimated_armors = false;
  cv::Mat dark(620,812,CV_8UC3,cv::Scalar::all(0));
  Diagnostics(no_markers).overlay(dark,s,solver,0.5);
  check(cv::norm(dark(cv::Rect(0,0,812,620)))==0, "markers off");
  auto predicted = run(tracker,solver,monitor,t+240ms,12,6,false);
  check(predicted.status=="PREDICT ONLY" && !predicted.observed && !predicted.valid, "prediction");
  check(std::abs(*predicted.age_ms-20)<1e-6, "prediction age");
  auto again = run(tracker,solver,monitor,t+500ms,13,6);
  check(again.reinitialized && again.generation==2 && !again.valid, "same-frame reinit");
  auto lost = run(tracker,solver,monitor,t+800ms,14,6,false);
  check(!lost.valid && !lost.finite && !lost.age_ms && lost.count==0, "lost reset");
  check(lost.telemetry()["spin_center_x_m"].is_null(), "no stale position");

  // 新增的跟随+开火模式配置（configs/spin_target_aim.yaml）：
  // 与诊断模式仅 diagnostics_only 不同；诊断快照/telemetry 同样可用，但标记为非诊断模式。
  if (std::filesystem::exists("configs/spin_target_aim.yaml")) {
    const auto aim_cfg = Config::load("configs/spin_target_aim.yaml");
    check(aim_cfg.enabled && !aim_cfg.diagnostics_only && aim_cfg.armor_count == 4,
          "follow/fire config");
    Tracker aim_tracker(config, solver);
    Diagnostics aim_monitor(aim_cfg);
    Snapshot aim_snap;
    for (int i = 0; i < 12; ++i)
      aim_snap = run(aim_tracker, solver, aim_monitor, t + 1000ms + i * 20ms, 100 + i, 6);
    check(aim_snap.valid && aim_snap.converged && aim_snap.model_match, "follow/fire snapshot");
    check(aim_snap.telemetry().at("spin_diagnostics_only") == 0, "follow/fire telemetry flag");
    check(aim_snap.telemetry().at("spin_radius_2_m") == aim_snap.x[8] + aim_snap.x[9], "follow/fire r2");
  }

  // Constructor inputs only, no mutation of the EKF or its convergence flags.
  Target negative(2.0,-CV_PI,0.23,0.0), positive(2.0,CV_PI,0.22,0.0);
  Target tall(2.0,0.0,0.23,0.08), bad(2.0,0.0,0.7,0.0);
  Target nan(2.0,std::numeric_limits<double>::quiet_NaN(),0.2,0.0);
  auto inspect = [&](const Target & target) {
    return monitor.inspect(Frame{50,t,"tracking",&target,t,false,false,false,true});
  };
  check(std::abs(inspect(negative).rpm()+30)<1e-8, "negative RPM");
  check(std::abs(inspect(positive).rpm()-30)<1e-8, "positive RPM");
  check(!inspect(tall).model_match && inspect(tall).status=="HEIGHT MISMATCH", "height");
  check(inspect(bad).diverged && !inspect(bad).valid, "diverged");
  check(!inspect(nan).finite && inspect(nan).telemetry()["spin_omega_rpm"].is_null(), "NaN");
  check(!inspect(positive).valid, "unconverged");
  check(!monitor.inspect(Frame{51,t,"tracking",&positive,t+1ms}).valid, "future observation");
  // ── 旋转靶“正前方拦截点 + 等待 + 提前开火”纯几何 / 时序 ──
  {
    constexpr double kPi = 3.14159265358979323846;
    auto make_x = [](double cx, double cy, double cz, double phase, double omega, double r,
                     double dr = 0.0, double dh = 0.0) {
      Eigen::VectorXd x(11);
      x << cx, 0.0, cy, 0.0, cz, 0.0, phase, omega, r, dr, dh;
      return x;
    };
    auto make_input = [](const Eigen::VectorXd & x) {
      spin::InterceptInput in;
      in.x = x;
      in.armor_count = 4;
      in.converged = true;
      in.diverged = false;
      in.bullet_speed = 22.4;
      in.state_age_s = 0.0;
      return in;
    };
    const spin::InterceptConfig ic;  // latency 0, width 0.135, height 0.03

    // 1) 静止、0 号板正对枪口：拦截点 / 瞄准角 / 飞行时间与原有弹道一致
    const auto front0 = spin::intercept(make_input(make_x(3.0, 0.0, 0.1, 0.0, 0.0, 0.3)), ic);
    check(front0.valid && front0.status == "OK", "intercept ok");
    check(
      front0.best_plate == 0 && front0.in_window && front0.time_to_window_s == 0.0,
      "front plate window open");
    check(
      std::abs(front0.front_point.x() - 2.7) < 1e-9 &&
        std::abs(front0.front_point.y()) < 1e-12 &&
        std::abs(front0.front_point.z() - 0.1) < 1e-12,
      "front point geometry");
    check(
      std::abs(front0.front_yaw) < 1e-12 && std::abs(front0.theta_front) < 1e-12,
      "front yaw equals center direction");
    const tools::Trajectory ball0(22.4, 2.7, 0.1);
    check(std::abs(front0.flight_time_s - ball0.fly_time) < 1e-9, "flight time");
    check(std::abs(front0.front_pitch - ball0.pitch) < 1e-9, "ballistic pitch");
    check(std::abs(front0.meet_delay_s - ball0.fly_time) < 1e-9, "meet delay");
    check(
      std::abs(front0.plates[0].facing - 1.0) < 1e-12 &&
        std::abs(front0.plates[2].facing + 1.0) < 1e-12 && !front0.plates[2].in_window,
      "plate facing");
    check(
      std::abs(std::abs(front0.plates[1].lateral_error) - 0.3) < 1e-9,
      "tangential offset at 90 deg");
    check(
      std::abs(front0.hit_angle - std::asin(0.0675 / 0.3)) < 1e-12 &&
        !std::isfinite(front0.window_duration_s),
      "hit angle / static duration");

    // 2) 旋转（ω=2π）：相位设为“弹丸到达时 0 号板正对枪口”，命中窗口打开
    const double omega = 2.0 * kPi;
    const auto static_rot = spin::intercept(make_input(make_x(3.0, 0.0, 0.0, 0.0, omega, 0.3)), ic);
    check(static_rot.valid, "rotating intercept");
    const double meet = static_rot.meet_delay_s;
    const auto hit =
      spin::intercept(make_input(make_x(3.0, 0.0, 0.0, -omega * meet, omega, 0.3)), ic);
    check(hit.valid && hit.best_plate == 0 && hit.in_window, "predicted arrival at front");
    check(std::abs(hit.best_angular_error) < 1e-9, "predicted arrival angle error");
    check(
      std::abs(hit.window_duration_s - 2.0 * hit.hit_angle / omega) < 1e-12,
      "rotating window duration");
    // 相位提前 0.3 rad（尚未到正前方）：不在窗口内，需等待 (0.3 - hit_angle) / ω
    const auto wait = spin::intercept(
      make_input(make_x(3.0, 0.0, 0.0, -omega * meet - 0.3, omega, 0.3)), ic);
    check(wait.valid && !wait.in_window, "plate not yet at front");
    check(
      std::abs(wait.time_to_window_s - (0.3 - wait.hit_angle) / omega) < 1e-6,
      "waiting time to window");
    check(std::abs(wait.best_angular_error + 0.3) < 1e-9, "angular error sign");
    // 反方向旋转（ω=-2π）同样成立
    const auto reverse =
      spin::intercept(make_input(make_x(3.0, 0.0, 0.0, omega * meet, -omega, 0.3)), ic);
    check(reverse.valid && reverse.best_plate == 0 && reverse.in_window, "negative omega");

    // 3) 枪口不在原点：拦截点 / 瞄准方向仍由“枪口 -> 中心”连线决定
    spin::InterceptInput offset = make_input(make_x(3.0, 0.0, 0.0, 0.0, 0.0, 0.3));
    offset.muzzle = Eigen::Vector3d(0.0, 0.5, 0.0);
    const auto shifted = spin::intercept(offset, ic);
    const Eigen::Vector2d u(3.0, -0.5);
    const Eigen::Vector2d front_xy = Eigen::Vector2d(3.0, 0.0) - 0.3 * u.normalized();
    check(
      shifted.valid && (shifted.front_point.head<2>() - front_xy).norm() < 1e-9,
      "muzzle offset front point");
    check(std::abs(shifted.front_yaw - std::atan2(-0.5, 3.0)) < 1e-12, "muzzle offset yaw");

    // 4) 旋转中心带速度：拦截点按到达时刻中心预测，飞行时间自洽
    Eigen::VectorXd moving = make_x(3.0, 0.0, 0.1, 0.0, 0.0, 0.3);
    moving[1] = 0.5;
    const auto moving_result = spin::intercept(make_input(moving), ic);
    check(moving_result.valid, "moving center");
    check(
      std::abs(
        moving_result.front_point.x() - (3.0 + 0.5 * moving_result.meet_delay_s - 0.3)) < 1e-9,
      "moving center front point");
    check(
      std::abs(
        moving_result.flight_time_s -
        tools::Trajectory(22.4, moving_result.front_point.x(), 0.1).fly_time) < 1e-9,
      "moving center flight time");

    // 5) 提前量延迟补偿：meet_delay 增加 latency，窗口按延迟后的到达时刻判定
    spin::InterceptConfig lead_cfg = ic;
    lead_cfg.fire_lead_latency_s = 0.05;
    const auto delayed_static =
      spin::intercept(make_input(make_x(3.0, 0.0, 0.0, 0.0, omega, 0.3)), lead_cfg);
    check(
      std::abs(delayed_static.meet_delay_s - (static_rot.meet_delay_s + 0.05)) < 1e-9,
      "lead latency in meet delay");
    const auto delayed_hit = spin::intercept(
      make_input(make_x(3.0, 0.0, 0.0, -omega * delayed_static.meet_delay_s, omega, 0.3)),
      lead_cfg);
    check(
      delayed_hit.valid && delayed_hit.in_window && delayed_hit.best_plate == 0,
      "lead latency timing");

    // 6) 侧板半径 / 高度差：板 1/3 用 r2 与 dh
    const auto side =
      spin::intercept(make_input(make_x(3.0, 0.0, 0.1, 0.0, 0.0, 0.3, 0.02, 0.01)), ic);
    check(side.valid, "side plates");
    check(
      std::abs((side.plates[1].xyz.head<2>() - side.center.head<2>()).norm() - 0.32) < 1e-9 &&
        std::abs(side.plates[1].xyz.z() - (side.center.z() + 0.01)) < 1e-9 &&
        std::abs((side.plates[0].xyz.head<2>() - side.center.head<2>()).norm() - 0.3) < 1e-9,
      "side plate geometry");
    check(
      std::abs(side.radius_2 - 0.32) < 1e-12 && std::abs(side.delta_height - 0.01) < 1e-12,
      "side plate params");

    // 7) fail-closed：各种非法输入都不给可开火结论
    auto bad = [&](spin::InterceptInput input, const char * expected) {
      const auto result = spin::intercept(input, ic);
      check(!result.valid && !result.in_window && result.status == expected, expected);
      const auto json = result.telemetry();
      check(
        json.at("spin_aim_valid") == 0 && json.at("spin_aim_window_open") == 0 &&
          json.at("spin_aim_front_x_m").is_null() && json.at("spin_aim_best_plate").is_null(),
        "invalid telemetry");
    };
    {
      auto in = make_input(make_x(3.0, 0.0, 0.0, 0.0, 0.0, 0.3));
      in.armor_count = 2;
      bad(in, "MODEL MISMATCH");
      in = make_input(make_x(3.0, 0.0, 0.0, 0.0, 0.0, 0.3));
      in.converged = false;
      bad(in, "WARMUP");
      in = make_input(make_x(3.0, 0.0, 0.0, 0.0, 0.0, 0.3));
      in.diverged = true;
      bad(in, "DIVERGED");
      in = make_input(make_x(3.0, 0.0, 0.0, 0.0, 0.0, 0.01));
      bad(in, "BAD RADIUS");
      in = make_input(make_x(3.0, 0.0, 0.0, 0.0, 0.0, 0.3, 0.0, 0.1));
      bad(in, "HEIGHT MISMATCH");
      in = make_input(make_x(3.0, 0.0, 0.0, 0.0, 0.0, 0.3));
      in.state_age_s = 0.5;
      bad(in, "STATE AGE");
      in = make_input(make_x(3.0, 0.0, 0.0, 0.0, 0.0, 0.3));
      in.state_age_s = -0.2;
      bad(in, "STATE AGE");
      in = make_input(make_x(3.0, 0.0, 0.0, 0.0, 0.0, 0.3));
      in.bullet_speed = 0.0;
      bad(in, "BULLET SPEED");
      in = make_input(make_x(3.0, 0.0, 0.0, 0.0, 0.0, 0.3));
      in.bullet_speed = 1.0;
      bad(in, "BALLISTIC UNSOLVABLE");
      in = make_input(make_x(0.2, 0.0, 0.0, 0.0, 0.0, 0.3));
      bad(in, "TOO CLOSE");
      in = make_input(Eigen::VectorXd::Constant(11, std::numeric_limits<double>::quiet_NaN()));
      bad(in, "NONFINITE EKF");
      in = make_input(Eigen::VectorXd::Zero(10));
      bad(in, "BAD EKF SHAPE");
    }
    // 有效结果的 telemetry 字段
    const auto telemetry = hit.telemetry();
    check(
      telemetry.at("spin_aim_valid") == 1 && telemetry.at("spin_aim_window_open") == 1 &&
        telemetry.at("spin_aim_p0_in_window") == 1 && telemetry.at("spin_aim_p2_in_window") == 0,
      "valid telemetry");
  }
  // ── Planner::plan_spin：静止参考轨迹复用原有 MPC/门控，命中窗口作为额外门控 ──
  if (std::filesystem::exists("configs/spin_target_aim.yaml")) {
    auto_aim::Planner planner("configs/spin_target_aim.yaml");
    planner.set_fire_tolerances(0.05235987755982989, 0.05235987755982989);
    const double aim_yaw = 0.2, aim_pitch = 0.05;
    const float fb_yaw = 0.2F, fb_yaw_vel = 0.0F, fb_pitch = 0.08F;
    const auto blocked =
      planner.plan_spin(aim_yaw, aim_pitch, ArmorName::two, false, fb_yaw, fb_yaw_vel, fb_pitch);
    check(blocked.control && blocked.solver_invoked, "spin plan control");
    check(blocked.mpc_yaw_ok && blocked.mpc_pitch_ok, "spin plan mpc converged");
    check(blocked.gate_mpc_tracking_ok && !blocked.gate_spin_ok, "spin window gate closed");
    check(!blocked.fire && !blocked.fire_before_safety_gate, "closed window blocks fire");
    const auto open =
      planner.plan_spin(aim_yaw, aim_pitch, ArmorName::two, true, fb_yaw, fb_yaw_vel, fb_pitch);
    check(open.control && open.gate_spin_ok && open.fire, "open window allows fire");
    check(
      std::abs(open.plan_shoot_error) < 1e-3 && open.gate_plan_shoot_ok &&
        open.gate_gimbal_yaw_ok && open.gate_gimbal_pitch_ok,
      "spin plan fire gates");
    check(planner.fire_gate_stats().spin_window_rejects >= 1, "spin window rejects counted");
  }
  if (argc>4) replay(argv[4],config,cfg);
  std::cout << "PASS spin_target_test: " << checks << " checks\n";
  return 0;
} catch (const std::exception & error) {
  std::cerr << "FAIL: " << error.what() << '\n';
  return 1;
}
