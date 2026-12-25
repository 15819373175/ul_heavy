#pragma once
#include <Eigen/Dense>
#include <array>
#include <cmath>
#include <limits>
#include <nlohmann/json.hpp>
#include <string>

namespace auto_aim::spin {

// =============================================================================
// 旋转靶“正前方拦截点 + 等待 + 提前开火”纯几何 / 时序计算
//
// 考核靶结构：4 块装甲板绕竖直轴旋转，相邻间隔 90°，等高、朝外，旋转中心固定。
// 与 Target 里原有 4 板 EKF 模型（x = [cx,vx,cy,vy,cz,vz,phase,omega,r,dr,dh]）
// 完全对应，不新增第二套状态估计。
//
// 思路（不追随单块装甲板）：
//   1. 用 EKF 的中心 / 半径 / 相位 / 带符号角速度，预测弹丸到达时刻 t_meet；
//   2. 在圆周上求“面向枪口”的点 front_point（枪口 -> 旋转中心连线与圆周的近端
//      交点）。该点方向与“旋转中心方向”共线，因此云台稳定瞄准它等价于瞄准
//      旋转中心方向（pitch 按该点距离做弹道补偿）；
//   3. 预测 t_meet 时刻四块板的位置 θ_i 与朝向，判断是否有一块板转到正前方并
//      进入有效命中窗口（切向偏差 |r_i·sin(err)| <= armor_width_m/2，且外法线
//      朝向枪口）；
//   4. 命中窗口打开时提前请求开火，使弹丸与装甲板在正前方相遇。
//
// 约定：
//   * 坐标系与 PnP / 原有弹道一致：世界系原点即枪口（可由 muzzle 显式覆盖）；
//   * front_yaw / front_pitch 不含 planner 的 yaw_offset / pitch_offset，
//     由 Planner::plan_spin 按原有标定偏移补偿；
//   * 本模块为纯函数，不依赖 ROS2 / tinyMPC / OpenCV，可直接单元测试。
// =============================================================================

struct InterceptConfig
{
  double fire_lead_latency_s{0.0};   // 视觉决策到弹丸实际出膛的额外延迟补偿（s）
  double armor_width_m{0.135};       // 装甲板有效宽度（m），窗口半宽 = 该值 / 2
  double height_tolerance_m{0.03};   // 四板等高容差（m），超出视为模型不匹配
  double max_state_age_s{0.2};       // EKF 参考时刻到当前允许的最大年龄（s）
};

struct InterceptInput
{
  Eigen::VectorXd x;                             // 11 维 EKF 状态（参考时刻）
  int armor_count{4};                            // 必须为 4（四板模型）
  bool converged{true};                          // EKF 已收敛
  bool diverged{false};                          // EKF 已发散
  double bullet_speed{0.0};                      // 弹速（m/s）
  double state_age_s{0.0};                       // 参考时刻 -> now（s）
  Eigen::Vector3d muzzle{0.0, 0.0, 0.0};         // 枪口位置（世界系）
};

struct InterceptPlate
{
  int id{-1};
  Eigen::Vector3d xyz{Eigen::Vector3d::Zero()};  // 预测到达时刻的板中心（世界系）
  double yaw{0.0};                               // 预测到达时刻的朝向角 θ_i
  double angular_error{0.0};                     // wrap(θ_i - θ_front)，0 = 正对枪口
  double lateral_error{0.0};                     // r_i * sin(error)：切向偏差（m）
  double facing{0.0};                            // cos(error)：外法线与枪口方向一致性
  double hit_angle{0.0};                         // asin(min(1, W/2 / r_i))：最大允许角误差
  bool in_window{false};                         // 该板预测到达时是否在有效命中窗口内
};

struct InterceptResult
{
  bool valid{false};
  std::string status{"NO TARGET"};

  // 拦截点 / 瞄准（世界系，到达时刻）
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};       // 预测到达时刻的旋转中心
  Eigen::Vector3d front_point{Eigen::Vector3d::Zero()};  // 圆周上面向枪口的点
  double front_yaw{0.0};    // 瞄准方位角（未加 yaw_offset）
  double front_pitch{0.0};  // 弹道俯仰角（未加 pitch_offset）
  double theta_front{0.0};  // 正前方条件：θ_i == θ_front (mod 2π)
  double omega{0.0};        // 带符号角速度（rad/s）
  double radius{0.0};       // 主半径 r1（板 0/2）
  double radius_2{0.0};     // 二号半径 r1 + dr（板 1/3）
  double delta_height{0.0}; // 侧板高度差 dh
  double flight_time_s{0.0};  // 弹丸飞行时间（muzzle -> front_point）
  double meet_delay_s{0.0};   // 状态参考时刻 -> 弹丸到达的预测时间（age + lead + flight）
  double state_age_s{0.0};    // 状态参考时刻 -> now

  // 命中窗口（取最优板）
  int best_plate{-1};
  double best_angular_error{0.0};
  double best_lateral_error{0.0};
  double hit_angle{0.0};
  double window_duration_s{0.0};  // 命中窗口持续时间（|ω| 很小时为 +inf）
  double time_to_window_s{0.0};   // 从现在到下一次发射窗口开启的等待时间（+inf = 不可达）
  bool in_window{false};

  std::array<InterceptPlate, 4> plates{};

  nlohmann::json telemetry() const;
};

// 纯函数：同一组输入永远得到同一组输出。任何缺失 / 非法输入均 fail-closed
// （valid=false），不会返回可开火的伪造结果。
InterceptResult intercept(const InterceptInput & input, const InterceptConfig & config);

}  // namespace auto_aim::spin
