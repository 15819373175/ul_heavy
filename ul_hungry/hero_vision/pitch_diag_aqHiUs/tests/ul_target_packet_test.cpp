// UL 跨线程目标快照 回归测试
//
// 用**真实两个线程 + 显式同步屏障**控制交错（不是单线程模拟），覆盖：
//   1. 第 N 帧目标不得与第 N+1 帧观测状态混用；
//   2. 相机线程在规划（MPC）运行期间更新下一帧，不影响规划线程已持有的 packet；
//   3. 入队时观测年龄 30ms、开火判定时 110ms -> 必须拒绝；
//   4. 无观测 / 时间戳异常 / 时间倒退 / 目标丢失 / 模式切换 -> 不得允许开火；
//   5. 队列长度 1、满时覆盖旧数据的策略保持不变。

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <mutex>
#include <string>
#include <thread>

#include "tasks/auto_aim/planner/ul_fire_control.hpp"
#include "tasks/auto_aim/planner/ul_target_packet.hpp"
#include "tools/thread_safe_queue.hpp"

namespace
{
int failures = 0;

void expect(bool value, const std::string & name)
{
  if (value) {
    std::cout << "[PASS] " << name << '\n';
  } else {
    std::cerr << "[FAIL] " << name << '\n';
    ++failures;
  }
}

using Clock = std::chrono::steady_clock;
using std::chrono::milliseconds;

// 两线程循环屏障：保证“push / front / 覆盖”顺序确定，而不是靠 sleep 猜时序
class Barrier
{
public:
  explicit Barrier(int total) : total_(total) {}

  void wait()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    const int generation = generation_;
    if (++waiting_ == total_) {
      waiting_ = 0;
      ++generation_;
      condition_.notify_all();
    } else {
      condition_.wait(lock, [&] { return generation != generation_; });
    }
  }

private:
  int total_;
  int waiting_{0};
  int generation_{0};
  std::mutex mutex_;
  std::condition_variable condition_;
};

// 所有门控都通过的 Plan，便于把拒绝原因聚焦到目标时效 / 目标存在性
auto_aim::Plan good_plan()
{
  auto_aim::Plan plan;
  plan.control = true;
  plan.solver_invoked = true;
  plan.mpc_yaw_ok = true;
  plan.mpc_pitch_ok = true;
  plan.gate_mpc_tracking_ok = true;
  plan.gate_plan_shoot_ok = true;
  plan.gate_gimbal_yaw_ok = true;
  plan.gimbal_pitch_gate_enabled = true;
  plan.gate_gimbal_pitch_ok = true;
  plan.mpc_tracking_error = 0.0005F;
  plan.plan_shoot_error = 0.0004F;
  plan.gimbal_shoot_error = 0.001F;
  plan.gimbal_pitch_error = 0.001F;
  return plan;
}

auto_aim::ul::FireControlConfig good_config()
{
  auto_aim::ul::FireControlConfig config;
  config.target_stale_s = 0.100;
  config.launcher_installed = true;
  config.require_bullet_speed_trusted = true;
  config.fallback_bullet_speed_mps = 25.0;
  return config;
}

auto_aim::ul::FireControlInput good_input(const auto_aim::Plan & plan)
{
  auto_aim::ul::FireControlInput input;
  input.plan = &plan;
  input.target_valid = true;
  input.has_target_observation = true;
  input.target_observation_age_s = 0.030;
  input.feedback_valid = true;
  input.bullet_speed_trusted = true;
  input.bullet_speed_source = auto_aim::ul::BulletSpeedSource::kMeasured;
  input.output_safety_allow_control = true;
  input.output_safety_allow_fire = true;
  return input;
}

auto_aim::ul::TargetPacket make_packet(Clock::time_point frame_time, bool with_observation)
{
  auto_aim::ul::TargetPacket packet;
  packet.target = auto_aim::Target{};
  packet.has_observation = with_observation;
  packet.last_observation_time = frame_time;
  packet.frame_time = frame_time;
  return packet;
}

}  // namespace

int main()
{
  // ── 1/2) 真实双线程：目标与观测不错帧；规划期间的新帧不影响已持有的快照 ──
  {
    tools::ThreadSafeQueue<auto_aim::ul::TargetPacket, true> queue(1);
    const auto frame_n = Clock::now();
    const auto frame_n1 = frame_n + milliseconds(33);
    queue.push(make_packet(frame_n, true));

    Barrier barrier(2);
    auto_aim::ul::TargetPacket held;      // 规划线程“当前帧”持有的快照
    auto_aim::ul::TargetPacket after_push;  // 下一帧
    std::atomic<bool> held_unchanged{false};

    std::thread camera([&] {
      barrier.wait();  // 等规划线程取走第 N 帧
      // 模拟相机线程在规划（MPC）运行期间更新下一帧：队列长度 1，覆盖旧数据
      queue.push(make_packet(frame_n1, true));
      barrier.wait();  // 等规划线程确认快照未被影响
    });

    std::thread planner([&] {
      barrier.wait();
      held = queue.front();  // 一次 front() 取完整快照
      std::this_thread::sleep_for(milliseconds(15));  // 模拟 MPC 求解耗时
      barrier.wait();
      after_push = queue.front();  // 再取：应为第 N+1 帧
      held_unchanged.store(
        held.frame_time == frame_n && held.last_observation_time == frame_n);
    });

    camera.join();
    planner.join();

    expect(held.target.has_value(), "held packet keeps its target while next frame is pushed");
    expect(
      held_unchanged.load(),
      "N-th target never mixed with N+1-th observation timestamps");
    expect(
      after_push.frame_time == frame_n1 && after_push.last_observation_time == frame_n1,
      "queue length 1 overwrites old data with the newest complete packet");
  }

  // ── 3) 入队时 30ms、开火判定时 110ms -> 必须拒绝 ──
  {
    const auto plan = good_plan();
    const auto config = good_config();
    const auto frame_time = Clock::now();
    const auto packet = make_packet(frame_time, true);

    // 入队 30ms 后判定：仍新鲜
    auto input = good_input(plan);
    input.target_observation_age_s =
      auto_aim::ul::target_observation_age_s(packet, frame_time + milliseconds(30));
    const auto fresh = auto_aim::ul::evaluate(input, config);
    expect(
      fresh.target_fresh && fresh.reason == auto_aim::ul::FireRejectReason::kNone,
      "30 ms old observation is still fresh (fire allowed)");

    // 同一 packet 在 MPC/安全检查之后（80ms 后）重新计算：110ms -> 过期
    input.target_observation_age_s =
      auto_aim::ul::target_observation_age_s(packet, frame_time + milliseconds(110));
    const auto stale = auto_aim::ul::evaluate(input, config);
    expect(
      !stale.target_fresh && stale.reason == auto_aim::ul::FireRejectReason::kTargetStale,
      "age recomputed after MPC (110 ms) rejects fire with target_observation_stale");
  }

  // ── 4) 无观测 / 时间戳异常 / 时间倒退 / 目标丢失 / 模式切换 ──
  {
    const auto plan = good_plan();
    const auto config = good_config();
    const auto now = Clock::now();
    auto input = good_input(plan);

    auto no_target = make_packet(now, true);
    no_target.target.reset();
    expect(
      std::isinf(auto_aim::ul::target_observation_age_s(no_target, now)),
      "target missing -> observation age = +inf");
    input.target_valid = no_target.target.has_value();  // 与 standard_mpc_ul 的取值方式一致
    input.target_observation_age_s =
      auto_aim::ul::target_observation_age_s(no_target, now);
    expect(
      auto_aim::ul::evaluate(input, config).reason ==
        auto_aim::ul::FireRejectReason::kNoTarget,
      "missing target rejects fire (no_target)");
    input.target_valid = true;  // 恢复，继续用例

    auto no_observation = make_packet(now, false);
    expect(
      std::isinf(auto_aim::ul::target_observation_age_s(no_observation, now)),
      "never observed -> observation age = +inf");

    auto zero_stamp = make_packet(now, true);
    zero_stamp.last_observation_time = Clock::time_point{};
    expect(
      std::isinf(auto_aim::ul::target_observation_age_s(zero_stamp, now)),
      "unset observation timestamp -> observation age = +inf");

    auto zero_frame = make_packet(now, true);
    zero_frame.frame_time = Clock::time_point{};
    expect(
      std::isinf(auto_aim::ul::target_observation_age_s(zero_frame, now)),
      "unset frame timestamp -> observation age = +inf");

    auto backwards = make_packet(now, true);
    backwards.last_observation_time = now + milliseconds(5);
    backwards.frame_time = now + milliseconds(5);
    expect(
      std::isinf(auto_aim::ul::target_observation_age_s(backwards, now)),
      "observation later than now (clock went backwards) -> +inf");

    auto obs_after_frame = make_packet(now, true);
    obs_after_frame.frame_time = now - milliseconds(10);
    obs_after_frame.last_observation_time = now;
    expect(
      std::isinf(auto_aim::ul::target_observation_age_s(obs_after_frame, now)),
      "observation newer than its own frame -> +inf");

    // 目标丢失：全体字段合法但没有观测 -> 拒绝
    auto lost = make_packet(now, false);
    lost.target = auto_aim::Target{};
    input.target_observation_age_s = auto_aim::ul::target_observation_age_s(lost, now);
    expect(
      auto_aim::ul::evaluate(input, config).reason ==
        auto_aim::ul::FireRejectReason::kTargetStale,
      "target lost (EKF predicting only) rejects fire (target_observation_stale)");

    // 重新捕获：新观测时间 -> 重新允许（只证明快照语义，不代表实车命中）
    auto recaptured = make_packet(now, true);
    input.target_observation_age_s = auto_aim::ul::target_observation_age_s(recaptured, now);
    expect(
      auto_aim::ul::evaluate(input, config).target_fresh,
      "recaptured target with a fresh observation timestamp is accepted again");

    // 模式切换：清空队列 + 放入空快照，旧目标不得继续开火
    tools::ThreadSafeQueue<auto_aim::ul::TargetPacket, true> queue(1);
    queue.push(make_packet(now, true));
    const auto before_switch = queue.front();
    expect(before_switch.target.has_value(), "packet present before mode switch");
    queue.clear();
    queue.push(auto_aim::ul::empty_target_packet());
    const auto after_switch = queue.front();
    expect(
      !after_switch.target.has_value() && !after_switch.has_observation,
      "mode switch replaces the stale packet with an empty snapshot");
    auto switched_input = good_input(plan);
    switched_input.target_valid = after_switch.target.has_value();
    switched_input.has_target_observation = after_switch.has_observation;
    switched_input.target_observation_age_s =
      auto_aim::ul::target_observation_age_s(after_switch, Clock::now());
    const auto switched = auto_aim::ul::evaluate(switched_input, config);
    expect(
      !switched.vision_wants_fire && !switched.client_fire_request,
      "no fire request right after re-entering AUTO_AIM");
  }

  if (failures == 0) {
    std::cout << "ul_target_packet_test: ALL PASS\n";
    return EXIT_SUCCESS;
  }
  std::cerr << "ul_target_packet_test: " << failures << " FAILURE(S)\n";
  return EXIT_FAILURE;
}
