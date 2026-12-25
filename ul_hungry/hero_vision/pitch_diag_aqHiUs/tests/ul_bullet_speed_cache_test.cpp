// UL 弹速缓存 / 弹速三态 回归测试（纯逻辑，不依赖 ROS2 / 串口 / TinyMPC）
//
// 覆盖第七轮要求中“弹速测试”全部条目：
//   1. 非零实测后连续收到零弹速，旧测量不能无限续期；
//   2. 弹速过期后自动失去可信状态；
//   3. 已验收固定弹速被规划与火控一致使用（evidence_still_valid）；
//   4. 默认回退弹速只允许规划，不授予开火许可；
//   5. 状态不可信（0x24 过期 / 串口断开 / 重连）立即清空缓存；
//   6. 时钟回退 / 时间戳缺失 -> 年龄 +inf，不得授予许可。

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>

#include "io/gimbal/ul_bullet_speed_cache.hpp"
#include "tasks/auto_aim/planner/ul_fire_control.hpp"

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

// 把缓存结果套进三态解析，模拟客户端 bullet_speed_status() 的行为
auto_aim::ul::BulletSpeedResolution resolve(
  const io::ul::BulletSpeedCache & cache, Clock::time_point now, double timeout_s,
  double fixed_mps = 0.0, bool fixed_trusted = false, double fallback_mps = 25.0)
{
  auto_aim::ul::BulletSpeedObservation observation;
  observation.measured_fresh = cache.has_measurement() && cache.fresh(now, timeout_s);
  observation.measured_mps = cache.measured_mps();
  observation.fixed_mps = fixed_mps;
  observation.fixed_trusted = fixed_trusted;
  observation.fallback_mps = fallback_mps;
  return auto_aim::ul::resolve_bullet_speed(observation);
}

auto_aim::ul::BulletSpeedEvidence evidence(
  const auto_aim::ul::BulletSpeedResolution & resolution, bool measured_fresh)
{
  auto_aim::ul::BulletSpeedEvidence value;
  value.mps = resolution.mps;
  value.trusted = resolution.trusted;
  value.source = resolution.source;
  value.measured_fresh = measured_fresh;
  return value;
}

}  // namespace

int main()
{
  const auto t0 = Clock::now();
  const double timeout_s = 0.200;  // shoot_status_timeout_ms = 200

  // ── 1) 非零实测后连续收到零弹速：旧测量不能无限续期 ──
  {
    io::ul::BulletSpeedCache cache;
    cache.on_status_frame(true, 24000U, t0);  // 24 m/s 实测
    expect(cache.has_measurement(), "non-zero trusted measurement is cached");
    expect(std::fabs(cache.measured_mps() - 24.0) < 1e-9, "measured speed = 24.0 m/s");

    // 之后每 100ms 收到一帧 mmps=0，共 10 帧（1 秒）
    bool refreshed_by_zero = false;
    for (int i = 1; i <= 10; ++i) {
      const auto frame_time = t0 + milliseconds(100 * i);
      cache.on_status_frame(true, 0U, frame_time);
      if (cache.last_measurement_time() == frame_time) refreshed_by_zero = true;
    }
    expect(!refreshed_by_zero, "bullet_speed_mmps=0 never refreshes measurement timestamp");
    expect(
      cache.last_measurement_time() == t0,
      "measurement timestamp stays at the last non-zero frame");
    expect(
      !cache.fresh(t0 + milliseconds(1000), timeout_s),
      "old measurement expires after 1s even though 0x24 frames keep arriving");

    const auto expired = resolve(cache, t0 + milliseconds(1000), timeout_s);
    expect(
      !expired.trusted && expired.source == auto_aim::ul::BulletSpeedSource::kFallback,
      "expired measurement falls back to planning-only fallback speed (untrusted)");
  }

  // ── 2) 弹速过期后自动失去可信状态 ──
  {
    io::ul::BulletSpeedCache cache;
    cache.on_status_frame(true, 25000U, t0);
    const auto fresh_now = resolve(cache, t0 + milliseconds(100), timeout_s);
    expect(
      fresh_now.trusted && fresh_now.source == auto_aim::ul::BulletSpeedSource::kMeasured,
      "fresh measured speed is trusted (measured source)");
    const auto stale_now = resolve(cache, t0 + milliseconds(250), timeout_s);
    expect(
      !stale_now.trusted && stale_now.source == auto_aim::ul::BulletSpeedSource::kFallback,
      "measured speed becomes untrusted right after the 200 ms window");
    cache.on_status_frame(true, 25300U, t0 + milliseconds(300));
    const auto recovered = resolve(cache, t0 + milliseconds(400), timeout_s);
    expect(
      recovered.trusted && std::fabs(recovered.mps - 25.3) < 1e-9,
      "a new non-zero measurement restores trust with the new value");
  }


  // ── 3) 已验收固定弹速被规划与火控一致使用 ──
  {
    io::ul::BulletSpeedCache cache;  // 没有任何实测
    const auto resolution =
      resolve(cache, t0, timeout_s, /*fixed_mps=*/22.0, /*fixed_trusted=*/true);
    expect(
      resolution.trusted && resolution.source == auto_aim::ul::BulletSpeedSource::kFixed &&
        std::fabs(resolution.mps - 22.0) < 1e-9,
      "accepted fixed speed is trusted and used for planning");

    const auto start = evidence(resolution, false);
    const auto end = evidence(resolution, false);
    expect(
      auto_aim::ul::evidence_still_valid(start, end),
      "unchanged fixed-speed evidence stays valid across one planning cycle");

    // 固定值被撤销 -> 证据失效
    const auto revoked = resolve(cache, t0, timeout_s, 22.0, /*fixed_trusted=*/false);
    const auto revoked_evidence = evidence(revoked, false);
    expect(
      !auto_aim::ul::evidence_still_valid(start, revoked_evidence),
      "revoked fixed speed invalidates the planning-time evidence");

    // 实测优先于固定值：切换来源也算“证据改变”
    io::ul::BulletSpeedCache measured_cache;
    measured_cache.on_status_frame(true, 26000U, t0);
    const auto measured = resolve(measured_cache, t0, timeout_s, 22.0, true);
    expect(
      measured.source == auto_aim::ul::BulletSpeedSource::kMeasured &&
        std::fabs(measured.mps - 26.0) < 1e-9,
      "measured speed takes priority over the accepted fixed value");
    expect(
      !auto_aim::ul::evidence_still_valid(start, evidence(measured, true)),
      "source switch (fixed -> measured) invalidates the old trajectory evidence");
  }

  // ── 4) 默认回退弹速只允许规划，不授予开火许可 ──
  {
    io::ul::BulletSpeedCache empty_cache;
    const auto fallback = resolve(empty_cache, t0, timeout_s);
    expect(
      !fallback.trusted && fallback.source == auto_aim::ul::BulletSpeedSource::kFallback &&
        std::fabs(fallback.mps - 25.0) < 1e-9,
      "fallback speed is usable for planning but never trusted");
    expect(
      !auto_aim::ul::evidence_still_valid(evidence(fallback, false), evidence(fallback, false)),
      "fallback speed can never satisfy the fire evidence check");
  }

  // ── 5) 状态不可信（0x24 过期 / 串口断开 / 重连）立即清空缓存 ──
  {
    io::ul::BulletSpeedCache cache;
    cache.on_status_frame(true, 24000U, t0);
    expect(cache.has_measurement(), "measurement cached before link failure");
    cache.on_status_frame(false, 24000U, t0 + milliseconds(50));
    expect(!cache.has_measurement(), "untrusted status frame (disconnect/stale) clears the cache");
    expect(
      std::isinf(cache.age_s(t0 + milliseconds(60))),
      "cleared cache reports infinite measurement age");
    expect(
      !resolve(cache, t0 + milliseconds(60), timeout_s).trusted,
      "cleared cache grants no fire permission");

    // 重连后第一帧零弹速不能凭空恢复旧值
    cache.on_status_frame(true, 0U, t0 + milliseconds(80));
    expect(!cache.has_measurement(), "zero speed after reconnect does not resurrect old value");
    cache.on_status_frame(true, 23000U, t0 + milliseconds(100));
    expect(
      std::fabs(cache.measured_mps() - 23.0) < 1e-9,
      "first non-zero measurement after reconnect becomes the new value");
  }

  // ── 6) 时钟回退 / 时间戳缺失 -> +inf ──
  {
    io::ul::BulletSpeedCache cache;
    expect(std::isinf(cache.age_s(t0)), "no measurement -> infinite age");
    cache.on_status_frame(true, 24000U, t0);
    expect(
      std::isinf(cache.age_s(t0 - milliseconds(5))),
      "clock going backwards -> infinite age (fail-closed)");
    expect(
      !cache.fresh(t0 - milliseconds(5), timeout_s), "backwards clock never counts as fresh");
    expect(!cache.fresh(t0, 0.0), "non-positive timeout never counts as fresh");
    expect(
      !cache.fresh(t0, std::numeric_limits<double>::quiet_NaN()),
      "NaN timeout never counts as fresh");
  }

  // ── 7) 证据复核：实测证据在规划期间过期 -> 禁止开火 ──
  {
    io::ul::BulletSpeedCache cache;
    cache.on_status_frame(true, 24000U, t0);
    const auto start = resolve(cache, t0 + milliseconds(100), timeout_s);
    const auto start_evidence = evidence(start, true);
    // 规划耗时 300ms，期间没有新的非零测量
    const auto end = resolve(cache, t0 + milliseconds(300), timeout_s);
    const auto end_evidence = evidence(end, false);
    expect(!end.trusted, "measurement expired during planning");
    expect(
      !auto_aim::ul::evidence_still_valid(start_evidence, end_evidence),
      "expired measured evidence cannot endorse the old trajectory");
  }

  if (failures == 0) {
    std::cout << "ul_bullet_speed_cache_test: ALL PASS\n";
    return EXIT_SUCCESS;
  }
  std::cerr << "ul_bullet_speed_cache_test: " << failures << " FAILURE(S)\n";
  return EXIT_FAILURE;
}


