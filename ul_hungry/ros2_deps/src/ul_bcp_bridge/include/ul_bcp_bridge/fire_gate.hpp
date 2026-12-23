#ifndef UL_BCP_BRIDGE__FIRE_GATE_HPP_
#define UL_BCP_BRIDGE__FIRE_GATE_HPP_

#include <chrono>
#include <cstdint>
#include <vector>

#include "ul_bcp_bridge/bcp_codec.hpp"

namespace ul_bcp
{

enum class FireRejectReason : std::uint8_t
{
  kAllowed = 0,
  kHostFireDisabled = 1,   // auto_fire_enabled == false（上位机总闸）
  kSerialOffline = 2,      // 串口未打开
  kStatusUntrusted = 3,    // 从未收到合法 0x24（或 0x24 解码关闭）
  kStatusStale = 4,        // 最近一次合法 0x24 超过 can_fire_hold_ms
  kMcuRejected = 5,        // H723 当前 can_fire == false
  kLauncherNotReady = 6,   // 保留枚举：机构状态门控已从本层移除，不再产生
};

// Bridge 侧唯一的开火许可输入。
//
// 注意：摩擦轮、热量、机构锁紧、第一发确认、launcher_state 等一律**不再**
// 在 Bridge 重复计算，全部由 H723 在生成 can_fire 时综合决定。
struct FireGateInput
{
  bool auto_fire_enabled{false};  // 上位机自动开火总授权
  bool serial_online{false};
  bool status_trusted{false};     // 收到过合法 0x24
  bool status_fresh{false};       // 仍在有效期内
  bool mcu_can_fire{false};       // H723 当前自动开火许可
};

struct FireGateDecision
{
  bool allow_request{false};
  FireRejectReason reason{FireRejectReason::kStatusUntrusted};
};

FireGateDecision evaluate_fire_gate(const FireGateInput & input) noexcept;

// ─────────────────────────────────────────────────────────────────────────────
// can_fire 有效期窗口
//
// 规则（全部按 steady_clock 判定）：
//   1. 收到合法 0x24 才刷新窗口；窗口内允许沿用最近一次合法状态（容忍偶发丢帧）；
//   2. can_fire=false 的合法状态会被立即采纳（因为许可值本身来自最新状态）；
//   3. 超窗 -> fresh()==false，拒绝新的开火请求；
//   4. 串口断开 / 重连 / H723 重启 / 解析重同步 -> invalidate()，旧许可作废；
//   5. 首次连接尚未收到 0x24 时 fresh()==false（默认拒绝）。
// 不存在无限缓存 can_fire=true 的路径。
// ─────────────────────────────────────────────────────────────────────────────
class CanFireHoldWindow
{
public:
  void on_valid_status(std::chrono::steady_clock::time_point now) noexcept;
  void invalidate() noexcept;
  bool has_status() const noexcept { return has_status_; }
  bool fresh(
    std::chrono::steady_clock::time_point now, std::chrono::milliseconds hold) const noexcept;

private:
  bool has_status_{false};
  std::chrono::steady_clock::time_point last_valid_{};
};

// ─────────────────────────────────────────────────────────────────────────────
// 写串口前的最后一次许可复核
//
// 回调里检查过 can_fire 不代表写出时仍然允许：帧可能在实时槽里排队，
// 期间 H723 撤销许可 / 状态超时。因此在真正 write 之前再判一次：
//   kPassThrough        : 不是 0x22、或本来就是 mode!=2、或当前仍然允许
//   kDowngradedToAim    : 原来是 mode=2，许可已撤销 -> 降为 mode=1 继续瞄准
//   kReplacedByIdle     : 帧本身不合法（不是合法 0x22 负载）-> 换成 IDLE 安全帧
// 只有真正写出 mode=2 时才允许增加 wire_fire_request 计数。
// ─────────────────────────────────────────────────────────────────────────────
enum class FireWriteAction : std::uint8_t
{
  kPassThrough = 0,
  kDowngradedToAim = 1,
  kReplacedByIdle = 2,
};

FireWriteAction recheck_fire_before_write(
  std::vector<std::uint8_t> & frame, bool allow_request);

// ─────────────────────────────────────────────────────────────────────────────
// “这一帧最终是否真的是 0x22 mode=2”
//
// 统计口径的唯一判据：只有在 recheck 之后、write_all 成功之后，
// 用本函数确认帧内容仍然是 0x22 + mode=2，才允许增加
// wire_fire_requests（唯一权威的成功写出计数）。
// 被降级为 mode=1、被替换成 IDLE、坏帧、非 0x22 帧一律返回 false。
//
// 注意：本函数只描述“上位机成功写出了开火请求”，
// **不**代表 H723 已经击发。
// ─────────────────────────────────────────────────────────────────────────────
bool frame_is_fire_request(const std::vector<std::uint8_t> & frame);

// ─────────────────────────────────────────────────────────────────────────────
// 上位机自动开火总授权的参数解析（新旧参数兼容）
//
// 规则：
//   1. auto_fire_enabled 是唯一正式授权，默认 false；
//   2. 旧参数 allow_fire_requests 仅在 auto_fire_enabled **未被显式设置**时
//      作为迁移别名生效（同样默认 false）；
//   3. auto_fire_enabled 被显式设置时，旧参数不得覆盖它的关闭意图；
//      两者都显式且取值不同 -> 冲突 -> fail-closed（关闭）并告警；
//   4. 两者都显式且取值相同 -> 以新参数为准，提示旧参数可以迁移。
// ─────────────────────────────────────────────────────────────────────────────
struct AutoFireParamInput
{
  bool auto_fire_param{false};      // declare_parameter("auto_fire_enabled", false)
  bool auto_fire_explicit{false};   // 该参数是否被 launch/yaml 显式覆盖
  bool legacy_param{false};         // declare_parameter("allow_fire_requests", false)
  bool legacy_explicit{false};      // 该参数是否被 launch/yaml 显式覆盖
};

struct AutoFireParamDecision
{
  bool enabled{false};
  bool conflict{false};        // 新旧参数冲突（已按 fail-closed 关闭）
  bool legacy_migrated{false};  // 旧参数被用作迁移别名（需要告警提示）
};

AutoFireParamDecision resolve_auto_fire_authorization(
  const AutoFireParamInput & input) noexcept;

}  // namespace ul_bcp

#endif  // UL_BCP_BRIDGE__FIRE_GATE_HPP_
