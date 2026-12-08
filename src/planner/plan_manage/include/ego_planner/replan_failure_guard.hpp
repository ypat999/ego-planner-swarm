#ifndef EGO_PLANNER__REPLAN_FAILURE_GUARD_HPP_
#define EGO_PLANNER__REPLAN_FAILURE_GUARD_HPP_

#include <chrono>
#include <cstddef>

namespace ego_planner
{

/// 连续规划失败的次数/时间双上限判据（无 ROS 依赖，便于单测）。
///
/// 旧实现只在第 2 次连续失败时初始化时间锚，却在第 1 次失败就计算
/// now - fail_streak_start_。默认零时间锚会让 3s 时间帽恒真，新目标
/// 第一次规划失败就被误判为“连续失败不可达”。本类把“本轮首次失败”
/// 的初始化集中到 note_failure()，并在状态切换时 reset()。
class ReplanFailureGuard
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit ReplanFailureGuard(int max_failures = 4, double time_cap_s = 3.0)
  : max_failures_(max_failures),
    time_cap_(std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(time_cap_s)))
  {
  }

  void reset()
  {
    start_ = TimePoint{};
  }

  /// 记录一次失败；failure_index 是当前 FSM 状态连续调用计数（从 1 开始）。
  /// 返回 true 表示达到次数上限或从本轮首次失败起超过时间帽。
  bool note_failure(int failure_index, TimePoint now)
  {
    if (start_.time_since_epoch().count() == 0) {
      // 只在本轮首个失败评估点建立锚点；后续失败不得重新计时。
      // 第 1 拍可能是刚切入状态的首次尝试，第 2 拍才是第一次失败，
      // 因此不能依赖固定的 failure_index==2 来初始化。
      start_ = now;
    }
    if (failure_index >= max_failures_) {
      return true;
    }
    return now - start_ >= time_cap_;
  }

private:
  int max_failures_;
  Clock::duration time_cap_;
  TimePoint start_{};
};

}  // namespace ego_planner

#endif  // EGO_PLANNER__REPLAN_FAILURE_GUARD_HPP_
