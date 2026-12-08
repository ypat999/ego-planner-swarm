#include <gtest/gtest.h>

#include <ego_planner/replan_failure_guard.hpp>
#include <ego_planner/tracking_error.hpp>

TEST(TrackingError, StraightTrackSeparatesAlongAndAcross)
{
  const Eigen::Vector3d error(1.2, 0.4, -0.2);
  const auto parts = ego_planner::decomposeTrackingError(error, Eigen::Vector3d::UnitX());

  EXPECT_NEAR(parts.longitudinal, 1.2, 1e-9);
  EXPECT_NEAR(parts.lateral, std::sqrt(0.4 * 0.4 + 0.2 * 0.2), 1e-9);
}

TEST(TrackingError, ArbitraryTangentIsOrthogonalProjection)
{
  const Eigen::Vector3d tangent(1.0, 1.0, 0.0);
  const Eigen::Vector3d error(0.3, -0.1, 0.5);
  const auto parts = ego_planner::decomposeTrackingError(error, tangent);

  EXPECT_NEAR(parts.longitudinal, 0.2 / std::sqrt(2.0), 1e-9);
  EXPECT_NEAR(parts.lateral, std::sqrt(0.08 + 0.5 * 0.5), 1e-9);
}

TEST(TrackingError, ZeroTangentDoesNotInventAlongTrackDirection)
{
  const Eigen::Vector3d error(0.3, 0.4, 0.5);
  const auto parts = ego_planner::decomposeTrackingError(error, Eigen::Vector3d::Zero());

  EXPECT_DOUBLE_EQ(parts.longitudinal, 0.0);
  EXPECT_NEAR(parts.lateral, 0.5, 1e-9);
}

TEST(ReplanFailureGuard, FirstFailureIsNotImmediateTimeout)
{
  using ego_planner::ReplanFailureGuard;
  ReplanFailureGuard guard(4, 3.0);
  const auto t0 = ReplanFailureGuard::Clock::now();

  // 复现旧零时间锚：新目标/新状态后的第一次失败不能因 elapsed>=3s 立即放弃。
  EXPECT_FALSE(guard.note_failure(1, t0 + std::chrono::seconds(100)));
  EXPECT_FALSE(guard.note_failure(2, t0 + std::chrono::seconds(100)));
  EXPECT_FALSE(guard.note_failure(3, t0 + std::chrono::seconds(101)));
}

TEST(ReplanFailureGuard, CountAndTimeCapStillBoundFailures)
{
  using ego_planner::ReplanFailureGuard;
  ReplanFailureGuard by_count(4, 30.0);
  const auto t0 = ReplanFailureGuard::Clock::now();
  EXPECT_FALSE(by_count.note_failure(3, t0));
  EXPECT_TRUE(by_count.note_failure(4, t0));

  ReplanFailureGuard by_time(4, 3.0);
  EXPECT_FALSE(by_time.note_failure(2, t0));
  EXPECT_FALSE(by_time.note_failure(2, t0 + std::chrono::seconds(2)));
  EXPECT_TRUE(by_time.note_failure(2, t0 + std::chrono::seconds(3)));
}

TEST(ReplanFailureGuard, ResetClearsOldGoalTimeAnchor)
{
  using ego_planner::ReplanFailureGuard;
  ReplanFailureGuard guard(4, 3.0);
  const auto t0 = ReplanFailureGuard::Clock::now();
  EXPECT_FALSE(guard.note_failure(2, t0));
  guard.reset();
  EXPECT_FALSE(guard.note_failure(
    1, t0 + std::chrono::seconds(100)));
}
