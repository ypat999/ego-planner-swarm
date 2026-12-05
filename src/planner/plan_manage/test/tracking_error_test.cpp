#include <gtest/gtest.h>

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
