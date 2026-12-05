#ifndef EGO_PLANNER__TRACKING_ERROR_HPP_
#define EGO_PLANNER__TRACKING_ERROR_HPP_

#include <Eigen/Core>

namespace ego_planner
{

struct TrackingErrorParts
{
  double lateral{0.0};       // 垂直于轨迹切向的误差模长（含高度分量）
  double longitudinal{0.0};  // 沿水平切向的有符号误差
};

inline TrackingErrorParts decomposeTrackingError(
  const Eigen::Vector3d & error, const Eigen::Vector3d & horizontal_tangent)
{
  TrackingErrorParts parts;
  const double tangent_norm = horizontal_tangent.norm();
  if (tangent_norm < 1e-9) {
    // 没有可用切向时不虚构纵向方向，全部计入横向模长。
    parts.lateral = error.head<2>().norm();
    return parts;
  }

  const Eigen::Vector3d tangent = horizontal_tangent / tangent_norm;
  parts.longitudinal = error.dot(tangent);
  parts.lateral = (error - tangent * parts.longitudinal).norm();
  return parts;
}

}  // namespace ego_planner

#endif  // EGO_PLANNER__TRACKING_ERROR_HPP_
