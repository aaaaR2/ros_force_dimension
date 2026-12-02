// This Source Code Form is subject to the terms of the Mozilla Public
// License, v.2.0. If a copy of the MPL was not distributed with this
// file, you can obtain one at https://mozilla.org/MPL/2.0/.

#ifndef FORCE_DIMENSION_LEVER_CIRCLE_FIT_HPP_
#define FORCE_DIMENSION_LEVER_CIRCLE_FIT_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace force_dimension {

struct PlaneVector {
  double x = 0.0;
  double y = 0.0;
};

inline bool IsFinite(PlaneVector point) {
  return std::isfinite(point.x) && std::isfinite(point.y);
}

namespace lever_circle_quality {
constexpr std::size_t kMinSamples = 8;
constexpr double kFullTurn = 6.2831853071795864769;
constexpr double kMinCoverage = kFullTurn / 4.0;
constexpr double kMinScatterRatio = 0.01;
constexpr double kMaxRmsResidual = 0.01;
constexpr double kMaxPointResidual = 0.02;
}  // namespace lever_circle_quality

enum class LeverCircleStatus { kInvalidSamples, kPoorGeometry, kPoorResidual, kAccepted };

class LeverCircleFit {
 public:
  bool accepted() const { return status_ == LeverCircleStatus::kAccepted; }
  LeverCircleStatus status() const { return status_; }
  PlaneVector centre() const { return centre_; }
  double radius() const { return radius_; }
  double coverage_rad() const { return coverage_rad_; }
  double scatter_ratio() const { return scatter_ratio_; }
  double rms_relative_residual() const { return rms_relative_residual_; }
  double max_relative_residual() const { return max_relative_residual_; }

 private:
  friend LeverCircleFit FitLeverCircle(const PlaneVector*, std::size_t);

  LeverCircleStatus status_ = LeverCircleStatus::kInvalidSamples;
  PlaneVector centre_;
  double radius_ = 0.0;
  double coverage_rad_ = 0.0;
  double scatter_ratio_ = 0.0;  // determinant / trace squared of centred planar scatter
  double rms_relative_residual_ = 0.0;
  double max_relative_residual_ = 0.0;
};

// Off-tick algebraic least squares (Kasa) in translated and scaled coordinates.
// The caller owns the sample buffer. Sorting makes the fit independent of sweep order.
inline LeverCircleFit FitLeverCircle(const PlaneVector* samples, std::size_t count) {
  using namespace lever_circle_quality;
  LeverCircleFit fit;
  if (samples == nullptr || count < kMinSamples) return fit;

  PlaneVector low = samples[0];
  PlaneVector high = samples[0];
  for (std::size_t i = 0; i < count; ++i) {
    const auto point = samples[i];
    if (!IsFinite(point)) return fit;
    low = {std::min(low.x, point.x), std::min(low.y, point.y)};
    high = {std::max(high.x, point.x), std::max(high.y, point.y)};
  }

  std::vector<PlaneVector> points(samples, samples + count);
  std::sort(points.begin(), points.end(), [](PlaneVector a, PlaneVector b) {
    return a.x < b.x || (a.x == b.x && a.y < b.y);
  });
  const auto duplicate = std::adjacent_find(points.begin(), points.end(),
      [](PlaneVector a, PlaneVector b) { return a.x == b.x && a.y == b.y; });
  if (duplicate != points.end()) return fit;

  fit.status_ = LeverCircleStatus::kPoorGeometry;
  const PlaneVector origin{low.x * 0.5 + high.x * 0.5, low.y * 0.5 + high.y * 0.5};
  const double scale = std::max({high.x - origin.x, origin.x - low.x,
                                 high.y - origin.y, origin.y - low.y});
  if (!std::isfinite(scale) || scale <= 0.0) return fit;

  PlaneVector mean;
  for (auto& point : points) {
    point = {(point.x - origin.x) / scale, (point.y - origin.y) / scale};
    mean.x += point.x;
    mean.y += point.y;
  }
  mean.x /= count;
  mean.y /= count;

  double xx = 0.0, xy = 0.0, yy = 0.0;
  double x_squared_radius = 0.0, y_squared_radius = 0.0;
  for (const auto point : points) {
    const double x = point.x - mean.x;
    const double y = point.y - mean.y;
    const double squared_radius = x * x + y * y;
    xx += x * x;
    xy += x * y;
    yy += y * y;
    x_squared_radius += x * squared_radius;
    y_squared_radius += y * squared_radius;
  }
  const double trace = xx + yy;
  if (trace <= 0.0) return fit;
  const double determinant = xx * yy - xy * xy;
  const double scatter_ratio = determinant / (trace * trace);
  if (!std::isfinite(scatter_ratio)) return fit;
  fit.scatter_ratio_ = std::min(scatter_ratio, 0.25);
  if (fit.scatter_ratio_ < kMinScatterRatio) return fit;

  const double cx = (yy * x_squared_radius - xy * y_squared_radius) / (2.0 * determinant);
  const double cy = (xx * y_squared_radius - xy * x_squared_radius) / (2.0 * determinant);
  const PlaneVector centre{std::fma(scale, mean.x + cx, origin.x),
                           std::fma(scale, mean.y + cy, origin.y)};
  const double radius = scale * std::sqrt(trace / count + cx * cx + cy * cy);
  if (!IsFinite(centre) || !std::isfinite(radius) || radius <= 0.0) return fit;

  // Measure the geometry that the caller will actually receive after rounding
  // the centre and radius back to task-plane coordinates.
  const PlaneVector normal_centre{(centre.x - origin.x) / scale, (centre.y - origin.y) / scale};
  const double normal_radius = radius / scale;
  if (!IsFinite(normal_centre) || !std::isfinite(normal_radius) || normal_radius <= 0.0) return fit;
  fit.centre_ = centre;
  fit.radius_ = radius;

  // ponytail: qualify angular span and radial residuals with all samples.
  // If calibration must tolerate bad samples, review a robust fit and its
  // coverage/acceptance rules before changing this all-sample criterion.
  std::vector<double> angles;
  angles.reserve(count);
  double sum_squared_residual = 0.0;
  for (const auto point : points) {
    const double x = point.x - normal_centre.x;
    const double y = point.y - normal_centre.y;
    const double residual = std::abs(std::hypot(x, y) / normal_radius - 1.0);
    if (!std::isfinite(residual)) return fit;
    fit.max_relative_residual_ = std::max(fit.max_relative_residual_, residual);
    sum_squared_residual += residual * residual;
    angles.push_back(std::atan2(y, x));
  }
  fit.rms_relative_residual_ = std::min(std::sqrt(sum_squared_residual / count),
                                        fit.max_relative_residual_);
  std::sort(angles.begin(), angles.end());
  double largest_gap = (kFullTurn - angles.back()) + angles.front();
  for (std::size_t i = 1; i < count; ++i) {
    largest_gap = std::max(largest_gap, angles[i] - angles[i - 1]);
  }
  fit.coverage_rad_ = kFullTurn - largest_gap;
  if (fit.coverage_rad_ < kMinCoverage) return fit;
  fit.status_ = LeverCircleStatus::kPoorResidual;
  if (fit.rms_relative_residual_ > kMaxRmsResidual ||
      fit.max_relative_residual_ > kMaxPointResidual) return fit;
  fit.status_ = LeverCircleStatus::kAccepted;
  return fit;
}

}  // namespace force_dimension

#endif  // FORCE_DIMENSION_LEVER_CIRCLE_FIT_HPP_
