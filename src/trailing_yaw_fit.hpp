// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, you can obtain one at https://mozilla.org/MPL/2.0/.

#ifndef FORCE_DIMENSION_TRAILING_YAW_FIT_HPP_
#define FORCE_DIMENSION_TRAILING_YAW_FIT_HPP_

#include <cmath>
#include <cstdint>
#include <vector>

namespace force_dimension {

// Fit timestamped means of consecutive, completed 1 ms bins. The previous
// slope is held between bins. Storage is allocated when the profiler starts.
class TrailingYawFit {
 public:
  explicit TrailingYawFit(int window_ms)
      : bins_(window_ms > 0 ? window_ms + 1 : 0) {}

  bool enabled() const { return !bins_.empty(); }

  bool Update(int64_t stamp_ns, double angle_rad, double& slope_rad_s) {
    if (!std::isfinite(angle_rad)) return false;
    if (!bin_samples_) origin_ns_ = stamp_ns;
    const int64_t elapsed_ns = stamp_ns - origin_ns_;
    const int64_t index = elapsed_ns / 1000000;

    if (bin_samples_ && index != bin_index_) {
      if (index == bin_index_ + 1) {
        CompleteBin();
      } else {
        // A missing bin invalidates the fit until a full window is available.
        bin_count_ = 0;
      }
      bin_samples_ = 0;
      time_sum_ns_ = 0.0;
      angle_sum_rad_ = 0.0;
    }
    bin_index_ = index;
    ++bin_samples_;
    time_sum_ns_ += elapsed_ns;
    angle_sum_rad_ += angle_rad;

    if (bin_count_ < bins_.size()) return false;
    slope_rad_s = slope_rad_s_;
    return true;
  }

 private:
  struct Bin {
    double time_ns = 0.0;
    double angle_rad = 0.0;
  };

  void CompleteBin() {
    const Bin latest{time_sum_ns_ / bin_samples_, angle_sum_rad_ / bin_samples_};
    bins_[next_bin_] = latest;
    next_bin_ = (next_bin_ + 1) % bins_.size();
    if (bin_count_ < bins_.size()) ++bin_count_;
    if (bin_count_ < bins_.size()) return;

    double sum_time = 0.0;
    double sum_angle = 0.0;
    double sum_time_angle = 0.0;
    double sum_time_squared = 0.0;
    for (const auto& bin : bins_) {
      const double seconds = (bin.time_ns - latest.time_ns) * 1e-9;
      const double angle = bin.angle_rad - latest.angle_rad;
      sum_time += seconds;
      sum_angle += angle;
      sum_time_angle += seconds * angle;
      sum_time_squared += seconds * seconds;
    }
    const double count = static_cast<double>(bins_.size());
    slope_rad_s_ = (sum_time_angle - sum_time * sum_angle / count) /
                   (sum_time_squared - sum_time * sum_time / count);
  }

  std::vector<Bin> bins_;
  std::size_t bin_count_ = 0;
  std::size_t next_bin_ = 0;
  int64_t origin_ns_ = 0;
  int64_t bin_index_ = 0;
  int bin_samples_ = 0;
  double time_sum_ns_ = 0.0;
  double angle_sum_rad_ = 0.0;
  double slope_rad_s_ = 0.0;
};

}  // namespace force_dimension

#endif
