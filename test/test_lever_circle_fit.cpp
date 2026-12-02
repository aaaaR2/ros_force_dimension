// This Source Code Form is subject to the terms of the Mozilla Public
// License, v.2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include <algorithm>
#include <cmath>
#include <limits>
#include <type_traits>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "lever_circle_fit.hpp"

namespace force_dimension {
namespace {

std::vector<PlaneVector> MakeArc(PlaneVector centre, double radius, double start,
                               double span, double relative_noise = 0.0) {
  std::vector<PlaneVector> samples;
  for (int i = 0; i < 40; ++i) {
    const double angle = start + span * i / 39;
    const double r = radius * (1.0 + relative_noise * std::sin(2.1 * i));
    samples.push_back({centre.x + r * std::cos(angle), centre.y + r * std::sin(angle)});
  }
  return samples;
}

LeverCircleFit Fit(const std::vector<PlaneVector>& samples) {
  return FitLeverCircle(samples.data(), samples.size());
}

template <typename FitResult, typename = void>
struct CanReplaceCentre : std::false_type {};

template <typename FitResult>
struct CanReplaceCentre<FitResult, decltype(void(std::declval<FitResult&>().centre = PlaneVector{}))>
    : std::true_type {};

TEST(LeverCircle, ConsumersCannotReplaceCentreOfAcceptedResult) {
  EXPECT_FALSE(CanReplaceCentre<LeverCircleFit>::value);
}

TEST(LeverCircle, FitsTranslatedNoisyArcsInBothDirections) {
  const PlaneVector centre{2.750, -4.125};
  auto samples = MakeArc(centre, 0.085, 2.6, 2.4, 0.003);
  const auto ccw = Fit(samples);
  std::reverse(samples.begin(), samples.end());
  const auto cw = Fit(samples);
  ASSERT_TRUE(ccw.accepted());
  ASSERT_TRUE(cw.accepted());
  EXPECT_NEAR(ccw.centre().x, centre.x, 0.0005);
  EXPECT_NEAR(ccw.centre().y, centre.y, 0.0005);
  EXPECT_NEAR(ccw.radius(), 0.085, 0.0005);
  EXPECT_NEAR(ccw.coverage_rad(), 2.4, 0.03);
  EXPECT_GT(ccw.rms_relative_residual(), 0.0);
  EXPECT_LT(ccw.rms_relative_residual(), 0.004);
  EXPECT_EQ(cw.centre().x, ccw.centre().x);
  EXPECT_EQ(cw.centre().y, ccw.centre().y);
  EXPECT_EQ(cw.radius(), ccw.radius());
  EXPECT_EQ(cw.rms_relative_residual(), ccw.rms_relative_residual());
}

TEST(LeverCircle, FitsWideArcsAcrossScales) {
  for (double scale : {1e-150, 1.0, 1e150}) {
    const PlaneVector centre{-8.0 * scale, 5.0 * scale};
    const auto fit = Fit(MakeArc(centre, 0.085 * scale, -0.25, 6.15));
    ASSERT_TRUE(fit.accepted());
    EXPECT_NEAR(fit.centre().x / scale, -8.0, 1e-12);
    EXPECT_NEAR(fit.centre().y / scale, 5.0, 1e-12);
    EXPECT_NEAR(fit.radius() / scale, 0.085, 1e-12);
    EXPECT_NEAR(fit.rms_relative_residual(), 0.0, 1e-12);
  }
}

TEST(LeverCircle, RejectsMissingDuplicatedAndNonfiniteSamples) {
  auto samples = MakeArc({}, 0.085, 1.0, 4.0);
  EXPECT_FALSE(FitLeverCircle(nullptr, samples.size()).accepted());
  EXPECT_FALSE(FitLeverCircle(samples.data(), 7).accepted());
  samples[15] = samples[2];
  EXPECT_FALSE(Fit(samples).accepted());
  samples[15] = {0, std::numeric_limits<double>::infinity()};
  EXPECT_FALSE(Fit(samples).accepted());
  samples[15] = {std::numeric_limits<double>::quiet_NaN(), 0};
  EXPECT_FALSE(Fit(samples).accepted());
  EXPECT_FALSE(Fit(std::vector<PlaneVector>(12, {1, 2})).accepted());
}

TEST(LeverCircle, RejectsDegeneracyShortArcsAndPoorRadialQuality) {
  std::vector<PlaneVector> line;
  for (int i = 0; i < 12; ++i) {
    line.push_back({static_cast<double>(i), 2.0 * i});
  }
  EXPECT_FALSE(Fit(line).accepted());
  EXPECT_FALSE(Fit(MakeArc({}, 0.085, 0.8, 0.2)).accepted());
  EXPECT_FALSE(Fit(MakeArc({}, 0.085, 0.8, 1.45)).accepted());
  auto samples = MakeArc({}, 0.085, 0.8, 5.3);
  samples[14].x *= 1.05;
  samples[14].y *= 1.05;
  const auto outlier = Fit(samples);
  EXPECT_FALSE(outlier.accepted());
  EXPECT_LT(outlier.rms_relative_residual(), 0.01);
  EXPECT_GT(outlier.max_relative_residual(), 0.02);
  EXPECT_FALSE(Fit(MakeArc({}, 0.085, 0.8, 5.3, 0.018)).accepted());
}

}  // namespace
}  // namespace force_dimension
