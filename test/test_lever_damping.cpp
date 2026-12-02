// This Source Code Form is subject to the terms of the Mozilla Public
// License, v.2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "lever_damping.hpp"

namespace force_dimension {
namespace {

void ExpectZero(PlaneVector force) {
  EXPECT_EQ(force.x, 0.0);
  EXPECT_EQ(force.y, 0.0);
}

TEST(LeverDamping, TranslatedCentreDampsBothDirectionsWithoutRadialForce) {
  const PlaneVector centre{0.2, -0.1};
  const PlaneVector position{centre.x + 0.06, centre.y + 0.08};
  for (double sign : {-1.0, 1.0}) {
    const PlaneVector velocity{0.3 - sign * 0.16, 0.4 + sign * 0.12};
    const auto force = LeverDampingForce(position, velocity, centre, 0.3, 0.03, 1.2);
    EXPECT_NEAR(force.x, 4.8 * sign, 1e-12);
    EXPECT_NEAR(force.y, -3.6 * sign, 1e-12);
    EXPECT_NEAR(0.06 * force.x + 0.08 * force.y, 0.0, 1e-12);
    EXPECT_NEAR(0.06 * force.y - 0.08 * force.x, -0.6 * sign, 1e-12);
    EXPECT_LE(force.x * velocity.x + force.y * velocity.y, 0.0);
  }
  ExpectZero(LeverDampingForce({3, 4}, {6, 8}, {}, 1.0, 1.0, 1.2));
  ExpectZero(LeverDampingForce(position, {}, centre, 1.0, 0.03, 1.2));
}

TEST(LeverDamping, ConfiguredAndHardCapsPreserveDirection) {
  for (double sign : {-1.0, 1.0}) {
    for (double cap : {0.4, 1.2, 30.0}) {
      const auto force = LeverDampingForce({0.06, 0.08}, {-8 * sign, 6 * sign},
                                          {}, 20.0, 0.01, cap);
      const double expected = cap < 1.2 ? cap : 1.2;
      EXPECT_NEAR(force.x, sign * 8.0 * expected, 1e-12);
      EXPECT_NEAR(force.y, -sign * 6.0 * expected, 1e-12);
      EXPECT_LE(std::hypot(force.x, force.y), expected / std::hypot(0.06, 0.08));
    }
  }
}

TEST(LeverDamping, SaturatedOrdinaryAnglesRetainPassiveTangentForce) {
  for (double scale : {0.0843, 0.0834, 0.08499}) {
    const PlaneVector position{0.0001, scale};
    const auto force = LeverDampingForce(position, {1, 0}, {}, 1, 0.03, 1.2);
    EXPECT_LT(force.x, 0.0);
    EXPECT_GT(force.y, 0.0);
    EXPECT_NEAR(std::hypot(force.x, force.y), 1.2 / std::hypot(position.x, position.y), 1e-12);
  }
  const auto force = LeverDampingForce({0.0001, 0.0843}, {1, 0}, {}, 1, 0.03, 1.2);
  EXPECT_NEAR(std::hypot(force.x, force.y), 14.234865429445183, 1e-12);
}

TEST(LeverDamping, StrictCapOnReturnedAxisAndObliqueCommands) {
  const auto axis = LeverDampingForce({0.08, 0}, {0, 1}, {}, 1, 0, 1.2);
  EXPECT_LT(axis.y, 0.0);
  EXPECT_LE(std::fma(0.08, -axis.y, -1.2), 0.0);
  const auto oblique = LeverDampingForce({0.0001, 0.0834}, {1, 0}, {}, 1, 0.03, 1.2);
  EXPECT_LT(oblique.x, 0.0);
  EXPECT_LT(std::hypot(oblique.x, oblique.y), 1.2 / std::hypot(0.0001, 0.0834));
  const double centre_x = -std::ldexp(1.0, -60);
  const auto translated = LeverDampingForce({0.08, 0}, {0, 1}, {centre_x, 0}, 1, 0, 1.2);
  EXPECT_LT(translated.y, 0.0);
  EXPECT_LE(std::fma(0.08, -translated.y, -1.2) + centre_x * translated.y, 0.0);
}

TEST(LeverDamping, ExactMinimumRadiusAndItsAdjacentThresholds) {
  const PlaneVector position{63.0 / 1024.0, 16.0 / 1024.0};
  const double minimum = 65.0 / 1024.0;
  const PlaneVector velocity{0, 1};
  EXPECT_LT(LeverDampingForce(position, velocity, {}, 1, minimum, 1.2).y, 0.0);
  EXPECT_LT(LeverDampingForce(position, velocity, {}, 1, std::nextafter(minimum, 0.0), 1.2).y, 0.0);
  ExpectZero(LeverDampingForce(position, velocity, {}, 1, std::nextafter(minimum, 1.0), 1.2));
  const PlaneVector just_inside{position.x, std::nextafter(position.y, 0.0)};
  const PlaneVector just_outside{position.x, std::nextafter(position.y, 1.0)};
  ExpectZero(LeverDampingForce(just_inside, velocity, {}, 1, minimum, 1.2));
  EXPECT_LT(LeverDampingForce(just_outside, velocity, {}, 1, minimum, 1.2).y, 0.0);
}

TEST(LeverDamping, ProjectionKeepsBothProductsAcrossExponentRange) {
  const PlaneVector position{std::ldexp(1.0, 600), std::ldexp(1.0, -600)};
  const double speed_x = std::ldexp(1.0, 1000);
  ExpectZero(LeverDampingForce(position, {speed_x, std::ldexp(1.0, -200)}, {}, speed_x, 0, 1));
  const auto oblique = LeverDampingForce(position, {speed_x, 0}, {}, speed_x, 0, 1);
  EXPECT_GT(oblique.y, 0.0);
  EXPECT_NEAR(std::ldexp(oblique.y, 600), 1.0, 1e-14);
  const double least = std::numeric_limits<double>::denorm_min();
  ExpectZero(LeverDampingForce({2, least}, {std::ldexp(1.0, 1023), std::ldexp(1.0, -52)},
                               {}, std::ldexp(1.0, 54), 0, 1.2));
}

TEST(LeverDamping, SubnormalOpposingComponentPreservesARepresentablePassiveCommand) {
  const PlaneVector position{1.1245234563142414e30, -5.5e-322};
  const PlaneVector velocity{-5.081581457072746e307, 2.5947790343166644e-136};
  const auto force = LeverDampingForce(position, velocity, {}, 8.432613807579255e270, 0, 1.2);
  EXPECT_EQ(force.x, std::numeric_limits<double>::denorm_min());
  EXPECT_GT(force.y, 0.0);
  EXPECT_LE(std::fma(force.x, velocity.x, force.y * velocity.y), 0.0);
}

TEST(LeverDamping, RejectsInvalidInputsAndHonoursMinimumRadiusBoundary) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const PlaneVector position{0.125, 0.0};
  const PlaneVector velocity{0.0, 0.125};
  ExpectZero(LeverDampingForce({}, velocity, {}, 0.5, 0.0, 1.2));
  ExpectZero(LeverDampingForce(position, velocity, {}, 0.5, 0.126, 1.2));
  EXPECT_EQ(LeverDampingForce(position, velocity, {}, 0.5, 0.125, 1.2).y, -4.0);
  EXPECT_EQ(LeverDampingForce(position, velocity, {}, 0.5, 0.0, 1.2).y, -4.0);
  for (double invalid : {nan, inf, -inf}) {
    ExpectZero(LeverDampingForce({invalid, 0}, velocity, {}, 0.5, 0.0, 1.2));
    ExpectZero(LeverDampingForce(position, {0, invalid}, {}, 0.5, 0.0, 1.2));
    ExpectZero(LeverDampingForce(position, velocity, {invalid, 0}, 0.5, 0.0, 1.2));
    ExpectZero(LeverDampingForce(position, velocity, {}, invalid, 0.0, 1.2));
    ExpectZero(LeverDampingForce(position, velocity, {}, 0.5, invalid, 1.2));
    ExpectZero(LeverDampingForce(position, velocity, {}, 0.5, 0.0, invalid));
  }
  ExpectZero(LeverDampingForce(position, velocity, {}, 0.5, -1.0, 1.2));
  for (double disabled : {-1.0, 0.0}) {
    ExpectZero(LeverDampingForce(position, velocity, {}, disabled, 0.0, 1.2));
    ExpectZero(LeverDampingForce(position, velocity, {}, 0.5, 0.0, disabled));
  }
}

TEST(LeverDamping, RangeExtremesRemainFiniteAndCapped) {
  const double max = std::numeric_limits<double>::max();
  const auto overflowed_projection =
      LeverDampingForce({0.125, 0.125}, {-max, max}, {}, max, 0.0, 1.2);
  EXPECT_NEAR(overflowed_projection.x, 4.8, 1e-12);
  EXPECT_NEAR(overflowed_projection.y, -4.8, 1e-12);
  const auto tiny_radius = LeverDampingForce({1e-200, 0}, {0, max}, {}, max, 0.0, 1.2);
  EXPECT_EQ(tiny_radius.x, 0.0);
  EXPECT_NEAR(tiny_radius.y * 1e-200, -1.2, 1e-14);
  const auto finite_after_scaling =
      LeverDampingForce({1e-200, 0}, {0, 1e-300}, {}, 1e-200, 0.0, 1.2);
  EXPECT_NEAR(finite_after_scaling.y / 1e-100, -1.0, 1e-14);
  const auto huge_radius = LeverDampingForce({1e200, 0}, {0, 1e200}, {}, 0.4, 0.0, 1.2);
  EXPECT_NEAR(huge_radius.y * 1e200, -0.4, 1e-14);
  ExpectZero(LeverDampingForce({max, 0}, {0, 1}, {-max, 0}, 1.0, 0.0, 1.2));
  ExpectZero(LeverDampingForce({max, max}, {0, 1}, {}, 1.0, 0.0, 1.2));
  ExpectZero(LeverDampingForce({1e-310, 0}, {0, 1}, {}, 1.0, 0.0, 1.2));
  const auto representable =
      LeverDampingForce({1e-310, 0}, {0, 1e-310}, {}, 1e-310, 0.0, 1.2);
  EXPECT_NEAR(representable.y, -1.0, 1e-14);
  const double least = std::numeric_limits<double>::denorm_min();
  const auto two_subnormal_components = LeverDampingForce({least, least}, {0, 1}, {}, 1, 0, least);
  EXPECT_NEAR(two_subnormal_components.x, 0.5, 1e-14);
  EXPECT_NEAR(two_subnormal_components.y, -0.5, 1e-14);
  const auto speeds_differ_by_range = LeverDampingForce({least, 0}, {max, least}, {}, least, 0, 1);
  EXPECT_EQ(speeds_differ_by_range.y, -1.0);
  const auto subnormal_cap = LeverDampingForce({0.75, 0}, {0, 1}, {}, 1, 0, 2 * least);
  EXPECT_EQ(subnormal_cap.y, -2 * least);
}

TEST(LeverDamping, TickSeamRequiresHardwareModeFitAndReadyEstimator) {
  const PlaneVector samples[] = {{1, 0}, {1, 1}, {0, 1}, {-1, 1},
                                 {-1, 0}, {-1, -1}, {0, -1}, {1, -1}};
  const PlaneVector exact_samples[] = {{5, 0}, {4, 3}, {0, 5}, {-4, 3},
                                       {-5, 0}, {-4, -3}, {0, -5}, {4, -3}};
  const auto fit = FitLeverCircle(exact_samples, 8);
  ASSERT_TRUE(fit.accepted());
  const auto rejected = FitLeverCircle(samples, 8);
  ASSERT_FALSE(rejected.accepted());
  const PlaneVector position{5, 0};
  const PlaneVector velocity{0, 1};
  auto tick = [&](bool hardware_disabled, bool enabled,
                  const LeverCircleFit& calibration, bool ready, PlaneVector estimate) {
    return EvaluateLeverDamping(hardware_disabled, enabled, calibration, ready, position,
                                estimate, 1.0, 0.1, 1.2);
  };
  EXPECT_NEAR(tick(false, true, fit, true, velocity).y, -0.04, 1e-15);
  ExpectZero(tick(true, true, fit, true, velocity));
  ExpectZero(tick(false, false, fit, true, velocity));
  ExpectZero(tick(false, true, {}, true, velocity));
  ExpectZero(tick(false, true, rejected, true, velocity));
  ExpectZero(tick(false, true, fit, false, velocity));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  ExpectZero(tick(false, true, fit, true, {0, nan}));
}

TEST(LeverDamping, ExactTranslatedRadialVelocityIsZero) {
  const PlaneVector p{3.0 / 64.0, 5.0 / 64.0};
  const double k = std::ldexp(1.0, -12) + std::ldexp(1.0, -59);
  const double s = 1.0 / 16.0 + std::ldexp(1.0, -53);
  for (double b : {1.0, std::ldexp(1.0, 56), std::ldexp(1.0, 60)}) {
    const auto first = LeverDampingForce(p, p, {-3 * k, -5 * k}, b, 0, 1.2);
    EXPECT_EQ(first.x, 0.0);
    EXPECT_EQ(first.y, 0.0);
    const auto second = LeverDampingForce(p, {3.0 / 8.0, 5.0 / 8.0}, {-s * p.x, -s * p.y}, b, 0, 1.2);
    EXPECT_EQ(second.x, 0.0);
    EXPECT_EQ(second.y, 0.0);
  }
}

TEST(LeverDamping, ExactTranslatedMinimumRadiusIsInclusive) {
  for (double sign : {-1.0, 1.0}) {
    const PlaneVector p{sign * 0.15625, 0};
    const auto inside = LeverDampingForce(p, {0, 1}, {sign * std::nextafter(0.03125, 1.0), 0}, 1, 0.125, 1.2);
    EXPECT_EQ(inside.x, 0.0);
    EXPECT_EQ(inside.y, 0.0);
    const auto equal = LeverDampingForce(p, {0, 1}, {sign * 0.03125, 0}, 1, 0.125, 1.2);
    EXPECT_LT(equal.y, 0.0);
    const auto outside = LeverDampingForce(p, {0, 1}, {sign * std::nextafter(0.03125, 0.0), 0}, 1, 0.125, 1.2);
    EXPECT_LT(outside.y, 0.0);
  }
  const double least = std::numeric_limits<double>::denorm_min();
  const auto inside = LeverDampingForce({1, 0}, {0, 1}, {least, 0}, 1, 1, 1.2);
  EXPECT_EQ(inside.x, 0.0);
  EXPECT_EQ(inside.y, 0.0);
  const auto outside = LeverDampingForce({1, 0}, {0, 1}, {-least, 0}, 1, 1, 1.2);
  EXPECT_LT(outside.y, 0.0);
}

TEST(LeverDamping, TranslatedAdjacentTangentialVelocitySurvivesCancellation) {
  const PlaneVector p{3.0 / 64.0, 5.0 / 64.0};
  const double k = std::ldexp(1.0, -12) + std::ldexp(1.0, -59);
  const PlaneVector c{-3 * k, -5 * k};
  for (double destination : {0.0, 1.0}) {
    const PlaneVector v{p.x, std::nextafter(p.y, destination)};
    const auto f = LeverDampingForce(p, v, c, std::ldexp(1.0, 60), 0, 0.4);
    EXPECT_GT(std::hypot(f.x, f.y), 0.0);
    EXPECT_LE(std::fma(f.x, v.x, f.y * v.y), 0.0);
  }
}

TEST(LeverDamping, OverflowingDisplacementRetainsRepresentableForce) {
  const double largest = std::numeric_limits<double>::max();
  const auto translated = LeverDampingForce({largest, 0}, {0, 1}, {-largest, 0}, largest, largest, 1.2);
  EXPECT_EQ(translated.x, 0.0);
  EXPECT_LT(translated.y, 0.0);
  EXPECT_NEAR(std::scalbn(translated.y, 1024), -0.25, 2e-15);
  const auto oblique = LeverDampingForce({largest, largest}, {0, 1}, {}, largest, largest, 1.2);
  EXPECT_GT(oblique.x, 0.0);
  EXPECT_LT(oblique.y, 0.0);
  EXPECT_NEAR(std::scalbn(oblique.x, 1024), 0.25, 2e-15);
  EXPECT_NEAR(std::scalbn(oblique.y, 1024), -0.25, 2e-15);
}

}  // namespace
}  // namespace force_dimension
