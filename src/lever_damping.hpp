// This Source Code Form is subject to the terms of the Mozilla Public
// License, v.2.0. If a copy of the MPL was not distributed with this
// file, you can obtain one at https://mozilla.org/MPL/2.0/.

#ifndef FORCE_DIMENSION_LEVER_DAMPING_HPP_
#define FORCE_DIMENSION_LEVER_DAMPING_HPP_

#include <algorithm>
#include <cmath>
#include <limits>

#include "lever_circle_fit.hpp"

namespace force_dimension {

constexpr double kLeverMomentCeilingNm = 1.2;

namespace lever_damping_detail {

struct Scaled {
  double part;
  int exponent;

  double Value() const { return std::scalbn(part, exponent); }
};

inline Scaled Split(double value) {
  int exponent;
  const double part = std::frexp(value, &exponent);
  return {part, exponent};
}

// Error-free product difference in the cancellation range: only align
// exponents after splitting each input, so a tiny factor can pair with a
// large factor. FMA recovers the rounding error of the second product.
inline Scaled DifferenceOfProducts(double a, double b, double c, double d) {
  if (a == 0.0 || b == 0.0) {
    const auto left = Split(c);
    const auto right = Split(d);
    return {-left.part * right.part, left.exponent + right.exponent};
  }
  if (c == 0.0 || d == 0.0) {
    const auto left = Split(a);
    const auto right = Split(b);
    return {left.part * right.part, left.exponent + right.exponent};
  }
  const auto x = Split(a);
  const auto y = Split(b);
  const auto z = Split(c);
  const auto w = Split(d);
  const int left_exp = x.exponent + y.exponent;
  const int right_exp = z.exponent + w.exponent;
  const int exponent = std::max(left_exp, right_exp);
  const double left = std::scalbn(x.part, left_exp - exponent);
  const double right = std::scalbn(z.part, right_exp - exponent);
  const double rounded = right * w.part;
  const double difference = std::fma(left, y.part, -rounded) -
                            std::fma(right, w.part, -rounded);
  return {difference, exponent};
}

inline Scaled Dot(PlaneVector a, PlaneVector b) {
  return DifferenceOfProducts(a.x, b.x, -a.y, b.y);
}

// Fixed expansion for at most seven products (the exact squared-radius
// comparison below). Keep an exponent on each part: normalizing the whole
// displacement would erase tiny subtraction tails before cancellation.
class DisplacementProducts {
 public:
  void AddProduct(double a, double b, int power = 0) {
    const auto x = Split(a);
    const auto y = Split(b);
    const double product = x.part * y.part;
    const int exponent = x.exponent + y.exponent + power;
    Add(Normalize(std::fma(x.part, y.part, -product), exponent));
    Add(Normalize(product, exponent));
  }

  // Nonoverlapping parts are ordered by magnitude. The leading part gives
  // the exact sign/zero. After cancellation it need not contain 53 useful
  // bits, so sum the remaining parts when estimating the magnitude.
  Scaled Leading() const { return size_ == 0 ? Scaled{0.0, 0} : parts_[size_ - 1]; }

  Scaled Estimate() const {
    Scaled sum{0.0, 0};
    for (int i = 0; i < size_; ++i) {
      if (sum.part == 0.0) {
        sum = parts_[i];
      } else {
        const int exponent = std::max(sum.exponent, parts_[i].exponent);
        sum = Normalize(std::scalbn(sum.part, sum.exponent - exponent) +
                        std::scalbn(parts_[i].part, parts_[i].exponent - exponent), exponent);
      }
    }
    return sum;
  }

 private:
  static Scaled Normalize(double value, int exponent) {
    const auto split = Split(value);
    return {split.part, split.exponent + exponent};
  }

  void Add(Scaled value) {
    if (value.part == 0.0) return;
    int out = 0;
    for (int i = 0; i < size_; ++i) {
      Scaled other = parts_[i];
      if (value.part == 0.0) {
        value = other;
        continue;
      }
      if (value.exponent < other.exponent) std::swap(value, other);
      // Beyond 54 exponent bits the two normalized doubles do not overlap,
      // and the larger is already the correctly rounded sum.
      if (value.exponent - other.exponent > 54) {
        parts_[out++] = other;
        continue;
      }
      const int exponent = value.exponent;
      const double a = value.part;
      const double b = std::scalbn(other.part, other.exponent - exponent);
      const double sum = a + b;
      const double tail = sum - a;
      const double error = (a - (sum - tail)) + (b - tail);
      if (error != 0.0) parts_[out++] = Normalize(error, exponent);
      value = Normalize(sum, exponent);
    }
    if (value.part != 0.0) parts_[out++] = value;
    size_ = out;
  }

  Scaled parts_[14] = {};
  int size_ = 0;
};

inline bool ReachesMinimum(PlaneVector r, PlaneVector error, double minimum,
                           int x_exponent = 0, int y_exponent = 0) {
  DisplacementProducts comparison;
  comparison.AddProduct(r.x, r.x, 2 * x_exponent);
  comparison.AddProduct(r.x, error.x, 2 * x_exponent + 1);
  comparison.AddProduct(error.x, error.x, 2 * x_exponent);
  comparison.AddProduct(r.y, r.y, 2 * y_exponent);
  comparison.AddProduct(r.y, error.y, 2 * y_exponent + 1);
  comparison.AddProduct(error.y, error.y, 2 * y_exponent);
  comparison.AddProduct(minimum, -minimum);
  return comparison.Leading().part >= 0.0;
}

inline Scaled Projection(PlaneVector r, PlaneVector error, PlaneVector velocity,
                          int x_exponent = 0, int y_exponent = 0) {
  DisplacementProducts cross;
  cross.AddProduct(r.x, velocity.y, x_exponent);
  cross.AddProduct(error.x, velocity.y, x_exponent);
  cross.AddProduct(-r.y, velocity.x, y_exponent);
  cross.AddProduct(-error.y, velocity.x, y_exponent);
  return cross.Estimate();
}

inline double NextUp(double value) {
  return std::nextafter(value, std::numeric_limits<double>::infinity());
}

// Directed bounds using the residual of each rounded operation. A nonzero
// product close to the subnormal range is rounded out even if FMA's residual
// itself rounds to zero.
inline double UpperProduct(double a, double b) {
  if (a == 0.0 || b == 0.0) return 0.0;
  const double result = a * b;
  const double min_exact_residual = std::ldexp(std::numeric_limits<double>::min(),
                                              std::numeric_limits<double>::digits);
  return result < min_exact_residual || std::fma(a, b, -result) > 0.0 ? NextUp(result) : result;
}

inline double UpperSum(double a, double b) {
  const double largest = std::max(a, b);
  const double smallest = std::min(a, b);
  const double result = largest + smallest;
  return result - largest < smallest ? NextUp(result) : result;
}

inline double UpperComponent(double absolute, int exponent) {
  const double scaled = std::scalbn(absolute, -exponent);
  return absolute != 0.0 && scaled < std::numeric_limits<double>::min() ? NextUp(scaled) : scaled;
}

inline double UpperNorm(double x, double y) {
  if (x == 0.0 || y == 0.0) return std::max(x, y);
  const double squared = UpperSum(UpperProduct(x, x), UpperProduct(y, y));
  const double root = std::sqrt(squared);
  return std::fma(root, root, -squared) < 0.0 ? NextUp(root) : root;
}

// FastTwoSum's low part for the already rounded difference p - c.
inline double DifferenceError(double p, double c, double difference) {
  if (std::abs(p) >= std::abs(c)) return -c - (difference - p);
  return p - (difference + c);
}

// The exact component is (returned + error) * 2^exponent. Only an overflowing
// subtraction needs scaling; then both operands are large and halving is exact.
// Each coordinate has its own exponent so a subnormal other axis is retained.
inline double DisplacementComponent(double p, double c, double& error, int& exponent) {
  double difference = p - c;
  if (!std::isfinite(difference)) {
    p *= 0.5;
    c *= 0.5;
    exponent = 1;
    difference = p - c;
  }
  error = DifferenceError(p, c, difference);
  return difference;
}

inline double UpperDisplacement(double rounded, double error, int exponent) {
  const double value = UpperComponent(std::abs(rounded), exponent);
  if (error == 0.0 || std::signbit(rounded) != std::signbit(error)) return value;
  return UpperSum(value, UpperComponent(std::abs(error), exponent));
}

inline bool WithinCap(PlaneVector force, Scaled upper_radius, Scaled cap) {
  const auto force_major = Split(std::max(std::abs(force.x), std::abs(force.y)));
  if (force_major.part == 0.0) return true;
  const auto norm = UpperNorm(UpperComponent(std::abs(force.x), force_major.exponent),
                              UpperComponent(std::abs(force.y), force_major.exponent));
  const double moment = UpperProduct(upper_radius.part, norm);
  return moment <= std::scalbn(cap.part, cap.exponent - upper_radius.exponent -
                                       force_major.exponent);
}

inline double ForceComponent(double radial, double error, Scaled magnitude, Scaled radius,
                              int exponent = 0) {
  DisplacementProducts product;
  product.AddProduct(radial, magnitude.part);
  product.AddProduct(error, magnitude.part);
  const auto component = product.Estimate();
  return std::scalbn(component.part / radius.part,
                     component.exponent + exponent + magnitude.exponent - radius.exponent);
}

inline void MakePassive(PlaneVector& force, PlaneVector velocity, Scaled upper_radius, Scaled cap) {
  if (Dot(force, velocity).part <= 0.0) return;

  const bool x_pumps = force.x != 0.0 && velocity.x != 0.0 &&
      std::signbit(force.x) == std::signbit(velocity.x);
  double& pumping = x_pumps ? force.x : force.y;
  double& damping = x_pumps ? force.y : force.x;
  const double pumping_speed = x_pumps ? velocity.x : velocity.y;
  const double damping_speed = x_pumps ? velocity.y : velocity.x;

  // If the opposing component was subnormal, rounding it outward can preserve
  // a normal command that would otherwise be lost when removing positive work.
  if (std::abs(damping) < std::numeric_limits<double>::min() && damping_speed != 0.0) {
    const double previous_damping = damping;
    const double previous_pumping = pumping;
    damping = std::nextafter(damping, -std::copysign(std::numeric_limits<double>::infinity(),
                                                    damping_speed));
    if (Dot(force, velocity).part <= 0.0) {
      // Growing the opposing component by one subnormal can change the
      // outward cap check by an ULP. Try the neighbouring pumping values
      // before treating the rounded direction as unrepresentable.
      for (int step = 0; step < 4; ++step) {
        if (WithinCap(force, upper_radius, cap)) return;
        pumping = std::nextafter(pumping, 0.0);
      }
    }
    damping = previous_damping;
    pumping = previous_pumping;
  }
  const auto brake = Split(std::abs(damping));
  const auto brake_speed = Split(std::abs(damping_speed));
  const auto pump_speed = Split(std::abs(pumping_speed));
  const double limit = std::scalbn(brake.part * brake_speed.part / pump_speed.part,
                                  brake.exponent + brake_speed.exponent - pump_speed.exponent);
  pumping = std::copysign(std::min(std::abs(pumping), limit), pumping);
  while (Dot(force, velocity).part > 0.0) pumping = std::nextafter(pumping, 0.0);
}

}  // namespace lever_damping_detail

// The plane uses metres and metres/second. b is in N*m*s/rad, r_min is in
// metres and moment_cap is in N*m about the centre. Returns newtons.
inline PlaneVector LeverDampingForce(PlaneVector position, PlaneVector velocity,
                                    PlaneVector centre, double b, double r_min,
                                    double moment_cap) {
  using namespace lever_damping_detail;
  if (!IsFinite(position) || !IsFinite(velocity) || !IsFinite(centre) ||
      !std::isfinite(b) || b <= 0.0 || !std::isfinite(r_min) || r_min < 0.0 ||
      !std::isfinite(moment_cap) || moment_cap <= 0.0) return {};

  int x_exponent = 0, y_exponent = 0;
  PlaneVector error;
  const PlaneVector r{DisplacementComponent(position.x, centre.x, error.x, x_exponent),
                      DisplacementComponent(position.y, centre.y, error.y, y_exponent)};
  auto x = Split(std::abs(r.x));
  auto y = Split(std::abs(r.y));
  x.exponent += x_exponent;
  y.exponent += y_exponent;
  const bool x_is_major = y.part == 0.0 || (x.part != 0.0 &&
      (x.exponent > y.exponent || (x.exponent == y.exponent && x.part >= y.part)));
  const auto major = x_is_major ? x : y;
  if (major.part == 0.0 || !ReachesMinimum(r, error, r_min, x_exponent, y_exponent)) return {};
  const PlaneVector normalized{std::scalbn(r.x, x_exponent - major.exponent),
                                std::scalbn(r.y, y_exponent - major.exponent)};
  const Scaled radius{std::hypot(normalized.x, normalized.y), major.exponent};
  const auto cross = Projection(r, error, velocity, x_exponent, y_exponent);
  if (cross.part == 0.0) return {};

  const PlaneVector upper{
      UpperDisplacement(r.x, error.x, major.exponent - x_exponent),
      UpperDisplacement(r.y, error.y, major.exponent - y_exponent)};
  const Scaled upper_radius{UpperNorm(upper.x, upper.y), major.exponent};
  const auto cap = Split(std::min(moment_cap, kLeverMomentCeilingNm));
  const auto viscosity = Split(b);
  const Scaled raw{viscosity.part * std::abs(cross.part) /
                       (radius.part * radius.part * radius.part),
                   viscosity.exponent + cross.exponent - 3 * radius.exponent};
  const Scaled capped{cap.part / upper_radius.part, cap.exponent - upper_radius.exponent};
  const double magnitude = std::min(raw.Value(), capped.Value());
  if (!std::isfinite(magnitude) || magnitude <= 0.0) return {};
  const auto signed_magnitude = Split(std::copysign(magnitude, cross.part));
  PlaneVector force{ForceComponent(r.y, error.y, signed_magnitude, radius, y_exponent),
                    ForceComponent(-r.x, -error.x, signed_magnitude, radius, x_exponent)};
  if (!IsFinite(force)) return {};
  // A limit rounded down through the returned components is safe even when a
  // single ULP reduction of the scalar limit cannot change the larger component.
  while (!WithinCap(force, upper_radius, cap)) {
    force = {std::nextafter(force.x, 0.0), std::nextafter(force.y, 0.0)};
  }
  MakePassive(force, velocity, upper_radius, cap);
  if (r.x != 0.0 && r.y != 0.0 &&
      std::min(std::abs(force.x), std::abs(force.y)) < std::numeric_limits<double>::min()) {
    const auto force_major = Split(std::max(std::abs(force.x), std::abs(force.y)));
    const PlaneVector direction{std::scalbn(force.x, -force_major.exponent),
                                std::scalbn(force.y, -force_major.exponent)};
    if (std::abs(Dot(normalized, direction).Value()) >
        4.0 * std::numeric_limits<double>::epsilon() *
            std::hypot(direction.x, direction.y) * radius.part) return {};
  }
  return force;
}

// Pure tick seam. The caller provides the hardware and mode flags and the
// current synchronized estimator readiness. No sample storage or SDK calls.
inline PlaneVector EvaluateLeverDamping(bool hardware_disabled, bool mode_enabled,
                                        const LeverCircleFit& calibration, bool estimator_ready,
                                        PlaneVector position, PlaneVector estimated_velocity,
                                        double b, double r_min, double moment_cap) {
  if (hardware_disabled || !mode_enabled || !estimator_ready || !calibration.accepted()) return {};
  return LeverDampingForce(position, estimated_velocity, calibration.centre(), b, r_min, moment_cap);
}

}  // namespace force_dimension

#endif  // FORCE_DIMENSION_LEVER_DAMPING_HPP_
