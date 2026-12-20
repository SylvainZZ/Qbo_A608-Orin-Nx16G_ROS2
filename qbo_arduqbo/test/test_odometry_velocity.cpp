#include "qbo_arduqbo/controllers/odometry_velocity.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

int main() {
  OdometryVelocityEstimator estimator;
  constexpr std::int64_t t = 1797760000000000000LL;
  constexpr std::int64_t ms = 1000000;
  constexpr double pi = 3.14159265358979323846;
  auto check = [](OdometryVelocity v, double linear, double angular, const char* name) {
    if (!std::isfinite(v.linear) || !std::isfinite(v.angular) ||
        std::abs(v.linear - linear) > 1e-8 || std::abs(v.angular - angular) > 1e-8) {
      std::cerr << "FAIL: " << name << ": " << v.linear << ", " << v.angular << '\n';
      std::exit(1);
    }
    std::cout << "PASS: " << name << '\n';
  };

  check(estimator.update(1.0, 0.0, 0.0, t), 0.0, 0.0, "first sample");
  check(estimator.update(1.0075, 0.0, 0.0, t + 50 * ms), 0.15, 0.0, "50 ms");
  check(estimator.update(1.0135, 0.0, 0.0, t + 90 * ms), 0.15, 0.0, "40 ms");
  check(estimator.update(1.036, 0.0, 0.0, t + 240 * ms), 0.15, 0.0, "missing samples, 150 ms gap");
  check(estimator.update(1.036, 0.0, 0.0, t + 290 * ms), 0.0, 0.0, "stationary");
  check(estimator.update(1.0285, 0.0, 0.0, t + 340 * ms), -0.15, 0.0, "reverse");

  estimator.reset();
  check(estimator.update(20.0, -4.0, pi / 2, t + 390 * ms), 0.0, 0.0, "pose reset");
  check(estimator.update(20.0, -3.9925, pi / 2, t + 440 * ms), 0.15, 0.0, "robot frame");

  estimator.reset();
  check(estimator.update(0.0, 0.0, pi - 0.01, t + 500 * ms), 0.0, 0.0, "rotation baseline");
  check(estimator.update(0.0, 0.0, -pi + 0.01, t + 550 * ms), 0.0, 0.4, "positive angle wrap");
  check(estimator.update(0.0, 0.0, pi - 0.01, t + 600 * ms), 0.0, -0.4, "negative angle wrap");

  check(estimator.update(3.0, 0.0, 0.0, t + 600 * ms), 0.0, 0.0, "equal timestamp");
  check(estimator.update(4.0, 0.0, 0.0, t), 0.0, 0.0, "backward clock");
  check(estimator.update(4.0075, 0.0, 0.0, t + 50 * ms), 0.15, 0.0, "recovery");
}
