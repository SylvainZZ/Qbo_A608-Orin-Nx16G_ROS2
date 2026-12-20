#pragma once

#include <cmath>
#include <cstdint>

struct OdometryVelocity {
  double linear;
  double angular;
};

// Feed only successful, finite pose measurements. Missing samples leave the
// baseline unchanged so that the next velocity is averaged over the full gap.
class OdometryVelocityEstimator {
public:
  void reset() { has_sample_ = false; }

  OdometryVelocity update(double x, double y, double theta, std::int64_t stamp_ns) {
    OdometryVelocity velocity{0.0, 0.0};
    if (has_sample_ && stamp_ns > stamp_ns_) {
      const double elapsed = static_cast<double>(stamp_ns - stamp_ns_) * 1e-9;
      const double dx = x - x_;
      const double dy = y - y_;
      constexpr double two_pi = 6.28318530717958647692;
      const double dtheta = std::remainder(theta - theta_, two_pi);
      // Express forward speed in the robot frame, as before.
      velocity.linear = (std::cos(theta) * dx + std::sin(theta) * dy) / elapsed;
      velocity.angular = dtheta / elapsed;
    }
    // First sample, reset or non-increasing time: rebase without a speed spike.
    x_ = x;
    y_ = y;
    theta_ = theta;
    stamp_ns_ = stamp_ns;
    has_sample_ = true;
    return velocity;
  }

private:
  bool has_sample_{false};
  double x_{0.0}, y_{0.0}, theta_{0.0};
  std::int64_t stamp_ns_{0};
};
