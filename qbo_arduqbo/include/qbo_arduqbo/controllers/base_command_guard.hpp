#pragma once

#include <chrono>
#include <cmath>

// State machine used by BaseController's mutually exclusive callbacks.
// The serial acknowledgement is not proof of physical motor standstill.
class BaseCommandGuard {
public:
  using Clock = std::chrono::steady_clock;

  void requestStop() {
    linear_ = angular_ = 0.0f;
    dirty_ = false;
    stop_pending_ = true;
  }

  bool submit(float linear, float angular, Clock::time_point now) {
    if (!std::isfinite(linear) || !std::isfinite(angular)) {
      requestStop();
      return false;
    }
    if (linear == 0.0f && angular == 0.0f) {
      timed_out_ = false;
      requestStop();
      return true;
    }
    // A later velocity must never overwrite an unacknowledged stop.
    if (stop_pending_) return false;
    linear_ = linear;
    angular_ = angular;
    last_command_ = now;
    dirty_ = true;
    timed_out_ = false;
    return true;
  }

  template<class Send>
  bool dispatch(Clock::time_point now, double timeout_s, Send send) {
    if (motionRequested() &&
        std::chrono::duration<double>(now - last_command_).count() >= timeout_s) {
      requestStop();
      timed_out_ = true;
    }
    if (stop_pending_) {
      if (send(0.0f, 0.0f) < 0) {
        write_failed_ = true;
        return false; // Retry zero on the next dispatch.
      }
      stop_pending_ = false;
      write_failed_ = false;
    } else if (dirty_) {
      if (send(linear_, angular_) < 0) {
        write_failed_ = true;
        requestStop(); // Failed move is never retried; send zero instead.
        return false;
      }
      dirty_ = false;
      write_failed_ = false;
    }
    return true;
  }

  bool motionRequested() const { return linear_ != 0.0f || angular_ != 0.0f; }
  bool stopPending() const { return stop_pending_; }
  bool writeFailed() const { return write_failed_; }
  bool timedOut() const { return timed_out_; }

private:
  float linear_ = 0.0f, angular_ = 0.0f;
  bool dirty_ = false, stop_pending_ = true;
  bool write_failed_ = false, timed_out_ = false;
  Clock::time_point last_command_{};
};
