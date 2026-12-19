#include "qbo_arduqbo/controllers/base_command_guard.hpp"
#include <iostream>
#include <limits>
#include <utility>
#include <vector>
#include <cstdlib>

int main() {
  using namespace std::chrono;
  using Guard = BaseCommandGuard;
  Guard guard;
  const auto t = Guard::Clock::time_point{};
  std::vector<std::pair<float, float>> writes;
  bool fail = false;
  auto send = [&](float linear, float angular) {
    writes.emplace_back(linear, angular);
    return fail ? -1 : 0;
  };
  auto check = [](bool ok, const char* name) {
    if (!ok) { std::cerr << "FAIL: " << name << '\n'; std::exit(1); }
    std::cout << "PASS: " << name << '\n';
  };
  auto zero = [&]() { return writes.back() == std::make_pair(0.0f, 0.0f); };
  check(!guard.submit(0.1f, 0, t), "startup rejects motion before zero");
  check(guard.dispatch(t, .5, send) && zero() && !guard.stopPending(), "startup zero acknowledged");
  check(guard.submit(.1f, 0, t) && guard.dispatch(t, .5, send) && !zero(), "valid motion");
  guard.requestStop();
  check(!guard.submit(.2f, 0, t), "pending stop cannot be overwritten");
  check(guard.dispatch(t, .5, send) && zero(), "explicit stop without new twist");
  check(guard.submit(.1f, 0, t) && guard.dispatch(t, .5, send), "new motion after stop");
  auto count = writes.size();
  check(guard.dispatch(t + milliseconds(499), .5, send) && writes.size() == count, "no early timeout");
  check(guard.dispatch(t + milliseconds(500), .5, send) && zero() && guard.timedOut(), "watchdog stops at expiry");
  check(guard.submit(.1f, 0, t) && guard.dispatch(t, .5, send), "fresh command clears timeout");
  guard.requestStop(); fail = true;
  check(!guard.dispatch(t, .5, send) && zero() && guard.stopPending() && guard.writeFailed(), "failed stop stays pending");
  check(!guard.submit(.1f, 0, t), "failed stop rejects motion");
  fail = false;
  check(guard.dispatch(t, .5, send) && zero() && !guard.writeFailed(), "retry zero after failure");
  fail = true;
  check(guard.submit(.1f, 0, t) && !guard.dispatch(t, .5, send) && guard.stopPending(), "failed movement queues zero");
  fail = false;
  check(guard.dispatch(t, .5, send) && zero(), "failed motion not retried");
  check(!guard.submit(std::numeric_limits<float>::quiet_NaN(), 0, t) && guard.dispatch(t, .5, send) && zero(), "nonfinite command causes stop");
  check(guard.submit(.1f, 0, t) && guard.dispatch(t + milliseconds(500), .5, send) && zero(), "expired unsent command never moves");
  check(guard.submit(.1f, 0, t) && guard.dispatch(t, .5, send) && guard.submit(0, 0, t) && guard.dispatch(t, .5, send) && zero(), "explicit zero");
}
