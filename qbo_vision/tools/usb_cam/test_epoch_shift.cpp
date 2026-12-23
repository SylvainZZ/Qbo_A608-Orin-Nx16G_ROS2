// Regression test for upstream usb_cam PR #338. No camera or ROS required.
// GNU ld --wrap supplies deterministic POSIX clock values.
#include "usb_cam/utils.hpp"
#include <iostream>

namespace {
timeval epoch{};
timespec monotonic{};
}

extern "C" int __wrap_gettimeofday(timeval * value, void *) noexcept
{
  *value = epoch;
  return 0;
}

extern "C" int __wrap_clock_gettime(clockid_t, timespec * value) noexcept
{
  *value = monotonic;
  return 0;
}

int main()
{
  // Exercise several fractional wall-clock values, including near rollover.
  for (const long usec : {0L, 123456L, 509000L, 958000L, 999999L}) {
    epoch = timeval{1798010548, usec};
    monotonic = timespec{4852, 250000000};
    const int64_t expected =
      (static_cast<int64_t>(epoch.tv_sec) - monotonic.tv_sec) * 1000000 +
      usec - 250000;
    const auto offset = usb_cam::utils::get_epoch_time_shift_us();
    if (offset != expected) {
      std::cerr << "FAIL epoch us=" << usec << " offset=" << offset
                << " expected=" << expected << "\n";
      return 1;
    }
    const auto stamp = usb_cam::utils::calc_img_timestamp(
      timeval{monotonic.tv_sec, 250000}, offset);
    if (stamp.tv_sec != epoch.tv_sec || stamp.tv_nsec != usec * 1000) {
      std::cerr << "FAIL timestamp conversion\n";
      return 1;
    }
  }
  std::cout << "PASS 5 epoch offsets and timestamp conversions (PR #338)\n";
  return 0;
}
