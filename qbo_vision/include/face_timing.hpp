#ifndef QBO_FACE_TIMING_HPP
#define QBO_FACE_TIMING_HPP

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

namespace qbo_vision
{
// Constant memory, cumulative until node restart; no image or identity data.
struct TimingStats {
    uint64_t count=0;
    double sum_ms=0, last_ms=0, max_ms=0;
    void add(double ms) {
        if(!std::isfinite(ms) || ms<0) return;
        ++count;
        sum_ms+=ms;
        last_ms=ms;
        max_ms=std::max(max_ms,ms);
    }
    double mean_ms() const { return count ? sum_ms/count : 0; }
};

class ScopedTiming {
public:
    explicit ScopedTiming(TimingStats &stats) : stats_(stats), start_(Clock::now()) {}
    ~ScopedTiming() {
        stats_.add(std::chrono::duration<double,std::milli>(Clock::now()-start_).count());
    }
    ScopedTiming(const ScopedTiming &)=delete;
    ScopedTiming &operator=(const ScopedTiming &)=delete;
private:
    using Clock=std::chrono::steady_clock;
    TimingStats &stats_;
    Clock::time_point start_;
};

struct GapTiming {
    TimingStats stats;
    void observe(int64_t stamp) {
        if(stamp<=0) return;
        if(previous_>0 && stamp>previous_) stats.add((stamp-previous_)/1e6);
        previous_=stamp;
    }
    void reset_reference() { previous_=0; }
private:
    int64_t previous_=0;
};

} // namespace qbo_vision
#endif
