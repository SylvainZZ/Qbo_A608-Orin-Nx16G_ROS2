#ifndef QBO_FACE_FRAME_CONTRACT_HPP
#define QBO_FACE_FRAME_CONTRACT_HPP

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace qbo_vision
{
// All timestamps are nanoseconds. ROS time describes acquisition; monotonic
// time measures liveness independently of wall-clock / ROS-time adjustments.
class FrameContract
{
public:
    FrameContract(double max_age_s, double future_s, double timeout_s)
        : max_age_(duration(max_age_s, false)), future_(duration(future_s, true)),
          timeout_(duration(timeout_s, false))
    {}

    void start(int64_t steady_now)
    {
        reference_ = steady_now;
        last_stamp_ = 0;
        valid_ = false;
        expired_ = false;
    }

    bool fresh(int64_t stamp, int64_t ros_now) const
    {
        return stamp > 0 && ros_now > 0 &&
            (stamp <= ros_now ? ros_now - stamp <= max_age_ : stamp - ros_now <= future_);
    }

    bool accepts(int64_t stamp, int64_t ros_now) const
    {
        return fresh(stamp, ros_now) && stamp > last_stamp_;
    }

    void commit(int64_t stamp, int64_t steady_now)
    {
        last_stamp_ = stamp;
        reference_ = steady_now;
        valid_ = true;
        expired_ = false;
    }

    void invalidate() { valid_ = false; }

    bool timed_out(int64_t steady_now) const
    {
        return steady_now >= reference_ && steady_now - reference_ >= timeout_;
    }

    // One notification per loss; a new epoch can accept fresh timestamps
    // after a camera restart / clock reset.
    bool expire(int64_t steady_now)
    {
        if(expired_ || !timed_out(steady_now))
            return false;
        expired_ = true;
        valid_ = false;
        last_stamp_ = 0;
        return true;
    }

    bool valid() const { return valid_; }
    double elapsed(int64_t steady_now) const
    {
        return steady_now >= reference_ ? (steady_now - reference_) / 1e9 : 0.0;
    }

private:
    static int64_t duration(double s, bool allow_zero)
    {
        if(!std::isfinite(s) || s < (allow_zero ? 0.0 : 0.001) || s > 60.0)
            throw std::invalid_argument("Invalid frame timing parameter");
        return static_cast<int64_t>(std::llround(s * 1e9));
    }

    int64_t max_age_, future_, timeout_;
    int64_t reference_ = 0;
    int64_t last_stamp_ = 0;
    bool valid_ = false;
    bool expired_ = false;
};

inline bool valid_image_layout(uint32_t width, uint32_t height,
                               uint32_t step, uint64_t size)
{
    return width > 0 && height > 0 &&
        width <= static_cast<uint32_t>(std::numeric_limits<int>::max()) &&
        height <= static_cast<uint32_t>(std::numeric_limits<int>::max()) &&
        step >= width && step <= static_cast<uint32_t>(std::numeric_limits<int>::max()) &&
        static_cast<uint64_t>(step) * height == size;
}

inline bool valid_box(double x, double y, double w, double h, int width, int height)
{
    return std::isfinite(x) && std::isfinite(y) &&
        std::isfinite(w) && std::isfinite(h) &&
        x >= 0 && y >= 0 && w > 0 && h > 0 &&
        w <= width && h <= height && x <= width - w && y <= height - h;
}

inline bool valid_stamp(int32_t sec, uint32_t nanosec)
{
    return sec >= 0 && nanosec < 1000000000U && (sec != 0 || nanosec != 0);
}
}  // namespace qbo_vision
#endif
