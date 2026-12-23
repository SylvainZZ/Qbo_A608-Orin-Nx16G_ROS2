#ifndef QBO_FACE_TRACK_MOTION_HPP
#define QBO_FACE_TRACK_MOTION_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace qbo_vision
{
struct TrackBox
{
    double x{}, y{}, w{}, h{};
    double cx() const { return x + w / 2; }
    double cy() const { return y + h / 2; }
};

inline double overlap(const TrackBox &a, const TrackBox &b)
{
    const double w = std::max(0.0, std::min(a.x+a.w,b.x+b.w)-std::max(a.x,b.x));
    const double h = std::max(0.0, std::min(a.y+a.h,b.y+b.h)-std::max(a.y,b.y));
    const double area = w*h;
    const double total = a.w*a.h+b.w*b.h-area;
    return total > 0 ? area/total : 0;
}

// Conservative continuity gate, not a person identity test.
inline bool compatible_recheck(const TrackBox &tracked, const TrackBox &detected)
{
    return overlap(tracked, detected) >= 0.30 &&
        std::abs(tracked.cx()-detected.cx()) <= 0.5*tracked.w &&
        std::abs(tracked.cy()-detected.cy()) <= 0.5*tracked.h;
}

// A recovery is a new detector measurement, never a predicted-only observation.
inline bool compatible_recovery(const TrackBox &last, const TrackBox &prediction,
                                const TrackBox &detected, int count,
                                bool valid_landmarks, double score, double threshold)
{
    if (count != 1 || !valid_landmarks || !std::isfinite(score) ||
        score < threshold || score > 1 || detected.w < 40 || detected.h < 40)
        return false;
    const auto compatible = [&](const TrackBox &reference) {
        return reference.w > 0 && reference.h > 0 &&
            detected.w >= reference.w/1.6 && detected.w <= reference.w*1.6 &&
            detected.h >= reference.h/1.6 && detected.h <= reference.h*1.6 &&
            compatible_recheck(reference, detected);
    };
    return compatible(last) && compatible(prediction);
}

class RecoveryBudget
{
public:
    bool available(double elapsed) const {
        return elapsed > 0 && elapsed <= 0.2 && consecutive_ < 2;
    }
    void recovered() { ++consecutive_; }
    void reset() { consecutive_ = 0; }
private:
    unsigned consecutive_ = 0;
};

class TrackCadence
{
public:
    explicit TrackCadence(double period = 0.4) {
        if (!std::isfinite(period) || period < 0.05 || period > 5)
            throw std::invalid_argument("Invalid detector recheck period");
        period_ = static_cast<int64_t>(std::llround(period*1e9));
    }
    void reset() { last_ = 0; }
    void mark(int64_t stamp) { last_ = stamp; }
    bool due(int64_t stamp) const {
        return last_ > 0 && stamp > last_ && stamp-last_ >= period_;
    }
private:
    int64_t period_, last_ = 0;
};

// Two independent constant-velocity Kalman filters (px and px/s).
// Only measured boxes update the estimate; no predicted-only publication.
class TrackMotion
{
public:
    TrackMotion(double alpha = 0.35, double measurement_sigma = 4,
                double acceleration_sigma = 300, double max_gap = 0.5)
        : alpha_(alpha), r_(measurement_sigma*measurement_sigma),
          q_(acceleration_sigma*acceleration_sigma), max_gap_(max_gap)
    {
        if (!std::isfinite(alpha) || alpha < 0 || alpha > 1 ||
            !std::isfinite(measurement_sigma) || measurement_sigma < 0.1 || measurement_sigma > 100 ||
            !std::isfinite(acceleration_sigma) || acceleration_sigma < 1 || acceleration_sigma > 10000 ||
            !std::isfinite(max_gap) || max_gap < 0.01 || max_gap > 2)
            throw std::invalid_argument("Invalid face motion filter parameters");
    }
    void reset() { stamp_ = 0; dt_ = 0; x_ = {}; y_ = {}; w_ = h_ = 0; }
    bool valid() const { return stamp_ > 0; }
    double dt() const { return dt_; }
    double elapsed(int64_t stamp) const { return valid() ? (stamp-stamp_)/1e9 : 0; }
    bool gap(int64_t stamp) const {
        return valid() && (stamp <= stamp_ || (stamp-stamp_)/1e9 > max_gap_);
    }
    TrackBox predict(int64_t stamp) const {
        if (!valid() || gap(stamp)) return {};
        const double dt = (stamp-stamp_)/1e9;
        return {x_.p+x_.v*dt-w_/2, y_.p+y_.v*dt-h_/2, w_, h_};
    }
    TrackBox update(int64_t stamp, const TrackBox &raw, int width, int height)
    {
        if (stamp <= 0 || width <= 0 || height <= 0 ||
            !std::isfinite(raw.x) || !std::isfinite(raw.y) ||
            !std::isfinite(raw.w) || !std::isfinite(raw.h) ||
            raw.w <= 0 || raw.h <= 0 || raw.x < 0 || raw.y < 0 ||
            raw.x+raw.w > width || raw.y+raw.h > height)
            throw std::invalid_argument("Invalid measured face box");
        if (valid() && stamp <= stamp_)
            throw std::invalid_argument("Non-monotonic motion timestamp");
        if (!valid() || gap(stamp)) {
            x_ = Axis(raw.cx(), r_); y_ = Axis(raw.cy(), r_);
            w_ = raw.w; h_ = raw.h; dt_ = 0;
        } else {
            dt_ = (stamp-stamp_)/1e9;
            x_.step(raw.cx(), dt_, r_, q_);
            y_.step(raw.cy(), dt_, r_, q_);
            // Preserve the historical alpha at 25 Hz, independent of cadence.
            const double a = alpha_ == 0 ? 1 : 1-std::pow(1-alpha_, dt_/0.04);
            w_ += a*(raw.w-w_); h_ += a*(raw.h-h_);
        }
        stamp_ = stamp;
        // Bound the *output* lag; keep raw KCF crop independent.
        const double w = std::clamp(w_, 1.0, static_cast<double>(width));
        const double h = std::clamp(h_, 1.0, static_cast<double>(height));
        const double cx = std::clamp(x_.p, raw.cx()-raw.w*0.25, raw.cx()+raw.w*0.25);
        const double cy = std::clamp(y_.p, raw.cy()-raw.h*0.25, raw.cy()+raw.h*0.25);
        return {std::clamp(cx-w/2, 0.0, width-w),
                std::clamp(cy-h/2, 0.0, height-h), w, h};
    }
private:
    struct Axis {
        double p=0, v=0, pp=0, pv=0, vv=0;
        Axis() = default;
        Axis(double pos, double r): p(pos), pp(r), vv(10000) {}
        void step(double z, double dt, double r, double q) {
            const double dt2=dt*dt, dt3=dt2*dt, dt4=dt2*dt2;
            p += dt*v;
            pp += 2*dt*pv+dt2*vv+q*dt4/4;
            pv += dt*vv+q*dt3/2;
            vv += q*dt2;
            const double s=pp+r, kp=pp/s, kv=pv/s;
            const double innovation=z-p;
            p+=kp*innovation; v+=kv*innovation;
            // Joseph form for symmetric positive covariance.
            const double a=1-kp;
            const double npp=a*a*pp+kp*kp*r;
            const double npv=a*(pv-kv*pp)+kp*kv*r;
            const double nvv=vv-2*kv*pv+kv*kv*pp+kv*kv*r;
            pp=npp; pv=npv; vv=std::max(0.0,nvv);
        }
    };
    double alpha_, r_, q_, max_gap_;
    Axis x_, y_;
    double w_=0, h_=0, dt_=0;
    int64_t stamp_=0;
};
}  // namespace qbo_vision
#endif
