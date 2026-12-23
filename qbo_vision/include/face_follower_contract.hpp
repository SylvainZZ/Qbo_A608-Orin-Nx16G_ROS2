#ifndef QBO_VISION_FACE_FOLLOWER_CONTRACT_HPP
#define QBO_VISION_FACE_FOLLOWER_CONTRACT_HPP

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include "face_frame_contract.hpp"

namespace qbo_vision
{
// Source time checks freshness; steady time checks liveness even when ROS time stops.
// A rejected message never renews the lease. A new epoch is possible after silence.
class FollowerLease
{
public:
    FollowerLease(double age, double future, double timeout)
        : age_(ns(age)), future_(ns(future, true)), timeout_(ns(timeout)) {}
    bool acceptable(int64_t stamp, int64_t ros, int64_t steady) const
    {
        return sourceFresh(stamp, ros) && steady >= 0 &&
            (!seen_ || (steady >= receipt_ &&
                         stamp != stamp_ && (steady - receipt_ >= timeout_ || stamp > stamp_)));
    }
    void commit(int64_t stamp, int64_t steady)
    {
        stamp_ = stamp; receipt_ = steady; seen_ = valid_ = true;
    }
    void invalidate() { valid_ = false; }
    bool ready(int64_t ros, int64_t steady) const
    {
        return valid_ && steady >= receipt_ && steady - receipt_ < timeout_ &&
            sourceFresh(stamp_, ros);
    }
private:
    static int64_t ns(double seconds, bool allow_zero = false)
    {
        if(!std::isfinite(seconds) || seconds < (allow_zero ? 0.0 : 0.001) || seconds > 60)
            throw std::invalid_argument("Invalid follower timing parameter");
        return std::llround(seconds * 1e9);
    }
    bool sourceFresh(int64_t stamp, int64_t ros) const
    {
        return stamp > 0 && ros > 0 &&
            (stamp <= ros ? ros-stamp <= age_ : stamp-ros <= future_);
    }
    int64_t age_, future_, timeout_, stamp_=0, receipt_=0;
    bool seen_=false, valid_=false;
};

struct HeadFeedback { double pan=0, tilt=0; };
inline bool headFeedback(const std::vector<std::string>& names,
                         const std::vector<double>& positions, HeadFeedback& out)
{
    if(names.size()!=positions.size()) return false;
    bool pan=false, tilt=false;
    HeadFeedback result;
    for(size_t i=0;i<names.size();++i)
    {
        if(names[i]=="head_pan_joint") {
            if(pan || !std::isfinite(positions[i]) || std::abs(positions[i])>3.141593) return false;
            result.pan=positions[i]; pan=true;
        } else if(names[i]=="head_tilt_joint") {
            if(tilt || !std::isfinite(positions[i]) || std::abs(positions[i])>3.141593) return false;
            result.tilt=positions[i]; tilt=true;
        }
    }
    if(!pan || !tilt) return false;
    out=result;
    return true;
}

struct FollowerCalibration
{
    std::string frame;
    uint32_t width=0, height=0;
    double fx=0, fy=0, cx=0, cy=0;
    bool valid() const
    {
        return !frame.empty() && width>0 && height>0 &&
            width<=static_cast<uint32_t>(std::numeric_limits<int>::max()) &&
            height<=static_cast<uint32_t>(std::numeric_limits<int>::max()) &&
            std::isfinite(fx) && std::isfinite(fy) && fx>0 && fy>0 &&
            std::isfinite(cx) && std::isfinite(cy) && cx>=0 && cx<width && cy>=0 && cy<height;
    }
    bool same(const FollowerCalibration& other) const
    {
        return frame==other.frame && width==other.width && height==other.height &&
            fx==other.fx && fy==other.fy && cx==other.cx && cy==other.cy;
    }
};
struct FollowerObservation
{
    uint8_t state=0;
    uint32_t face=0, track=0, width=0, height=0;
    std::string frame;
    double x=0,y=0,w=0,h=0,cx=0,cy=0,distance=0;
};
inline bool emptyGeometry(const FollowerObservation& o)
{
    return !o.face && !o.track && o.x==0 && o.y==0 && o.w==0 && o.h==0 &&
        o.cx==0 && o.cy==0 && o.distance==0;
}
inline bool validObservation(const FollowerObservation& o, const FollowerCalibration& c)
{
    if(o.state<1 || o.state>3 || !c.valid() || o.frame!=c.frame ||
        o.width!=c.width || o.height!=c.height) return false;
    if(o.state!=3) return emptyGeometry(o);
    // KCF-only observations legitimately have zero detector score/landmarks.
    return o.face && o.track && valid_box(o.x,o.y,o.w,o.h,static_cast<int>(o.width),
        static_cast<int>(o.height)) && std::isfinite(o.cx) && std::isfinite(o.cy) &&
        std::abs(o.cx-(o.x+o.w/2))<0.01 && std::abs(o.cy-(o.y+o.h/2))<0.01 &&
        std::isfinite(o.distance) && o.distance>0;
}

// A changed tracking generation cannot inherit PID history or an old command.
// Require the next accepted sample of a directly changed target before movement.
class FollowerTarget
{
public:
    bool accept(uint32_t face, uint32_t track)
    {
        const bool changed=track_!=0 && (track_!=track || face_!=face);
        track_=track; face_=face;
        return !changed;
    }
    bool active() const { return track_!=0; }
    void clear() { track_=face_=0; }
private:
    uint32_t track_=0,face_=0;
};

inline bool mayScan(uint8_t state, bool enabled)
{
    return state==1 && enabled;
}
}  // namespace qbo_vision
#endif
