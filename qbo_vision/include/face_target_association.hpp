#ifndef QBO_FACE_TARGET_ASSOCIATION_HPP
#define QBO_FACE_TARGET_ASSOCIATION_HPP

#include "face_track_motion.hpp"
#include <vector>
#include <tuple>

namespace qbo_vision
{
struct FaceCandidate {
    TrackBox box;
    double score;
};
struct TargetChoice {
    int index = -1;
    bool ambiguous = false;
};

inline bool usable_candidate(const FaceCandidate &c) {
    const auto &b = c.box;
    return std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.w) &&
        std::isfinite(b.h) && b.w >= 40 && b.h >= 40 &&
        std::isfinite(c.score) && c.score >= 0 && c.score <= 1;
}

// Geometric continuity only. Never infer person identity.
inline bool compatible_target(const TrackBox &ref, const TrackBox &box) {
    return ref.w > 0 && ref.h > 0 &&
        box.w >= ref.w/1.6 && box.w <= ref.w*1.6 &&
        box.h >= ref.h/1.6 && box.h <= ref.h*1.6 &&
        compatible_recheck(ref, box);
}

// Reject all ambiguous associations, including candidates of unequal confidence.
inline TargetChoice associate_target(const std::vector<FaceCandidate> &candidates,
                                     const TrackBox &first, const TrackBox *second = nullptr) {
    TargetChoice result;
    for (size_t i=0; i<candidates.size(); ++i) {
        const auto &c = candidates[i];
        if (!usable_candidate(c) || !compatible_target(first,c.box) ||
            (second && !compatible_target(*second,c.box))) continue;
        if (result.index >= 0) return {-1,true};
        result.index = static_cast<int>(i);
    }
    return result;
}

// A failed global association only permits local confirmation when the
// global scene has no plausible competing observation near either reference.
// Unvalidated raw global rows are conservatively treated as uncertainty.
enum class LocalConfirmGate { Allowed, Matched, Ambiguous, Uncertain, Conflict, Gap };
inline LocalConfirmGate local_confirm_gate(
    const TargetChoice &choice, const std::vector<FaceCandidate> &global,
    int raw_count, const TrackBox &measured, const TrackBox &prediction,
    double elapsed)
{
    if(choice.ambiguous) return LocalConfirmGate::Ambiguous;
    if(choice.index>=0) return LocalConfirmGate::Matched;
    if(!std::isfinite(elapsed) || elapsed<=0 || elapsed>0.2 ||
       measured.w<=0 || measured.h<=0 || prediction.w<=0 || prediction.h<=0)
        return LocalConfirmGate::Gap;
    if(raw_count<0 || static_cast<size_t>(raw_count)!=global.size())
        return LocalConfirmGate::Uncertain;
    for(const auto &c:global) {
        if(!usable_candidate(c)) return LocalConfirmGate::Uncertain;
        // A nonmatching detection overlapping either reference is a potential
        // competing face, even when scale/center gates reject it.
        if(overlap(measured,c.box)>0 || overlap(prediction,c.box)>0)
            return LocalConfirmGate::Conflict;
    }
    return LocalConfirmGate::Allowed;
}

// Initial acquisition: prefer larger, central, high-confidence faces.
// Deterministic tie break independent of detector row order.
inline TargetChoice acquire_target(const std::vector<FaceCandidate> &candidates,
                                   int width, int height) {
    TargetChoice result;
    if (width <= 0 || height <= 0) return result;
    double best = -1;
    for (size_t i=0; i<candidates.size(); ++i) {
        const auto &c = candidates[i];
        if (!usable_candidate(c)) continue;
        const auto &b = c.box;
        const double centrality = 1-std::min(1.0,
            std::hypot((b.cx()-width/2.0)/(width/2.0), (b.cy()-height/2.0)/(height/2.0)));
        const double size = std::min(1.0, std::sqrt(b.w*b.h)/std::min(width,height));
        const double rank = 0.65*size + 0.25*centrality + 0.10*c.score;
        const auto key = std::tie(b.x,b.y,b.w,b.h);
        if (result.index < 0 || rank > best ||
            (rank == best && key < std::tie(candidates[result.index].box.x,
               candidates[result.index].box.y,candidates[result.index].box.w,
               candidates[result.index].box.h))) {
            best = rank;
            result.index = static_cast<int>(i);
        }
    }
    return result;
}

inline bool consecutive_candidate(int64_t previous, int64_t stamp) {
    return previous > 0 && stamp > previous && stamp-previous <= 200000000;
}

// A bounded spatial preference after loss, not an active track or identity.
// No old ID, velocity, landmark or pose is published / restored.
class TargetReservation {
public:
    explicit TargetReservation(double seconds=0.6) {
        if (!std::isfinite(seconds) || seconds<0 || seconds>2)
            throw std::invalid_argument("Invalid target_hold_s");
        duration_=static_cast<int64_t>(std::llround(seconds*1e9));
    }
    void reserve(const TrackBox &box, int64_t stamp) {
        box_=box; start_=duration_>0 && stamp>0 && box.w>0 && box.h>0 ? stamp : 0;
    }
    bool pending() const { return start_>0; }
    bool active(int64_t stamp) const {
        return pending() && stamp>=start_ && stamp-start_<duration_;
    }
    bool expire(int64_t stamp) {
        if (!pending() || active(stamp)) return false;
        clear(); return true;
    }
    void clear() { start_=0; box_={}; }
    const TrackBox &box() const { return box_; }
private:
    TrackBox box_;
    int64_t duration_=0, start_=0;
};
}
#endif
