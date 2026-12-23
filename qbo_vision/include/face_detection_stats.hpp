#ifndef QBO_VISION_FACE_DETECTION_STATS_HPP
#define QBO_VISION_FACE_DETECTION_STATS_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace qbo_vision {
// One first-failure reason per raw detector row. No image or biometric data.
enum class DetectionReject : std::size_t {
    Layout, Dimensions, Bounds, Confidence, AspectRatio, EdgeMargin,
    Distance, Landmarks, OtherGeometry, Count
};
inline constexpr std::array<std::string_view,static_cast<std::size_t>(DetectionReject::Count)>
    detection_reject_names{"layout","dimensions","bounds","confidence","aspect_ratio",
                           "edge_margin","distance","landmarks","other_geometry"};
inline DetectionReject rectReject(std::string_view reason)
{
    if(reason=="bounds") return DetectionReject::Bounds;
    if(reason=="aspect_ratio") return DetectionReject::AspectRatio;
    if(reason=="edge_margin") return DetectionReject::EdgeMargin;
    if(reason=="distance") return DetectionReject::Distance;
    return DetectionReject::OtherGeometry;
}
struct DetectionStats {
    uint64_t calls=0, rows=0, accepted=0;
    std::array<uint64_t,detection_reject_names.size()> rejected{};
    void begin(uint64_t count) { ++calls; rows+=count; }
    void reject(DetectionReject reason,uint64_t count=1) {
        rejected.at(static_cast<std::size_t>(reason))+=count;
    }
    uint64_t rejectedRows() const {
        uint64_t total=0;
        for(auto n:rejected) total+=n;
        return total;
    }
};
}
#endif
