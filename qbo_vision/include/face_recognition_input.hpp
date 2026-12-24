#ifndef QBO_FACE_RECOGNITION_INPUT_HPP
#define QBO_FACE_RECOGNITION_INPUT_HPP

#include "face_frame_contract.hpp"
#include <array>
#include <algorithm>
#include <map>
#include <optional>
#include <string>
#include <utility>

namespace qbo_vision {
struct RecognitionImage {
    int64_t stamp{};
    std::string frame, encoding;
    uint32_t width{}, height{}, step{};
    uint64_t bytes{};
};
struct RecognitionFace {
    int64_t stamp{};
    std::string frame;
    uint32_t width{}, height{}, face_id{}, track_id{}, detections{};
    uint8_t state{};
    double x{}, y{}, w{}, h{}, cx{}, cy{}, size{}, distance{}, score{}, quality{};
    std::array<float, 10> landmarks{};
};
inline bool recognition_fresh(int64_t stamp, int64_t now)
{
    return stamp > 0 && now > 0 &&
        (stamp <= now ? now - stamp <= 350000000 : stamp - now <= 50000000);
}
inline bool recognition_image_valid(const RecognitionImage &i, int64_t now)
{
    const unsigned channels = i.encoding == "mono8" ? 1 :
        (i.encoding == "rgb8" || i.encoding == "bgr8") ? 3 : 0;
    return !i.frame.empty() && recognition_fresh(i.stamp, now) && channels &&
        i.width <= 4096 && i.height <= 4096 && i.bytes <= 32 * 1024 * 1024 &&
        valid_image_layout(i.width, i.height, i.step, i.bytes) &&
        static_cast<uint64_t>(i.step) >= static_cast<uint64_t>(i.width) * channels;
}
enum class RecognitionFaceKind { Invalid, Idle, KcfOnly, Detector };
inline RecognitionFaceKind recognition_face_kind(const RecognitionFace &f, int64_t now)
{
    if (f.state <= 2) {
        if (f.state == 0 && f.stamp == 0 && f.frame.empty()) return RecognitionFaceKind::Idle;
        return recognition_fresh(f.stamp, now) && !f.frame.empty()
            ? RecognitionFaceKind::Idle : RecognitionFaceKind::Invalid;
    }
    if (f.state != 3 || !recognition_fresh(f.stamp, now) || f.frame.empty() ||
        !f.face_id || !f.track_id || !f.detections || !f.width || !f.height ||
        f.width > 4096 || f.height > 4096 ||
        !valid_box(f.x, f.y, f.w, f.h, f.width, f.height) ||
        !std::isfinite(f.cx) || !std::isfinite(f.cy) || !std::isfinite(f.size) ||
        std::abs(f.cx - (f.x + f.w/2)) > 1 || std::abs(f.cy - (f.y + f.h/2)) > 1 ||
        std::abs(f.size - std::max(f.w, f.h)) > 1 ||
        !std::isfinite(f.distance) || f.distance <= 0 ||
        !std::isfinite(f.score) || !std::isfinite(f.quality) ||
        f.score < 0 || f.score > 1 || f.quality < 0 || f.quality > 1)
        return RecognitionFaceKind::Invalid;
    const bool empty = std::all_of(f.landmarks.begin(), f.landmarks.end(),
                                   [](float v) { return v == 0; });
    if (f.score == 0 && f.quality == 0 && empty) return RecognitionFaceKind::KcfOnly;
    if (f.score <= 0 || f.quality <= 0 || std::abs(f.score - f.quality) > 1e-5 || empty)
        return RecognitionFaceKind::Invalid;
    for (size_t j = 0; j < 5; ++j) {
        const double x = f.landmarks[2*j], y = f.landmarks[2*j+1];
        // Tracker box is filtered; permit a limited margin, not a landmark from another image region.
        if (!std::isfinite(x) || !std::isfinite(y) || x <= 0 || y <= 0 ||
            x >= f.width || y >= f.height || x < f.x - .25*f.w || x > f.x + 1.25*f.w ||
            y < f.y - .25*f.h || y > f.y + 1.25*f.h)
            return RecognitionFaceKind::Invalid;
        for (size_t k = 0; k < j; ++k)
            if (std::hypot(x - f.landmarks[2*k], y - f.landmarks[2*k+1]) < 1)
                return RecognitionFaceKind::Invalid;
    }
    if (std::hypot(f.landmarks[0]-f.landmarks[2], f.landmarks[1]-f.landmarks[3]) <
        .05*f.w || std::hypot(f.landmarks[6]-f.landmarks[8], f.landmarks[7]-f.landmarks[9]) < .05*f.w)
        return RecognitionFaceKind::Invalid;
    return RecognitionFaceKind::Detector;
}
inline bool recognition_pair_valid(const RecognitionImage &i, const RecognitionFace &f, int64_t now)
{
    return recognition_image_valid(i, now) && recognition_face_kind(f, now) == RecognitionFaceKind::Detector &&
        i.stamp == f.stamp && i.frame == f.frame && i.width == f.width && i.height == f.height;
}

// Single pending detector observation, at most eight images. No approximate
// pairing, no repeated consumption, no backlog of past observations.
template<class Image, class Face>
class RecognitionPairBuffer {
public:
    using Pair = std::pair<Image, Face>;
    std::optional<Pair> image(int64_t stamp, Image value)
    {
        if (stamp <= last_image_) return {};
        last_image_ = stamp;
        if (pending_ && pending_->first == stamp) {
            Pair pair{std::move(value), std::move(pending_->second)};
            pending_.reset();
            images_.erase(images_.begin(), images_.upper_bound(stamp));
            return pair;
        }
        images_.emplace(stamp, std::move(value));
        while (images_.size() > 8) images_.erase(images_.begin());
        return {};
    }
    std::optional<Pair> face(int64_t stamp, Face value)
    {
        if (stamp <= last_face_) return {};
        skip(stamp);
        auto it = images_.find(stamp);
        if (it != images_.end()) {
            Pair pair{std::move(it->second), std::move(value)};
            images_.erase(images_.begin(), images_.upper_bound(stamp));
            return pair;
        }
        pending_ = std::make_pair(stamp, std::move(value));
        return {};
    }
    void skip(int64_t stamp)
    {
        if (stamp <= last_face_) return;
        last_face_ = stamp;
        pending_.reset();
        images_.erase(images_.begin(), images_.lower_bound(stamp));
    }
    void clear() { pending_.reset(); images_.clear(); }
    void clear_pending() { pending_.reset(); }
    size_t images() const { return images_.size(); }
    bool pending() const { return pending_.has_value(); }
private:
    int64_t last_image_{}, last_face_{};
    std::map<int64_t, Image> images_;
    std::optional<std::pair<int64_t, Face>> pending_;
};
}
#endif
