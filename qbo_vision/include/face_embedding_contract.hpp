#ifndef QBO_FACE_EMBEDDING_CONTRACT_HPP
#define QBO_FACE_EMBEDDING_CONTRACT_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <vector>

namespace qbo_vision {
constexpr std::size_t embedding_dimensions = 128;
// Compute in double to avoid overflowing the square of a finite float.
// Reject numerical null vectors; do not normalize or change matching.
inline bool valid_embedding_values(const float *values, std::size_t count)
{
    if (!values || count != embedding_dimensions) return false;
    double squared = 0;
    for (std::size_t i = 0; i < count; ++i) {
        if (!std::isfinite(values[i])) return false;
        squared += double(values[i]) * values[i];
    }
    return std::isfinite(squared) && squared > 1e-12;
}

struct SFaceSample {
    double convert_ms{}, align_ms{}, feature_ms{}, total_ms{}, age_ms{};
};
struct SFaceSummary {
    double mean{}, median{}, p95{}, maximum{};
};
class SFaceTiming {
public:
    static constexpr std::size_t capacity = 512;
    static constexpr uint64_t warmup = 3;
    bool add(const SFaceSample &sample) {
        const auto values = fields(sample);
        for (std::size_t i=0; i<values.size(); ++i)
            if (!std::isfinite(values[i]) || (i != 4 && values[i]<0)) return false;
        if (sample.total_ms + 1e-6 < sample.convert_ms + sample.align_ms + sample.feature_ms)
            return false;
        if (++count_ == 1) first_ = sample.total_ms;
        if (count_ <= warmup) return true;
        if (samples_.size() == capacity) samples_.pop_front();
        samples_.push_back(sample);
        return true;
    }
    uint64_t count() const { return count_; }
    std::size_t size() const { return samples_.size(); }
    double first_ms() const { return first_; }
    SFaceSummary summary(std::size_t stage) const {
        if (samples_.empty() || stage>=5) return {};
        std::vector<double> sorted;
        sorted.reserve(samples_.size());
        double sum=0;
        for (const auto &s: samples_) {
            const auto v=fields(s)[stage];
            sorted.push_back(v);
            sum+=v;
        }
        std::sort(sorted.begin(), sorted.end());
        const auto n=sorted.size();
        return {sum/n, (sorted[(n-1)/2]+sorted[n/2])/2,
            sorted[static_cast<std::size_t>(std::ceil(.95*n))-1], sorted.back()};
    }
private:
    static std::array<double,5> fields(const SFaceSample &s) {
        return {s.convert_ms,s.align_ms,s.feature_ms,s.total_ms,s.age_ms};
    }
    uint64_t count_{};
    double first_{};
    std::deque<SFaceSample> samples_;
};
}
#endif
