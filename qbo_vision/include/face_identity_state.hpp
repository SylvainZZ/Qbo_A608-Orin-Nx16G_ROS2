#ifndef QBO_FACE_IDENTITY_STATE_HPP
#define QBO_FACE_IDENTITY_STATE_HPP

#include "face_identity_audit.hpp"
#include <cstdint>
#include <string>

namespace qbo_vision {
struct IdentityMatch {
    std::string name;
    double score{}, margin{};
    bool has_runner{};
    IdentityDecision decision{IdentityDecision::NoCandidate};
};

enum class IdentityState { NoFace, Unknown, Candidate, Recognized };
inline const char *identity_state_name(IdentityState state)
{
    switch (state) {
        case IdentityState::NoFace: return "NO_FACE";
        case IdentityState::Unknown: return "UNKNOWN";
        case IdentityState::Candidate: return "CANDIDATE";
        case IdentityState::Recognized: return "RECOGNIZED";
    }
    return "UNKNOWN";
}

// Only consecutive qualifying comparisons from the same observation session.
// No name or score from a previous winner is used to publish a new result.
class IdentityConfirmation {
public:
    void configure(unsigned samples, int64_t gap_ns)
    {
        if (samples < 2 || samples > 10 || gap_ns < 500000000 || gap_ns > 3000000000LL)
            throw std::invalid_argument("Invalid confirmation configuration");
        required_ = samples;
        gap_ = gap_ns;
        reset();
    }
    bool begin(uint32_t face, uint32_t track)
    {
        if (face_ == face && track_ == track && face && track) return false;
        const bool was_known = known();
        reset();
        if (face && track) {
            face_=face; track_=track; state_=IdentityState::Unknown;
        }
        return was_known;
    }
    bool reset()
    {
        const bool was_known=known();
        face_=track_=0; stamp_=0;
        clear_evidence();
        state_=IdentityState::NoFace;
        return was_known;
    }
    bool invalidate()
    {
        const bool was_known=known();
        clear_evidence();
        state_=track_ ? IdentityState::Unknown : IdentityState::NoFace;
        return was_known;
    }
    bool expire(int64_t steady_ns)
    {
        if (!count_) return false;
        if (steady_ns < last_ || steady_ns-last_ >= gap_) return invalidate();
        return false;
    }
    // False means no new observation was consumed (e.g. duplicate/stale).
    bool observe(uint32_t face, uint32_t track, int64_t source_ns,
                 int64_t steady_ns, const IdentityMatch &match)
    {
        if (!face || !track || face != face_ || track != track_ ||
            source_ns <= stamp_ || steady_ns <= 0 ||
            (count_ && steady_ns <= last_)) return false;
        expire(steady_ns);
        stamp_=source_ns;
        if (match.decision != IdentityDecision::Accepted || match.name.empty() ||
            match.name == "unknown" || !std::isfinite(match.score) ||
            match.score <= 0 || match.score > 1 ||
            (match.has_runner && (!std::isfinite(match.margin) || match.margin <= 0 || match.margin > 2))) {
            invalidate();
            return true;
        }
        if (match.name != name_) {
            clear_evidence();
            name_=match.name;
        }
        if (count_ < required_) ++count_;
        last_=steady_ns;
        score_=match.score;
        state_=count_ >= required_ ? IdentityState::Recognized : IdentityState::Candidate;
        return true;
    }
    bool known() const { return state_ == IdentityState::Recognized; }
    IdentityState state() const { return state_; }
    unsigned count() const { return count_; }
    std::string name() const { return known() ? name_ : "unknown"; }
    double score() const { return known() ? score_ : 0.; }
private:
    void clear_evidence() { name_.clear(); count_=0; last_=0; score_=0.; }
    unsigned required_{3}, count_{};
    uint32_t face_{}, track_{};
    int64_t gap_{1200000000}, stamp_{}, last_{};
    std::string name_;
    double score_{};
    IdentityState state_{IdentityState::NoFace};
};
}
#endif
