#pragma once
#include <array>
#include <chrono>
#include <cstdint>
#include <cstddef>
#include <mutex>

namespace qboHead {
constexpr uint8_t BOARD_ID=1, LEGACY=2, DIGITAL=3;
constexpr uint8_t SET_LEVEL=0x56, GET_STATUS=0x58, SCHEMA=1;
constexpr std::size_t SIZE=19;
constexpr int UNSUPPORTED=-8, INVALID_ARGUMENT=-9, INVALID_STATUS=-10, NACK=-11;
constexpr int DIGITAL_TIMEOUT_MS=100;
constexpr uint32_t MASK=0xFFFFF0;
enum Flag : uint8_t { ARMED=1, FRESH=2, MOUTH_TEST=4, NOSE_TEST=8, EXPIRED=16 };
inline bool supported(int id,int version) { return id==BOARD_ID && (version==LEGACY || version==DIGITAL); }
inline bool digital(int version) { return version==DIGITAL; }
inline uint16_t le16(const uint8_t* p) { return uint16_t(p[0]) | (uint16_t(p[1])<<8); }
inline uint32_t be24(const uint8_t* p) { return (uint32_t(p[0])<<16) | (uint32_t(p[1])<<8) | p[2]; }
struct Status {
    uint8_t flags=0, nose=0, manual_nose=0, level=0;
    uint32_t manual_mask=0, active_mask=0;
    uint16_t accepted=0, rejected=0, watchdogs=0, age_ms=65535;
    bool has(Flag f) const { return (flags & f)!=0; }
};
// Strict validation, output remains untouched if any field is invalid.
inline bool decode(const uint8_t* p,std::size_t size,Status& out) {
    if (!p || size!=SIZE || p[0]!=SCHEMA || (p[1]&0xe0) ||
        p[2]>7 || p[3]>7 || p[4]>4 || (p[7]&15) || (p[10]&15)) return false;
    Status s;
    s.flags=p[1]; s.nose=p[2]; s.manual_nose=p[3]; s.level=p[4];
    s.manual_mask=be24(p+5); s.active_mask=be24(p+8);
    s.accepted=le16(p+11); s.rejected=le16(p+13);
    s.watchdogs=le16(p+15); s.age_ms=le16(p+17);
    if ((s.has(FRESH) && !s.has(ARMED)) ||
        (s.has(FRESH) ? s.age_ms>=300 : s.age_ms!=65535) ||
        (!s.has(ARMED) && s.level!=0) ||
        (s.has(ARMED) && s.has(MOUTH_TEST)) ||
        (s.has(EXPIRED) && (s.has(ARMED) || s.has(MOUTH_TEST) || s.manual_mask || s.active_mask)) ||
        (!s.has(NOSE_TEST) && s.nose!=s.manual_nose)) return false;
    if (s.has(ARMED)) {
        const uint32_t masks[]={0x07C000,0xFC5C00,0xFC62E0,0xFFFEE0,0xFFDC00};
        if (s.active_mask!=masks[s.level] || (!s.has(FRESH) && s.level!=0)) return false;
    } else if (s.has(MOUTH_TEST)) {
        if (s.active_mask!=0 && s.active_mask!=MASK) return false;
    } else if (s.active_mask!=s.manual_mask) return false;
    out=s; return true;
}
using Clock=std::chrono::steady_clock;
struct Sample { Status status; Clock::time_point received; };
class Cache {
public:
    void store(const Status& status,Clock::time_point now) {
        std::lock_guard<std::mutex> l(mutex_); sample_={status,now}; valid_=true;
    }
    void invalidate() { std::lock_guard<std::mutex> l(mutex_); valid_=false; }
    bool get(Sample& out,std::chrono::milliseconds max_age,Clock::time_point now) const {
        std::lock_guard<std::mutex> l(mutex_);
        if (!valid_ || max_age.count()<0 || now<sample_.received || now-sample_.received>max_age) return false;
        out=sample_; return true;
    }
private:
    mutable std::mutex mutex_;
    Sample sample_{};
    bool valid_=false;
};
}
