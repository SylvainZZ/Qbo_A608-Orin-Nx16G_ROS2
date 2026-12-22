#pragma once
#include <array>
#include <cstdint>
#include <cstddef>
#include <string>

namespace qboHead {
// Largest supported head reply: 19 payload bytes, command/length/checksum,
// with worst-case escaping, plus delimiters.
constexpr std::size_t MAX_HEAD_WIRE=46;
enum class FrameResult { Incomplete, Complete, Overflow };
class FrameReader {
public:
    FrameResult push(uint8_t b) {
        if (b==0xff) { n_=0; raw_[n_++]=b; return FrameResult::Incomplete; }
        if (!n_) return FrameResult::Incomplete;
        if (n_==raw_.size()) { n_=0; return FrameResult::Overflow; }
        raw_[n_++]=b;
        return b==0xfe ? FrameResult::Complete : FrameResult::Incomplete;
    }
    const uint8_t* data() const { return raw_.data(); }
    std::size_t size() const { return n_; }
private:
    std::array<uint8_t, MAX_HEAD_WIRE> raw_{};
    std::size_t n_=0;
};
// Wire decoder independent of ROS/CerealPort; checksum supplied by existing driver.
template<class Checksum>
int decodeFrame(const uint8_t* p,std::size_t n,std::string& out,Checksum checksum) {
    out.clear();
    if (!p || n<2 || n>MAX_HEAD_WIRE || p[0]!=0xff || p[n-1]!=0xfe) return -1;
    if (n==2) return -11;
    std::array<uint8_t,22> data{};
    std::size_t len=0;
    bool escaped=false;
    for (std::size_t i=1;i<n-1;++i) {
        uint8_t b=p[i];
        if (escaped) {
            if (b<0xfb || b>0xfd) return -1;
            b+=2; escaped=false;
        } else if (b==0xfd) { escaped=true; continue; }
        else if (b>=0xfe) return -1;
        if (len>=data.size()) return -1;
        data[len++]=b;
    }
    if (escaped || len<3 || len!=std::size_t(data[1])+3 || checksum(data.data(),uint8_t(len-1))!=data[len-1]) return -1;
    out.assign(reinterpret_cast<const char*>(data.data()),len-1);
    return 1;
}
}
