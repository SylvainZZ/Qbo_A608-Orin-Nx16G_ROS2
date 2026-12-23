#include "face_frame_contract.hpp"

#include <iostream>
#include <limits>

using qbo_vision::FrameContract;

#define CHECK(expr) do { if(!(expr)) { std::cerr << "FAIL line " << __LINE__ \
    << ": " #expr << "\n"; return 1; } ++checks; } while(false)

int main()
{
    int checks = 0;
    constexpr int64_t now = 10000000000LL;
    constexpr int64_t t = 5000000000LL;
    FrameContract gate(0.35, 0.05, 0.5);
    gate.start(t);
    CHECK(!gate.valid());
    CHECK(gate.accepts(now, now));
    CHECK(gate.accepts(now-350000000, now));
    CHECK(!gate.accepts(now-350000001, now));
    CHECK(gate.accepts(now+50000000, now));
    CHECK(!gate.accepts(now+50000001, now));
    CHECK(!gate.accepts(0, now));
    CHECK(!gate.accepts(-1, now));
    CHECK(!gate.accepts(now, 0));
    CHECK(!gate.timed_out(t+499999999));
    CHECK(gate.timed_out(t+500000000));
    CHECK(gate.expire(t+500000000));
    CHECK(!gate.expire(t+600000000));
    gate.commit(now, t+700000000);
    CHECK(gate.valid());
    CHECK(!gate.accepts(now, now));
    CHECK(!gate.accepts(now-1, now));
    CHECK(gate.accepts(now+1, now));
    CHECK(!gate.fresh(now, now+350000001)); // stale after processing
    gate.invalidate();
    CHECK(!gate.valid());
    CHECK(!gate.accepts(now, now)); // rejection does not forget last accepted sample
    CHECK(!gate.expire(t+1199999999));
    CHECK(gate.expire(t+1200000000));
    CHECK(!gate.expire(t+1300000000));
    CHECK(gate.accepts(now-1, now)); // a fresh new epoch after timeout
    gate.commit(now+1, t+1400000000);
    CHECK(gate.valid());
    CHECK(!gate.expire(t+1899999999));
    CHECK(gate.expire(t+1900000000));
    gate.start(t+2000000000);
    CHECK(!gate.valid());
    CHECK(gate.accepts(now, now));
    CHECK(gate.elapsed(t+2000000000) == 0.0);
    CHECK(qbo_vision::valid_stamp(1, 0));
    CHECK(!qbo_vision::valid_stamp(0, 0));
    CHECK(!qbo_vision::valid_stamp(-1, 0));
    CHECK(!qbo_vision::valid_stamp(1, 1000000000));
    CHECK(qbo_vision::valid_image_layout(640, 480, 1920, 921600));
    CHECK(!qbo_vision::valid_image_layout(640, 480, 1920, 921599));
    CHECK(!qbo_vision::valid_image_layout(640, 480, 639, 639*480));
    CHECK(!qbo_vision::valid_image_layout(0, 480, 1920, 921600));
    CHECK(!qbo_vision::valid_image_layout(640, 0, 1920, 0));
    CHECK(qbo_vision::valid_box(10, 10, 60, 80, 640, 480));
    CHECK(!qbo_vision::valid_box(-1, 10, 60, 80, 640, 480));
    CHECK(!qbo_vision::valid_box(610, 10, 60, 80, 640, 480));
    CHECK(!qbo_vision::valid_box(10, 10, 60, 0, 640, 480));
    CHECK(!qbo_vision::valid_box(std::numeric_limits<double>::quiet_NaN(), 10, 60, 80, 640, 480));
    CHECK(!qbo_vision::valid_box(10, 10, std::numeric_limits<double>::infinity(), 80, 640, 480));
    bool invalid = false;
    try { FrameContract bad(-1, 0.05, 0.5); } catch(const std::invalid_argument &) { invalid = true; }
    CHECK(invalid);
    invalid = false;
    try { FrameContract bad(0.35, -0.01, 0.5); } catch(const std::invalid_argument &) { invalid = true; }
    CHECK(invalid);
    invalid = false;
    try { FrameContract bad(0.35, 0.05, 0); } catch(const std::invalid_argument &) { invalid = true; }
    CHECK(invalid);
    std::cout << "PASS frame contract: " << checks << " checks\n";
}
