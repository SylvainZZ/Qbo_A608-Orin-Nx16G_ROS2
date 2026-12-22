#include "qbo_arduqbo/drivers/head_coordinator.hpp"
#include <iostream>
#include <cstdlib>
#include <string>

#define CHECK(x) do { if (!(x)) { std::cerr << __LINE__ << ": " #x "\n"; std::exit(1); } } while (0)
using namespace qboHead;
struct Time {
    static Clock::time_point t;
    static Clock::time_point now() { return t; }
    static void step(int ms) { t+=Ms(ms); }
};
Clock::time_point Time::t{};
struct Driver {
    Status s{};
    int rc=1, read_rc=1, writes=0;
    int readHeadStatus(Sample& out) {
        if (read_rc!=1) return read_rc;
        ++s.accepted; out={s,Time::now()}; return 1;
    }
    int setNose(int color) {
        ++writes; if (rc==1) s.nose=s.manual_nose=color; return rc;
    }
    int setMouth(uint8_t a,uint8_t b,uint8_t c) {
        ++writes;
        if (rc==1) { s.flags&=~EXPIRED; s.manual_mask=s.active_mask=(uint32_t(a)<<16)|(uint32_t(b)<<8)|c; }
        return rc;
    }
    int testNose() { ++writes; if (rc==1) s.flags|=NOSE_TEST; return rc; }
    int testMouth() { ++writes; if (rc==1) s.flags|=MOUTH_TEST; return rc; }
    int setMouthAnimation(bool enable) {
        ++writes;
        if (rc==1) {
            s.flags&=~(MOUTH_TEST|FRESH|EXPIRED|ARMED);
            if (enable) s.flags|=ARMED;
        }
        return rc;
    }
    int setMouthLevel(int level) {
        ++writes; if (rc==1) { s.level=level; s.flags|=FRESH; } return rc;
    }
};
int main() {
    auto d=std::make_shared<Driver>();
    Coordinator<Driver,Time> c(d);
    CHECK(c.nose(2)==STALE && d->writes==0);
    CHECK(c.level(2)==STALE && d->writes==0);
    c.poll(); CHECK(c.view().fresh && std::string(c.view().mode())=="IDLE");
    CHECK(c.nose(8)==INVALID_ARGUMENT && d->writes==0);
    CHECK(c.mouth(1)==INVALID_ARGUMENT && d->writes==0);
    Time::step(1);
    CHECK(c.nose(4)==1 && c.view().nose.acknowledged==4 && c.view().sample.status.nose==0);
    CHECK(c.view().sample.received<c.view().nose.value_ack_at);
    c.poll(); CHECK(c.view().sample.status.nose==4);
    d->rc=NACK; CHECK(c.nose(5)==NACK && c.view().nose.acknowledged==4);
    CHECK(c.view().fresh);
    d->rc=1; CHECK(c.mouth(0xF80000)==1);
    c.poll(); CHECK(c.view().sample.status.active_mask==0xF80000 && std::string(c.view().mode())=="EXPRESSION");
    CHECK(c.test(false)==1 && c.view().mouth.test==TestState::Pending);
    CHECK(c.mouth(0)==BUSY && c.arm(true)==BUSY && c.test(false)==BUSY);
    CHECK(c.nose(2)==1); // independent nose
    c.poll(); CHECK(c.view().mouth.test==TestState::Running && std::string(c.view().mode())=="TEST");
    Time::step(3000); d->s.flags&=~MOUTH_TEST; c.poll(); CHECK(c.view().mouth.test==TestState::Completed);
    CHECK(c.test(true)==1); c.poll(); CHECK(c.view().nose.test==TestState::Running);
    CHECK(c.nose(1)==BUSY);
    Time::step(100); d->s.flags&=~NOSE_TEST; c.poll(); CHECK(c.view().nose.test==TestState::Unconfirmed);
    CHECK(c.test(true)==1); c.poll();
    Time::step(3200); d->s.flags&=~NOSE_TEST; c.poll(); CHECK(c.view().nose.test==TestState::Completed);
    CHECK(c.level(2)==NO_LEASE);
    CHECK(c.arm(true)==1);
    CHECK(c.mouth(0)==BUSY && c.test(false)==BUSY); // before poll
    auto w=d->writes;
    CHECK(c.arm(true)==1 && d->writes==w); // idempotent, no extra write
    CHECK(c.level(5)==INVALID_ARGUMENT);
    Time::step(100); c.poll(); CHECK(c.level(3)==1 && c.view().lease);
    Time::step(200); c.poll(); CHECK(c.arm(true)==1);
    Time::step(51); CHECK(c.level(1)==NO_LEASE);
    CHECK(c.arm(true)==BUSY && c.mouth(0)==BUSY); // no silent re-arm
    d->s.flags=EXPIRED; d->s.manual_mask=d->s.active_mask=0; c.poll();
    CHECK(!c.view().lease && std::string(c.view().mode())=="IDLE");
    CHECK(c.arm(true)==1);
    d->rc=-6; CHECK(c.level(1)==-6 && !c.view().fresh && !c.view().lease);
    d->rc=1; c.poll(); CHECK(c.arm(true)==BUSY);
    CHECK(c.arm(false)==1); c.poll(); CHECK(!c.view().lease);
    CHECK(c.test(false)==1); c.poll(); CHECK(c.arm(false)==1);
    c.poll(); CHECK(c.view().mouth.test==TestState::Interrupted);
    CHECK(c.test(false)==1); c.poll(); d->read_rc=-6; c.poll();
    CHECK(!c.view().fresh && c.view().mouth.test==TestState::Unconfirmed);
    d->read_rc=1; d->s.flags=0; c.poll();
    Time::step(501); CHECK(!c.view().fresh && c.mouth(0)==STALE);
    CHECK(c.arm(false)==1); // stop allowed even stale
    c.poll(); CHECK(c.arm(true)==1); c.poll();
    d->s=Status{}; c.poll(); CHECK(!c.view().lease && c.view().nose.acknowledged==-1);
    CHECK(c.level(1)==NO_LEASE);
    std::cout << "PASS head coordinator: feedback, failures, arbitration, tests, lease, watchdog, reset\n";
}
