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
    // Two consecutive sequences on each output, without recreating the manager.
    // Saved diagnostics remain historical even if state strings match.
    auto d2=std::make_shared<Driver>();
    Coordinator<Driver,Time> repeat(d2);
    repeat.poll();
    for (bool nose_test : {false,true}) {
        auto action=[&]() { auto v=repeat.view(); return nose_test?v.nose:v.mouth; };
        uint64_t previous=0;
        for (int i=0;i<3;++i) {
            const auto prior=action();
            CHECK(prior.test_sequence==previous);
            Time::step(1);
            uint64_t id=0;
            CHECK(repeat.test(nose_test,&id)==1 && id==previous+1);
            CHECK(action().test==TestState::Pending && action().test_sequence==id);
            CHECK(action().accepted_sequence==prior.accepted_sequence+1);
            CHECK(!repeat.view().commandObserved(action()));
            uint64_t denied=99;
            CHECK(repeat.test(nose_test,&denied)==BUSY && denied==0);
            CHECK(action().test_sequence==id && action().test==TestState::Pending);
            CHECK(action().accepted_sequence==prior.accepted_sequence+1);
            repeat.poll();
            CHECK(action().test==TestState::Running && repeat.view().commandObserved(action()));
            if (!nose_test) {
                d2->s.active_mask=0; // zero mask is NOT completion of the test
                CHECK(repeat.mouth(0)==BUSY);
            } else CHECK(repeat.nose(0)==BUSY);
            Time::step(nose_test?3200:3000);
            d2->s.flags&=~(nose_test?NOSE_TEST:MOUTH_TEST);
            repeat.poll();
            CHECK(action().test==TestState::Completed && action().test_sequence==id);
            d2->rc=NACK;
            denied=99;
            CHECK(repeat.test(nose_test,&denied)==NACK && denied==0);
            CHECK(action().test==TestState::Completed && action().test_sequence==id);
            d2->rc=1;
            // Rewriting the same static value still requires a new sample and ACK ID.
            auto last=action().accepted_sequence;
            Time::step(1);
            CHECK((nose_test?repeat.nose(0):repeat.mouth(0))==1);
            CHECK(action().accepted_sequence==last+1 && !repeat.view().commandObserved(action()));
            repeat.poll();
            CHECK(repeat.view().commandObserved(action()));
            previous=id;
        }
    }
    CHECK(repeat.view().nose.test_sequence==3 && repeat.view().mouth.test_sequence==3);
    auto previous_ack=repeat.view().mouth.accepted_sequence;
    d2->s=Status{}; repeat.poll(); // simulated firmware reset; host IDs never rewind
    CHECK(repeat.view().mouth.accepted_sequence==previous_ack);
    CHECK(!repeat.view().commandObserved(repeat.view().mouth));
    CHECK(repeat.view().mouth.test_sequence==3);
    uint64_t new_id=0;
    CHECK(repeat.test(false,&new_id)==1 && new_id==4);
    auto sd=std::make_shared<Driver>();
    Coordinator<Driver,Time> sessions(sd);
    auto ns=[]() { return static_cast<uint64_t>(std::chrono::duration_cast<
        std::chrono::nanoseconds>(Time::now().time_since_epoch()).count()); };
    Time::step(1000); sessions.poll();
    auto id=ns();
    CHECK(sessions.session(0,id,id,0)==1);
    auto writes=sd->writes;
    CHECK(sessions.arm(true)==BUSY && sessions.level(4)==WRONG_SESSION);
    CHECK(sessions.session(0,id,id,0)==WRONG_SESSION);
    CHECK(sessions.session(1,id,id,4)==WRONG_SESSION);
    CHECK(sd->writes==writes);
    Time::step(1);
    CHECK(sessions.session(1,id,ns(),3)==1);
    CHECK(sessions.view().session_id==id && sd->s.level==3);
    sessions.poll();
    Time::step(110);
    writes=sd->writes;
    CHECK(sessions.session(1,id,ns()-110000000ULL,4)==STALE);
    CHECK(sessions.session(1,id-1,ns(),4)==WRONG_SESSION);
    CHECK(sessions.session(2,id-1,ns(),0)==WRONG_SESSION);
    CHECK(sd->writes==writes);
    CHECK(sessions.session(2,id,ns(),0)==1);
    sessions.poll(); CHECK(!sessions.view().lease && !sessions.view().session_id);
    Time::step(1); auto id2=ns();
    CHECK(sessions.session(0,id2,id2,0)==1);
    Time::step(1); writes=sd->writes;
    CHECK(sessions.session(2,id,ns(),0)==WRONG_SESSION);
    CHECK(sessions.session(1,id,ns(),4)==WRONG_SESSION);
    CHECK(sd->writes==writes);
    CHECK(sessions.session(1,id2,ns(),2)==1);
    Time::step(251); sessions.poll();
    CHECK(sessions.session(1,id2,ns(),1)==NO_LEASE);
    CHECK(sessions.session(2,id2,ns(),0)==1);
    sessions.poll();
    // END overtaking an unprocessed BEGIN prevents late arming.
    Time::step(1); auto id3=ns();
    CHECK(sessions.session(2,id3,ns(),0)==WRONG_SESSION);
    CHECK(sessions.session(0,id3,ns(),0)==WRONG_SESSION);
    Time::step(1); auto id4=ns(); Time::step(101);
    CHECK(sessions.session(0,id4,id4,0)==STALE);
    CHECK(sessions.session(0,ns()+1,ns()+1,0)==INVALID_ARGUMENT);
    CHECK(sessions.session(0,ns(),ns(),0)==1);
    CHECK(sessions.arm(false)==1);
    sessions.poll(); CHECK(!sessions.view().session_id);
    // A restart is a new epoch even if the request was just stamped.
    Time::step(1);
    auto old_id=ns();
    Time::step(1);
    Coordinator<Driver,Time> restarted(sd);
    restarted.poll();
    writes=sd->writes;
    CHECK(restarted.session(0,old_id,ns(),0)==WRONG_SESSION);
    CHECK(restarted.session(1,old_id,ns(),4)==WRONG_SESSION);
    CHECK(restarted.session(2,old_id,ns(),0)==WRONG_SESSION);
    CHECK(sd->writes==writes);
    Time::step(1);
    auto late=ns();
    Time::step(101);
    restarted.poll();
    CHECK(restarted.session(0,late,ns(),0)==STALE);
    // Ambiguous arm acknowledgement: retain cleanup ownership, no levels.
    Time::step(1);
    auto ambiguous=ns();
    sd->rc=-6;
    CHECK(restarted.session(0,ambiguous,ns(),0)==-6);
    CHECK(restarted.view().session_id==ambiguous && !restarted.view().lease);
    sd->s.flags|=ARMED; // hardware applied arm but ACK was lost
    sd->rc=1;
    restarted.poll();
    Time::step(1);
    CHECK(restarted.session(1,ambiguous,ns(),3)==NO_LEASE);
    CHECK(restarted.session(2,ambiguous,ns(),0)==1);
    restarted.poll();
    Time::step(1);
    auto recovery=ns();
    CHECK(restarted.session(0,recovery,ns(),0)==1);
    sd->read_rc=-6;
    restarted.poll();
    Time::step(1);
    CHECK(restarted.session(1,recovery,ns(),3)==STALE);
    sd->read_rc=1;
    restarted.poll();
    Time::step(1);
    CHECK(restarted.session(1,recovery,ns(),3)==NO_LEASE);
    CHECK(restarted.session(2,recovery,ns(),0)==1);
    restarted.poll();
    CHECK(!restarted.view().lease && !restarted.view().session_id);
    std::cout << "PASS head coordinator: feedback, failures, arbitration, tests, lease, watchdog, reset\n";
}
