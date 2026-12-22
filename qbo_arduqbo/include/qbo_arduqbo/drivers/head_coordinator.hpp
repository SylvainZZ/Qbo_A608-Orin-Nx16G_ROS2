#pragma once
#include "qbo_arduqbo/drivers/head_status.hpp"
#include <memory>

class QboDuinoDriver;

namespace qboHead {
constexpr int BUSY=-12, STALE=-13, NO_LEASE=-14, WRONG_SESSION=-15;
using Ms=std::chrono::milliseconds;
enum class TestState { None, Pending, Running, Completed, Unconfirmed, Interrupted };
inline const char* testName(TestState s) {
    switch (s) {
    case TestState::Pending: return "PENDING";
    case TestState::Running: return "RUNNING";
    case TestState::Completed: return "COMPLETED";
    case TestState::Unconfirmed: return "UNCONFIRMED";
    case TestState::Interrupted: return "INTERRUPTED";
    default: return "NONE";
    }
}
inline bool testing(TestState s) {
    return s==TestState::Pending || s==TestState::Running;
}
struct Action {
    const char* command="None";
    int code=0;
    int requested=-1, acknowledged=-1;
    Clock::time_point accepted_at{};
    Clock::time_point value_ack_at{};
    unsigned failures=0;
    uint64_t accepted_sequence=0, test_sequence=0;
    bool ack_valid=false;
    TestState test=TestState::None;
    Clock::time_point test_started{};
};
struct View {
    Sample sample{};
    bool fresh=false, lease=false;
    int read_code=0;
    uint64_t session_id=0, session_rejections=0;
    Action nose, mouth;
    bool commandObserved(const Action& action) const {
        return fresh && action.ack_valid && action.accepted_sequence!=0 &&
            sample.received>=action.accepted_at;
    }
    const char* mode() const {
        if (!fresh) return "UNKNOWN";
        if (sample.status.has(MOUTH_TEST)) return "TEST";
        if (sample.status.has(ARMED)) return "SPEAKING";
        return sample.status.active_mask ? "EXPRESSION" : "IDLE";
    }
};
// Exactly one poller and one command arbiter per V3 board.
// No retries or auto-arm; status is a sampled firmware state, not optical feedback.
template<class Driver, class Time=Clock>
class Coordinator {
public:
    explicit Coordinator(std::shared_ptr<Driver> driver): driver_(driver), watermark_(nowNs()) {}
    void poll() {
        std::unique_lock<std::mutex> lock(mu_,std::try_to_lock);
        if (!lock.owns_lock()) return;
        Sample next{};
        view_.read_code=driver_->readHeadStatus(next);
        if (view_.read_code!=1) {
            view_.fresh=false;
            loseLease();
            uncertain(view_.nose); uncertain(view_.mouth);
            return;
        }
        if (seen_ && next.status.accepted<view_.sample.status.accepted) {
            loseLease();
            uncertain(view_.nose); uncertain(view_.mouth);
            view_.nose.acknowledged=view_.mouth.acknowledged=-1;
            view_.nose.ack_valid=view_.mouth.ack_valid=false;
        }
        seen_=true;
        view_.sample=next;
        view_.fresh=true;
        if (!next.status.has(ARMED) || next.status.has(EXPIRED)) {
            loseLease(); await_disarmed_=false; view_.session_id=0;
        }
        updateTest(view_.nose,next.status.has(NOSE_TEST),Ms(3200));
        updateTest(view_.mouth,next.status.has(MOUTH_TEST),Ms(3000));
    }
    View view() const {
        std::lock_guard<std::mutex> lock(mu_);
        View result=view_;
        result.fresh=fresh();
        result.lease=lease();
        return result;
    }
    int nose(int color) {
        std::lock_guard<std::mutex> lock(mu_);
        auto& a=view_.nose; a.requested=color;
        if (color<0 || color>7) return result(a,"color",INVALID_ARGUMENT);
        if (!fresh()) return result(a,"color",STALE);
        if (noseBusy()) return result(a,"color",BUSY);
        int rc=driver_->setNose(color);
        if (rc==1) { a.acknowledged=color; a.value_ack_at=Time::now(); }
        return sent(a,"color",rc);
    }
    int mouth(uint32_t mask) {
        std::lock_guard<std::mutex> lock(mu_);
        auto& a=view_.mouth; a.requested=static_cast<int>(mask);
        if (mask & ~MASK) return result(a,"mask",INVALID_ARGUMENT);
        if (!fresh()) return result(a,"mask",STALE);
        if (mouthBusy()) return result(a,"mask",BUSY);
        int rc=driver_->setMouth(mask>>16,mask>>8,mask);
        if (rc==1) { a.acknowledged=mask; a.value_ack_at=Time::now(); }
        return sent(a,"mask",rc);
    }
    int test(bool nose_test, uint64_t* sequence=nullptr) {
        std::lock_guard<std::mutex> lock(mu_);
        auto& a=nose_test?view_.nose:view_.mouth;
        if (sequence) *sequence=0;
        if (!fresh()) return result(a,"test",STALE);
        if (nose_test?noseBusy():mouthBusy()) return result(a,"test",BUSY);
        auto started=Time::now();
        int rc=nose_test?driver_->testNose():driver_->testMouth();
        if (rc==1) {
            a.test=TestState::Pending;
            a.test_started=started;
            ++a.test_sequence;
            if (sequence) *sequence=a.test_sequence;
        }
        return sent(a,"test",rc);
    }
    int arm(bool enable) {
        std::lock_guard<std::mutex> lock(mu_);
        if (enable && view_.session_id) return BUSY;
        if (!enable) view_.session_id=0; // legacy stop remains an emergency stop
        return armLocked(enable);
    }
    int level(int level) {
        std::lock_guard<std::mutex> lock(mu_);
        if (view_.session_id) return WRONG_SESSION;
        return levelLocked(level);
    }
    // Local monotonic clock, same Jetson boot. Reject delayed BEGIN/LEVEL,
    // duplicates and frames from another session before touching the board.
    int session(unsigned op, uint64_t id, uint64_t stamp, int level) {
        std::lock_guard<std::mutex> lock(mu_);
        const auto now=nowNs();
        auto reject=[&](int rc) { ++view_.session_rejections; return rc; };
        if (!id || id>stamp || stamp>now || op>2 || level<0 || level>4)
            return reject(INVALID_ARGUMENT);
        if (op==2) {
            // A close arriving before BEGIN invalidates that BEGIN too.
            if (id>watermark_) watermark_=id;
            if (id!=view_.session_id) return reject(WRONG_SESSION);
            view_.session_id=0;
            return armLocked(false);
        }
        if (now-stamp>100000000ULL) return reject(STALE);
        if (op==0) {
            if (id<=watermark_) return reject(WRONG_SESSION);
            if (now-id>100000000ULL) return reject(STALE);
            watermark_=id;
            if (view_.session_id || lease() || mouthBusy()) return reject(BUSY);
            int rc=armLocked(true);
            // Keep ownership on an ambiguous arm result, so END can
            // disarm even if the board applied BEGIN but its ACK was lost.
            if (rc==1 || await_disarmed_) { view_.session_id=id; last_stamp_=stamp; }
            return rc;
        }
        if (id!=view_.session_id || stamp<=last_stamp_) return reject(WRONG_SESSION);
        last_stamp_=stamp;
        return levelLocked(level);
    }
private:
    static uint64_t nowNs() {
        return static_cast<uint64_t>(std::chrono::duration_cast<
            std::chrono::nanoseconds>(Time::now().time_since_epoch()).count());
    }
    int armLocked(bool enable) {
        auto& a=view_.mouth;
        if (!enable) {
            loseLease();
            if (testing(a.test)) a.test=TestState::Interrupted;
            return sent(a,"disarm",driver_->setMouthAnimation(false));
        }
        if (!fresh()) return result(a,"arm",STALE);
        if (lease()) return result(a,"arm",1); // does not extend lease
        if (mouthBusy()) return result(a,"arm",BUSY);
        auto started=Time::now();
        await_disarmed_=true;
        int rc=driver_->setMouthAnimation(true);
        if (rc==NACK || rc==INVALID_ARGUMENT) await_disarmed_=false;
        if (rc==1) { view_.lease=true; deadline_=started+Ms(250); }
        return sent(a,"arm",rc);
    }
    int levelLocked(int level) {
        auto& a=view_.mouth;
        if (level<0 || level>4) return result(a,"level",INVALID_ARGUMENT);
        if (!fresh()) { loseLease(); return result(a,"level",STALE); }
        if (!lease()) { loseLease(); return result(a,"level",NO_LEASE); }
        auto started=Time::now();
        int rc=driver_->setMouthLevel(level);
        if (rc==1) deadline_=started+Ms(250);
        else loseLease();
        return sent(a,"level",rc);
    }
public:
    int invalidMouth() {
        std::lock_guard<std::mutex> lock(mu_);
        return result(view_.mouth,"mask",INVALID_ARGUMENT);
    }
private:
    bool fresh() const {
        return view_.fresh && Time::now()>=view_.sample.received &&
            Time::now()-view_.sample.received<=Ms(500);
    }
    bool lease() const { return view_.lease && Time::now()<deadline_; }
    void loseLease() { view_.lease=false; }
    bool noseBusy() const {
        return testing(view_.nose.test) || view_.sample.status.has(NOSE_TEST);
    }
    bool mouthBusy() const {
        // Even after the local deadline, wait for a fresh disarmed sample.
        return await_disarmed_ || view_.lease || testing(view_.mouth.test) ||
            view_.sample.status.has(MOUTH_TEST) || view_.sample.status.has(ARMED);
    }
    static void uncertain(Action& a) {
        if (testing(a.test)) a.test=TestState::Unconfirmed;
    }
    void updateTest(Action& a,bool flag,Ms duration) {
        if (a.test==TestState::Pending && flag) a.test=TestState::Running;
        else if (testing(a.test) && !flag) {
            if (a.test==TestState::Running)
                a.test=view_.sample.received-a.test_started>=duration-Ms(100)?
                    TestState::Completed:TestState::Unconfirmed;
            else if (view_.sample.received-a.test_started>=duration)
                a.test=TestState::Unconfirmed;
        }
    }
    static int result(Action& a,const char* command,int rc) {
        a.command=command; a.code=rc; if (rc!=1) ++a.failures; return rc;
    }
    int sent(Action& a,const char* command,int rc) {
        if (rc==1) {
            a.accepted_at=Time::now();
            ++a.accepted_sequence;
            a.ack_valid=true;
        }
        else {
            // An ambiguous transport failure may have changed the board.
            if (rc!=NACK && rc!=INVALID_ARGUMENT) {
                view_.fresh=false;
                view_.nose.ack_valid=view_.mouth.ack_valid=false;
                loseLease();
                uncertain(view_.nose); uncertain(view_.mouth);
            }
        }
        return result(a,command,rc);
    }
    std::shared_ptr<Driver> driver_;
    mutable std::mutex mu_;
    View view_{};
    bool seen_=false, await_disarmed_=false;
    Clock::time_point deadline_{};
    uint64_t watermark_=0, last_stamp_=0;
};
}
using HeadCoordinator=qboHead::Coordinator<QboDuinoDriver>;
