#include "face_identity_state.hpp"
#include <cassert>
#include <iostream>

using namespace qbo_vision;
int main()
{
    IdentityConfirmation state;
    state.configure(3,1200000000);
    const IdentityMatch a{"SyntheticA",.82,.31,true,IdentityDecision::Accepted};
    const IdentityMatch b{"SyntheticB",.71,.19,true,IdentityDecision::Accepted};
    const IdentityMatch low{"",.40,.1,true,IdentityDecision::BelowThreshold};
    const IdentityMatch ambiguous{"",.70,.03,true,IdentityDecision::Ambiguous};
    int64_t stamp=1000000000, steady=1000000000;
    auto next=[&](const IdentityMatch &match) {
        stamp+=400000000; steady+=400000000;
        assert(state.observe(1,2,stamp,steady,match));
    };
    assert(state.state()==IdentityState::NoFace && !state.known());
    assert(!state.observe(1,2,stamp,steady,a));
    assert(!state.begin(1,2) && state.state()==IdentityState::Unknown);
    next(a); assert(state.count()==1 && state.name()=="unknown" && state.score()==0);
    assert(!state.observe(1,2,stamp,steady+1,a));
    assert(!state.observe(1,3,stamp+1,steady+1,a));
    next(a); assert(state.count()==2 && !state.known());
    next(a); assert(state.known() && state.name()==a.name && state.score()==a.score);
    next(b); assert(!state.known() && state.count()==1 && state.name()=="unknown");
    next(b); next(b); assert(state.known() && state.name()==b.name && state.score()==b.score);
    auto b2=b; b2.score=.91; next(b2);
    assert(state.known() && state.score()==.91 && state.count()==3);
    next(ambiguous); assert(!state.known() && state.count()==0);
    next(a); next(low); next(a); next(a);
    assert(!state.known() && state.count()==2);
    next(a); assert(state.known());
    assert(!state.expire(steady+1199999999));
    assert(state.expire(steady+1200000000));
    assert(!state.known() && !state.expire(steady+1300000000));
    steady+=1300000000; stamp+=1300000000;
    next(a); next(a); next(a);
    assert(state.known() && state.begin(1,5));
    assert(state.state()==IdentityState::Unknown && !state.known() && state.count()==0);
    assert(!state.observe(1,2,stamp+1,steady+1,a));
    assert(!state.begin(1,2));
    next(a); next(a); next(a); assert(state.reset());
    assert(!state.reset() && state.state()==IdentityState::NoFace);
    state.begin(1,2);
    next(a); next(a);
    steady+=1200000000;
    next(a); assert(state.count()==1 && !state.known());
    next(a); next(a);
    assert(state.invalidate() && !state.invalidate());
    assert(state.state()==IdentityState::Unknown);
    auto invalid=a; invalid.score=std::numeric_limits<double>::quiet_NaN();
    next(invalid); assert(!state.count());
    invalid=a; invalid.margin=0; next(invalid); assert(!state.count());
    next(a); next(a); next(a);
    assert(state.expire(steady-1) && !state.known());
    bool rejected=false;
    try { state.configure(1,1200000000); } catch (const std::invalid_argument &) { rejected=true; }
    assert(rejected);
    std::cout << "PASS identity confirmation, contradiction, revocation, session and expiry contracts\n";
}
