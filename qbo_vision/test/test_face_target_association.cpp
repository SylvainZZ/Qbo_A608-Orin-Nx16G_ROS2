#include "face_target_association.hpp"
#include <iostream>
#include <limits>
#include <cstdlib>

using namespace qbo_vision;
namespace {
int checks=0;
void check(bool good,const char *label) {
    ++checks;
    if(!good) { std::cerr<<"FAIL "<<label<<'\n'; std::exit(1); }
}
}
int main() {
    const FaceCandidate a{{240,170,80,100},0.95};
    const FaceCandidate b{{420,130,120,150},0.99};
    const FaceCandidate near{{244,173,80,100},0.86};
    const FaceCandidate ambiguous{{251,170,80,100},0.99};
    const TrackBox prediction{242,172,80,100};
    check(acquire_target({},640,480).index<0,"empty acquisition");
    check(acquire_target({a},640,480).index==0,"single acquisition");
    check(acquire_target({a},0,480).index<0,"invalid image");
    check(acquire_target({a,b},640,480).index==0,"central target beats marginal larger target");
    const FaceCandidate large{{200,130,160,200},0.99};
    check(acquire_target({a,large},640,480).index==1,"larger central target");
    check(acquire_target({large,a},640,480).index==0,"independent of detector order");
    const FaceCandidate left{{180,190,80,100},0.95}, right{{380,190,80,100},0.95};
    check(acquire_target({right,left},640,480).index==1,"deterministic tie");
    check(acquire_target({left,right},640,480).index==0,"reversed tie");
    check(associate_target({b,near},a.box).index==1,"maintain existing target against larger competitor");
    check(associate_target({near,b},a.box).index==0,"same association after order change");
    check(associate_target({b},a.box).index<0,"unrelated face excluded");
    check(associate_target({},a.box).index<0,"occlusion no measurement");
    check(associate_target({near,ambiguous},a.box).ambiguous,"ambiguous even unequal scores");
    check(associate_target({ambiguous,near},a.box).index<0,"ambiguity not resolved by order");
    check(associate_target({near,b},a.box,&prediction).index==0,"KCF and prediction agree");
    check(associate_target({near},a.box,&b.box).index<0,"prediction disagrees");
    check(associate_target({{{200,150,145,145},0.99}},a.box).index<0,"scale gate");
    check(associate_target({{{240,170,30,100},0.99}},a.box).index<0,"minimum size");
    check(associate_target({{{240,170,80,100},std::numeric_limits<double>::quiet_NaN()}},a.box).index<0,"invalid score");
    check(acquire_target({{{240,170,80,100},2}},640,480).index<0,"out-of-range score");
    check(associate_target({near},{},nullptr).index<0,"invalid reference");
    const int64_t t=1000000000;
    check(consecutive_candidate(t,t+200000000),"candidate interval boundary");
    check(!consecutive_candidate(t,t+200000001),"candidate gap");
    check(!consecutive_candidate(t,t),"duplicate candidate");
    check(!consecutive_candidate(t,t-1),"backwards candidate");
    check(!consecutive_candidate(0,t),"no prior candidate");
    TargetReservation hold;
    check(!hold.pending() && !hold.active(t),"initial no hold");
    hold.reserve(a.box,t);
    check(hold.pending() && hold.active(t),"reserve current box");
    check(associate_target({b},hold.box()).index<0,"hold blocks alternate during occlusion");
    check(associate_target({near,b},hold.box()).index==0,"hold permits compatible return");
    check(associate_target({near,ambiguous},hold.box()).ambiguous,"hold refuses ambiguity");
    check(hold.active(t+599999999),"hold just before expiry");
    check(!hold.active(t+600000000),"hold expires at boundary");
    check(hold.expire(t+600000000) && !hold.pending(),"expire clears anchor");
    check(acquire_target({b},640,480).index==0,"alternate available after expiration");
    check(!hold.expire(t+700000000),"expiration counted once");
    hold.reserve(a.box,t); hold.clear();
    check(!hold.pending(),"stream reset clears reservation");
    hold.reserve(a.box,t);
    check(hold.expire(t-1),"backwards stamp clears reservation");
    TargetReservation off(0); off.reserve(a.box,t);
    check(!off.pending(),"zero duration disables reservation");
    bool threw=false;
    try { TargetReservation bad(-0.1); } catch(const std::invalid_argument &) {threw=true;}
    check(threw,"reject invalid hold");
    threw=false;
    try { TargetReservation bad(3); } catch(const std::invalid_argument &) {threw=true;}
    check(threw,"reject excessive hold");
    std::cout<<"PASS face target association: "<<checks<<" checks\n";
}
