#include "face_follower_contract.hpp"

#include <iostream>
#include <limits>
#include <stdexcept>

using namespace qbo_vision;
namespace {
int count=0;
void check(bool value,const char* name)
{
    ++count;
    if(!value) throw std::runtime_error(name);
}
constexpr int64_t S=1000000000, M=1000000;
}
int main()
{
    FollowerLease f(.35,.05,.5);
    check(!f.ready(10*S,S),"startup invalid");
    check(!f.acceptable(0,10*S,S),"zero stamp");
    check(!f.acceptable(10*S-351*M,10*S,S),"old stamp");
    check(f.acceptable(10*S-350*M,10*S,S),"age boundary");
    check(!f.acceptable(10*S+51*M,10*S,S),"future stamp");
    check(f.acceptable(10*S+50*M,10*S,S),"future boundary");
    check(!f.acceptable(10*S,0,S),"invalid ROS clock");
    f.commit(10*S,S);
    check(f.ready(10*S,S),"committed");
    check(!f.acceptable(10*S,10*S,S+M),"duplicate");
    check(!f.acceptable(10*S-M,10*S,S+M),"backward");
    check(f.acceptable(10*S+M,10*S+M,S+M),"fresh new");
    check(!f.ready(10*S+351*M,S+M),"source age watchdog");
    check(!f.ready(10*S,S+500*M),"steady watchdog frozen ROS");
    check(!f.ready(10*S,S-M),"steady backward");
    f.invalidate();
    check(!f.ready(10*S,S+M),"explicit invalidate");
    check(!f.acceptable(10*S,10*S,S+M),"invalidate retains watermark");
    check(!f.acceptable(10*S,10*S,S+500*M),"frozen clock duplicate after silence");
    check(f.acceptable(9*S,9*S,S+500*M),"new epoch after silence");
    f.commit(9*S,S+500*M);
    check(f.ready(9*S,S+501*M),"new epoch valid");
    FollowerLease j(.25,.05,.25);
    j.commit(20*S,2*S);
    check(j.ready(20*S+249*M,2*S+249*M),"joint fresh");
    check(!j.ready(20*S,2*S+250*M),"joint silence");
    check(!j.ready(20*S+251*M,2*S+M),"joint aged");
    bool threw=false;
    try { FollowerLease bad(0,.05,.5); (void)bad; } catch(const std::invalid_argument&) { threw=true; }
    check(threw,"reject invalid timing config");

    HeadFeedback h;
    const auto nan=std::numeric_limits<double>::quiet_NaN();
    const auto inf=std::numeric_limits<double>::infinity();
    check(!headFeedback({}, {},h),"empty joint vector");
    check(!headFeedback({"head_pan_joint"},{0.1},h),"partial feedback");
    check(!headFeedback({"head_tilt_joint"},{-0.1},h),"other partial feedback");
    check(!headFeedback({"wheel","other"},{0,0},h),"unrelated feedback");
    check(!headFeedback({"head_pan_joint","head_tilt_joint"},{0},h),"bad shape");
    check(!headFeedback({"head_pan_joint","head_pan_joint","head_tilt_joint"},{0,0,0},h),"duplicate pan");
    check(!headFeedback({"head_pan_joint","head_tilt_joint","head_tilt_joint"},{0,0,0},h),"duplicate tilt");
    check(!headFeedback({"head_pan_joint","head_tilt_joint"},{nan,0},h),"nan feedback");
    check(!headFeedback({"head_pan_joint","head_tilt_joint"},{0,inf},h),"inf feedback");
    check(!headFeedback({"head_pan_joint","head_tilt_joint"},{4,0},h),"implausible angle");
    check(headFeedback({"head_tilt_joint","other","head_pan_joint"},{-.2,12,.3},h),"complete arbitrary order");
    check(h.pan==.3 && h.tilt==-.2,"correct assignment");
    check(!headFeedback({"head_pan_joint"},{1},h) && h.pan==.3,"no partial update");

    FollowerCalibration c{"camera",640,480,462,463,327,233};
    check(c.valid(),"calibration");
    auto bad=c; bad.fx=0; check(!bad.valid(),"zero focal");
    bad=c; bad.fy=nan; check(!bad.valid(),"nan focal");
    bad=c; bad.cx=640; check(!bad.valid(),"principal outside");
    bad=c; bad.frame=""; check(!bad.valid(),"missing frame");
    bad=c; bad.width=0; check(!bad.valid(),"size zero");
    bad=c; bad.fx+=1; check(!bad.same(c),"changed projection");
    check(c.same(c),"same calibration");

    FollowerObservation o{3,1,1,640,480,"camera",350,170,80,100,390,220,1.2};
    check(validObservation(o,c),"tracked geometry");
    auto x=o; x.track=0; check(!validObservation(x,c),"missing track");
    x=o; x.face=0; check(!validObservation(x,c),"missing face");
    x=o; x.state=9; check(!validObservation(x,c),"unknown state");
    x=o; x.state=0; check(!validObservation(x,c),"control event never motion");
    x=o; x.frame="else"; check(!validObservation(x,c),"frame mismatch");
    x=o; x.width=320; check(!validObservation(x,c),"size mismatch");
    x=o; x.distance=0; check(!validObservation(x,c),"distance zero");
    x=o; x.distance=nan; check(!validObservation(x,c),"nan distance");
    x=o; x.x=-1; check(!validObservation(x,c),"negative box");
    x=o; x.w=1000; check(!validObservation(x,c),"oversized box");
    x=o; x.cx=nan; check(!validObservation(x,c),"nan center");
    x=o; x.cy=221; check(!validObservation(x,c),"center inconsistent");
    x=o; x.state=1; check(!validObservation(x,c),"stale geometry in search");
    x=FollowerObservation{1,0,0,640,480,"camera"};
    check(validObservation(x,c),"search no geometry");
    x.state=2; check(validObservation(x,c),"candidate no geometry");
    x.distance=1; check(!validObservation(x,c),"candidate with distance");
    check(!mayScan(0,true) && !mayScan(2,true) && !mayScan(3,true),"scan forbidden states");
    check(!mayScan(1,false),"scan opt in");
    check(mayScan(1,true),"scan search only");

    FollowerTarget target;
    check(!target.active(),"no target");
    check(target.accept(1,1) && target.active(),"first target");
    check(target.accept(1,1),"same target");
    check(!target.accept(1,2),"track change barrier");
    check(target.accept(1,2),"subsequent sample");
    check(!target.accept(2,2),"face change barrier");
    target.clear();
    check(!target.active(),"target reset");
    check(target.accept(1,1),"new acquisition");
    std::cout<<"PASS face follower contract: "<<count<<" checks\n";
}
