#include "face_head_motion.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace qbo_vision;
namespace {
int count=0;
void check(bool v,const char* name) { ++count; if(!v) throw std::runtime_error(name); }
bool near(double a,double b,double tol=1e-8) { return std::abs(a-b)<tol; }
constexpr int64_t S=1000000000, M=1000000;
}
int main()
{
    AxisMotionConfig c;
    check(c.valid(),"default axis config");
    auto bad=c; bad.exit=bad.enter; check(!bad.valid(),"hysteresis order");
    bad=c; bad.max_speed=.01; check(!bad.valid(),"speed bounds");
    bad=c; bad.min_position=bad.max_position; check(!bad.valid(),"position bounds");
    bad=c; bad.kd=std::numeric_limits<double>::quiet_NaN(); check(!bad.valid(),"finite gains");
    bool threw=false;
    bad=c; bad.min_speed=.08;
    try { HeadMotion x(bad,c,30,.20); (void)x; } catch(const std::invalid_argument&) { threw=true; }
    check(threw,"minimum speed compatible with first ramp");
    threw=false;
    try { HeadMotion x(c,c,15,.05); (void)x; } catch(const std::invalid_argument&) { threw=true; }
    check(threw,"gap less than command period");
    check(near(opticalError(327,327,462,true),0),"optical center not image center");
    check(opticalError(400,327,462,true)<0,"pan sign preserved");
    check(opticalError(300,233,463,false)>0,"tilt sign preserved");
    check(near(opticalError(400,327,462,true),-std::atan2(73.,462.)),"angular projection");

    c.kd=0;
    AxisMotion axis(c);
    auto r=axis.step(.035,0,.07,.07);
    check(r.action==MotionAction::None,"inside entry band");
    r=axis.step(.05,0,.07,.07);
    check(r.action==MotionAction::Move && near(r.position,.05) && near(r.speed,.084),"initial ramp");
    r=axis.step(.035,0,.07,.07);
    check(r.action==MotionAction::Move && near(r.speed,.063),"hysteresis active");
    r=axis.step(.025,0,.07,.07);
    check(r.action==MotionAction::Hold && r.reason==MotionReason::Centered,"exit hold");
    r=axis.step(.035,0,.07,.07);
    check(r.action==MotionAction::None,"no rearm jitter");
    r=axis.step(.024,0,.07,.07);
    check(r.action==MotionAction::None,"center hold one shot");

    r=axis.step(.5,0,.07,.07);
    check(r.action==MotionAction::Move && near(r.speed,.084),"restart ramp");
    r=axis.step(.5,0,.1,.1);
    check(r.action==MotionAction::Move && near(r.speed,.204),"actual command dt acceleration");
    r=axis.step(.5,0,.1,.1);
    check(near(r.speed,.324),"acceleration step");
    r=axis.step(.10,0,.07,.07);
    check(r.action==MotionAction::Move && near(r.speed,.198),"bounded deceleration");
    r=axis.step(-.2,0,.07,.07);
    check(r.action==MotionAction::Hold && r.reason==MotionReason::Reversal,"hold before reversal");
    r=axis.step(-.2,0,.07,.07);
    check(r.action==MotionAction::Move && r.position<0 && near(r.speed,.084),"reversal ramps from rest");
    axis.reset();
    r=axis.step(.5,1.20,.07,.07);
    check(r.action==MotionAction::Move && near(r.position,1.22),"position bound");
    r=axis.step(.5,1.22,.07,.07);
    check(r.action==MotionAction::Hold && r.reason==MotionReason::Limit,"at limit releases prior goal");
    r=axis.step(.5,1.22,.07,.07);
    check(r.action==MotionAction::None,"no repeated limit command");
    r=axis.step(-.5,1.22,.07,.07);
    check(r.action==MotionAction::Move && r.position<1.22,"inward command allowed");
    axis.reset();
    check(near(boundedHeadPosition(1.225,c),1.22),"upper hold clamped");
    check(near(boundedHeadPosition(-1.225,c),-1.22),"lower hold clamped");
    check(near(boundedHeadPosition(.25,c),.25),"inside hold unchanged");
    check(!headFeedbackOutsideTolerance(1.225,c),"small encoder discrepancy permitted");
    check(headFeedbackOutsideTolerance(1.24,c),"large discrepancy flagged");
    r=axis.step(.2,1.225,.07,.07);
    check(r.action==MotionAction::None && r.reason==MotionReason::Limit,"near outside no outward command");
    r=axis.step(-.2,1.225,.07,.07);
    check(r.action==MotionAction::Move && r.position<1.22,"near outside inward movement");
    r=axis.step(-.2,1.4,.07,.07);
    check(r.action==MotionAction::Hold && r.reason==MotionReason::Limit && near(r.position,1.22),"far outside releases owned goal at boundary");
    r=axis.step(-.2,1.4,.07,.07);
    check(r.action==MotionAction::None,"far outside no autonomous correction");
    axis.reset();
    for(int i=0;i<20;++i) r=axis.step(1,0,.07,.07);
    check(r.action==MotionAction::Move && near(r.speed,c.max_speed),"saturation bound");
    r=axis.step(.1,1.21,.07,.07);
    check(r.action==MotionAction::Hold && r.reason==MotionReason::Brake,"shortened stopping distance holds");
    r=axis.step(.3,0,.07,.07);
    check(r.action==MotionAction::Move && near(r.speed,.084),"brake resets ramp");
    r=axis.step(.3,0,.3,.07);
    check(r.action==MotionAction::Hold && r.reason==MotionReason::TimingGap,"axis gap hold");
    r=axis.step(.3,0,.3,.07);
    check(r.action==MotionAction::None,"axis gap no repeat");
    r=axis.step(std::numeric_limits<double>::infinity(),0,.07,.07);
    check(r.action==MotionAction::None,"nonfinite no command");

    // Time-normalized, filtered derivative; compare same change with different dt.
    auto pd=c; pd.kp=1.; pd.kd=.08; pd.acceleration=10.; pd.deceleration=10.;
    AxisMotion fast(pd),slow(pd);
    fast.step(.1,0,.07,.07); slow.step(.1,0,.07,.07);
    auto a=fast.step(.2,0,.04,.07);
    auto b=slow.step(.2,0,.10,.07);
    check(a.action==MotionAction::Move && b.action==MotionAction::Move && a.speed>b.speed,"source dt derivative");
    check(near(a.speed,.25),"filtered derivative formula");
    check(near(b.speed,.2+.08*.1/.22),"slower derivative formula");
    auto pi=c; pi.kp=1.; pi.ki=.5; pi.integral_limit=.05; pi.acceleration=10;
    AxisMotion integ(pi);
    for(int i=0;i<20;++i) r=integ.step(.1,0,.07,.07);
    check(near(r.speed,.125),"bounded optional integral");
    integ.release(MotionReason::Centered,0);
    r=integ.step(.1,0,.07,.07);
    check(near(r.speed,.1035),"integral reset");

    AxisMotionConfig tilt=c; tilt.min_position=-.5; tilt.max_position=.3;
    HeadMotion head(c,tilt,15,.20);
    check(near(head.panPosition(1.225),1.22) && near(head.tiltPosition(-.505),-.5),
          "two axis hold uses configured limits");
    check(head.tiltOutsideTolerance(-.68) && !head.tiltOutsideTolerance(-.505),
          "tilt outside tolerance");
    auto h=head.update(10*S,S,.3,.3,0,0);
    check(h.due && !h.gap && h.pan.action==MotionAction::Move && h.tilt.action==MotionAction::Move,"first two axis tick");
    check(!head.update(10*S+32*M,S+32*M,.3,.3,0,0).due,"rate gate first interval");
    check(!head.update(10*S+64*M,S+64*M,.3,.3,0,0).due,"rate gate second interval");
    h=head.update(10*S+96*M,S+96*M,.0,.3,0,0);
    check(h.due && near(h.source_dt,.096) && near(h.command_dt,.096),"source and monotonic dt");
    check(h.pan.action==MotionAction::Hold && h.tilt.action==MotionAction::Move,"independent axis hold and move");
    h=head.update(10*S+170*M,S+170*M,0,.3,0,.29);
    check(h.pan.action==MotionAction::None && near(h.tilt.position,.3),"no repeated centered hold and bounded tilt");
    h=head.update(10*S+450*M,S+450*M,.3,.3,0,0);
    check(h.gap && h.pan.action==MotionAction::None,"long accepted gap barrier");
    h=head.update(10*S+520*M,S+520*M,.3,.3,0,0);
    check(h.due && !h.gap && h.pan.action==MotionAction::Move && near(h.pan.speed,.084),"fresh sample starts after gap");
    h=head.update(10*S+520*M,S+600*M,.3,.3,0,0);
    check(h.gap && h.pan.action==MotionAction::Hold,"duplicate at due tick holds");
    head.reset();
    h=head.update(11*S,2*S,.3,.3,0,0);
    check(h.due && near(h.pan.speed,.0800000004,1e-7),"new session no inherited velocity");
    // Deliberately idealized position-servo model, not mechanical dynamics:
    // each 32 ms it approaches the last setpoint at the commanded speed.
    // This checks the command law and absence of repeated holds at equilibrium.
    AxisMotionConfig nominal;
    AxisMotionConfig nominal_tilt=nominal;
    nominal_tilt.min_position=-.5; nominal_tilt.max_position=.3;
    HeadMotion simulated(nominal,nominal_tilt,15,.20);
    double p=0,t=0,goal_p=0,goal_t=0,speed_p=0,speed_t=0,max_p=0,max_t=0;
    int moves=0,holds=0,last_motion_tick=-1;
    const auto plant=[](double position,double goal,double speed) {
        return position+std::clamp(goal-position,-speed*.032,speed*.032);
    };
    for(int tick=0;tick<160;++tick) {
        p=plant(p,goal_p,speed_p); t=plant(t,goal_t,speed_t);
        const auto step=simulated.update(20*S+tick*32*M,3*S+tick*32*M,.5-p,-.25-t,p,t);
        if(!step.due) continue;
        const auto drive=[&](const AxisMotionStep& a,double measured,double& goal,double& speed,double& max) {
            if(a.action==MotionAction::Move) {
                goal=a.position; speed=a.speed; max=std::max(max,speed);
                ++moves; last_motion_tick=tick;
            } else if(a.action==MotionAction::Hold) {
                goal=measured; speed=.2; ++holds;
            }
        };
        drive(step.pan,p,goal_p,speed_p,max_p);
        drive(step.tilt,t,goal_t,speed_t,max_t);
    }
    check(std::abs(.5-p)<=nominal.enter && std::abs(-.25-t)<=nominal.enter,"idealized plant converges");
    check(p<=.5 && t>=-.25,"idealized plant no overshoot");
    check(max_p<=nominal.max_speed && max_t<=nominal_tilt.max_speed,"idealized speed envelope");
    check(holds==2 && last_motion_tick<120,"idealized centered hold no chatter");

    // 2B.4B: candidate remains opt-in. Time between actual observations
    // and time between rate-limited command ticks are distinct.
    auto fluid=c; fluid.fluidity=true;
    fluid.kp=1.2; fluid.acceleration=.6; fluid.deceleration=1.; fluid.max_speed=.3;
    HeadMotion smooth(fluid,fluid,15,.20,true);
    h=smooth.update(30*S,4*S,.3,.3,0,0);
    check(h.pan.action==MotionAction::Move && near(h.pan.speed,.04,1e-7),"candidate unchanged initial ramp");
    check(!smooth.update(30*S+60*M,4*S+60*M,.3,.3,0,0).due,"candidate remembers throttled sample");
    h=smooth.update(30*S+220*M,4*S+220*M,.3,.3,0,0);
    check(h.due && !h.gap && h.timing_rebased,"continuous frames despite long control interval");
    check(h.pan.action==MotionAction::Move && h.tilt.action==MotionAction::Move &&
          near(h.pan.speed,.08,1e-7) && near(h.ramp_dt,1./15,1e-7),"rebase preserves motion without catch-up");
    h=smooth.update(30*S+300*M,4*S+300*M,.3,.3,0,0);
    check(!h.gap && !h.timing_rebased && near(h.pan.speed,.128,1e-7),"normal cadence restores actual ramp dt");
    h=smooth.update(30*S+510*M,4*S+510*M,.3,.3,0,0);
    check(h.gap && h.pan.action==MotionAction::Hold && h.tilt.action==MotionAction::Hold,"real gap still holds both");
    h=smooth.update(30*S+590*M,4*S+590*M,.3,.3,0,0);
    check(h.pan.action==MotionAction::Move && near(h.pan.speed,.048),"fresh sample restarts after real gap");
    h=smooth.update(30*S+581*M,4*S+600*M,.3,.3,0,0);
    check(h.gap && h.pan.action==MotionAction::Hold,"nonmonotonic input holds even inside rate gate");
    smooth.reset();
    smooth.update(40*S,5*S,.3,.3,0,0);
    h=smooth.update(40*S+210*M,5*S+40*M,.3,.3,0,0);
    check(h.gap && h.pan.action==MotionAction::Hold,"source discontinuity not masked by arrival cadence");
    smooth.reset();
    smooth.update(40*S,5*S,.3,.3,0,0);
    h=smooth.update(40*S+40*M,5*S+210*M,.3,.3,0,0);
    check(h.gap && h.pan.action==MotionAction::Hold,"arrival discontinuity not masked by source cadence");

    AxisMotion stable(fluid);
    r=stable.step(.065,0,.07,.07);
    r=stable.step(.068,0,.07,.07);
    check(r.goal_stabilized && near(r.position,.065),"outward sub-tick jitter retains safe closer goal");
    r=stable.step(.062,0,.07,.07);
    check(!r.goal_stabilized && near(r.position,.062),"closer goal not delayed");
    r=stable.step(.085,0,.07,.07);
    check(!r.goal_stabilized && near(r.position,.085),"meaningful movement responds immediately");
    r=stable.step(-.085,0,.07,.07);
    check(r.action==MotionAction::Hold && r.reason==MotionReason::Reversal,"candidate reversal remains hold");
    r=stable.step(-.085,0,.07,.07);
    check(r.action==MotionAction::Move && r.position<0,"candidate reversal resumes next fresh step");
    r=stable.step(-.02,0,.07,.07);
    check(r.action==MotionAction::Hold && r.reason==MotionReason::Centered,"candidate centering remains hold");

    auto noise=fluid; noise.kd=1.; noise.acceleration=10.; noise.deceleration=10.;
    AxisMotion damped(noise);
    damped.step(.15,0,.07,.07);
    r=damped.step(.045,0,.07,.07);
    check(r.action==MotionAction::Move && r.derivative_limited && near(r.speed,.04),"negative derivative alone cannot stop approach");
    r=damped.step(.06,0,.07,.07,true);
    check(r.action==MotionAction::Move && !r.derivative_limited && near(r.speed,.072),"rebase clears derivative without suppressing new error");
    r=damped.step(.3,noise.max_position,.07,.07);
    check(r.action==MotionAction::Hold && r.reason==MotionReason::Limit,"candidate limit remains authoritative");
    smooth.reset();
    smooth.update(50*S,6*S,.3,.3,0,0);
    h=smooth.update(50*S+160*M,6*S+160*M,-.3,0,0,0);
    check(h.timing_rebased && h.pan.reason==MotionReason::Reversal && h.tilt.reason==MotionReason::Centered &&
          h.pan.action==MotionAction::Hold && h.tilt.action==MotionAction::Hold,"rebase never overrides reversal or centering");

    std::cout<<"Idealized plant: pan/tilt final error rad "<<.5-p<<"/"<<-.25-t
             <<", max speeds "<<max_p<<"/"<<max_t<<", move axes "<<moves
             <<", holds "<<holds<<", last move s "<<last_motion_tick*.032<<"\n";
    std::cout<<"PASS face head motion: "<<count<<" checks\n";
}
