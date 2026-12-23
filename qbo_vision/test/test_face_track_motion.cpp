#include "face_track_motion.hpp"
#include <iostream>
#include <limits>
#include <string>

using namespace qbo_vision;
namespace {
int checks=0;
void check(bool good, const char* message) {
    ++checks;
    if (!good) { std::cerr << "FAIL " << message << '\n'; std::exit(1); }
}
bool close(double a,double b,double tolerance=1e-6) {
    return std::abs(a-b)<=tolerance;
}
template<class F> void invalid(F fn, const char* message) {
    bool thrown=false;
    try { fn(); } catch(const std::invalid_argument &) { thrown=true; }
    check(thrown,message);
}
}

int main()
{
    const int64_t t=1000000000;
    TrackMotion m;
    TrackBox raw{200,150,80,100};
    check(!m.valid(),"initial invalid");
    check(m.predict(t).w==0,"no prediction without measurement");
    auto box=m.update(t,raw,640,480);
    check(m.valid() && m.dt()==0,"initialize");
    check(close(box.cx(),raw.cx()) && close(box.cy(),raw.cy()),"initial center");
    check(close(box.w,raw.w) && close(box.h,raw.h),"initial dimensions");
    check(!m.gap(t+500000000),"exact gap boundary");
    check(m.gap(t+500000001),"gap above boundary");
    check(m.predict(t+500000001).w==0,"no stale prediction");
    invalid([&]{m.update(t,raw,640,480);},"duplicate rejected");
    invalid([&]{m.update(t-1,raw,640,480);},"backwards rejected");
    invalid([&]{m.update(t+1,{0,0,-1,100},640,480);},"negative width");
    invalid([&]{m.update(t+1,{620,0,40,50},640,480);},"outside frame");
    invalid([&]{m.update(t+1,{0,std::numeric_limits<double>::quiet_NaN(),40,50},640,480);},"nonfinite");
    check(m.dt()==0,"invalid input unchanged");
    auto b=m.update(t+40000000,{196,145,88,110},640,480);
    check(close(m.dt(),0.04),"dt from timestamp");
    check(close(b.w,82.8) && close(b.h,103.5),"size smoothing nominal");
    TrackMotion fast, slow;
    fast.update(t,raw,640,480);
    slow.update(t,raw,640,480);
    const TrackBox larger{190,140,100,120};
    fast.update(t+20000000,larger,640,480);
    const auto f=fast.update(t+40000000,larger,640,480);
    const auto s=slow.update(t+40000000,larger,640,480);
    check(close(f.w,s.w) && close(f.h,s.h),"size response independent of cadence");
    TrackMotion no_size(0);
    no_size.update(t,raw,640,480);
    check(close(no_size.update(t+40000000,larger,640,480).w,100),"alpha zero bypass");
    TrackMotion full_size(1);
    full_size.update(t,raw,640,480);
    check(close(full_size.update(t+40000000,larger,640,480).w,100),"alpha one bypass");
    TrackMotion jitter;
    double raw_error=0, filtered_error=0;
    for(int i=0;i<200;++i) {
        const double noise=i%2==0?4:-4;
        const auto out=jitter.update(t+40000000LL*i,{200+noise,150,80,100},640,480);
        if(i>10) { raw_error+=noise*noise; filtered_error+=std::pow(out.cx()-240,2); }
    }
    check(filtered_error<0.25*raw_error,"suppresses stationary jitter");
    TrackMotion moving;
    int64_t stamp=t;
    double x=100;
    for(int i=0;i<90;++i) {
        const double dt=i%2==0?0.02:0.06;
        stamp+=static_cast<int64_t>(dt*1e9);
        x+=80*dt;
        const auto out=moving.update(stamp,{x,150,80,100},640,480);
        if(i==89) {
            check(std::abs(out.cx()-(x+40))<3,"follows variable-cadence linear motion");
            const auto p=moving.predict(stamp+40000000);
            check(std::abs(p.cx()-(x+40+3.2))<4,"prediction px/s");
        }
    }
    check(close(moving.dt(),0.06),"irregular dt preserved");
    const auto reset=moving.update(stamp+600000000,raw,640,480);
    check(reset.cx()==raw.cx() && moving.dt()==0,"gap resets old velocity");
    moving.reset();
    check(!moving.valid() && moving.dt()==0,"explicit reset");
    check(close(moving.update(stamp+700000000,raw,640,480).cx(),raw.cx()),"reacquisition no old state");
    TrackMotion edge;
    edge.update(t,raw,640,480);
    const auto e=edge.update(t+40000000,{560,380,80,100},640,480);
    check(e.x>=0 && e.y>=0 && e.x+e.w<=640 && e.y+e.h<=480,"bounded output");
    check(std::abs(e.cx()-600)<=20 && std::abs(e.cy()-430)<=25,"bounded lag");
    TrackCadence cadence;
    check(!cadence.due(t),"unarmed cadence");
    cadence.mark(t);
    check(!cadence.due(t+399999999),"before recheck");
    check(cadence.due(t+400000000),"recheck at period");
    cadence.mark(t+425000000);
    check(!cadence.due(t+800000000),"no modulo frame effect");
    check(cadence.due(t+825000000),"next interval");
    cadence.reset();
    check(!cadence.due(t+999999999),"cadence reset");
    check(close(overlap(raw,raw),1),"identical overlap");
    check(overlap(raw,{400,150,80,100})==0,"nonoverlap");
    check(compatible_recheck(raw,{205,152,80,100}),"compatible recheck");
    check(!compatible_recheck(raw,{400,150,80,100}),"reject unrelated recheck");
    check(!compatible_recheck(raw,{245,150,80,100}),"reject distant center");
    invalid([]{TrackMotion bad(-1);},"invalid alpha");
    invalid([]{TrackMotion bad(0.35,0);},"invalid measurement sigma");
    invalid([]{TrackMotion bad(0.35,4,0);},"invalid acceleration sigma");
    invalid([]{TrackMotion bad(0.35,4,300,0);},"invalid gap");
    invalid([]{TrackCadence bad(0);},"invalid cadence");
    const TrackBox near{205,152,80,100};
    const auto recovery = [&](TrackBox detected, int count=1, bool landmarks=true, double score=0.95) {
        return compatible_recovery(raw,near,detected,count,landmarks,score,0.8);
    };
    check(recovery(near),"same-frame compatible recovery");
    check(!recovery(near,0),"no detection");
    check(!recovery(near,2),"ambiguous detections");
    check(!recovery(near,1,false),"missing landmarks");
    check(!recovery(near,1,true,0.79),"low score");
    check(!recovery(near,1,true,1.01),"invalid score");
    check(!recovery(near,1,true,std::numeric_limits<double>::quiet_NaN()),"nonfinite score");
    check(!recovery({400,150,80,100}),"unrelated target");
    check(!recovery({210,150,30,100}),"small target");
    check(!recovery({175,150,135,100}),"scale change");
    check(!compatible_recovery(raw,{400,150,80,100},near,1,true,0.95,0.8),"prediction incompatible");
    check(!compatible_recovery(raw,{},near,1,true,0.95,0.8),"no prediction");
    RecoveryBudget budget;
    check(!budget.available(0),"no prior frame");
    check(!budget.available(-0.04),"backwards frame");
    check(!budget.available(0.201),"recovery interval exceeded");
    check(budget.available(0.2),"maximum recovery interval");
    budget.recovered();
    check(budget.available(0.04),"one further recovery");
    budget.recovered();
    check(!budget.available(0.04),"consecutive recovery cap");
    budget.reset();
    check(budget.available(0.04),"valid KCF or new session resets budget");
    TrackMotion recovering;
    recovering.update(t,raw,640,480);
    check(close(recovering.elapsed(t+40000000),0.04),"elapsed source interval");
    recovering.update(t+40000000,near,640,480);
    check(close(recovering.dt(),0.04) && recovering.valid(),"recovered measurement keeps filter history");
    recovering.reset();
    check(recovering.elapsed(t+80000000)==0,"reset removes old source stamp");
    std::cout << "PASS track motion: " << checks << " checks\n";
}
