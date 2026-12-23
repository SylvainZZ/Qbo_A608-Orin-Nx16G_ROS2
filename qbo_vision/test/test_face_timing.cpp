#include "face_timing.hpp"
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
    TimingStats stats;
    check(stats.count==0 && stats.mean_ms()==0 && stats.max_ms==0,"empty stats");
    stats.add(10); stats.add(20); stats.add(5);
    check(stats.count==3,"count");
    check(stats.sum_ms==35,"sum");
    check(std::abs(stats.mean_ms()-35.0/3)<1e-9,"mean");
    check(stats.last_ms==5 && stats.max_ms==20,"last/max");
    stats.add(-1); stats.add(std::numeric_limits<double>::quiet_NaN());
    check(stats.count==3,"invalid timings ignored");
    stats.add(0);
    check(stats.count==4 && stats.last_ms==0,"zero valid");
    TimingStats scoped;
    { ScopedTiming scope(scoped); check(scoped.count==0,"not recorded before destruction"); }
    check(scoped.count==1 && scoped.last_ms>=0,"scope exit");
    try { ScopedTiming scope(scoped); throw 1; } catch(int) {}
    check(scoped.count==2,"exception scope exit");
    GapTiming gaps;
    gaps.observe(1000000000); gaps.observe(1032000000);
    check(gaps.stats.count==1 && gaps.stats.last_ms==32,"gap nanoseconds to ms");
    gaps.observe(1532000000);
    check(gaps.stats.max_ms==500,"long source gap");
    gaps.observe(1532000000);
    check(gaps.stats.count==2,"duplicate ignored");
    gaps.observe(1000000000);
    check(gaps.stats.count==2,"backwards gap ignored");
    gaps.observe(1040000000);
    check(gaps.stats.last_ms==40,"new epoch");
    gaps.reset_reference();
    gaps.observe(3000000000);
    check(gaps.stats.count==3,"reset excludes downtime");
    check(gaps.stats.max_ms==500,"reset preserves accumulated stats");
    gaps.observe(0);
    gaps.observe(3032000000);
    check(gaps.stats.last_ms==32 && gaps.stats.count==4,"invalid timestamp ignored");
    std::cout<<"PASS face timing: "<<checks<<" checks\n";
}
