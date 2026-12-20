#ifdef NDEBUG
#undef NDEBUG
#endif
#include "qbo_arduqbo/controllers/dynamixel_command_guard.hpp"
#include <cassert>
#include <limits>
#include <iostream>
int main() {
    using namespace qboDxl;
    JointLimits l{-1.22,1.22, 5.23598775598/1024,2.0,530,205,818,false};
    CommandPlan p;
    assert(planCommand(0,0.8,l,p) && p.goal==530 && p.speed==68);
    assert(planCommand(99,99,l,p) && p.goal<818 && p.speed*speedUnit<=2.0);
    assert(planCommand(-99,0.001,l,p) && p.goal>=205 && p.speed==1);
    assert(!planCommand(0,0,l,p) && !planCommand(0,-1,l,p));
    assert(!planCommand(NAN,1,l,p) && !planCommand(0,INFINITY,l,p));
    l.invert=true; assert(planCommand(0.2,1,l,p) && p.goal<530);
    l.cw=540; l.ccw=600; assert(planCommand(0,1,l,p) && p.goal==540);
    l.ccw=540; assert(!planCommand(0,1,l,p));
    l.ccw=600; l.radPerTick=0; assert(!planCommand(0,1,l,p));
    std::set<std::string> known{"pan","tilt"};
    assert(validMessage({"pan"},{0},{},known));
    assert(validMessage({"pan","tilt"},{0,0},{0,1},known));
    assert(!validMessage({"pan","pan"},{0,0},{},known));
    assert(!validMessage({"bad"},{0},{},known));
    assert(!validMessage({"pan","tilt"},{0,0},{1},known));
    assert(!validMessage({"pan"},{NAN},{},known));
    assert(!validMessage({"pan"},{0},{-1},known));
    assert(!validMessage({"pan"},{0},{INFINITY},known));
    p={530,68};
    for (int fail=0; fail<=3; ++fail) {
        std::string calls;
        auto result=applyCommand(p,true,[&](int v){calls+='S';assert(v==68);return fail!=1;},
            [&](int v){calls+='G';assert(v==530);return fail!=2;},[&](){calls+='E';return fail!=3;});
        assert(calls==(fail==1?"S":fail==2?"SG":"SGE"));
        assert((result==WriteResult::Ok)==(fail==0));
    }
    std::string calls;
    assert(applyCommand(p,false,[&](int){calls+='S';return true;},[&](int){calls+='G';return true;},[&](){calls+='E';return true;})==WriteResult::Ok && calls=="SG");
    std::cout << "Dynamixel command guard: all checks passed\n";
}
