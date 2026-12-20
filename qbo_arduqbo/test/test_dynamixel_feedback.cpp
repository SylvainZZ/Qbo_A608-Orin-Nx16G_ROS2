#ifdef NDEBUG
#undef NDEBUG
#endif
#include "qbo_arduqbo/controllers/dynamixel_feedback.hpp"
#include <cassert>
#include <cmath>
#include <iostream>

int main() {
    using namespace qboDxl;
    assert(axModel(12) && axModel(18) && !axModel(0));
    assert(positionValid(0) && positionValid(1023) && !positionValid(-1) && !positionValid(1024));
    assert(jointMode(0, 1023) && jointMode(300, 700) && !jointMode(0,0) && !jointMode(700,300));
    assert(!jointMode(-1, 1023) && !jointMode(0,1024));
    assert(speedRadPerSec(0,false) == 0.0 && speedRadPerSec(1024,false) == 0.0);
    const double v = 300.0 * 0.111 * 6.283185307179586 / 60.0;
    assert(std::abs(speedRadPerSec(300,false)-v)<1e-10);
    assert(std::abs(speedRadPerSec(1324,false)+v)<1e-10);
    assert(std::abs(speedRadPerSec(300,true)+v)<1e-10);
    assert(std::abs(speedRadPerSec(1324,true)-v)<1e-10);
    assert(std::isnan(speedRadPerSec(-1,false)) && std::isnan(speedRadPerSec(2048,false)));
    assert(loadPercent(0)==0 && loadPercent(1023)==100 && loadPercent(2047)==100);
    assert(std::isnan(loadPercent(2048)));
    auto health=[](bool read=true, bool mode=true, bool fresh=true, double t=33, double v=9.1,
                   bool torque=false, bool software=false, int limit=800, int error=3) {
        return evaluate(read,mode,fresh,t,v,65,9,12,torque,software,limit,800,error,20);
    };
    assert(health()==Health::Idle);
    assert(health(false)==Health::RegisterFailure);
    assert(health(true,false)==Health::UnsupportedMode);
    assert(health(true,true,false)==Health::Feedback);
    assert(health(true,true,true,66)==Health::Temperature);
    assert(health(true,true,true,33,8.9)==Health::Voltage);
    assert(health(true,true,true,33,12.1)==Health::Voltage);
    assert(health(true,true,true,33,9.0)==Health::Idle);
    assert(health(true,true,true,33,12.0)==Health::Idle);
    assert(health(true,true,true,33,9.1,true,false)==Health::TorqueMismatch);
    assert(health(true,true,true,33,9.1,false,false,900)==Health::LimitMismatch);
    assert(health(true,true,true,33,9.1,false,false,800,99)==Health::Idle);
    assert(health(true,true,true,33,9.1,true,true,800,21)==Health::PositionError);
    assert(health(true,true,true,33,9.1,true,true,800,20)==Health::Ok);
    std::cout << "AX feedback and diagnostics: all checks passed\n";
}
