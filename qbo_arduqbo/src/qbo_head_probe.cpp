// Standalone bench using the production C++ serial driver, no ROS nodes.
#include "qbo_arduqbo/drivers/qboduino_driver.h"
#include <chrono>
#include <iomanip>
#include <stdexcept>
#include <thread>

using namespace qboHead;
static void check(bool ok,const char* message) {
    if (!ok) throw std::runtime_error(message);
}
static Sample read_status(QboDuinoDriver& driver) {
    Sample sample;
    const int rc=driver.readHeadStatus(sample);
    if(rc!=1) throw std::runtime_error("GET_HEAD_STATUS returned "+std::to_string(rc));
    return sample;
}
static void print(const Sample& s) {
    const auto& x=s.status;
    std::cout<<"flags="<<int(x.flags)<<" nose="<<int(x.nose)
             <<" level="<<int(x.level)<<" manual_mask=0x"<<std::hex<<x.manual_mask
             <<" active_mask=0x"<<x.active_mask<<std::dec
             <<" accepted="<<x.accepted<<" rejected="<<x.rejected
             <<" watchdogs="<<x.watchdogs<<" level_age_ms="<<x.age_ms<<"\n";
}
struct Cleanup {
    QboDuinoDriver& driver;
    bool enabled=false;
    ~Cleanup() {
        if (enabled) {
            driver.setMouthAnimation(false);
            driver.setMouth(0,0,0);
            driver.setNose(0);
        }
    }
};
int main(int argc,char** argv) {
    if(argc>3 || (argc==3 && std::string(argv[2])!="--exercise")) {
        std::cerr<<"Usage: qbo_head_probe [port] [--exercise]\n";return 2;
    }
    try {
        QboDuinoDriver driver("",500000,argc>1?argv[1]:"/dev/ttyQboard2",115200,1.,3.);
        int id=-1,version=-1;
        check(driver.getVersion("head",id,version)==1 && supported(id,version),"Invalid QBoard2 identity");
        std::cout<<"QBoard2 ID="<<id<<" Version="<<version<<"\n";
        if (!digital(version)) {
            check(argc!=3,"Digital exercise requires V3");
            std::cout<<"V2: digital status/level unavailable; no visual command sent\n";
            return 0;
        }
        auto s=read_status(driver); print(s);
        Sample cached;
        check(driver.cachedHeadStatus(cached,std::chrono::milliseconds(1000)),"Missing cache");
        if(argc!=3) return 0;
        Cleanup cleanup{driver,true};
        check(driver.setMouthAnimation(false)==1,"Disarm failed");
        check(!driver.cachedHeadStatus(cached,std::chrono::milliseconds(1000)),"Cache not invalidated by write");
        check(driver.setMouth(0xf8,0,0)==1,"Mouth failed");
        check(read_status(driver).status.active_mask==0xf80000,"Mask mismatch");
        check(driver.setNose(1)==1,"Nose failed");
        check(read_status(driver).status.nose==1,"Nose mismatch");
        check(driver.setMouthLevel(5)==INVALID_ARGUMENT,"Invalid level not refused locally");
        int16_t ambient=123;uint8_t dir=42;uint16_t a=1,b=2,c=3;
        check(driver.getMicReport(ambient,dir,a,b,c)==UNSUPPORTED && ambient==123 && dir==42 && a==1 && b==2 && c==3,"Legacy mic gate failed");
        check(driver.setMouthLevel(1)==NACK,"Disarmed level NACK not recognized");
        check(driver.setMouthAnimation(true)==1,"Arm failed");
        for (int i=0;i<30;++i) {
            auto t=Clock::now();
            check(driver.setMouthLevel(uint8_t(i%5))==1,"Level failed");
            const auto v=read_status(driver).status;
            check(v.has(ARMED) && v.has(FRESH) && v.level==i%5,"Level feedback mismatch");
            std::this_thread::sleep_until(t+std::chrono::milliseconds(40));
        }
        auto prior=read_status(driver).status.watchdogs;
        std::this_thread::sleep_for(std::chrono::milliseconds(380));
        auto after=read_status(driver).status;
        check(after.has(EXPIRED) && !after.has(ARMED) && !after.active_mask &&
              after.watchdogs==(prior==65535?65535:prior+1),"Watchdog mismatch");
        check(driver.testMouth()==1 && driver.testNose()==1,"Async tests failed to start");
        auto during=read_status(driver).status;
        check(during.has(MOUTH_TEST)&&during.has(NOSE_TEST),"Async flags missing");
        std::this_thread::sleep_for(std::chrono::milliseconds(3300));
        s=read_status(driver);
        check(!s.status.has(MOUTH_TEST)&&!s.status.has(NOSE_TEST),"Test still active");
        print(s);
        std::cout<<"PASS C++ QBoard2 V3: status, cache, mask, nose, NACK, animation, watchdog, asynchronous tests\n";
    } catch (const std::exception& e) {std::cerr<<"FAIL: "<<e.what()<<"\n";return 1;}
}
