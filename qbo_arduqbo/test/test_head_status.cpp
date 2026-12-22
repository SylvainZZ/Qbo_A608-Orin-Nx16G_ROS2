#include "qbo_arduqbo/drivers/head_status.hpp"
#include "qbo_arduqbo/drivers/head_frame.hpp"
#include "qbo_arduqbo/drivers/arduqbo_instructions.h"
#include <iostream>
#include <cstdlib>
#include <vector>
using namespace qboHead;
#define CHECK(x) do { if(!(x)){std::cerr<<"line "<<__LINE__<<": "<<#x<<"\n";std::abort();} } while(0)

int main() {
    CHECK(supported(1,2) && supported(1,3));
    CHECK(!supported(0,3) && !supported(1,4) && !supported(1,1));
    std::array<uint8_t,SIZE> raw{};
    raw[0]=1; raw[17]=raw[18]=255;
    Status s;
    CHECK(decode(raw.data(),raw.size(),s));
    CHECK(s.age_ms==65535 && !s.has(ARMED));
    auto bad=raw;
    for (auto i : {0,1,2,3,4,7,10,17,18}) {
        bad=raw; bad[i]= (i==1?32: (i==17||i==18?0:255));
        CHECK(!decode(bad.data(),bad.size(),s));
    }
    CHECK(!decode(raw.data(),18,s));
    CHECK(!decode(nullptr,19,s));
    raw[1]=ARMED|FRESH;
    raw[4]=2; raw[8]=0xfc; raw[9]=0x62;raw[10]=0xe0;
    raw[11]=0x34;raw[12]=0x12;raw[15]=1;raw[17]=42;raw[18]=0;
    CHECK(decode(raw.data(),raw.size(),s));
    CHECK(s.active_mask==0xfc62e0 && s.accepted==0x1234 && s.watchdogs==1 && s.age_ms==42);
    bad=raw;bad[17]=44;bad[18]=1;CHECK(!decode(bad.data(),bad.size(),s)); // age=300
    bad=raw;bad[1]=FRESH;CHECK(!decode(bad.data(),bad.size(),s));
    bad=raw;bad[10]=0;CHECK(!decode(bad.data(),bad.size(),s));
    bad=raw;bad[1]|=MOUTH_TEST;CHECK(!decode(bad.data(),bad.size(),s));
    CHECK(s.active_mask==0xfc62e0); // unchanged on invalid packet
    Cache cache; Sample sample; const auto t=Clock::now();
    CHECK(!cache.get(sample,std::chrono::milliseconds(100),t));
    cache.store(s,t);
    CHECK(cache.get(sample,std::chrono::milliseconds(100),t+std::chrono::milliseconds(100)));
    CHECK(!cache.get(sample,std::chrono::milliseconds(100),t+std::chrono::milliseconds(101)));
    CHECK(!cache.get(sample,std::chrono::milliseconds(100),t-std::chrono::milliseconds(1)));
    cache.invalidate();CHECK(!cache.get(sample,std::chrono::milliseconds(100),t));
    // Wire framing rejects malformed escapes and nested markers; real checksum covered by transport test.
    auto cs=[](const uint8_t*,uint8_t){return uint8_t(0);};
    std::string out;
    const uint8_t ack[]={255,0x56,0,0,254};
    CHECK(decodeFrame(ack,sizeof(ack),out,cs)==1 && out.size()==2);
    const uint8_t nack[]={255,254};
    CHECK(decodeFrame(nack,sizeof(nack),out,cs)==NACK && out.empty());
    const uint8_t invalid[]={255,0x56,1,253,1,0,254};
    CHECK(decodeFrame(invalid,sizeof(invalid),out,cs)<0);
    const uint8_t escape[]={255,0x58,3,253,251,253,252,253,253,0,254};
    CHECK(decodeFrame(escape,sizeof(escape),out,cs)==1 && uint8_t(out[2])==253 && uint8_t(out[4])==255);
    FrameReader reader;
    CHECK(reader.push(0)==FrameResult::Incomplete && reader.size()==0);
    for(auto b:ack) reader.push(b);
    CHECK(reader.size()==5);
    reader.push(255);
    for(std::size_t i=1;i<MAX_HEAD_WIRE;++i) CHECK(reader.push(0)==FrameResult::Incomplete);
    CHECK(reader.push(0)==FrameResult::Overflow);
    reader.push(255);CHECK(reader.push(254)==FrameResult::Complete);
    CHECK(reader.size()==2);
    ComandosSet commands;
    std::vector<dataUnion> data(1), response;
    data[0].b=4;
    CHECK(commands.setMouthLevel.serialize(data,out)==1 && out==std::string("\x56\x01\x04",3));
    CHECK(commands.getHeadStatus.serialize({},out)==1 && out==std::string("\x58\x00",2));
    std::string body("\x58\x13",2); body.append(reinterpret_cast<const char*>(raw.data()),raw.size());
    CHECK(commands.getHeadStatus.deserialize(body,response)==1 && response.size()==SIZE);
    CHECK(commands.getHeadStatus.deserialize(body.substr(0,body.size()-1),response)<0);
    std::cout<<"PASS head status schema, freshness, command contracts and framing\n";
}
