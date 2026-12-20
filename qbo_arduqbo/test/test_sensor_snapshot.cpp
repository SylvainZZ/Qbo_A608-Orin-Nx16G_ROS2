#include "qbo_arduqbo/drivers/sensor_snapshot.hpp"
#include <cassert>
#include <iostream>
int main() {
  using namespace qboSnapshot;
  uint8_t p[SIZE]={VERSION,3,uint8_t(L_NEAR|R_UNKNOWN),BENCH,0};
  for(uint8_t i=0;i<COUNT;++i) record(p+5+7*i,VALID,0,0,uint16_t(100+i*100),50);
  assert(validPacket(p,SIZE));
  assert(get16(p+19+3)==300 && get16(p+26+3)==400);
  assert(!validPacket(p,SIZE-1));
  p[0]=2; assert(!validPacket(p,SIZE)); p[0]=VERSION;
  p[1]=10; assert(!validPacket(p,SIZE)); p[1]=3;
  p[5]=99; assert(!validPacket(p,SIZE));
  record(p+5,VALID,0,0,0,10); assert(!validPacket(p,SIZE));
  record(p+5,VALID,0,0,100,65535); assert(!validPacket(p,SIZE));
  record(p+5,INVALID,4,0,1420,10); assert(validPacket(p,SIZE));
  assert(age(20,0xfffffff0u,true)==36 && age(100,50,false)==65535);
  assert(age(70000,0,true)==65535);
  std::cout<<"Snapshot tests passed\n";
}
