#include "qbo_arduqbo/drivers/sensor_snapshot.hpp"
#include <cassert>
#include <iostream>
int main() {
  using namespace qboSnapshot;
  uint8_t p[SIZE]={1,3,uint8_t(L_NEAR|R_UNKNOWN),BENCH,0};
  for(uint8_t i=0;i<COUNT;++i) record(p+5+7*i,VALID,0,0,uint16_t(100+i*100),50);
  assert(validPacket(p,SIZE));
  assert(!validPacket(p,SIZE-1));
  p[0]=3; assert(!validPacket(p,SIZE)); p[0]=1;
  p[4]=4; assert(!validPacket(p,SIZE)); p[4]=0;
  p[1]=10; assert(!validPacket(p,SIZE)); p[1]=3;
  p[5]=99; assert(!validPacket(p,SIZE));
  record(p+5,VALID,0,0,0,10); assert(!validPacket(p,SIZE));
  record(p+5,VALID,0,0,100,65535); assert(!validPacket(p,SIZE));
  record(p+5,INVALID,4,0,1420,10); assert(validPacket(p,SIZE));
  p[0]=VERSION; p[3]=LCD_PRESENT; p[4]=7;
  assert(!validPacket(p,SIZE)); // rear must explicitly be disabled
  record(p+19,DISABLED,255,255,0,65535);
  record(p+26,DISABLED,255,255,0,65535);
  assert(validPacket(p,SIZE));
  p[3]|=BENCH; assert(!validPacket(p,SIZE)); p[3]=LCD_PRESENT;
  p[4]=10; assert(!validPacket(p,SIZE)); p[4]=7;
  record(p+19,DISABLED,255,255,20,65535); assert(!validPacket(p,SIZE));
  record(p+19,DISABLED,255,255,0,65535); assert(validPacket(p,SIZE));
  assert(age(20,0xfffffff0u,true)==36 && age(100,50,false)==65535);
  assert(age(70000,0,true)==65535);
  std::cout<<"Snapshot v1/v2 tests passed\n";
}
