#pragma once
#include <stdint.h>

// Wire formats v1 (RC4-B bench) / v2 (V5): 5-byte header + 5 x 7-byte observations, little endian.
// Order: front L/R, rear L/R (0x73/0x72), floor. All distances in mm.
namespace qboSnapshot {
constexpr uint8_t COMMAND = 0x83, VERSION = 2, SIZE = 40, COUNT = 5;
enum State : uint8_t { WAITING, VALID, INVALID, I2C_ERROR, STALE, NO_ECHO, SHORT_READ, DISABLED };
enum Condition : uint8_t { IMU_BAD=1, FLOOR_BAD=2, L_UNKNOWN=4, R_UNKNOWN=8, L_NEAR=16, R_NEAR=32 };
enum Flag : uint8_t { BENCH=1, LCD_PRESENT=2 };
inline uint16_t age(uint32_t now, uint32_t stamp, bool seen) {
  const uint32_t dt=now-stamp;
  return !seen || dt>=65535UL ? 65535U : uint16_t(dt);
}
inline void put16(uint8_t *p, uint16_t v) { p[0]=uint8_t(v); p[1]=uint8_t(v>>8); }
inline uint16_t get16(const uint8_t *p) { return uint16_t(p[0]) | (uint16_t(p[1])<<8); }
inline void record(uint8_t *p, State state, uint8_t status, uint8_t i2c, uint16_t mm, uint16_t ageMs) {
  p[0]=state; p[1]=status; p[2]=i2c; put16(p+3,mm); put16(p+5,ageMs);
}
inline bool validPacket(const uint8_t *p, uint8_t count) {
  if (count!=SIZE || (p[0]!=1 && p[0]!=VERSION) || p[1]>9 || (p[2]&0xc0) || (p[3]&0xfc)) return false;
  if (p[0]==1 && (p[4]!=0 || !(p[3]&BENCH))) return false;
  if (p[0]==VERSION && (p[4]>9 || (p[3]&BENCH))) return false;
  for(uint8_t i=0;i<COUNT;++i) {
    const uint8_t *s=p+5+7*i;
    if(s[0]>(p[0]==1 ? SHORT_READ : DISABLED) || (s[0]==VALID && (get16(s+3)==0 || get16(s+5)==65535))) return false;
    if (p[0]==VERSION) {
      if ((i==2 || i==3) != (s[0]==DISABLED)) return false;
      if (s[0]==DISABLED && (get16(s+3)!=0 || get16(s+5)!=65535)) return false;
    }
  }
  return true;
}
}
