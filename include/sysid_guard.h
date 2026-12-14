#pragma once
#include <stdint.h>
#include <math.h>
// Experimental conservative envelope. Not a certified safety interlock.
inline bool sidHang(float theta) { return isfinite(theta) && fabsf(fabsf(theta)-180.0f)<=20.0f; }
inline bool sidTravel(float p, float v) {
  return isfinite(p) && isfinite(v) && fabsf(p)<=80.0f && fabsf(v)<=350.0f && fabsf(p+0.15f*v)<=100.0f;
}
inline bool sidStepArgs(long u,long ms) { return u>=-700 && u<=700 && u!=0 && ms>=20 && ms<=400; }
inline int sidTog(uint32_t elapsedMs) { return ((elapsedMs/15u)&1u) ? -700 : 700; }