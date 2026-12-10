#pragma once
#include <cstdint>
#include <cmath>
#include <algorithm>
#include <iostream>
#include <string>
using std::isfinite;
#define DEG_TO_RAD 0.017453292519943295f
#define RAD_TO_DEG 57.29577951308232f
template<class T> T constrain(T x,T a,T b){return std::min(b,std::max(a,x));}
struct SerialMock {
  std::string input;
  void begin(unsigned long) {}
  int available() { return (int)input.size(); }
  int read() { char c = input[0]; input.erase(0,1); return (unsigned char)c; }
  template<class T> void print(T x){std::cout<<x;}
  template<class T> void println(T x){std::cout<<x<<"\n";}
};
extern SerialMock Serial;
inline void delay(unsigned long) {}
inline uint32_t millis() { return 0; }
