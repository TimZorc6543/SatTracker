#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <string>
#include <deque>
using std::max;
using std::min;
#define HIGH 1
#define LOW_PIN 0
// Arduino LOW is a macro; the real sketch must not declare another LOW identifier.
#define LOW 0
#define OUTPUT 1
#define A0 14
inline uint32_t fake_ms=1000;
inline int pins[32]{};
inline uint32_t millis(){return fake_ms;}
inline void delay(uint32_t n){fake_ms+=n;}
inline void delayMicroseconds(unsigned){}
inline void noInterrupts(){}
inline void interrupts(){}
inline void digitalWrite(int p,int v){pins[p]=v;}
inline void pinMode(int,int){}
inline void analogReadResolution(int){}
inline int analogRead(int){return 12800;}
inline void tone(int,int){}
inline void noTone(int){}
struct SerialStub{
  std::deque<int> bytes;
  void begin(int){}
  int available(){return bytes.size();}
  int read(){if(bytes.empty())return -1;int b=bytes.front();bytes.pop_front();return b;}
  void write(uint8_t*,size_t){}
  template<typename T>void println(T){}
};
inline SerialStub Serial,Serial1;
struct IPAddress {IPAddress(int,int,int,int){}};
