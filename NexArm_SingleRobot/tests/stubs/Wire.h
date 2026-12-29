#pragma once
#include "Arduino.h"
struct TwoWire {
 bool fail=false;
 std::vector<uint8_t> data;
 void begin(int,int,int){}
 void beginTransmission(int){data.clear();}
 void write(uint8_t v){data.push_back(v);}
 int endTransmission(){return fail?2:0;}
 int requestFrom(int,int){return 0;}
 int available(){return 0;}
 int read(){return 0;}
};
