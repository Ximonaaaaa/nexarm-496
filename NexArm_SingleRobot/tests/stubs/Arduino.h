#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cctype>
#include <cstdlib>
#include <string>
#include <vector>
#include <map>
#include <iostream>
#define PROGMEM
#define SERIAL_8N1 1
using std::max;
using std::abs;
using std::isfinite;
extern uint32_t nowMs;
inline uint32_t millis(){return nowMs;}
inline void delay(uint32_t n){nowMs+=n;}
inline void setCpuFrequencyMhz(int){}
inline uint32_t esp_random(){return 4242;}
class String:public std::string{
public:
 using std::string::string;
 using std::string::operator=;
 String():std::string(){}
 String(const std::string&s):std::string(s){}
 explicit String(unsigned long v):std::string(std::to_string(v)){}
 int indexOf(const char *s){auto i=find(s);return i==npos?-1:(int)i;}
 void trim(){erase(0,find_first_not_of(" \t\r\n"));erase(find_last_not_of(" \t\r\n")+1);}
 void toLowerCase(){for(auto&c:*this)c=std::tolower((unsigned char)c);}
};
class HardwareSerial{
public:
 std::string incoming;
 std::vector<uint8_t> packet;
 void begin(int,int=0,int=0,int=0){}
 void setRxBufferSize(int){}
 void setTxBufferSize(int){}
 size_t write(uint8_t* p, size_t n){packet.assign(p,p+n);return n;}
 int available(){return incoming.size();}
 int read(){auto c=incoming.front();incoming.erase(0,1);return (unsigned char)c;}
 void print(const char*){}
 void println(const char*){}
 void printf(const char*,...){}
};
extern HardwareSerial Serial,Serial1;
using esp_event_loop_handle_t=void*;
struct File{};
struct esp_adc_cal_characteristics_t{};
struct IPAddress{String toString(){return "127.0.0.1";}};
enum {WIFI_AP, HTTP_GET, HTTP_POST};
struct FakeWiFi{
 void mode(int){}
 void setSleep(bool){}
 bool softAP(const char*,const char*,int,int,int){return true;}
 IPAddress softAPIP(){return {};}
};
extern FakeWiFi WiFi;
struct WebServer{
 WebServer(int){}
 std::map<std::string,String> fields;
 int status=0,verb=HTTP_GET;
 String result,version;
 String arg(const char* key){return fields[key];}
 int method(){return verb;}
 void sendHeader(const char *k,String v){if(std::string(k)=="X-Revision")version=v;}
 void send(int c,const char*,const String& s){result=s;status=c;}
 void send_P(int c,const char* t,const char*s){send(c,t,s);}
 void on(const char*,void(*)()){}
 void onNotFound(void(*)()){}
 void begin(){}
 void handleClient(){}
};
