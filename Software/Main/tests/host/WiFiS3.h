#pragma once
#include "Arduino.h"
#define WL_AP_LISTENING 7
struct WiFiClient {
 std::string out;
 explicit operator bool() const{return true;}
 bool connected(){return true;}
 int available(){return 0;}
 int read(){return -1;}
 void print(const char* x){out=x;}
 void stop(){}
};
struct WiFiServer {explicit WiFiServer(int){}void begin(){}WiFiClient available(){return WiFiClient();}};
struct WiFiStub {void config(IPAddress){}int beginAP(const char*,const char*){return WL_AP_LISTENING;}int localIP(){return 0;}};
inline WiFiStub WiFi;
