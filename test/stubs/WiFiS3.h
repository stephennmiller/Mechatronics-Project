#pragma once
#include <string>
enum { WL_AP_LISTENING = 7, WL_AP_FAILED = 9 };

inline int wifiCalls = 0;             // Calls that would talk to the radio
inline bool wifiWorks = true;         // The access point can start
inline bool wifiVisitor = false;      // A phone is connected
inline bool wifiVisitorLeft = false;  // ... and has gone again: sends fail
inline std::string wifiRequest, wifiSent;

struct WiFiStub {
  int beginAP(const char*) { wifiCalls++; return wifiWorks ? WL_AP_LISTENING : WL_AP_FAILED; }
};
inline WiFiStub WiFi;

struct WiFiClient {
  bool live = false;
  operator bool() { return live; }
  int available() { return (int)wifiRequest.size(); }
  int read() {
    if (wifiRequest.empty()) return -1;
    int c = (uint8_t)wifiRequest[0];
    wifiRequest.erase(0, 1);
    return c;
  }
  size_t write(const uint8_t* data, size_t size) {
    wifiCalls++;
    if (wifiVisitorLeft) return 0;
    wifiSent.append((const char*)data, size);
    return size;
  }
  void stop() { wifiVisitor = false; }
};

struct WiFiServer {
  WiFiServer(int) {}
  void begin() { wifiCalls++; }
  WiFiClient available() { wifiCalls++; WiFiClient c; c.live = wifiVisitor; return c; }
};
