// Stand-ins for the Arduino calls MazeRobot.ino makes, so it runs on a computer.
// Time is virtual: it only moves when the sketch does something that takes time.
// shortcut: long is 64-bit here, so millis() rollover is not exercised; test that on the board.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#define PI 3.1415926535897932
#define HIGH 1
#define LOW 0
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
enum { OUTPUT = 1, INPUT_PULLUP = 2, RISING = 3 };
enum { A0 = 14, A1, A2, A3, A4, A5 };
enum { AR_DEFAULT, AR_INTERNAL };

// Provided by the test file
void tick(unsigned long us);
unsigned long nowUs();
int analogRead(int pin);
void analogReference(int ref);
void analogWrite(int pin, int value);
void attachInterrupt(int pin, void (*isr)(), int mode);

inline unsigned long micros() { tick(1); return nowUs(); }
inline unsigned long millis() { return micros() / 1000; }
inline void delay(unsigned long ms) { tick(ms * 1000); }
inline void delayMicroseconds(unsigned int us) { tick(us); }
void pinMode(int pin, int mode);       // These three work on the Qwiic lines only, see Wire.h
void digitalWrite(int pin, int level);
int digitalRead(int pin);
inline int digitalPinToInterrupt(int pin) { return pin; }
inline void noInterrupts() {}
inline void interrupts() {}
inline long random(long n) { return rand() % n; }
inline void randomSeed(unsigned long seed) { srand((unsigned)seed); }

// Serial output is shown only when the SERIAL environment variable is set
inline unsigned long serialPrints = 0;  // On the board every character holds up the loop
inline std::string serialText;           // Every text printed so far
struct SerialStub {
  bool on = getenv("SERIAL") != nullptr;
  void begin(long) {}
  void print(const char* s) { serialPrints++; serialText += s; if (on) fputs(s, stdout); }
  void print(int v) { serialPrints++; if (on) printf("%d", v); }
  void print(double v, int digits = 2) { serialPrints++; if (on) printf("%.*f", digits, v); }
  template <class T> void println(T v) { print(v); print("\n"); }
};
inline SerialStub Serial;
