#pragma once
bool expanderWrite(uint8_t reg, uint8_t value);  // Provided by the test file; false = no answer
bool gyroAnswers();                              // Provided by the test file; false = not fitted, or its plug is loose
double gyroDps();                                // Provided by the test file: what it measures, deg/s, positive to the left

// The registers of an MPU-6050 that the sketch uses. It powers up asleep, and then reads 0.
struct GyroStub {
  uint8_t power = 0x40, range = 0;
  int16_t rateZ() {
    double raw = power & 0x40 ? 0 : gyroDps() * 131 / (1 << (range >> 3 & 3));
    return (int16_t)constrain(raw, -32768.0, 32767.0);
  }
};
inline GyroStub mpu;

enum { WIRE1_SCL_PIN = 26, WIRE1_SDA_PIN = 27 };

struct WireStub {
  int address = 0, count = 0, unread = 0;
  uint8_t bytes[2];
  int16_t reply = 0;
  bool running = false;
  long hz = 0;

  // The two lines. A chip cut off in the middle of a reading pulls the data line low for every 0 it still
  // has to send. It goes to the next bit when the clock line falls. A STOP ends it, or the START of the next call.
  std::string unsent;                   // its bits, '0' or '1'. It stays at the last one. Empty = the bus is free
  bool clockLow = false, dataLow = false;  // pulled low by the sketch or the driver
  bool driverHangs = false;             // a call on a held line leaves the driver pulling both lines low until end()
  bool misused = false;                 // the sketch drove a line high (they are level-shifted), or took one the driver still had
  int clocks = 0;                       // times the clock line was pulled low outside a call that worked
  bool dataIsLow() { return dataLow || (!unsent.empty() && unsent[0] == '0'); }
  void pull(int pin, bool low) {
    bool wasLow = dataIsLow();
    if (pin == WIRE1_SCL_PIN) {
      if (low && !clockLow) clocks++;
      if (low && !clockLow && unsent.size() > 1) unsent.erase(0, 1);
      clockLow = low;
    }
    if (pin == WIRE1_SDA_PIN) dataLow = low;
    if (!clockLow && wasLow && !dataIsLow()) unsent.clear();  // the data line rose while the clock was high: a STOP
  }

  void begin() { running = true; hz = 100000; }
  void end() { running = false; pull(WIRE1_SDA_PIN, false); pull(WIRE1_SCL_PIN, false); }
  bool blocked() {
    bool low = dataIsLow();
    if (low && driverHangs) { pull(WIRE1_SCL_PIN, true); pull(WIRE1_SDA_PIN, true); }
    if (running && !low) unsent.clear();
    return !running || low;
  }
  void setClock(long to) { hz = to; }
  void setWireTimeout(unsigned) {}
  void beginTransmission(int to) { address = to; count = 0; }
  void write(uint8_t b) { if (count < 2) bytes[count++] = b; }
  int endTransmission() {
    tick(70);
    if (blocked()) return 4;
    if (address == 0x20) return expanderWrite(bytes[0], bytes[1]) ? 0 : 2;
    if (address != 0x68 || !gyroAnswers()) return 2;
    if (count == 2 && bytes[0] == 0x6B) mpu.power = bytes[1];
    if (count == 2 && bytes[0] == 0x1B) mpu.range = bytes[1];
    return 0;
  }
  int requestFrom(int from, int) {
    tick(90);
    unread = !blocked() && from == 0x68 && gyroAnswers() ? 2 : 0;
    if (unread) reply = bytes[0] == 0x47 ? mpu.rateZ() : 0;
    return unread;
  }
  int read() { return unread ? (uint8_t)(reply >> (8 * --unread)) : -1; }
};
inline WireStub Wire1;

inline void pinMode(int pin, int mode) {
  if (Wire1.running && (pin == WIRE1_SCL_PIN || pin == WIRE1_SDA_PIN)) Wire1.misused = true;
  Wire1.pull(pin, mode == OUTPUT);
}
inline void digitalWrite(int pin, int level) {
  if (level && (pin == WIRE1_SCL_PIN || pin == WIRE1_SDA_PIN)) Wire1.misused = true;
}
inline int digitalRead(int pin) { return pin == WIRE1_SDA_PIN && Wire1.dataIsLow() ? LOW : HIGH; }
