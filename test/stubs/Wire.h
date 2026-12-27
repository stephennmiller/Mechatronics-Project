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

struct WireStub {
  int address = 0, count = 0, unread = 0;
  uint8_t bytes[2];
  int16_t reply = 0;
  void begin() {}
  void setClock(long) {}
  void setWireTimeout(unsigned) {}
  void beginTransmission(int to) { address = to; count = 0; }
  void write(uint8_t b) { if (count < 2) bytes[count++] = b; }
  int endTransmission() {
    tick(70);
    if (address == 0x20) return expanderWrite(bytes[0], bytes[1]) ? 0 : 2;
    if (address != 0x68 || !gyroAnswers()) return 2;
    if (count == 2 && bytes[0] == 0x6B) mpu.power = bytes[1];
    if (count == 2 && bytes[0] == 0x1B) mpu.range = bytes[1];
    return 0;
  }
  int requestFrom(int from, int) {
    tick(90);
    unread = from == 0x68 && gyroAnswers() ? 2 : 0;
    if (unread) reply = bytes[0] == 0x47 ? mpu.rateZ() : 0;
    return unread;
  }
  int read() { return unread ? (uint8_t)(reply >> (8 * --unread)) : -1; }
};
inline WireStub Wire1;
