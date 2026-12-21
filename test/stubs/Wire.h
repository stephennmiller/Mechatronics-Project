#pragma once
void expanderWrite(uint8_t reg, uint8_t value);  // Provided by the test file
struct WireStub {
  uint8_t bytes[2];
  int count = 0;
  void begin() {}
  void setClock(long) {}
  void beginTransmission(int) { count = 0; }
  void write(uint8_t b) { if (count < 2) bytes[count++] = b; }
  int endTransmission() { tick(70); expanderWrite(bytes[0], bytes[1]); return 0; }
};
inline WireStub Wire1;
