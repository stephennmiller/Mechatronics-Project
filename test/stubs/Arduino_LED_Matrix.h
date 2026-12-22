#pragma once
struct ArduinoLEDMatrix {
  void begin() {}
  template <class T> void renderBitmap(T&, int, int) {}
};
