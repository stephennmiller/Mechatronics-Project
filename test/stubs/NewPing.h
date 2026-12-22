#pragma once
unsigned long pingCm(int trigPin, int maxCm);  // Provided by the test file
struct NewPing {
  int trig, maxCm;
  NewPing(int trigPin, int, int maxDistance) : trig(trigPin), maxCm(maxDistance) {}
  unsigned long ping_cm() { return pingCm(trig, maxCm); }
};
