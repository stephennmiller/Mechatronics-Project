/* Runs the place network on a bare UNO R4 WiFi: nothing but the USB cable is needed.
   It feeds the network recorded simulator readings, compares each answer with the one
   ml/train.py worked out, and measures the time. It drives no pins. From the repo's folder:

   arduino-cli compile --upload -p <port> --fqbn arduino:renesas_uno:unor4wifi \
     --build-property "compiler.cpp.extra_flags=\"-I$PWD/MazeRobot\"" ml/BoardCheck
   arduino-cli monitor -p <port> -c baudrate=115200
*/
#include "PlaceNet.h"
#include "cases.h"

const int NUM_CASES = sizeof(CASES) / sizeof(CASES[0]);

void setup() {
  Serial.begin(115200);
}

void loop() {  // over and over, so it does not matter when the monitor is opened
  int wrong = 0;
  unsigned long total = 0, longest = 0;
  for (int i = 0; i < NUM_CASES; i++) {
    unsigned long start = micros();
    volatile uint8_t place = placeOf(CASES[i].reads);  // volatile: the call must not be optimized away
    unsigned long took = micros() - start;
    total += took;
    if (took > longest) longest = took;
    if (place != CASES[i].place) wrong++;
  }
  Serial.print("PlaceNet: ");
  Serial.print(NUM_CASES - wrong);
  Serial.print(" of ");
  Serial.print(NUM_CASES);
  Serial.print(" answers match, ");
  Serial.print(total / NUM_CASES);
  Serial.print(" us each, longest ");
  Serial.print(longest);
  Serial.println(" us");
  delay(2000);
}
