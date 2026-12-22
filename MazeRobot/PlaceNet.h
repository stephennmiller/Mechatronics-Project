// Guesses where the robot is from its last ultrasonic readings, with a small neural
// network: 24 distances -> 16 hidden values -> one score per place, highest wins.
// It only advises: the sketch prints the guess and never acts on it.
// ml/train.py trained it on simulated robots and wrote PlaceWeights.h.
#pragma once
#include <stdint.h>

const uint8_t PLACE_READS = 8, PLACE_HIDDEN = 16;

// Named by which sides are open where the side sensors are. A corner counts as an opening.
enum MazePlace : uint8_t {
  PLACE_CORRIDOR, PLACE_LEFT, PLACE_RIGHT, PLACE_JUNCTION, PLACE_DEAD_END,
  PLACE_OPEN,      // outside the maze: past the exit, or back out of the entrance
  NUM_PLACES,
  PLACE_UNKNOWN = NUM_PLACES
};
const char* const PLACE_NAMES[] = { "corridor", "left open", "right open", "junction", "dead end", "outside", "unknown" };

#include "PlaceWeights.h"

// reads: oldest first, each {front, left, right} in cm, 200 = no echo
MazePlace placeOf(const uint8_t reads[PLACE_READS][3]) {
  float hidden[PLACE_HIDDEN];
  for (uint8_t h = 0; h < PLACE_HIDDEN; h++) {
    const float* w = PLACE_W1[h];
    float sum = w[PLACE_READS * 3];  // the bias comes last
    for (uint8_t i = 0; i < PLACE_READS * 3; i++) sum += w[i] * reads[i / 3][i % 3];
    hidden[h] = sum > 0 ? sum : 0;
  }
  uint8_t best = 0;
  float bestScore = 0;
  for (uint8_t p = 0; p < NUM_PLACES; p++) {
    float score = PLACE_W2[p][PLACE_HIDDEN];
    for (uint8_t h = 0; h < PLACE_HIDDEN; h++) score += PLACE_W2[p][h] * hidden[h];
    if (p == 0 || score > bestScore) { best = p; bestScore = score; }
  }
  return (MazePlace)best;
}
