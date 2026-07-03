#include "autons.h"
#include "config.hpp"

using namespace barc;

void auton::skills() {
  chassis.getOdometry().setPose({0, 0, 0}, false);
  chassis.moveDistance(12, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  // chassis.moveToPoint(0, 24, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
}