#include "autons.h"
#include "config.hpp"

void auton::skills() {
  chassis.getOdometry().setPose({0, 0, 0}, false);

  chassis.moveToPoint(0, 24, {.voltMax = 90, .voltMin = 1, .exitRange = 0.25, .timeout = 5000}).waitUntilDone();
}