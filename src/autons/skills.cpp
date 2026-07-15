#include "autons.h"
#include "config.hpp"

void auton::skills() {
  chassis.getOdometry().setPose({-63, 0, 90}, false);

  chassis.moveToPoint(-42, 0, {.voltMax = 60, .voltMin = 1, .exitRange = 0.25, .timeout = 5000}).waitUntilDone();

  chassis.turnToPoint(-38, 36, {.voltMax = 60, .voltMin = 1, .exitRange = 0.25, .timeout = 5000}).waitUntilDone();

  chassis.moveToPoint(-38, 36, {.voltMax = 60, .voltMin = 1, .exitRange = 0.25, .timeout = 5000}).waitUntilDone();
}