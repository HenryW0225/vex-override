#include "autons.h"
#include "barc/test.hpp"
#include "config.hpp"

void auton::driveTest() {
  chassis.getOdometry().setPose({0, 0, 0}, false);
  chassis.moveToPoint(6, 24, {.voltMin = 5, .exitRange = 1}).waitUntilDone();
  pros::delay(2000);
  chassis.moveToPoint(0, 0, {.forwards = false, .voltMin = 5, .exitRange = 1}).waitUntilDone();
  pros::delay(2000);
  chassis.turnToHeading(0, {.voltMin = 5, .exitRange = 1}).waitUntilDone();
}
