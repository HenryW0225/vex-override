#include "autons.h"
#include "barc/test.hpp"
#include "config.hpp"

void auton::driveTest() {
  chassis.getOdometry().setPose({0, 0, 0}, false);
  chassis.moveToPoint(6, 48, {}).waitUntilDone();
  pros::delay(1000);
  chassis.moveToPoint(0, 0, {.forwards = false}).waitUntilDone();
  pros::delay(1000);
  chassis.turnToHeading(0, {}).waitUntilDone();
}
