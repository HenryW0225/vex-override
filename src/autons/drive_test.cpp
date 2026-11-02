#include "autons.h"
#include "barc/test.hpp"
#include "config.hpp"

void auton::driveTest() {
  chassis.getOdometry().setPose({0, 0, 0}, false);
  chassis.moveToPose(24, 36, 60, {.lead = 0.25}).waitUntilDone();
  pros::delay(1000);
  chassis.moveToPose(0, 0, 0, {.forwards = false, .lead = 0.25}).waitUntilDone();
  pros::delay(1000);
}
