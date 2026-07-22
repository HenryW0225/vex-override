#include "autons.h"
#include "config.hpp"

void auton::skills() {
  chassis.getOdometry().setPose({-63, 0, 90}, false);

  chassis.move(60);
  pros::delay(200);
  chassis.move(0);
  pros::delay(200);
  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(200);

  chassis.turnToPoint(-32, -24, {.voltMax = 60, .voltMin = 1, .exitRange = 0.5, .timeout = 5000}).waitUntilDone();
  pros::delay(200);
  chassis.moveToPoint(-32, -24, {.voltMax = 80, .voltMin = 1, .exitRange = 0.5, .timeout = 5000}).waitUntilDone();
  chassis.turnToHeading(90, {.voltMax = 80, .voltMin = 1, .exitRange = 0.5, .timeout = 5000}).waitUntilDone();
}