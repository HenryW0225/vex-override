#include "autons.h"
#include "config.hpp"

void auton::skills() {
  chassis.getOdometry().setPose({-63, 0, 90}, false);

  chassis.moveToPoint(-48, 0, {.voltMax = 60, .voltMin = 1, .exitRange = 0.25, .timeout = 5000}).waitUntilDone();
  pros::delay(3000);
  chassis.turnToPoint(0, 48, {.voltMax = 60, .voltMin = 1, .exitRange = 0.25, .timeout = 5000}).waitUntilDone();
  chassis.moveToPoint(0, 48, {.voltMax = 60, .voltMin = 1, .exitRange = 0.25, .timeout = 5000}).waitUntilDone();
  pros::delay(3000);
  chassis.turnToPoint(48, 0, {.voltMax = 60, .voltMin = 1, .exitRange = 0.25, .timeout = 5000}).waitUntilDone();
  chassis.moveToPoint(48, 0, {.voltMax = 60, .voltMin = 1, .exitRange = 0.25, .timeout = 5000}).waitUntilDone();
  pros::delay(3000);
  chassis.turnToPoint(0, -48, {.voltMax = 60, .voltMin = 1, .exitRange = 0.25, .timeout = 5000}).waitUntilDone();
  chassis.moveToPoint(0, -48, {.voltMax = 60, .voltMin = 1, .exitRange = 0.25, .timeout = 5000}).waitUntilDone();
  pros::delay(3000);
  chassis.turnToPoint(-48, 0, {.voltMax = 60, .voltMin = 1, .exitRange = 0.25, .timeout = 5000}).waitUntilDone();
  chassis.moveToPoint(-48, 0, {.voltMax = 60, .voltMin = 1, .exitRange = 0.25, .timeout = 5000}).waitUntilDone();
}