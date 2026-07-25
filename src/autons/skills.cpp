#include "autons.h"
#include "config.hpp"

void auton::skills() {
  chassis.getOdometry().setPose({-63, 12, 90}, false);
  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);

  // don't forget to hit the toggle

  chassis
      .moveToPoint(-24 - chassis.getOdometry().getPose().y, chassis.getOdometry().getPose().y,
                   {.voltMax = 100, .voltMin = 2.5, .exitRange = 0.5, .timeout = 5000})
      .waitUntilDone();
  chassis.turnToPoint(-24, 0, {.voltMax = 60, .voltMin = 1, .exitRange = 0.5, .timeout = 5000}).waitUntilDone();
  pros::delay(100);
  chassis.moveToPoint(-40, 16, {.forwards = false, .voltMax = 60, .voltMin = 2.5, .exitRange = 0.5, .timeout = 5000})
      .waitUntilDone();
  // Score the the preload
  pros::delay(1000);

  chassis.moveToPoint(-36, 12, {.voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout = 5000}).waitUntilDone();
  chassis.turnToPoint(-48, 24, {.voltMax = 60, .voltMin = 1, .exitRange = 0.5, .timeout = 5000}).waitUntilDone();
  pros::delay(100);
  chassis.moveToPoint(-29, 5, {.forwards = false, .voltMax = 60, .voltMin = 2.5, .exitRange = 0.5, .timeout = 5000})
      .waitUntilDone();
  // pick up the pin + cup
  pros::delay(1000);

  chassis.moveToPoint(-36, 12, {.voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout = 5000}).waitUntilDone();
  chassis.turnToPoint(-24, 0, {.voltMax = 60, .voltMin = 1, .exitRange = 0.5, .timeout = 5000}).waitUntilDone();
  pros::delay(100);
  chassis.moveToPoint(-41, 17, {.forwards = false, .voltMax = 60, .voltMin = 2.5, .exitRange = 0.5, .timeout = 5000})
      .waitUntilDone();
  // Score the the preload
  pros::delay(1000);

  chassis.move(50);
  pros::delay(75);
  chassis.move(0);
  chassis.turnToPoint(-33.5, 24, {.voltMax = 60, .voltMin = 1, .exitRange = 0.5, .timeout = 5000}).waitUntilDone();
  // intake on
  chassis.moveDistance(50);
  pros::delay(250);
  chassis.move(0);
  pros::delay(1000);

  chassis.moveToPoint(-48, -14, {.forwards = false, .voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout = 5000})
      .waitUntilDone();
  chassis.turnToPoint(-48, 0, {.voltMax = 80, .voltMin = 1, .exitRange = 0.5, .timeout = 5000}).waitUntilDone();

  // score the pin
}