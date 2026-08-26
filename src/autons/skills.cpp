#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

void auton::skills() {
  // Starting position
  setMatchStartPosition(-10, -64, 335);

  // Toggle the roller twice;
  chassis.move(-127, -127);
  pros::delay(200);
  chassis.move(0, 0);
  pros::delay(100);
  chassis.move(0, -127);
  pros::delay(500);
  chassis.move(0, 0);
  pros::delay(50);

  // Reset odometry heading
  barc::Pose pose = chassis.getOdometry().getPose();
  const float alignedHeading = color == barc::BLUE ? 180.0f : 0.0f;
  chassis.getOdometry().setPose({pose.x, pose.y, alignedHeading}, false);

  // Reset odometry position
  chassis.moveDistance(18, {.voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  pros::delay(50);
  distanceReset.fullResetMedian(chassis, chassis.getOdometry(), false, true, false, true, 3, 50);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Odom x,y reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Score preload
  chassis.turnToPoint(-19, -48, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 1250})
      .waitUntilDone();
  chassis.moveToPoint(-19, -48, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 1000})
      .waitUntilDone();
  pros::delay(100);
  distanceReset.fullResetMedian(chassis, chassis.getOdometry(), false, false, true, true, 3, 50);

  // Collect pin
  chassis.moveToPoint(15, -26, {.voltMax = 100, .voltMin = 10, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  intake.forward(65);
  chassis.moveDistance(10, {.voltMax = 100, .voltMin = 10, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  pros::delay(100);

  // Collect cup
  chassis.moveToPoint(2.5, -40, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 1000})
      .waitUntilDone();
  chassis.turnToPoint(2.5, -12, {.voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  intake.forward(100);
  chassis.moveToPoint(2.5, -28, {.voltMax = 100, .voltMin = 25, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  pros::delay(300);
  chassis.moveToPoint(2.5, -22, {.voltMax = 60, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  pros::delay(250);
  intake.reverse();
  pros::delay(100);
  intake.forward(100);
  pros::delay(500);

  // Score pin and cup
  chassis.turnToPoint(20.5, -43, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 0.5, .timeout = 1000})
      .waitUntilDone();
  pros::delay(50);
  intake.stop();
  chassis.moveToPoint(20.5, -43, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 0.1, .timeout = 1250})
      .waitUntilDone();
  pros::delay(75);
}