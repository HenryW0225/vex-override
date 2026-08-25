#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

void auton::leftClose2pin() {
  // Set starting position
  setMatchStartPosition(-60, -12, 115);

  // Toggle the roller twice
  leftMotors.move(-12000);
  pros::delay(400);
  leftMotors.move(0);
  pros::delay(100);
  leftMotors.move(12000);
  pros::delay(175);
  leftMotors.move(-12000);
  pros::delay(350);
  leftMotors.move(0);
  pros::delay(100);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Roller flipped: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Set heading
  const barc::Pose pose = chassis.getOdometry().getPose();
  const float alignedHeading = color == barc::BLUE ? 270.0f : 90.0f;
  chassis.getOdometry().setPose({pose.x, pose.y, alignedHeading}, false);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Heading reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Reset position
  chassis.moveDistance(8, {.voltMax = 100, .exitRange = 0.25, .timeout = 1500}).waitUntilDone();
  chassis.stop();
  pros::delay(100);
  distanceReset.fullResetMedian(chassis, chassis.getOdometry(), false, false, true, true, 5, 50);
  pros::delay(50);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Odom x,y reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Score preload.
  chassis.turnToPoint(-48, -24, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 0.1, .timeout = 1500})
      .waitUntilDone();
  chassis.moveDistance(-9, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 1000})
      .waitUntilDone();
  pros::delay(50);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Preload scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Move to pick up yellow pin and cup
  chassis.moveDistance(10, {.voltMax = 100, .voltMin = 10, .exitRange = 1.0, .timeout = 1000}).waitUntilDone();
  chassis.turnToPoint(-58, -38, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 1000})
      .waitUntilDone();
  chassis.moveToPoint(-58, -38, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 2000})
      .waitUntilDone();
  chassis.turnToPoint(-48, -48, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 0.25, .timeout = 1250})
      .waitUntilDone();
  chassis.moveDistance(-5.5, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();
  chassis.waitUntilDone();
  pros::delay(150);

  chassis
      .turnToPoint(-47, -23.25, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 0.25, .timeout = 1250})
      .waitUntilDone();
  chassis.moveDistance(-11, {.forwards = false, .voltMax = 100, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  pros::delay(150);

  chassis.moveDistance(4, {.voltMax = 100, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();

  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Pin/cup scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);
}