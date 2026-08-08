#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

void auton::rightElims() {
  // Starting position
  setMatchStartPosition(-10, -64, 335);

  // Toggle the roller twice;
  chassis.move(-127, -127);
  pros::delay(200);
  chassis.move(0, 0);
  pros::delay(100);
  chassis.move(0, -127);
  pros::delay(400);
  chassis.move(0, 0);
  pros::delay(100);

  // Reset odometry heading
  barc::Pose pose = chassis.getOdometry().getPose();
  const float alignedHeading = color == barc::BLUE ? 180.0f : 0.0f;
  chassis.getOdometry().setPose({pose.x, pose.y, alignedHeading}, false);
  pros::delay(100);

  // Reset odometry position
  chassis.moveDistance(12, {.voltMax = 100, .exitRange = 0.1, .timeout = 1000}).waitUntilDone();
  pros::delay(200);
  distanceReset.fullResetMedian(chassis, chassis.getOdometry(), false, false, true, true, 3, 50);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Odom x,y reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Score preload
}
