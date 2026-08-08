#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void waitForScoringMech(int timeout) {
  const std::uint32_t startTime = pros::millis();
  while (pros::millis() - startTime < timeout) {
    if (scoringMech.currentPhase == barc::ScoringPhase::IDLE) {
      return;
    }
    if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
      logMessage(barc::INFO, "[LEFT CLOSE 2PIN] Scoring fault: %s\n", scoringMech.getPhaseName());
      scoringMech.cancel();
      return;
    }
    pros::delay(10);
  }

  logMessage(barc::INFO, "[LEFT CLOSE 2PIN] Scoring operation timed out: %s\n", scoringMech.getPhaseName());
  scoringMech.cancel();
}

bool waitForCascade(int targetPosition, int timeout, int tolerance = 300) {
  const std::uint32_t startTime = pros::millis();
  while (pros::millis() - startTime < timeout) {
    const int position = scoringMech.getCascadePosition();
    if (position != PROS_ERR && std::abs(targetPosition - position) <= tolerance) {
      return true;
    }
    pros::delay(10);
  }

  logMessage(barc::INFO, "[LEFT CLOSE 2PIN] Cascade wait timed out at %d, target %d\n",
             scoringMech.getCascadePosition(), targetPosition);
  return false;
}
} // namespace

void auton::rightElims() {
  // Starting position
  setMatchStartPosition(-10, -64, 335);
  scoringMech.moveLoadToLowSafe(0, 15000);

  // Toggle the roller twice;
  scoringMech.nextState();
  chassis.move(-127, -127);
  pros::delay(200);
  chassis.move(0, 0);
  pros::delay(100);
  chassis.move(0, -127);
  pros::delay(350);
  chassis.move(0, 0);
  pros::delay(50);

  // Reset odometry heading
  barc::Pose pose = chassis.getOdometry().getPose();
  const float alignedHeading = color == barc::BLUE ? 180.0f : 0.0f;
  chassis.getOdometry().setPose({pose.x, pose.y, alignedHeading}, false);
  pros::delay(50);

  // Reset odometry position
  chassis.moveDistance(20.5, {.voltMax = 100, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  pros::delay(50);
  distanceReset.fullResetMedian(chassis, chassis.getOdometry(), false, true, false, true, 3, 50);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Odom x,y reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Score preload
  chassis.turnToPoint(-20, -45, {.forwards = false, .voltMax = 80, .exitRange = 1, .timeout = 1250}).waitUntilDone();
  chassis.moveToPoint(-20, -45, {.forwards = false, .voltMax = 80, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  // scoringMech.moveClawToPosition(-1500);
  scoringMech.moveCascadeToPosition(0);
  waitForCascade(0, 1000);
  scoringMech.toggleClaw();
  distanceReset.fullResetMedian(chassis, chassis.getOdometry(), false, false, true, true, 3, 50);

  // Collect pin
  chassis.moveToPoint(15, -26, {.voltMax = 100, .exitRange = 0.25, .timeout = 1000});
  scoringMech.moveLowToLoad();
  chassis.waitUntilDone();
  waitForScoringMech(5000);
  intake.forward(75);
  chassis.moveDistance(5.5, {.voltMax = 60, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  pros::delay(500);

  // Collect cup
  chassis.moveToPoint(2, -40, {.forwards = false, .voltMax = 100, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  chassis.turnToPoint(2, -12, {.voltMax = 100, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  intake.forward(100);
  chassis.moveToPoint(2, -28, {.voltMax = 60, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  pros::delay(350);
  chassis.moveToPoint(2, -12, {.voltMax = 40, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  pros::delay(300);
  intake.reverse();
  pros::delay(100);
  intake.forward(100);
  pros::delay(500);

  // Score pin and cup
  chassis.turnToPoint(24, -48, {.forwards = false, .voltMax = 100, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  intake.stop();
  scoringMech.moveLoadToLowSafe(0, 30000);
  chassis.moveToPoint(24, -48, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  waitForScoringMech(2500);
  scoringMech.moveCascadeToPosition(27500);
  waitForCascade(27500, 1000);
  pros::delay(100);
  scoringMech.toggleClaw();
}