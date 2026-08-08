#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"
#include <cstdlib>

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

void auton::rightClose2pin() {
  // Set starting position
  setMatchStartPosition(-12, -60, 335);

  // Toggle the roller twice
  rightMotors.move(-120);
  pros::delay(400);
  rightMotors.move(0);
  pros::delay(100);
  rightMotors.move(120);
  pros::delay(150);
  rightMotors.move(-120);
  pros::delay(400);
  rightMotors.move(0);
  pros::delay(150);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Roller flipped: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Set heading
  const barc::Pose pose = chassis.getOdometry().getPose();
  const float alignedHeading = color == barc::BLUE ? 270.0f : 90.0f;
  chassis.getOdometry().setPose({pose.x, pose.y, alignedHeading}, false);
  pros::delay(100);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Heading reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Reset position
  chassis.moveDistance(9, {.voltMax = 60, .exitRange = 0.25, .timeout = 1500}).waitUntilDone();
  chassis.stop();
  pros::delay(100);
  distanceReset.fullResetMedian(chassis, chassis.getOdometry(), false, false, true, true, 5, 50);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Odom x,y reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Score preload.
  scoringMech.moveLoadToLow(0, 12500);
  chassis.turnToPoint(-24, -45, {.forwards = false, .voltMax = 55, .exitRange = 0.25, .timeout = 1500}).waitUntilDone();
  pros::delay(250);
  chassis.moveDistance(-10.5, {.forwards = false, .voltMax = 70, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  while (scoringMech.currentPhase != barc::ScoringPhase::IDLE &&
         scoringMech.currentPhase != barc::ScoringPhase::FAULT) {
    pros::delay(10);
  }
  if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
    logMessage(barc::INFO, "[LEFT CLOSE 2PIN] LOAD->LOW failed: %s\n", scoringMech.getPhaseName());
    scoringMech.cancel();
  }
  scoringMech.moveCascadeToPosition(0);
  waitForCascade(0, 0);
  pros::delay(500);

  scoringMech.openClaw();
  pros::delay(100);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Preload scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Move to pick up yellow pin and cup
  scoringMech.moveCascadeToPosition(13000);
  chassis.moveDistance(10, {.voltMax = 80, .exitRange = 1.0, .timeout = 1000}).waitUntilDone();
  chassis.turnToPoint(-34.5, -55.5, {.forwards = false, .voltMax = 60, .exitRange = 1, .timeout = 1000})
      .waitUntilDone();
  chassis.moveToPoint(-34.5, -55.5, {.forwards = false, .voltMax = 80, .exitRange = 1, .timeout = 1000})
      .waitUntilDone();
  chassis.turnToPoint(-44.5, -45.5, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1250})
      .waitUntilDone();
  scoringMech.moveClawToPosition(-2750);
  chassis.moveDistance(-6, {.forwards = false, .voltMax = 50, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  scoringMech.moveCascadeToPosition(0);
  chassis.waitUntilDone();
  waitForCascade(0, 750);
  pros::delay(150);

  scoringMech.toggleClaw();
  while (scoringMech.currentPhase == barc::ScoringPhase::LOW_CLAW_CLOSE) {
    pros::delay(10);
  }
  if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
    return;
  }
  pros::delay(100);
  scoringMech.moveCascadeToPosition(50000);
  chassis.turnToPoint(-24, -46, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 0.25, .timeout = 1250})
      .waitUntilDone();
  scoringMech.moveClawToPosition(-1500);
  pros::delay(500);
  chassis.moveToPoint(-24, -47, {.forwards = false, .voltMax = 60, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  pros::delay(300);

  scoringMech.moveCascadeToPosition(35000);
  pros::delay(700);
  scoringMech.toggleClawPiston();
  pros::delay(150);

  chassis.moveDistance(4, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();

  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Pin/cup scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);
}
