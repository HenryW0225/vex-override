#include "autons.h"
#include "barc/log.hpp"
#include "barc/scoringSettings.hpp"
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

void auton::leftElims() {
  //  Red Left is the reference position; Blue is rotated 180 degrees.
  setMatchStartPosition(-60, -12, 115);

  // Move only the left drivetrain to set the Toggle and square against the wall.
  leftMotors.move(-12000);
  pros::delay(500);
  leftMotors.move(0);
  pros::delay(150);
  leftMotors.move(12000);
  pros::delay(200);
  leftMotors.move(-12000);
  pros::delay(400);
  leftMotors.move(0);
  pros::delay(150);

  logMessage(barc::INFO, "\n[LEFT FAR 2PIN] Roller flipped: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Wall contact gives us a known heading after the Toggle movement.
  const barc::Pose pose = chassis.getOdometry().getPose();
  const float alignedHeading = color == barc::BLUE ? 270.0f : 90.0f;
  chassis.getOdometry().setPose({pose.x, pose.y, alignedHeading}, false);
  pros::delay(100);
  logMessage(barc::INFO, "\n[LEFT FAR 2PIN] Heading reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Reset position
  chassis.moveDistance(9, {.voltMax = 60, .exitRange = 0.25, .timeout = 1500}).waitUntilDone();
  chassis.stop();
  pros::delay(500);
  distanceReset.fullResetMedian(chassis, chassis.getOdometry(), false, false, true, true, 7, 100);
  pros::delay(500);
  logMessage(barc::INFO, "\n[LEFT FAR 2PIN] Odom x,y reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // score preload
  chassis
      .moveToPoint(-24 + chassis.getOdometry().getPose().y, chassis.getOdometry().getPose().y,
                   {.voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();
  scoringMech.moveLoadToLow(0, 35000);
  pros::delay(4000);

  chassis.turnToPoint(-24, 0, {.voltMax = 80, .voltMin = 10, .exitRange = 0.25, .timeout = 1250}).waitUntilDone();

  chassis.moveDistance(-12, {.forwards = false, .voltMax = 60, .exitRange = 0.25, .timeout = 1500}).waitUntilDone();

  // Finish driving to the goal while LOAD -> LOW runs in the background.
  while (scoringMech.currentPhase != barc::ScoringPhase::IDLE &&
         scoringMech.currentPhase != barc::ScoringPhase::FAULT) {
    pros::delay(10);
  }
  if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
    logMessage(barc::INFO, "[LEFT FAR 2PIN] LOAD->LOW failed: %s\n", scoringMech.getPhaseName());
    return;
  }
  scoringMech.moveCascadeToPosition(0);
  waitForCascade(0, 1000);
  pros::delay(700);

  scoringMech.toggleClaw();
  pros::delay(300);
  logMessage(barc::INFO, "\n[LEFT FAR 2PIN] Preload scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // score yellow cup
  chassis.moveToPoint(-32, -12, {.voltMax = 80, .exitRange = 0.25, .timeout = 800});
  scoringMech.moveClawToPosition(-2800);
  scoringMech.moveCascadeToPosition(35000);
  chassis.waitUntilDone();
  chassis.turnToPoint(-48, 0, {.voltMax = 70, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();
  chassis.moveToPoint(-26.5, -17.5, {.forwards = false, .voltMax = 60, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();

  scoringMech.moveCascadeToPosition(0);
  waitForCascade(0, 1000);
  pros::delay(700);
  scoringMech.moveClawToPosition(-2000);
  pros::delay(500);
  scoringMech.toggleClaw();
  while (scoringMech.currentPhase == barc::ScoringPhase::LOW_CLAW_CLOSE) {
    pros::delay(10);
  }
  if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
    return;
  }
  pros::delay(200);
  scoringMech.moveCascadeToPosition(50000);
  pros::delay(1000);
  chassis.turnToPoint(24, 6, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();

  chassis.moveToPoint(-41.0, -19.3, {.forwards = false, .voltMax = 60, .exitRange = 0.25, .timeout = 1400})
      .waitUntilDone();
  scoringMech.moveCascadeToPosition(39000);
  scoringMech.moveClawToPosition(-2000);
  pros::delay(1000);
  scoringMech.toggleClaw();
  pros::delay(350);
  chassis.moveDistance(4, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  logMessage(barc::INFO, "\n[LEFT FAR 2PIN] Second pin/cup scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // score second yellow cup
  chassis.turnToHeading(90, {.voltMax = 80, .voltMin = 0.25, .exitRange = 1., .timeout = 800}).waitUntilDone();
  pros::delay(500);
  distanceReset.fullResetMedian(chassis, chassis.getOdometry(), false, false, true, true, 7, 100);
  pros::delay(500);
  chassis.moveDistance(7, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000});
  scoringMech.moveCascadeToPosition(35000);
  scoringMech.moveClawToPosition(-2800);
  chassis.waitUntilDone();
  chassis.turnToPoint(-51, -48, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800})
      .waitUntilDone();
  chassis.moveToPoint(-42, -40.5, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 900})
      .waitUntilDone();

  scoringMech.moveCascadeToPosition(0);
  waitForCascade(0, 5000);

  scoringMech.moveClawToPosition(-2000);
  pros::delay(500);
  scoringMech.toggleClawPiston();
  while (scoringMech.currentPhase == barc::ScoringPhase::LOW_CLAW_CLOSE) {
    pros::delay(10);
  }
  if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
    return;
  }
  pros::delay(500);
  scoringMech.moveCascadeToPosition(80000);
  pros::delay(5000);
  chassis.turnToPoint(-46, -24, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800})
      .waitUntilDone();

  chassis.moveToPoint(-45, -24, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  pros::delay(1000);
  scoringMech.toggleClaw();
  pros::delay(1000);
  logMessage(barc::INFO, "\n[LEFT 3PIN] Third pin/cup scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  chassis.moveDistance(6, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  chassis.turnToPoint(-8, -8, {.voltMax = 80, .timeout = 800}).waitUntilDone();
  chassis.moveToPoint(-8, -8, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();

  scoringMech.moveCascadeToPosition(0);
}
