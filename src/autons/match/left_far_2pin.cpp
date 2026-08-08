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

void auton::leftFar2pin() {

  //  Red Left is the reference position; Blue is rotated 180 degrees.
  setMatchStartPosition(-60, -12, 115);

  // Move only the left drivetrain to set the Toggle and square against the wall.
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
  pros::delay(100);
  distanceReset.fullResetMedian(chassis, chassis.getOdometry(), false, false, true, true, 5, 50);
  logMessage(barc::INFO, "\n[LEFT FAR 2PIN] Odom x,y reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // score preload
  scoringMech.moveLoadToLow(0, 14000);
  chassis
      .moveToPoint(-24 + chassis.getOdometry().getPose().y, chassis.getOdometry().getPose().y,
                   {.voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();

  chassis.turnToPoint(-24, 0, {.voltMax = 80, .voltMin = 10, .exitRange = 0.25, .timeout = 1250}).waitUntilDone();

  chassis.moveDistance(-10.5, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();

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
  waitForCascade(0, 0);
  pros::delay(150);

  scoringMech.toggleClaw();
  pros::delay(100);
  logMessage(barc::INFO, "\n[LEFT FAR 2PIN] Preload scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // score yellow cup
  chassis.moveToPoint(-32, -12, {.voltMax = 80, .exitRange = 0.25, .timeout = 800});
  scoringMech.moveClawToPosition(-2800);
  scoringMech.moveCascadeToPosition(0);
  chassis.waitUntilDone();
  chassis.turnToPoint(-46, 2, {.voltMax = 70, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();
  chassis.moveToPoint(-28.2, -18.3, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 800})
      .waitUntilDone();

  scoringMech.moveClawToPosition(-2000);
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
  pros::delay(700);
  chassis.turnToPoint(24, 6, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();
  scoringMech.moveClawToPosition(-2800);
  chassis.moveToPoint(-41.0, -19.3, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();
  scoringMech.moveCascadeToPosition(41000);
  scoringMech.moveClawToPosition(-2000);
  pros::delay(700);
  scoringMech.toggleClaw();
  pros::delay(350);
  chassis.moveDistance(4, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  logMessage(barc::INFO, "\n[LEFT FAR 2PIN] Second pin/cup scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // scoringMech.openClaw();
  // pros::delay(250);

  // score second yellow cup

  /*chassis.turnToHeading(90, {.voltMax = 80, .voltMin = 0.25, .exitRange = 1., .timeout = 800}).waitUntilDone();
  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);
  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);
  chassis.moveDistance(7, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000});
  scoringMech.moveCascadeToPosition(200);
  scoringMech.moveClawToPosition(-2800);
  chassis.waitUntilDone();
  chassis.turnToPoint(-48, -48,
                      {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800})
      .waitUntilDone();
  chassis.moveToPoint(-41.1, -39.3,
                      {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 900})
      .waitUntilDone();

  scoringMech.moveClawToPosition(-2000);
  pros::delay(300);
  scoringMech.toggleClawPiston();
  while (scoringMech.currentPhase == barc::ScoringPhase::LOW_CLAW_CLOSE) {
    pros::delay(10);
  }
  if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
    return;
  }
  pros::delay(200);
  chassis.turnToPoint(-46, -24,
                      {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800});
  scoringMech.moveTwoBarAndClawToPosition(-16000, 11000);
  chassis.waitUntilDone();

  chassis.moveToPoint(-43, -32, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();
  pros::delay(150);
  scoringMech.toggleClaw();
  logMessage(barc::INFO, "\n[LEFT FAR 2PIN] Third pin/cup scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);*/
}
