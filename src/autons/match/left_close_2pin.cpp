#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"
#include <cstdlib>

namespace {
constexpr int TOGGLE_VOLTAGE = 120;
constexpr int TOGGLE_MOVE_BACK_TIME = 400;
constexpr int TOGGLE_MOVE_FWD_TIME = 150;
constexpr int TOGGLE_STOP_TIME = 75;
constexpr int WALL_SETTLE_TIME = 150;
constexpr float WALL_CLEAR_DISTANCE = 9;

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

  logMessage(barc::INFO, "[LEFT CLOSE 2PIN] Cascade wait timed out at %d, target %d\n", scoringMech.getCascadePosition(),
             targetPosition);
  return false;
}
} // namespace

void auton::leftClose2pin() {
  // Red Left is the reference position; Blue is rotated 180 degrees.
  setMatchStartPosition(-60, -12, 115);

  // Move only the left drivetrain to set the Toggle and square against the wall.
  leftMotors.move(-TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_BACK_TIME);
  leftMotors.move(0);
  pros::delay(TOGGLE_STOP_TIME);
  leftMotors.move(TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_FWD_TIME);
  leftMotors.move(-TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_BACK_TIME);
  scoringMech.moveLoadToLow(-500, 1000); // <-- tune this for initial goal scoring
  leftMotors.move(0);
  pros::delay(WALL_SETTLE_TIME);

  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Roller flipped: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Wall contact gives us a known heading after the Toggle movement.
  const barc::Pose pose = chassis.getOdometry().getPose();
  const float alignedHeading = color == barc::BLUE ? 270.0f : 90.0f;
  chassis.getOdometry().setPose({pose.x, pose.y, alignedHeading}, false);
  pros::delay(100);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Heading reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Move away from the wall so all distance sensors can take useful readings.
  chassis.moveDistance(WALL_CLEAR_DISTANCE, {.voltMax = 60, .exitRange = 0.25, .timeout = 1500}).waitUntilDone();
  chassis.stop();
  pros::delay(WALL_SETTLE_TIME);

  distanceReset.fullReset(chassis, chassis.getOdometry(), false, false);
  pros::delay(50);
  distanceReset.fullReset(chassis, chassis.getOdometry(), false, false);
  pros::delay(50);
  distanceReset.fullReset(chassis, chassis.getOdometry(), false, false);
  pros::delay(100);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Odom x,y reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Score preload.
  chassis.turnToPoint(-43, -24, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 0.25, .timeout = 1250})
      .waitUntilDone();

  chassis.moveDistance(-9, {.forwards = false, .voltMax = 60, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();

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
  pros::delay(150);

  scoringMech.openClaw();
  pros::delay(150);
  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Preload scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  chassis.moveDistance(5, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  scoringMech.moveCascadeToPosition(13000);

  chassis.turnToPoint(-66, -36, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 0.25, .timeout = 1250})
      .waitUntilDone();

  chassis.moveDistance(-9.5, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();

  chassis.turnToPoint(-48, -48, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 0.25, .timeout = 1250})
      .waitUntilDone();
  scoringMech.moveClawToPosition(-2750);

  chassis.moveToPoint(-47.6, -38.5, {.forwards = false, .voltMax = 60, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();
  scoringMech.moveCascadeToPosition(0);
  chassis.waitUntilDone();
  waitForCascade(0, 0);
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
  chassis.turnToPoint(-43, -24, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 0.25, .timeout = 1250})
      .waitUntilDone();
  scoringMech.moveClawToPosition(-1500);
  pros::delay(700);
  chassis.moveToPoint(-46, -24, {.forwards = false, .voltMax = 60, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();

  scoringMech.moveCascadeToPosition(35000);
  pros::delay(500);
  scoringMech.toggleClawPiston();
  pros::delay(150);

  chassis.moveDistance(4, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();

  logMessage(barc::INFO, "\n[LEFT CLOSE 2PIN] Pin/cup scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);
}
