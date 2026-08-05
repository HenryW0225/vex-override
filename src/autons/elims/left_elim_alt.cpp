#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"
#include <cstdlib>

namespace {
constexpr int TOGGLE_VOLTAGE = 90;
constexpr int TOGGLE_MOVE_BACK_TIME = 300;
constexpr int TOGGLE_MOVE_FWD_TIME = 150;
constexpr int TOGGLE_STOP_TIME = 75;
constexpr int WALL_SETTLE_TIME = 150;
constexpr float WALL_CLEAR_DISTANCE = 6;

void waitForScoringMech(int timeout) {
  const std::uint32_t startTime = pros::millis();
  while (pros::millis() - startTime < timeout) {
    if (scoringMech.currentPhase == barc::ScoringPhase::IDLE) {
      return;
    }
    if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
      logMessage(barc::INFO, "[LEFT ELIMS ALT] Scoring fault: %s\n", scoringMech.getPhaseName());
      scoringMech.cancel();
      return;
    }
    pros::delay(10);
  }

  logMessage(barc::INFO, "[LEFT ELIMS ALT] Scoring operation timed out: %s\n", scoringMech.getPhaseName());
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

  logMessage(barc::INFO, "[LEFT ELIMS ALT] Cascade wait timed out at %d, target %d\n",
             scoringMech.getCascadePosition(), targetPosition);
  return false;
}
} // namespace

void auton::leftElimAlt() {
  //  Red Left is the reference position; Blue is rotated 180 degrees.
  setMatchStartPosition(-60, -12, 115);

  // Move only the left drivetrain to set the Toggle and square against the wall.
  leftMotors.move(-TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_BACK_TIME);
  leftMotors.move(0);
  pros::delay(TOGGLE_STOP_TIME);
  scoringMech.moveLoadToLow(0, 7500);
  leftMotors.move(TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_FWD_TIME);
  leftMotors.move(-TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_BACK_TIME);
  leftMotors.move(0);
  pros::delay(WALL_SETTLE_TIME);

  logMessage(barc::INFO, "\n[LEFT AUTON] Roller flipped: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Wall contact gives us a known heading after the Toggle movement.
  const barc::Pose pose = chassis.getOdometry().getPose();
  const float alignedHeading = color == barc::BLUE ? 270.0f : 90.0f;
  chassis.getOdometry().setPose({pose.x, pose.y, alignedHeading}, false);
  pros::delay(100);
  logMessage(barc::INFO, "\n[LEFT AUTON] Heading reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Move away from the wall so all distance sensors can take useful readings.
  chassis.moveDistance(WALL_CLEAR_DISTANCE, {.voltMax = 60, .exitRange = 0.25, .timeout = 1500}).waitUntilDone();
  chassis.stop();
  pros::delay(WALL_SETTLE_TIME);

  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);
  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);
  logMessage(barc::INFO, "\n[LEFT AUTON] Odom x,y reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // score preload
  chassis
      .moveToPoint(-24 + chassis.getOdometry().getPose().y, chassis.getOdometry().getPose().y,
                   {.voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();

  chassis.turnToPoint(-24, 0, {.voltMax = 80, .voltMin = 10, .exitRange = 0.25, .timeout = 1250}).waitUntilDone();

  chassis.moveDistance(-10.5, {.forwards = false,.voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();

  // Finish driving to the goal while LOAD -> LOW runs in the background.
  while (scoringMech.currentPhase != barc::ScoringPhase::IDLE &&
         scoringMech.currentPhase != barc::ScoringPhase::FAULT) {
    pros::delay(10);
  }
  if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
    logMessage(barc::INFO, "[LEFT AUTON] LOAD->LOW failed: %s\n", scoringMech.getPhaseName());
    scoringMech.cancel();
  }

  scoringMech.openClaw();
  pros::delay(150);
  logMessage(barc::INFO, "\n[LEFT AUTON] Preload scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Leave the Goal while returning LOW -> LOAD.
  chassis.moveToPoint(-23.5, 17, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000});
  scoringMech.moveLowToLoad();
  chassis.waitUntilDone();
  waitForScoringMech(5000);
  // Collect one of the flower formation Pins on the way in.
  intake.forward(80);

  chassis.moveDistance(3, {.voltMax = 60, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  intake.stop();

  // // Secure the Pin, then move LOAD -> LOW while backing away and turning.
  scoringMech.closeClaw();
  pros::delay(150);
  scoringMech.moveLoadToLow(-800, 35000);

  // chassis.moveDistance(-3, {.forwards = false, .voltMax = 60, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  // chassis.turnToPoint(-30, 12, {.voltMax = 80, .exitRange = 0.5, .timeout = 1250}).waitUntilDone();
  chassis.moveToPoint(-30, 12, {.voltMax = 80, .exitRange = 0.5, .timeout = 800}).waitUntilDone();
  chassis.turnToPoint(-24, 24, {.forwards = false, .voltMax = 80, .exitRange = 0.5, .timeout = 1250})
      .waitUntilDone();
  chassis.moveToPoint(-24.5, 16.5, {.forwards = false, .voltMax = 35, .exitRange = 0.1, .timeout = 1250});
  // Lower toward the insertion height while approaching the Cup.
  scoringMech.moveCascadeToPosition(24000);
  chassis.waitUntilDone();
  waitForScoringMech(3500);

  scoringMech.moveClawToPosition(-2500);
  waitForCascade(24000, 1000, 750);
  scoringMech.toggleClawPiston();
  pros::delay(250);
  // Move the claw and cascade together after releasing the Pin.
  scoringMech.moveCascadeToPosition(0);
  scoringMech.moveClawToPosition(-1500);
  pros::delay(50);
  waitForCascade(0, 1200);
  scoringMech.toggleClawPiston();
  pros::delay(150);

  scoringMech.moveCascadeToPosition(65000);

  chassis.moveToPoint(-36, 12, {.voltMax = 80, .exitRange = 0.5, .timeout = 800}).waitUntilDone();
  chassis.turnToPoint(-48, 24, {.forwards = false, .voltMax = 80, .exitRange = 0.5, .timeout = 800});
  scoringMech.moveClawToPosition(-2000);
  chassis.waitUntilDone();
  // Continue raising during the drive once the Cup safely clears the Goal.
  waitForCascade(65000, 1000, 1500);
  chassis.moveToPoint(-39.5, 19.5, {.forwards = false, .voltMax = 80, .exitRange = 0.5, .timeout = 800}).waitUntilDone();
  scoringMech.moveCascadeToPosition(52000);
  waitForCascade(52000, 800, 1000);
  scoringMech.toggleClawPiston();
  pros::delay(100);

  logMessage(barc::INFO, "\n[LEFT ELIMS ALT] Pin/cup scored: %.3f seconds\n\n",
             overallStopwatch.get() / 1000.0);
}
