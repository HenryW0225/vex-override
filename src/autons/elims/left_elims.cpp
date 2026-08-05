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

// Wait for the mechanism sensor instead of using a fixed delay.
bool waitForCascade(int targetPosition, int timeout) {
  const std::uint32_t startTime = pros::millis();
  while (pros::millis() - startTime < timeout) {
    const int position = scoringMech.getCascadePosition();
    if (position != PROS_ERR && std::abs(targetPosition - position) <= 300) {
      return true;
    }
    pros::delay(10);
  }

  logMessage(barc::INFO, "[LEFT ELIMS] Cascade wait timed out at %d, target %d\n",
             scoringMech.getCascadePosition(), targetPosition);
  return false;
}

// toggleClaw() may start a background claw-close operation.
void waitForClawOperation(int timeout) {
  const std::uint32_t startTime = pros::millis();
  while (scoringMech.currentPhase != barc::ScoringPhase::IDLE &&
         scoringMech.currentPhase != barc::ScoringPhase::FAULT && pros::millis() - startTime < timeout) {
    pros::delay(10);
  }
}
} // namespace

void auton::leftElims() {
  // Start on the other side of the left roller.
  setMatchStartPosition(-60, 12, 65);

  // Use only the right drivetrain to switch the roller and square against the wall.
  
  rightMotors.move(-TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_BACK_TIME);
  rightMotors.move(0);
  pros::delay(TOGGLE_STOP_TIME);
  rightMotors.move(TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_FWD_TIME);
  scoringMech.moveLoadToLow(-800, 35000);
  rightMotors.move(-TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_BACK_TIME);
  rightMotors.move(0);
  pros::delay(WALL_SETTLE_TIME);

  logMessage(barc::INFO, "\n[LEFT ELIMS] Roller flipped: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Wall contact gives us a known heading after the roller movement.
  const barc::Pose pose = chassis.getOdometry().getPose();
  const float alignedHeading = color == barc::BLUE ? 270.0f : 90.0f;
  chassis.getOdometry().setPose({pose.x, pose.y, alignedHeading}, false);
  pros::delay(100);

  logMessage(barc::INFO, "\n[LEFT ELIMS] Heading reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Move away from the wall so the distance sensors can see the field walls.
  chassis.moveDistance(WALL_CLEAR_DISTANCE, {.voltMax = 60, .exitRange = 0.25, .timeout = 1500}).waitUntilDone();
  chassis.stop();
  pros::delay(WALL_SETTLE_TIME);

  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);
  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);

  logMessage(barc::INFO, "\n[LEFT ELIMS] Odom x,y reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  chassis
      .moveToPoint(-21.5 - chassis.getOdometry().getPose().y, chassis.getOdometry().getPose().y,
                   {.voltMax = 50, .exitRange = 0.25, .timeout = 1250})
      .waitUntilDone();
  chassis
      .turnToHeading(225, {.voltMax = 80, .exitRange = 0.1, .timeout = 1250})
      .waitUntilDone();
  pros::delay(100);
  chassis.moveToPoint(-25.4, 17, {.forwards = false, .voltMax = 35, .exitRange = 0.1, .timeout = 1250})
      .waitUntilDone();
  scoringMech.moveCascadeToPosition(24000);
  waitForCascade(24000, 1000);
  scoringMech.toggleClawPiston();
  pros::delay(250);
  scoringMech.moveClawToPosition(-1500);
  pros::delay(50);
  scoringMech.moveCascadeToPosition(0);
  waitForCascade(0, 1200);
  scoringMech.toggleClawPiston();
  pros::delay(150);

  scoringMech.moveCascadeToPosition(56000);
  chassis.moveToPoint(-36, 12, {.voltMax = 80, .exitRange = 0.5, .timeout = 800}).waitUntilDone();
  chassis.turnToPoint(-48, 24, {.forwards = false, .voltMax = 80, .exitRange = 0.5, .timeout = 800});
  scoringMech.moveClawToPosition(-2000);
  chassis.waitUntilDone();
  waitForCascade(56000, 1000);
  chassis.moveToPoint(-41.25, 17.25, {.forwards = false, .voltMax = 80, .exitRange = 0.5, .timeout = 800}).waitUntilDone();
  scoringMech.moveCascadeToPosition(52000);
  waitForCascade(52000, 800);
  scoringMech.toggleClawPiston();
  pros::delay(100);

  chassis.moveToPoint(-34, 10, {.voltMax = 80, .exitRange = 0.5, .timeout = 800}).waitUntilDone();
  chassis
      .turnToHeading(90, {.voltMax = 80, .exitRange = 0.1, .timeout = 1250})
      .waitUntilDone();
  pros::delay(100);
  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);
  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(50);
  chassis.turnToPoint(-20, 0, {.forwards = false, .voltMax = 80, .exitRange = 0.1, .timeout = 1250});
  scoringMech.moveCascadeToPosition(15700);
  chassis.waitUntilDone();

  chassis.moveToPoint(-26, 5, {.forwards = false, .voltMax = 80, .exitRange = 0.1, .timeout = 1250})
      .waitUntilDone();
  scoringMech.toggleClaw();
  pros::delay(250);
  waitForClawOperation(1000);
  scoringMech.moveCascadeToPosition(35000);
  pros::delay(250);
  chassis.turnToPoint(-48, -24, {.forwards = false, .voltMax = 50, .exitRange = 0.1, .timeout = 1250}).waitUntilDone();

  // Keep driving after releasing instead of stopping and starting a second movement.
  scoringMech.moveCascadeToPosition(25000);
  chassis.moveToPoint(-47.1, -22.4,
                      {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1750});
  scoringMech.moveClawToPosition(-1000);
  chassis.waitUntilDistance(31.5);
  scoringMech.toggleClawPiston();
  chassis.waitUntilDone();

}
