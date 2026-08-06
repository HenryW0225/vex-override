#include "autons.h"
#include "barc/scoringSettings.hpp"
#include "config.hpp"
#include "barc/log.hpp"

namespace {
constexpr int TOGGLE_VOLTAGE = 90;
constexpr int TOGGLE_MOVE_BACK_TIME = 300;
constexpr int TOGGLE_MOVE_FWD_TIME = 150;
constexpr int TOGGLE_STOP_TIME = 75;
constexpr int WALL_SETTLE_TIME = 150;
constexpr float WALL_CLEAR_DISTANCE = 6;
} // namespace

void auton::rightMatch3() {
  // X and Y keep the same field directions. This is the physical mirror of Left Match 3.
  setMatchStartPosition(-12, -60, 335);

  // Move only the right drivetrain to set the Toggle and square against the wall.
  rightMotors.move(-TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_BACK_TIME);
  rightMotors.move(0);
  pros::delay(TOGGLE_STOP_TIME);
  rightMotors.move(TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_FWD_TIME);
  rightMotors.move(-TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_BACK_TIME);
  rightMotors.move(0);
  pros::delay(WALL_SETTLE_TIME);

  logMessage(barc::INFO, "\n[RIGHT MATCH 3] Roller flipped: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Wall contact gives us a known heading after the Toggle movement.
  const barc::Pose pose = chassis.getOdometry().getPose();
  const float alignedHeading = color == barc::BLUE ? 180.0f : 0.0f;
  chassis.getOdometry().setPose({pose.x, pose.y, alignedHeading}, false);
  pros::delay(100);
  logMessage(barc::INFO, "\n[RIGHT MATCH 3] Heading reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // Move away from the wall so all distance sensors can take useful readings.
  chassis.moveDistance(WALL_CLEAR_DISTANCE, {.voltMax = 60, .exitRange = 0.25, .timeout = 1500}).waitUntilDone();
  chassis.stop();
  pros::delay(WALL_SETTLE_TIME);

  scoringMech.moveLoadToLow(0, 7500);

  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);
  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);
  logMessage(barc::INFO, "\n[RIGHT MATCH 3] Odom x,y reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // score preload
  chassis
      .moveToPoint(chassis.getOdometry().getPose().x, -24 + chassis.getOdometry().getPose().x,
                   {.voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();

  chassis.turnToPoint(0, -24, {.voltMax = 80, .voltMin = 10, .exitRange = 0.25, .timeout = 1250}).waitUntilDone();

  chassis.moveDistance(-10.5, {.forwards = false,.voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();

  // Finish driving to the goal while LOAD -> LOW runs in the background.
  while (scoringMech.currentPhase != barc::ScoringPhase::IDLE &&
         scoringMech.currentPhase != barc::ScoringPhase::FAULT) {
    pros::delay(10);
  }
  if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
    logMessage(barc::INFO, "[RIGHT MATCH 3] LOAD->LOW failed: %s\n", scoringMech.getPhaseName());
    return;
  }
  scoringMech.toggleClaw();
  pros::delay(150);
  logMessage(barc::INFO, "\n[RIGHT MATCH 3] Preload scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // score yellow cup
  chassis.moveToPoint(-12, -32, {.voltMax = 80, .exitRange = 0.25, .timeout = 800});
  scoringMech.moveClawToPosition(-2750);
  scoringMech.moveCascadeToPosition(0);
  chassis.waitUntilDone();
  chassis.turnToPoint(0, -46, {.voltMax = 70, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();
  chassis.moveToPoint(-17.1, -27.8, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 800}).waitUntilDone();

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
  chassis.turnToPoint(6, 24, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();

  chassis.moveToPoint(-19.3, -41.0, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  scoringMech.moveCascadeToPosition(42000);
  scoringMech.moveClawToPosition(-2000);
  pros::delay(700);
  scoringMech.toggleClaw();
  pros::delay(350);
  chassis.moveDistance(4, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  logMessage(barc::INFO, "\n[RIGHT MATCH 3] Second pin/cup scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // score second yellow cup
  chassis.turnToHeading(0, {.voltMax = 80, .voltMin = 0.25, .exitRange = 1., .timeout = 800}).waitUntilDone();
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
  chassis.moveToPoint(-39.3, -41.1,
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
  chassis.turnToPoint(-24, -46,
                      {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800});
  scoringMech.moveTwoBarAndClawToPosition(-16000, 11000);
  chassis.waitUntilDone();

  chassis.moveToPoint(-32, -43, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();
  pros::delay(150);
  scoringMech.toggleClaw();
  logMessage(barc::INFO, "\n[RIGHT MATCH 3] Third pin/cup scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);
}
