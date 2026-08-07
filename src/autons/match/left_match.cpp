#include "autons.h"
#include "barc/log.hpp"
#include "barc/scoringSettings.hpp"
#include "config.hpp"

namespace {
constexpr int TOGGLE_VOLTAGE = 120;
constexpr int TOGGLE_MOVE_BACK_TIME = 300;
constexpr int TOGGLE_MOVE_FWD_TIME = 150;
constexpr int TOGGLE_STOP_TIME = 75;
constexpr int WALL_SETTLE_TIME = 150;
constexpr float WALL_CLEAR_DISTANCE = 6;
} // namespace

void auton::leftMatch() {

  //  Red Left is the reference position; Blue is rotated 180 degrees.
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

  scoringMech.moveLoadToLow(0, 7500);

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

  chassis.moveDistance(-10.5, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();

  // Finish driving to the goal while LOAD -> LOW runs in the background.
  while (scoringMech.currentPhase != barc::ScoringPhase::IDLE &&
         scoringMech.currentPhase != barc::ScoringPhase::FAULT) {
    pros::delay(10);
  }
  if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
    logMessage(barc::INFO, "[LEFT AUTON] LOAD->LOW failed: %s\n", scoringMech.getPhaseName());
    return;
  }
  // pros::delay(1000);

  // chassis.moveToPoint(-42, -18, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000})
  //     .waitUntilDone();
  // pros::delay(300);
  // pros::delay(150);
  scoringMech.toggleClaw();
  pros::delay(150);
  logMessage(barc::INFO, "\n[LEFT AUTON] Preload scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  // score yellow cup
  chassis.moveToPoint(-32, -12, {.voltMax = 80, .exitRange = 0.25, .timeout = 800});
  scoringMech.moveClawToPosition(-2750);
  scoringMech.moveCascadeToPosition(0);
  chassis.waitUntilDone();
  chassis.turnToPoint(-46, 0, {.voltMax = 70, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();
  chassis.moveToPoint(-27.8, -17.1, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 800})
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

  chassis.moveToPoint(-41.0, -19.3, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();
  scoringMech.moveCascadeToPosition(41000);
  scoringMech.moveClawToPosition(-2000);
  pros::delay(700);
  scoringMech.toggleClaw();
  pros::delay(350);
  chassis.moveDistance(4, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  logMessage(barc::INFO, "\n[LEFT AUTON] Second pin/cup scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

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
  logMessage(barc::INFO, "\n[LEFT AUTON] Third pin/cup scored: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);*/
}
