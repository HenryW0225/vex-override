#include "autons.h"
#include "barc/scoringSettings.hpp"
#include "config.hpp"

namespace {
constexpr int TOGGLE_VOLTAGE = 90;
constexpr int TOGGLE_MOVE_BACK_TIME = 350;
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

  // Wall contact gives us a known heading after the Toggle movement.
  const barc::Pose pose = chassis.getOdometry().getPose();
  const float alignedHeading = color == barc::BLUE ? 270.0f : 90.0f;
  chassis.getOdometry().setPose({pose.x, pose.y, alignedHeading}, false);
  pros::delay(100);

  // Move away from the wall so all distance sensors can take useful readings.
  chassis.moveDistance(WALL_CLEAR_DISTANCE, {.voltMax = 60, .exitRange = 0.25, .timeout = 1500}).waitUntilDone();
  chassis.stop();
  pros::delay(WALL_SETTLE_TIME);

  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(150);
  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(150);

  scoringMech.nextState();
  // score preload
  chassis
      .moveToPoint(-24 + chassis.getOdometry().getPose().y, chassis.getOdometry().getPose().y,
                   {.voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();

  int x_at_middle_auto = chassis.getOdometry().getPose().x;
  int y_at_middle_auto = chassis.getOdometry().getPose().y;

  chassis.turnToPoint(-24, 0, {.voltMax = 80, .voltMin = 10, .exitRange = 0.25, .timeout = 1250}).waitUntilDone();

  while (scoringMech.currentPhase != barc::ScoringPhase::IDLE) {
    pros::delay(10);
  }
  scoringMech.moveCascadeToPosition(7500);
  scoringMech.nextState();
  while (scoringMech.currentPhase != barc::ScoringPhase::IDLE) {
    pros::delay(10);
  }

  chassis.moveDistance(-9, {.forwards = false,.voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  // pros::delay(1000);

  // chassis.moveToPoint(-42, -18, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000})
  //     .waitUntilDone();
  pros::delay(300);
  scoringMech.moveClawToPosition(0);
  pros::delay(150);
  scoringMech.toggleClaw();
  pros::delay(150);

  // score yellow cup
  chassis.moveToPoint(-32, -12, {.voltMax = 80, .exitRange = 0.25, .timeout = 800}).waitUntilDone();
  scoringMech.moveClawToPosition(barc::ScoringSettings::LOW_CLAW_POSITION);
  scoringMech.moveCascadeToPosition(0);
  scoringMech.moveClawToPosition(-2800);
  chassis.turnToPoint(-46, 0, {.voltMax = 60, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();
  chassis.moveToPoint(-27.5, -17.5, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 800}).waitUntilDone(); 
  scoringMech.toggleClaw(); 
  pros::delay(350); 
  scoringMech.moveCascadeToPosition(45000);
  pros::delay(500); 
  // chassis.moveToPoint(-36, -12, {.voltMax = 80, .exitRange = 0.25, .timeout = 800}).waitUntilDone();
  chassis.turnToPoint(24, 6, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();
  chassis.moveToPoint(-42, -19.5, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone(); 
  scoringMech.moveClawToPosition(-700);
  pros::delay(150);
  scoringMech.toggleClaw();
  pros::delay(150);

  // scoringMech.openClaw(); 
  // pros::delay(250);

  // score second yellow cup

  // chassis.turnToPoint(-24, -24, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();
  // scoringMech.moveCascadeToPosition(250);
  // chassis.moveToPoint(-24, -24, {.forwards = true, .voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  // chassis.turnToPoint(0, 0, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();
  // chassis.moveToPoint(-43.5, -41.5, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000})
  //     .waitUntilDone();
  // scoringMech.toggleClaw();
  // pros::delay(350);
  // scoringMech.moveCascadeToPosition(7600);
  // chassis.turnToPoint(-36, -68, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();
  // pros::delay(500);
  // chassis.moveToPoint(-44, -25, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
  // scoringMech.openClaw();
  // pros::delay(250);
}
