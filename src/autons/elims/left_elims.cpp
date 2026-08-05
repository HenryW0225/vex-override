#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {
constexpr int TOGGLE_VOLTAGE = 90;
constexpr int TOGGLE_MOVE_BACK_TIME = 300;
constexpr int TOGGLE_MOVE_FWD_TIME = 150;
constexpr int TOGGLE_STOP_TIME = 75;
constexpr int WALL_SETTLE_TIME = 150;
constexpr float WALL_CLEAR_DISTANCE = 6;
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
  scoringMech.moveLoadToLow(-800, 31500);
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
  pros::delay(150);
  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);

  logMessage(barc::INFO, "\n[LEFT ELIMS] Odom x,y reset: %.3f seconds\n\n", overallStopwatch.get() / 1000.0);

  chassis.moveToPoint(-22-chassis.getOdometry().getPose().y, chassis.getOdometry().getPose().y, {.voltMax = 50, .exitRange = 0.25, .timeout = 1250}).waitUntilDone();
  chassis
      .turnToHeading(225, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();
  pros::delay(100);
  chassis.moveToPoint(-26.18, 17.82, {.forwards = false, .voltMax = 35, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();

  scoringMech.moveCascadeToPosition(24000);
  pros::delay(300);
  scoringMech.toggleClawPiston();
  pros::delay(200);

  scoringMech.moveCascadeToPosition(0);
  scoringMech.moveClawToPosition(-2000);
  pros::delay(650);
  scoringMech.toggleClawPiston();
  pros::delay(150);

  scoringMech.moveCascadeToPosition(60000);
  chassis.moveToPoint(-36, 12, {.voltMax = 80, .exitRange = 0.5, .timeout = 800}).waitUntilDone();
  chassis.turnToPoint(-48, 24, {.forwards = false, .voltMax = 80, .exitRange = 0.5, .timeout = 800}).waitUntilDone();
  scoringMech.moveClawToPosition(-2000);
  pros::delay(600);
  chassis.moveToPoint(-42, 18, {.forwards = false, .voltMax = 80, .exitRange = 0.5, .timeout = 800}).waitUntilDone();
  scoringMech.toggleClawPiston();




  

 // chassis.moveToPoint(-30, 12, {.voltMax = 80, .exitRange = 0.25, .timeout = 1000}).waitUntilDone();
}
