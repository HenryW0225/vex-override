#include "autons.h"
#include "config.hpp"

namespace {
constexpr int TOGGLE_VOLTAGE = 90;
constexpr int TOGGLE_MOVE_BACK_TIME = 350;
constexpr int TOGGLE_MOVE_FWD_TIME = 150;
constexpr int TOGGLE_STOP_TIME = 75;
constexpr int WALL_SETTLE_TIME = 150;
constexpr float WALL_CLEAR_DISTANCE = 6;
} // namespace

void auton::rightMatch() {
  // Mirror of Red Left across the field's vertical centerline.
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

  // Wall contact gives us a known heading after the Toggle movement.
  const barc::Pose pose = chassis.getOdometry().getPose();
  const float alignedHeading = color == barc::BLUE ? 180.0f : 0.0f;
  chassis.getOdometry().setPose({pose.x, pose.y, alignedHeading}, false);
  pros::delay(100);
  scoringMech.nextState();

  // Move away from the wall so all distance sensors can take useful readings.
  chassis.moveDistance(WALL_CLEAR_DISTANCE, {.voltMax = 60, .exitRange = 0.25, .timeout = 1500}).waitUntilDone();
  chassis.stop();
  pros::delay(WALL_SETTLE_TIME);

  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);

  // Score preload.
  chassis
      .moveToPoint(chassis.getOdometry().getPose().x, -24 + chassis.getOdometry().getPose().x,
                   {.voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();

  const int xAtMiddle = chassis.getOdometry().getPose().x;
  const int yAtMiddle = chassis.getOdometry().getPose().y;

  chassis.turnToPoint(0, -24, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();
  scoringMech.nextState();
  scoringMech.simpleCascade(1000);

  chassis.moveToPoint(-18, -42, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();

  // Score yellow cup.
  chassis.moveToPoint(xAtMiddle, yAtMiddle, {.voltMax = 80, .exitRange = 0.25, .timeout = 800}).waitUntilDone();

  chassis.turnToPoint(0, -48, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();

  chassis.moveToPoint(-20, -30, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 800})
      .waitUntilDone();

  chassis.moveToPoint(xAtMiddle, yAtMiddle, {.voltMax = 80, .exitRange = 0.25, .timeout = 800}).waitUntilDone();

  chassis.turnToPoint(0, -24, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();

  chassis.moveToPoint(-18, -42, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();

  pros::delay(500); // scoring

  // Score second yellow cup.
  chassis.turnToPoint(-24, -24, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();

  chassis.moveToPoint(-24, -24, {.forwards = true, .voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();

  chassis.turnToPoint(0, 0, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();

  chassis.moveToPoint(-41.5, -43.5, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();

  chassis.turnToPoint(-68, -36, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 800}).waitUntilDone();

  chassis.moveToPoint(-25, -44, {.forwards = false, .voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();
}
