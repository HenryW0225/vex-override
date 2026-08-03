#include "autons.h"
#include "config.hpp"

namespace {
constexpr int TOGGLE_SPEED = 300;
constexpr int TOGGLE_MOVE_TIME = 150;
constexpr int TOGGLE_STOP_TIME = 75;
constexpr int WALL_SETTLE_TIME = 100;
constexpr float WALL_CLEAR_DISTANCE = 4.0f;
} // namespace

void auton::leftMatch() {
  // Red Left is the reference position; Blue is rotated 180 degrees.
  setMatchStartPosition(15, -62, 25);

  // Move only the left drivetrain to set the Toggle and square against the wall.
  rightMotors.move_velocity(0);
  leftMotors.move_velocity(-TOGGLE_SPEED);
  pros::delay(TOGGLE_MOVE_TIME);

  leftMotors.move_velocity(0);
  pros::delay(TOGGLE_STOP_TIME);

  leftMotors.move_velocity(TOGGLE_SPEED);
  pros::delay(TOGGLE_MOVE_TIME);

  leftMotors.move_velocity(-TOGGLE_SPEED);
  pros::delay(TOGGLE_MOVE_TIME);

  leftMotors.move_velocity(0);

  pros::delay(WALL_SETTLE_TIME);

  // Wall contact gives us a known heading after the Toggle movement.
  const barc::Pose pose = chassis.getOdometry().getPose();
  const float alignedHeading = color == barc::BLUE ? 180.0f : 0.0f;
  chassis.getOdometry().setPose({pose.x, pose.y, alignedHeading}, false);

  // Move away from the wall so all distance sensors can take useful readings.
  chassis.moveDistance(WALL_CLEAR_DISTANCE, {.voltMax = 60, .exitRange = 0.25, .timeout = 1500}).waitUntilDone();
  chassis.stop();
  pros::delay(WALL_SETTLE_TIME);

  distanceReset.fullReset(chassis, chassis.getOdometry());
}
