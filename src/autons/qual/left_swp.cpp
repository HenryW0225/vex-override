#include "autons.h"
#include "config.hpp"

void auton::leftSwp() {
  // set inital position
  barc::Pose pose = chassis.getOdometry().getPose();
  chassis.getOdometry().setPose({36 - pose.y, pose.x, 270 + pose.theta}, false);

  // toggle the roller twice
  scoringMech.toggleRaise();
  scoringMech.moveCascadeTo(360);
  scoringMech.waitForCascade(1500);
  scoringMech.moveIntake(12000);
  pros::delay(500);
  scoringMech.moveIntake(0);

  // score preload
  chassis.moveToPoint(52, 18, {.forwards = false, .voltMax = 120, .voltMin = 10, .exitRange = 1, .timeout = 600});
  scoringMech.moveCascadeTo(0);
  scoringMech.waitForCascade(1500);
  scoringMech.toggleClaw();
  pros::delay(100);

  // grab the pin + cup near the wall
  chassis.moveToPoint(55, 15, {.voltMax = 120, .voltMin = 10, .exitRange = 1, .timeout = 600});
}
