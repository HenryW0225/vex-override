#include "autons.h"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::solo_awp() {
  // constants
  // Pose longGoalBottomLeft = {-21, -48};
  // float distanceFromAlignerToCenter = 7.25;

  if (side == RIGHT)
    side = LEFT;

  chassis.getOdometry().setPose({-48 - 7.25f + chassis.getOdometry().getPose().y,
                                 -24 + 6.375f - chassis.getOdometry().getPose().x,
                                 90 + chassis.getOdometry().getPose().theta},
                                false);

  // wing up
  wingPiston.setValue(true);
  scorer.setArmTargetGoal(LONG_GOAL);

  // intake block from partner
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(127);
  chassis.moveDistance(7, {.voltMax = 80, .voltMin = 10, .exitRange = 1.5}).waitUntilDone();

  // move to loader
  chassis
      .moveToPoint(chassis.getOdometry().getPose().x, -46.5,
                   {.forwards = false, .voltMax = 100, .voltMin = 35, .exitRange = 15})
      .waitUntilDone();
  chassis
      .moveToPoint(chassis.getOdometry().getPose().x, -46.5,
                   {.forwards = false, .voltMax = 35, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  loaderPiston.setValue(true);
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(35);
  pros::delay(800);
  chassis.move(15);
  pros::delay(350);

  // drive back to goal
  chassis.moveToPoint(-34, -47.25, {.forwards = false, .voltMin = 60, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  loaderPiston.setValue(false);
  // if ((reduce_negative_180_to_180(chassis.getOdometry().getPose(false).theta) - (-90)) > 1)
  //   chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-50);
  pros::delay(400);
  scorer.score(127);
  pros::delay(100);
  scorer.score(90);
  pros::delay(100);
  chassis.move(-15);
  pros::delay(400);

  // intake 3-block cluster
  chassis.turnToPoint(-23.75, -23, {.voltMin = 20, .exitRange = 3, .timeout = 800}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(127);
  chassis.moveToPoint(-23.75, -23, {.voltMax = 110, .voltMin = 65, .exitRange = 11.5}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-23.75, -23, {.voltMax = 65, .voltMin = 40, .exitRange = 3}).waitUntilDone();
  loaderPiston.setValue(false);

  // intake 3-block cluster
  chassis.moveToPoint(-24.5, 24, {.voltMax = 110, .voltMin = 65, .exitRange = 20}).waitUntilDone();
  // loaderPiston.setValue(true);
  chassis.moveToPoint(-24.5, 24, {.voltMax = 65, .voltMin = 40, .exitRange = 3, .timeout = 1300}).waitUntilDone();
  // pros::delay(100);
  // loaderPiston.setValue(false);

  // drive to goal
  // PID tempGoalCurvePID{7.0, 0, 10};
  chassis.moveToPoint(-38.5, 48.2, {.voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  chassis.stop();
  pros::delay(100);
  chassis.turnToHeading(270, {.exitRange = 1, .timeout = 500}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-80);
  pros::delay(600);
  chassis.move(-15);
  scorer.score(127);
  pros::delay(100);
  scorer.score(90);
  pros::delay(500);

  // drive to loader
  loaderPiston.setValue(true);
  chassis.moveToPoint(-54.5, 47.25, {.voltMax = 80, .voltMin = 40, .exitRange = 4, .timeout = 1000}).waitUntilDone();

  // intake from loader
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(127);
  chassis.move(30);
  pros::delay(500);
  chassis.move(15);
  pros::delay(250);

  // drive to upper center goal
  chassis.move(-25);
  pros::delay(200);
  chassis.move(0);
  pros::delay(100);

  scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
  scorer.setIntakeDirection(OFF);
  loaderPiston.setValue(false);
  PID curvePIDUpperGoal = {3.0, 0, 10};
  chassis
      .moveToPoint(-15.25, 13.5,
                   {.forwards = false, .voltMax = 100, .voltMin = 45, .exitRange = 3, .curvePID = &curvePIDUpperGoal})
      .waitUntilDone();

  chassis.move(-45);
  pros::delay(200);
  chassis.move(-10);

  scorer.setHoodOverrideEnabled(true);
  hoodPiston.setValue(true);
  scorer.score(127);
  pros::delay(100);
  scorer.score(45);

  // auton end
  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  chassis.move(0);
  scorer.setIntakeDirection(OFF);
}