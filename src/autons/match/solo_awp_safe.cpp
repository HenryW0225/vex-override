#include "autons.h"
#include "config.hpp"

using namespace barc;

void auton::solo_awp_safe() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 - 7.25f + chassis.getOdometry().getPose().y,
                                   24 - 6.375f - chassis.getOdometry().getPose().x,
                                   90 + chassis.getOdometry().getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 - 7.25f + chassis.getOdometry().getPose().y,
                                   -24 + 6.375f - chassis.getOdometry().getPose().x,
                                   90 + chassis.getOdometry().getPose().theta},
                                  false);
  }

  // wing up
  wingPiston.setValue(true);
  scorer.setArmTargetGoal(LONG_GOAL);

  // move to loader
  if (side == RIGHT) {
    chassis.moveToPoint(chassis.getOdometry().getPose().x, 44.25, {.voltMax = 80, .voltMin = 10, .exitRange = 1})
        .waitUntilDone();
  } else {
    chassis.moveToPoint(chassis.getOdometry().getPose().x, 44.25, {.voltMax = 80, .voltMin = 10, .exitRange = 1})
        .waitUntilDone();
  }
  loaderPiston.setValue(true);
  scorer.setIntakeDirection(INTAKE);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(40);
  pros::delay(700);
  chassis.move(15);
  pros::delay(350);

  // drive back to goal
  chassis.moveToPoint(-34, 47.75, {.forwards = false, .voltMin = 60, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  loaderPiston.setValue(false);
  // if ((reduce_negative_180_to_180(chassis.getOdometry().getPose(false).theta) - (-90)) > 1)
  //   chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-30);
  pros::delay(400);
  chassis.move(-15);
  scorer.score(127);
  pros::delay(100);
  scorer.score(90);
  pros::delay(500);

  // intake 3-block cluster
  chassis.turnToPoint(-24, 22, {.exitRange = 3}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(127);
  chassis.moveToPoint(-24, 22, {.voltMax = 70, .voltMin = 35, .exitRange = 12}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-24, 22, {.voltMax = 35, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  loaderPiston.setValue(false);

  if (side == RIGHT) {
    // score into low goal
    chassis.turnToPoint(-13, 14.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-13, 14.5, {.voltMin = 20, .exitRange = 3}).waitUntilDone();
    chassis.move(20);
    pros::delay(200);
    scorer.setIntakeVoltage(60);
    scorer.setIntakeDirection(OUTTAKE);
    pros::delay(100);
    chassis.moveDistance(-2, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    scorer.setIntakeVoltage(80);
    pros::delay(700);

    // drive to 3-block cluster
    chassis.moveDistance(-8, {.forwards = false, .voltMin = 15, .exitRange = 2}).waitUntilDone();
    chassis.turnToPoint(-22.25, -25, {.exitRange = 2}).waitUntilDone();
    scorer.setIntakeVoltage(127);
    scorer.setIntakeDirection(INTAKE);

    // intake 3-block cluster
    chassis.moveToPoint(-23, -25, {.voltMax = 100, .voltMin = 40, .exitRange = 20}).waitUntilDone();
    loaderPiston.setValue(true);
    chassis.moveToPoint(-23, -25, {.voltMax = 40, .voltMin = 10, .exitRange = 2, .timeout = 1300}).waitUntilDone();
    pros::delay(100);
    loaderPiston.setValue(false);
    chassis.moveDistance(-6, {.forwards = false, .voltMin = 15, .exitRange = 2}).waitUntilDone();
  } else {
    // drive to upper center goal
    scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
    chassis.turnToPoint(-13, 13, {.forwards = false, .voltMin = 10, .exitRange = 5, .timeout = 700}).waitUntilDone();
    chassis.moveToPoint(-13, 13, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
    chassis.move(-45);
    pros::delay(100);
    chassis.move(-15);
    scorer.score(127);
    pros::delay(100);
    scorer.score(45);
    pros::delay(800);
    loaderPiston.setValue(false);

    // drive to 3-block cluster
    chassis.moveDistance(10, {.voltMin = 15, .exitRange = 2}).waitUntilDone();
    chassis.turnToPoint(-23.5, -25, {.exitRange = 2}).waitUntilDone();
    scorer.setIntakeVoltage(127);
    scorer.setIntakeDirection(INTAKE);
    scorer.setArmTargetGoal(barc::LONG_GOAL);

    // intake 3-block cluster
    chassis.moveToPoint(-24.5, -26, {.voltMax = 100, .voltMin = 40, .exitRange = 20}).waitUntilDone();
    loaderPiston.setValue(true);
    chassis.moveToPoint(-24.5, -26, {.voltMax = 40, .voltMin = 10, .exitRange = 2, .timeout = 1300}).waitUntilDone();
    pros::delay(100);
    loaderPiston.setValue(false);
    chassis.moveDistance(-6, {.forwards = false, .voltMin = 15, .exitRange = 2}).waitUntilDone();
  }

  if (wingConfig == ENABLED) {

    // drive to blocks under goal
    if (side == RIGHT) {
      chassis.turnToPoint(-7.75, -40, {.voltMin = 15, .exitRange = 2}).waitUntilDone();
      chassis.moveToPoint(-7.75, -40, {.voltMax = 80, .voltMin = 20, .exitRange = 7}).waitUntilDone();
      // loaderPiston.setValue(true);
      chassis.moveToPoint(-7.75, -40, {.voltMax = 20, .voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();
    } else {
      chassis.turnToPoint(-12, -40, {.voltMin = 15, .exitRange = 2}).waitUntilDone();
      chassis.moveToPoint(-12, -40, {.voltMax = 80, .voltMin = 20, .exitRange = 7}).waitUntilDone();
      // loaderPiston.setValue(true);
      chassis.moveToPoint(-12, -40, {.voltMax = 20, .voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();
    }
    // pros::delay(0);
    // chassis.moveDistance(-10, {.forwards = false, .voltMin = 20, .exitRange = 2});
    // chassis.waitUntilDistance(5);
    // loaderPiston.setValue(false);
    // chassis.waitUntilDone();
    // chassis.moveDistance(6, {.voltMin = 20, .exitRange = 2}).waitUntilDone();

    if (side == RIGHT) {
      // come back to middle goal and score
      chassis.moveToPoint(-17, -19, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
      chassis.turnToPoint(-14.5, -13.5, {.forwards = false, .voltMin = 15, .exitRange = 2, .timeout = 700})
          .waitUntilDone();
      chassis.moveToPoint(-14.5, -13.5, {.forwards = false, .voltMin = 15, .exitRange = 2, .timeout = 1000})
          .waitUntilDone();
      chassis.move(-45);
      pros::delay(200);
      chassis.move(-40);
      scorer.setHoodOverrideEnabled(true);
      hoodPiston.setValue(true);
      scorer.score(40);
      chassis.move(-15);
      pros::delay(1000);
      chassis.moveDistance(3, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      scorer.setHoodOverrideEnabled(false);
    } else {
      // move to middle
      chassis.moveToPoint(-22.5, -24, {.forwards = false, .voltMax = 100, .voltMin = 20, .exitRange = 1.5})
          .waitUntilDone();
      scorer.setIntakeDirection(INTAKE);
      loaderPiston.setValue(false);

      // score 4 blocks in middle goal
      chassis.turnToPoint(-13.5, -12.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
      chassis.moveToPoint(-13.5, -12.5, {.voltMin = 40, .exitRange = 3}).waitUntilDone();
      chassis.move(20);
      pros::delay(200);
      scorer.setIntakeVoltage(60);
      scorer.setIntakeDirection(OUTTAKE);
      chassis.moveDistance(-2, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      scorer.setIntakeVoltage(85);
      pros::delay(500);
    }

  } else {

    if (side == RIGHT) {
      // come back to middle goal and score
      scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
      chassis.turnToPoint(-14.5, -13.5, {.forwards = false, .voltMin = 15, .exitRange = 2, .timeout = 700})
          .waitUntilDone();
      chassis.moveToPoint(-14.5, -13.5, {.forwards = false, .voltMin = 15, .exitRange = 2, .timeout = 1000})
          .waitUntilDone();
      chassis.move(-45);
      pros::delay(200);
      chassis.move(-40);
      scorer.setHoodOverrideEnabled(true);
      hoodPiston.setValue(true);
      scorer.score(45);
      chassis.move(-15);
      pros::delay(1000);
      chassis.moveDistance(3, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      scorer.setHoodOverrideEnabled(false);
    } else {
      // move to middle
      scorer.setIntakeDirection(INTAKE);
      loaderPiston.setValue(false);

      // score 4 blocks in middle goal
      chassis.turnToPoint(-13, -13, {.exitRange = 2}).waitUntilDone();
      chassis.moveToPoint(-13, -13, {.voltMin = 40, .exitRange = 3}).waitUntilDone();
      chassis.move(20);
      pros::delay(200);
      scorer.setIntakeVoltage(60);
      scorer.setIntakeDirection(OUTTAKE);
      chassis.moveDistance(-2, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      scorer.setIntakeVoltage(80);
      pros::delay(900);
    }
  }

  // auton end
  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  chassis.move(0);
  scorer.setIntakeDirection(OFF);
}