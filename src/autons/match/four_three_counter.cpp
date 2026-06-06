#include "autons.h"
#include "barc/scorer.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include <sys/_intsup.h>

using namespace barc;

void auton::four_three_counter() {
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
    chassis.moveToPoint(chassis.getOdometry().getPose().x, 43.5, {.voltMax = 80, .voltMin = 10, .exitRange = 1})
        .waitUntilDone();
  } else {
    chassis.moveToPoint(chassis.getOdometry().getPose().x, 44.25, {.voltMax = 80, .voltMin = 10, .exitRange = 1})
        .waitUntilDone();
  }
  loaderPiston.setValue(true);
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(127);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(40);
  pros::delay(600);
  chassis.move(15);
  if (side == RIGHT) {
    pros::delay(450);
  } else {
    pros::delay(400);
  }

  // drive back to goal
  if (side == RIGHT) {
    chassis.moveToPoint(-34, 48, {.forwards = false, .voltMin = 60, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  } else {
    chassis.moveToPoint(-34, 48, {.forwards = false, .voltMin = 60, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  }
  // if ((reduce_negative_180_to_180(chassis.getOdometry().getPose(false).theta) - (-90)) > 1)
  //   chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-60);
  pros::delay(300);
  chassis.move(-15);
  pros::delay(150);
  scorer.score(127);
  pros::delay(100);
  scorer.score(70);
  pros::delay(550);
  loaderPiston.setValue(false);

  // get ready to wing
  if (side == LEFT) {
    chassis.turnToHeading(210, {.voltMin = 40, .exitRange = 5}).waitUntilDone();
    chassis.moveDistance(5, {.voltMin = 20, .exitRange = 1.5}).waitUntilDone();
    chassis.turnToHeading(270, {.forwards = false, .voltMin = 15, .exitRange = 4}).waitUntilDone();
    wingPiston.setValue(false);
    pros::delay(1000);
    chassis.moveDistance(-10, {.forwards = false, .voltMin = 70, .exitRange = 4}).waitUntilDone();
  } else {
    chassis.turnToHeading(210, {.voltMin = 40, .exitRange = 5}).waitUntilDone();
    chassis.moveDistance(5, {.voltMin = 20, .exitRange = 1.5}).waitUntilDone();
    chassis.turnToHeading(270, {.forwards = false, .voltMin = 15, .exitRange = 4}).waitUntilDone();
    wingPiston.setValue(false);
    pros::delay(1000);
    chassis.moveDistance(-10, {.forwards = false, .voltMin = 70, .exitRange = 4}).waitUntilDone();
  }

  // wing blocks
  chassis.move(-100);
  int i = 0;
  while (fabs(chassis.getOdometry().getPose().x) > 16) {
    pros::delay(10);
    i++;
  }
  logMessage(DEBUG, "Within 16 inches after %d ms.\n", (i * 10 + 100));
  if (side == LEFT) {
    chassis.move(0, -20);
  } else {
    chassis.move(-20, 0);
  }
  pros::delay(100);

  wingPiston.setValue(true);
  chassis.moveToPoint(-32, 40, {.voltMax = 100, .voltMin = 10, .exitRange = 1.5}).waitUntilDone();

  if (side == RIGHT) {
    // intake 3-block cluster
    chassis.turnToPoint(-23.5, 24, {.voltMin = 20, .exitRange = 3, .timeout = 800}).waitUntilDone();
    scorer.setIntakeDirection(INTAKE);
    chassis.moveToPoint(-23.5, 24, {.voltMax = 90, .voltMin = 40, .exitRange = 12}).waitUntilDone();
    loaderPiston.setValue(true);
    chassis.moveToPoint(-23.5, 24, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    loaderPiston.setValue(false);

    // drive to blocks under goal
    if (side == RIGHT) {
      chassis.turnToPoint(-11, 41.5, {.voltMin = 15, .exitRange = 2}).waitUntilDone();
      chassis.moveToPoint(-11, 41.5, {.voltMax = 80, .voltMin = 20, .exitRange = 7}).waitUntilDone();
      loaderPiston.setValue(true);
      chassis.moveToPoint(-11, 41.5, {.voltMax = 20, .voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();
    } else {
      chassis.turnToPoint(-12, 41, {.voltMin = 15, .exitRange = 2}).waitUntilDone();
      chassis.moveToPoint(-12, 41, {.voltMax = 80, .voltMin = 20, .exitRange = 7}).waitUntilDone();
      loaderPiston.setValue(true);
      chassis.moveToPoint(-12, 41, {.voltMax = 20, .voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();
    }
    chassis.moveDistance(-10, {.forwards = false, .voltMin = 20, .exitRange = 2});
    chassis.waitUntilDistance(5);
    loaderPiston.setValue(false);
    chassis.waitUntilDone();
    chassis.moveDistance(6, {.voltMin = 20, .exitRange = 2}).waitUntilDone();

    if (side == LEFT) {
      // come back to middle goal and score
      chassis.moveToPoint(-17, 19, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
      chassis.turnToPoint(-14.5, 13.5, {.forwards = false, .voltMin = 15, .exitRange = 2, .timeout = 700})
          .waitUntilDone();
      chassis.moveToPoint(-14.5, 13.5, {.forwards = false, .voltMin = 15, .exitRange = 2, .timeout = 1000})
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
      chassis.moveToPoint(-22.5, 24, {.forwards = false, .voltMax = 100, .voltMin = 20, .exitRange = 1.5})
          .waitUntilDone();
      scorer.setIntakeDirection(INTAKE);
      loaderPiston.setValue(false);

      // score 4 blocks in middle goal
      chassis.turnToPoint(-13.5, 13.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
      chassis.moveToPoint(-13.5, 13.5, {.voltMin = 40, .exitRange = 3}).waitUntilDone();
      chassis.move(20);
      pros::delay(200);
      scorer.setIntakeVoltage(60);
      scorer.setIntakeDirection(OUTTAKE);
      chassis.moveDistance(-2, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      scorer.setIntakeVoltage(127);
      pros::delay(900);
    }
  }

  // wait until almost end of auton
  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  scorer.setIntakeDirection(OFF);
  chassis.move(0);
}