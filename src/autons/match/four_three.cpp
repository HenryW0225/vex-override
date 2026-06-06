#include "autons.h"
#include "barc/scorer.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include <sys/_intsup.h>

using namespace barc;

void auton::four_three() {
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
  scorer.score(90);
  pros::delay(550);
  loaderPiston.setValue(false);

  if (side == RIGHT) {
    // intake 3-block cluster
    chassis.turnToPoint(-24, 24, {.voltMin = 20, .exitRange = 3, .timeout = 800}).waitUntilDone();
    scorer.setIntakeDirection(INTAKE);
    chassis.moveToPoint(-24, 24, {.voltMax = 90, .voltMin = 40, .exitRange = 12}).waitUntilDone();
    loaderPiston.setValue(true);
    chassis.moveToPoint(-24, 24, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    loaderPiston.setValue(false);

    // score into low goal
    chassis.turnToPoint(-13, 14.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-13, 14.5, {.voltMin = 20, .exitRange = 3}).waitUntilDone();
    chassis.move(20);
    pros::delay(200);
    scorer.setIntakeVoltage(60);
    scorer.setIntakeDirection(OUTTAKE);
    chassis.moveDistance(-2, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    scorer.setIntakeVoltage(127);
    pros::delay(900);

    if (wingConfig == ENABLED) {
      scorer.setIntakeDirection(OFF);
      chassis.moveToPoint(-33.75, 35.25, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1})
          .waitUntilDone();
      scorer.setIntakeDirection(INTAKE);
      scorer.setIntakeVoltage(127);
      chassis.turnToHeading(270, {.exitRange = 1.5}).waitUntilDone();
      wingPiston.setValue(false);

      // wing blocks
      chassis.move(-60);
      int i = 0;
      while (fabs(chassis.getOdometry().getPose().x) > 16) {
        pros::delay(10);
        i++;
      }
      logMessage(DEBUG, "Within 16 inches after %d ms.\n", (i * 10 + 100));
      logMessage(DEBUG, "Overall time: %.3lf seconds.\n", (overallStopwatch.get() / 1000.0));
      if (side == LEFT) {
        chassis.move(0, -20);
      } else {
        chassis.move(-20, 0);
      }
    }

    // wait until almost end of auton
    while ((overallStopwatch.get() / 1000.0) < 15) {
      pros::delay(10);
    }

    scorer.setIntakeDirection(OFF);
    chassis.move(0);
  } else {
    // intake 3-block cluster
    chassis.turnToPoint(-23.75, 21, {.voltMin = 20, .exitRange = 3, .timeout = 800}).waitUntilDone();
    scorer.setIntakeDirection(INTAKE);
    scorer.setIntakeVoltage(127);
    chassis.moveToPoint(-23.75, 21, {.voltMax = 70, .voltMin = 30, .exitRange = 12}).waitUntilDone();
    loaderPiston.setValue(true);
    chassis.moveToPoint(-23.75, 21, {.voltMax = 30, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    loaderPiston.setValue(false);

    // drive to upper center goal
    scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
    chassis.turnToPoint(-10, 10, {.forwards = false, .voltMin = 10, .exitRange = 5, .timeout = 700}).waitUntilDone();
    chassis.moveToPoint(-14, 12, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
    chassis.move(-45);
    pros::delay(100);
    scorer.setHoodOverrideEnabled(true);
    hoodPiston.setValue(true);
    scorer.score(45);
    chassis.move(-15);
    pros::delay(900);
    loaderPiston.setValue(false);

    if (wingConfig == ENABLED) {
      chassis.moveToPoint(-30, 36.75, {.voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
      scorer.setHoodOverrideEnabled(false);
      chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
      wingPiston.setValue(false);

      // wing blocks
      chassis.move(-60);
      int i = 0;
      while (fabs(chassis.getOdometry().getPose().x) > 16) {
        pros::delay(10);
        i++;
      }
      logMessage(DEBUG, "Within 16 inches after %d ms.\n", (i * 10 + 100));
      logMessage(DEBUG, "Overall time: %.3lf seconds.\n", (overallStopwatch.get() / 1000.0));
      if (side == LEFT) {
        chassis.move(0, -20);
      } else {
        chassis.move(-20, 0);
      }
    } else {
      pros::delay(500);
      chassis.moveDistance(6, {.voltMin = 20, .exitRange = 2}).waitUntilDone();
      scorer.setHoodOverrideEnabled(false);
      chassis.move(-30);
      pros::delay(400);
      chassis.move(-10);
    }

    // wait until almost end of auton
    while ((overallStopwatch.get() / 1000.0) < 15) {
      pros::delay(10);
    }

    scorer.setIntakeDirection(OFF);
    chassis.move(0);
  }

  chassis.move(0);
}