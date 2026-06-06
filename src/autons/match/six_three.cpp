#include "autons.h"
#include "barc/scorer.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include <sys/_intsup.h>

using namespace barc;

void auton::six_three() {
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

  scorer.setArmTargetGoal(LONG_GOAL);
  wingPiston.setValue(true);

  // intake 3-block cluster
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(127);
  chassis.moveToPoint(-37, 17.625, {.voltMin = 80, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 24, {.voltMax = 80, .voltMin = 30, .exitRange = 2.5});
  chassis.waitUntilDistance(3);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();
  loaderPiston.setValue(false);

  // drive to blocks under goal
  if (side == RIGHT) {
    chassis.moveToPoint(-13, 26, {.voltMax = 100, .voltMin = 20, .exitRange = 2}).waitUntilDone();
    chassis.turnToPoint(-9, 41, {.voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
    chassis.moveToPoint(-9, 41, {.voltMax = 60, .voltMin = 20, .exitRange = 7}).waitUntilDone();
    chassis.moveToPoint(-9, 41, {.voltMax = 20, .voltMin = 10, .exitRange = 1});
  } else {
    chassis.moveToPoint(-13, 26, {.voltMax = 100, .voltMin = 20, .exitRange = 2}).waitUntilDone();
    chassis.turnToPoint(-8, 41, {.voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
    chassis.moveToPoint(-8, 41, {.voltMax = 60, .voltMin = 20, .exitRange = 7}).waitUntilDone();
    chassis.moveToPoint(-8, 41, {.voltMax = 20, .voltMin = 10, .exitRange = 1});
  }
  chassis.waitUntilDistance(3);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();
  // pros::delay(300);

  // drive back and drive forward to get block
  chassis.moveDistance(-7, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  loaderPiston.setValue(false);
  chassis.moveDistance(6, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // drive to goal
  chassis.moveDistance(-8, {.forwards = false, .exitRange = 3}).waitUntilDone();
  chassis.moveToPoint(-36.5, 47.5, {.forwards = false, .voltMax = 70, .exitRange = 1}).waitUntilDone();
  pros::delay(100);
  chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();

  // drive back to goal
  chassis.move(-60);
  pros::delay(400);

  // score blocks in the goal
  chassis.move(-20);
  scorer.score(127);
  pros::delay(100);
  scorer.score(90);
  pros::delay(600);

  // drive to loader
  loaderPiston.setValue(true);
  if (side == LEFT) {
    chassis.moveToPoint(-55, 48.75, {.voltMax = 80, .voltMin = 35, .exitRange = 2}).waitUntilDone();
  } else {
    chassis.moveToPoint(-55, 48, {.voltMax = 80, .voltMin = 35, .exitRange = 2}).waitUntilDone();
  }

  // intake from loader
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(127);
  chassis.move(35);
  pros::delay(500);
  chassis.move(15);
  if (side == RIGHT) {
    pros::delay(250);
  } else {
    pros::delay(150);
  }

  if (side == RIGHT) {
    // move to middle
    chassis.moveDistance(-8, {.forwards = false, .voltMin = 10, .exitRange = 2}).waitUntilDone();
    scorer.setIntakeDirection(INTAKE);
    loaderPiston.setValue(false);

    // score 4 blocks in middle goal
    chassis.turnToPoint(-11.25, 14, {.exitRange = 2}).waitUntilDone();
    chassis.moveToPoint(-12.25, 14, {.voltMin = 40, .exitRange = 3}).waitUntilDone();
    chassis.move(20);
    pros::delay(200);
    scorer.setIntakeVoltage(60);
    scorer.setIntakeDirection(OUTTAKE);
    chassis.moveDistance(-2, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    scorer.setIntakeVoltage(127);
    pros::delay(900);

    if (wingConfig == ENABLED) {
      chassis.moveToPoint(-34, 35.75, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1})
          .waitUntilDone();
      chassis.turnToHeading(270, {.exitRange = 1}).waitUntilDone();
      wingPiston.setValue(false);

      // wing blocks
      chassis.move(-60);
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
    }

    // wait until almost end of auton
    while ((overallStopwatch.get() / 1000.0) < 15) {
      pros::delay(10);
    }

    scorer.setIntakeDirection(OFF);
    chassis.move(0);
  } else {
    // drive to upper center goal
    chassis.move(-30);
    pros::delay(300);
    scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
    chassis.turnToPoint(-14, 12.5, {.forwards = false, .voltMin = 10, .exitRange = 5, .timeout = 700}).waitUntilDone();
    chassis.moveToPoint(-14, 12.5, {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 1000})
        .waitUntilDone();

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

    // drive forward at auton end
    while ((overallStopwatch.get() / 1000.0) < 15) {
      pros::delay(10);
    }

    scorer.setIntakeDirection(OFF);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.move(0);
  }

  chassis.move(0);
}