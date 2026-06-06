#include "autons.h"
#include "barc/stopwatch.h"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::six_wing() {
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
    chassis.moveToPoint(-14, 26, {.voltMax = 100, .voltMin = 60, .exitRange = 2}).waitUntilDone();
    chassis.moveToPoint(-9.5, 41, {.voltMax = 70, .voltMin = 20, .exitRange = 7}).waitUntilDone();
    chassis.moveToPoint(-9.5, 41, {.voltMax = 20, .voltMin = 10, .exitRange = 1});
  } else {
    chassis.moveToPoint(-15, 26, {.voltMax = 100, .voltMin = 60, .exitRange = 2}).waitUntilDone();
    chassis.moveToPoint(-8, 41, {.voltMax = 70, .voltMin = 20, .exitRange = 7}).waitUntilDone();
    chassis.moveToPoint(-8, 41, {.voltMax = 20, .voltMin = 10, .exitRange = 1});
  }
  chassis.waitUntilDistance(3);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();
  pros::delay(300);

  // drive back and drive forward to get block
  chassis.moveDistance(-10, {.forwards = false, .voltMin = 20, .exitRange = 2}).waitUntilDone();
  loaderPiston.setValue(false);

  // turn to goal
  if (side == LEFT) {
    chassis.turnToPoint(-31, 48, {.forwards = false, .voltMin = 20, .exitRange = 2}).waitUntilDone();
  } else {
    chassis.turnToPoint(-31.75, 48, {.forwards = false, .voltMin = 20, .exitRange = 2}).waitUntilDone();
  }
  chassis.moveDistance(-12, {.forwards = false, .voltMin = 127, .exitRange = 2}).waitUntilDone();
  chassis.move(-127);
  pros::delay(300);
  if (side == LEFT) {
    chassis.move(0, -127);
  } else {
    chassis.move(-127, 0);
  }
  pros::delay(375);
  loaderPiston.setValue(false);

  // score
  chassis.move(-15);
  pros::delay(100);
  scorer.score(100);
  pros::delay(700);
  loaderPiston.setValue(false);

  if (wingConfig == ENABLED) {
    // get ready to wing
    if (side == LEFT) {
      chassis.turnToHeading(210, {.voltMin = 40, .exitRange = 5}).waitUntilDone();
      chassis.move(40);
      pros::delay(150);
      chassis.move(0);
      pros::delay(50);
      chassis.turnToHeading(270, {.forwards = false, .voltMin = 15, .exitRange = 4}).waitUntilDone();
      wingPiston.setValue(false);
      chassis.moveDistance(-10, {.forwards = false, .voltMin = 70, .exitRange = 4}).waitUntilDone();
    } else {
      chassis.turnToHeading(210, {.voltMin = 40, .exitRange = 5}).waitUntilDone();
      chassis.move(40);
      pros::delay(150);
      chassis.move(0);
      pros::delay(50);
      chassis.turnToHeading(270, {.forwards = false, .voltMin = 15, .exitRange = 4}).waitUntilDone();
      wingPiston.setValue(false);
      chassis.moveDistance(-10, {.forwards = false, .voltMin = 70, .exitRange = 4}).waitUntilDone();
    }

    // wing blocks
    chassis.move(-70);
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
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  chassis.move(0);
}