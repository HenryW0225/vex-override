#include "autons.h"
#include "config.hpp"
#include "pros/device.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"

using namespace barc;

void auton::four_wing() {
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
  chassis.waitUntilDistance(4);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();

  // turn to goal
  if (side == LEFT) {
    chassis.turnToPoint(-29.75, 48, {.forwards = false, .voltMin = 20, .exitRange = 2}).waitUntilDone();
  } else {
    chassis.turnToPoint(-29.75, 48, {.forwards = false, .voltMin = 20, .exitRange = 2}).waitUntilDone();
  }
  // pros::delay(200);
  chassis.moveDistance(-12, {.forwards = false, .voltMin = 127, .exitRange = 2}).waitUntilDone();
  chassis.move(-127);
  pros::delay(300);
  if (side == LEFT) {
    chassis.move(0, -127);
  } else {
    chassis.move(-127, 0);
  }
  pros::delay(300);
  loaderPiston.setValue(false);

  // score
  chassis.move(-15);
  scorer.score(85);
  pros::delay(600);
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