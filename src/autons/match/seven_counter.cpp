#include "autons.h"
#include "barc/chassis.hpp"
#include "barc/stopwatch.h"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::seven_counter() {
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
  chassis.moveToPoint(-37, 17.625, {.voltMin = 50, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 24, {.voltMax = 50, .voltMin = 10, .exitRange = 2.5});
  chassis.waitUntilDistance(3);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();
  loaderPiston.setValue(false);

  // drive to blocks under goal
  if (side == RIGHT) {
    chassis.moveToPoint(-15, 26, {.voltMax = 40, .voltMin = 10, .exitRange = 2}).waitUntilDone();
    chassis.moveToPoint(-9.5, 42, {.voltMax = 40, .voltMin = 10, .exitRange = 7}).waitUntilDone();
    chassis.moveToPoint(-9.5, 42, {.voltMax = 20, .voltMin = 10, .exitRange = 1, .timeout = 1000});
  } else {
    chassis.moveToPoint(-15, 26, {.voltMax = 40, .voltMin = 10, .exitRange = 2}).waitUntilDone();
    chassis.moveToPoint(-8, 41, {.voltMax = 40, .voltMin = 10, .exitRange = 7}).waitUntilDone();
    chassis.moveToPoint(-8, 41, {.voltMax = 20, .voltMin = 10, .exitRange = 1, .timeout = 1000});
  }
  chassis.waitUntilDistance(3);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();
  pros::delay(200);
  loaderPiston.setValue(false);
  chassis.moveDistance(-7, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  pros::delay(100);
  chassis.moveDistance(7, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);
  chassis.moveDistance(-5, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  wingPiston.setValue(true);
  chassis.turnToHeading(290, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(4.25, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(265, {.voltMin = 20, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(-5.25, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(600);
  wingPiston.setValue(false);
  pros::delay(50);
  chassis.moveDistance(17, {.voltMin = 15, .exitRange = 1}).waitUntilDone();
  wingPiston.setValue(true);

  chassis.turnToPoint(-37, 46.5, {.voltMin = 15, .exitRange = 5}).waitUntilDone();
  chassis.moveToPoint(-37, 46.5, {.voltMin = 15, .exitRange = 2}).waitUntilDone();
  pros::delay(50);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 2}).waitUntilDone();

  // drive back to goal
  chassis.move(-80);
  pros::delay(500);

  // score blocks in the goal
  chassis.move(-20);
  scorer.score(127);
  pros::delay(100);
  scorer.score(127);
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
    pros::delay(150);
  } else {
    pros::delay(150);
  }

  if (side == RIGHT) {
    // move to middle
    chassis.moveDistance(-8, {.forwards = false, .voltMin = 20, .exitRange = 2}).waitUntilDone();
    scorer.setIntakeDirection(INTAKE);
    loaderPiston.setValue(false);

    // score 4 blocks in middle goal
    chassis.turnToPoint(-11.25, 14, {.voltMin = 10, .exitRange = 2}).waitUntilDone();
    chassis.moveToPoint(-12.25, 14, {.voltMin = 40, .exitRange = 3}).waitUntilDone();
    chassis.move(40);
    pros::delay(100);
    scorer.setIntakeVoltage(60);
    scorer.setIntakeDirection(OUTTAKE);
    chassis.moveDistance(-2, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    scorer.setIntakeVoltage(127);
    pros::delay(500);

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

    pros::delay(500);
    chassis.moveDistance(6, {.voltMin = 20, .exitRange = 2}).waitUntilDone();
    scorer.setHoodOverrideEnabled(false);
    chassis.move(-30);
    pros::delay(400);
    chassis.move(-10);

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