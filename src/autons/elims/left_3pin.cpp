#include "autons.h"
#include "config.hpp"

void auton::left3Pin() {
  // setting initial value
  chassis.getOdometry().setPose({-48 - 7.4375f + chassis.getOdometry().getPose().y,
                                 0 - 6.75f - chassis.getOdometry().getPose().x,
                                 90 + chassis.getOdometry().getPose().theta},
                                false);
  // flip toggle twice
  scoringMech.moveIntake(-12000);
  scoringMech.toggleRaise();
  chassis.moveDistance(3, {.voltMin = 5, .timeout = 300}).waitUntilDone();
  scoringMech.moveIntake(0);

  // score preload
  chassis.moveToPoint(-51.75, -18.25, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 600})
      .waitUntilDone();
  pros::delay(100);
  scoringMech.toggleClaw();
  pros::delay(100);

  // grab first pin + cup
  chassis.moveToPoint(-58.5, -15.5, {.voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToPoint(-69, -28.1, {.forwards = false, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(-64, -18.5, {.forwards = false, .voltMax = 40, .voltMin = 5, .exitRange = 0.25}).waitUntilDone();
  chassis
      .swingToHeading(
          90, {.voltMax = 60, .voltMin = 5, .exitRange = 0.25, .lockedSide = barc::DriveSide::LEFT, .timeout = 900})
      .waitUntilDone();
  scoringMech.toggleClaw();
  chassis.moveDistance(1, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  pros::delay(200);

  // score first pin + cup
  scoringMech.moveCascadeTo(825);
  pros::delay(100);
  chassis.moveToPoint(-60, -8, {.voltMin = 10, .exitRange = 1, .angularCorrection = true}).waitUntilDone();
  chassis.turnToPoint(-50, -24, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-53, -18, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 600}).waitUntilDone();
  scoringMech.moveCascadeTo(400);
  pros::delay(500);
  scoringMech.toggleClaw();
  chassis.moveDistance(2, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  scoringMech.moveCascadeTo(0);

  // grab second pin + cup
  chassis.moveToPoint(-58.5, 15, {.voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToPoint(-69, 28.1, {.forwards = false, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(-64, 18.5, {.forwards = false, .voltMax = 40, .voltMin = 5, .exitRange = 0.25}).waitUntilDone();
  chassis
      .swingToHeading(
          90, {.voltMax = 60, .voltMin = 5, .exitRange = 0.25, .lockedSide = barc::DriveSide::RIGHT, .timeout = 825})
      .waitUntilDone();
  scoringMech.toggleClaw();
  chassis.moveDistance(1, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  pros::delay(200);

  // score second pin + cup
  scoringMech.moveCascadeTo(800);
  pros::delay(100);
  chassis.moveToPoint(-60, 8, {.voltMin = 10, .exitRange = 1, .angularCorrection = true}).waitUntilDone();
  chassis.turnToPoint(-49, 24, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-53, 18, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 600}).waitUntilDone();
  scoringMech.moveCascadeTo(400);
  pros::delay(500);
  scoringMech.toggleClaw();
}