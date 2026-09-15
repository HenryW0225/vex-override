#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logRight4PinStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::INFO,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::right4Pin() {
  // setting initial value
  chassis.getOdometry().setPose({-6.375f + chassis.getOdometry().getPose().x,
                                 -54.375f + chassis.getOdometry().getPose().y,
                                 0.0f + chassis.getOdometry().getPose().theta},
                                false);
  logRight4PinStep("START");

  // flip toggle twice
  scoringMech.moveIntake(-12000);
  scoringMech.toggleRaise();
  chassis.moveDistance(3, {.voltMin = 5, .timeout = 300}).waitUntilDone();
  scoringMech.moveIntake(0);
  logRight4PinStep("TOGGLE_FLIPPED");

  // score preload
  chassis.moveToPoint(-17.875, -50.6875, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 600})
      .waitUntilDone();
  pros::delay(50);
  scoringMech.toggleClaw();
  pros::delay(100);
  logRight4PinStep("PRELOAD_SCORED");

  // grab first pin + cup
  chassis.moveToPoint(-15.125, -57.4375, {.voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToPoint(-27.725, -67.9375, {.forwards = false, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(-18.125, -62.9375, {.forwards = false, .voltMax = 40, .voltMin = 5, .exitRange = 0.25})
      .waitUntilDone();
  chassis
      .swingToHeading(
          0, {.voltMax = 60, .voltMin = 5, .exitRange = 0.25, .lockedSide = barc::DriveSide::RIGHT, .timeout = 750})
      .waitUntilDone();
  scoringMech.toggleClaw();
  chassis.moveDistance(1, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  pros::delay(200);
  logRight4PinStep("FIRST_GRABBED");

  // score first pin + cup
  scoringMech.moveCascadeTo(850);
  pros::delay(100);
  chassis.moveToPoint(-7.625, -58.9375, {.voltMin = 10, .exitRange = 1, .angularCorrection = true}).waitUntilDone();
  chassis.turnToPoint(-23.625, -49, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-17.625, -52, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 650})
      .waitUntilDone();
  scoringMech.moveCascadeTo(400);
  pros::delay(400);
  scoringMech.toggleClaw();
  //   chassis.moveDistance(2, {.voltMin = 10, .timeout = 100}).waitUntilDone();
  scoringMech.moveCascadeTo(0);
  logRight4PinStep("FIRST_SCORED");

  // grab second pin + cup
  chassis.moveToPoint(-4, -53, {.voltMin = 10, .exitRange = 1, .timeout = 900}).waitUntilDone();
  chassis
      .moveToPoint(-21.25, -31.6, {.forwards = false, .voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout = 1800})
      .waitUntilDone();
  pros::delay(50);
  scoringMech.toggleClaw();
  pros::delay(200);
  logRight4PinStep("SECOND_GRABBED");

  // score second pin + cup
  scoringMech.moveCascadeTo(1450);
  chassis.turnToPoint(-23, -40.5, {.forwards = false, .voltMin = 10, .exitRange = 3, .timeout = 900}).waitUntilDone();
  chassis.moveToPoint(-23, -40.5, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 1250}).waitUntilDone();
  scoringMech.moveCascadeTo(1000);
  pros::delay(300);
  scoringMech.toggleClaw();
  logRight4PinStep("SECOND_SCORED");

  // grab third pin + cup
  chassis.turnToHeading(355, {.voltMin = 10, .exitRange = 3, .timeout = 500}).waitUntilDone();
  chassis.moveDistance(5, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  pros::delay(150);
  scoringMech.moveCascadeTo(0);
  chassis.waitUntilDone();
  chassis.turnToPoint(0, 0, {.voltMin = 10, .exitRange = 3, .timeout = 600}).waitUntilDone();
  chassis
      .moveToPoint(-41.75, -45.25,
                   {.forwards = false, .voltMax = 60, .voltMin = 2.5, .exitRange = 0.5, .timeout = 1400})
      .waitUntilDone();
  pros::delay(50);
  scoringMech.toggleClaw();
  pros::delay(250);
  logRight4PinStep("THIRD_GRABBED");

  // score third pin + cup
  scoringMech.moveCascadeTo(2100);
  chassis.turnToPoint(-32.75, -47, {.forwards = false, .voltMin = 10, .exitRange = 3, .timeout = 1100}).waitUntilDone();
  chassis.moveToPoint(-32.75, -47, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 1000})
      .waitUntilDone();
  scoringMech.moveCascadeTo(1700);
  pros::delay(300);
  scoringMech.toggleClaw();
  logRight4PinStep("DONE");

  // finish - use for testing
  pros::delay(1000);
  chassis.moveDistance(7, {.voltMin = 10, .timeout = 1000}).waitUntilDone();
  scoringMech.moveCascadeTo(0);
}
