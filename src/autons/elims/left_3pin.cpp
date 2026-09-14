#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logLeft3PinStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::INFO,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::left3Pin() {
  // setting initial value
  chassis.getOdometry().setPose({-54.375f + chassis.getOdometry().getPose().y,
                                 -6.375f - chassis.getOdometry().getPose().x,
                                 90.0f + chassis.getOdometry().getPose().theta},
                                false);
  logLeft3PinStep("START");

  // flip toggle twice
  scoringMech.moveIntake(-12000);
  scoringMech.toggleRaise();
  chassis.moveDistance(3, {.voltMin = 5, .timeout = 300}).waitUntilDone();
  scoringMech.moveIntake(0);
  logLeft3PinStep("PRELOAD_FLIPPED");

  // score preload
  chassis.moveToPoint(-50.6875, -17.875, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 600})
      .waitUntilDone();
  pros::delay(100);
  scoringMech.toggleClaw();
  pros::delay(100);
  logLeft3PinStep("PRELOAD_SCORED");

  // grab first pin + cup
  chassis.moveToPoint(-57.4375, -15.125, {.voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToPoint(-67.9375, -27.725, {.forwards = false, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(-62.9375, -18.125, {.forwards = false, .voltMax = 40, .voltMin = 5, .exitRange = 0.25})
      .waitUntilDone();
  chassis
      .swingToHeading(
          90, {.voltMax = 60, .voltMin = 5, .exitRange = 0.25, .lockedSide = barc::DriveSide::LEFT, .timeout = 750})
      .waitUntilDone();
  scoringMech.toggleClaw();
  chassis.moveDistance(1, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  pros::delay(200);
  logLeft3PinStep("FIRST_GRABBED");

  // score first pin + cup
  scoringMech.moveCascadeTo(850);
  pros::delay(100);
  chassis.moveToPoint(-58.9375, -7.625, {.voltMin = 10, .exitRange = 1, .angularCorrection = true}).waitUntilDone();
  chassis.turnToPoint(-49.5, -23.625, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-52.25, -17.625, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 650})
      .waitUntilDone();
  scoringMech.moveCascadeTo(400);
  pros::delay(500);
  scoringMech.toggleClaw();
  chassis.moveDistance(2, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  scoringMech.moveCascadeTo(0);
  logLeft3PinStep("FIRST_SCORED");

  // grab second pin + cup
  chassis.moveToPoint(-52, -4, {.voltMin = 5, .exitRange = 0.5}).waitUntilDone();

  chassis.turnToPoint(-58, 15.75, {.forwards = false, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(-58, 15.75, {.forwards = false, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToPoint(-67, 24.6, {.forwards = false, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(-60, 19.6, {.forwards = false, .voltMax = 40, .voltMin = 5, .exitRange = 0.25, .timeout = 900})
      .waitUntilDone();
  chassis
      .swingToHeading(
          90, {.voltMax = 60, .voltMin = 10, .exitRange = 0.25, .lockedSide = barc::DriveSide::RIGHT, .timeout = 900})
      .waitUntilDone();
  scoringMech.toggleClaw();
  chassis.moveDistance(1, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  pros::delay(200);
  logLeft3PinStep("SECOND_GRABBED");

  // score second pin + cup
  scoringMech.moveCascadeTo(1100);
  pros::delay(100);
  chassis
      .swingToHeading(
          120, {.voltMax = 70, .voltMin = 10, .exitRange = 0.25, .lockedSide = barc::DriveSide::RIGHT, .timeout = 500})
      .waitUntilDone();
  chassis.moveToPoint(-58.9375, 7.625, {.voltMin = 10, .exitRange = 1, .angularCorrection = true}).waitUntilDone();
  chassis.turnToPoint(-49, 23.625, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-52, 17.625, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 650}).waitUntilDone();
  scoringMech.moveCascadeTo(600);
  pros::delay(500);
  scoringMech.toggleClaw();
  logLeft3PinStep("DONE");

  // finish - use for testing
  pros::delay(1000);
  chassis.moveDistance(7, {.voltMin = 10, .timeout = 1000}).waitUntilDone();
  scoringMech.moveCascadeTo(0);
}
