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
  scoringMech.moveClaw(500);
  scoringMech.moveActiveToggleRotations(1.8);
  if (scoringMech.waitUntilToggleDone(1000)) {
    logLeft3PinStep("TOGGLE_FLIPPED");
  } else {
    logLeft3PinStep("TOGGLE_TIMEOUT");
  }

  // score preload
  scoringMech.moveCascadeTo(160);
  chassis.moveDistance(5, {.forwards = false, .voltMin = 10, .timeout = 600}).waitUntilDone();
  chassis.moveToPose(-48, -18, 0, {.forwards = false, .voltMax = 90, .lead = 0.135, .timeout = 1200}).waitUntilDone();
  scoringMech.moveClaw(0);
  scoringMech.moveCascadeTo(80);
  pros::delay(300);
  scoringMech.moveClaw(-12000);
  pros::delay(200);
  logLeft3PinStep("PRELOAD_SCORED");

  // grab first pin + cup
  scoringMech.moveCascadeTo(10);
  chassis.moveDistance(4.75, {.timeout = 600}).waitUntilDone();
  scoringMech.moveClaw(0);
  chassis.turnToPoint(-58.25, -18.25, {.forwards = false, .voltMax = 90, .timeout = 1000}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-58.25, -18.25, {.forwards = false, .voltMax = 70, .timeout = 1150}).waitUntilDone();
  chassis.swingToHeading(75, {.voltMin = 30, .lockedSide = barc::DriveSide::LEFT, .timeout = 400}).waitUntilDone();
  pros::delay(150);
  logLeft3PinStep("FIRST_GRABBED");

  // // score first pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.moveToPoint(-47, -9.5, {.voltMin = 5, .timeout = 750}).waitUntilDone();

  chassis.turnToPoint(-47, -24, {.forwards = false, .timeout = 500}).waitUntilDone();
  chassis.moveToPoint(-47, -17.1, {.forwards = false, .timeout = 900}).waitUntilDone();
  scoringMech.moveCascadeTo(175);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(125);
  logLeft3PinStep("FIRST_SCORED");

  // grab second pin + cup
  chassis.moveToPoint(-47, 11, {.voltMax = 90, .timeout = 1125}).waitUntilDone();
  scoringMech.moveClaw(0);
  scoringMech.moveCascadeTo(10);
  chassis.turnToPoint(-58.35, 18.65, {.forwards = false, .voltMax = 90, .timeout = 750}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPose(-58.35, 18.65, 125, {.forwards = false, .voltMax = 70, .lead = 0.135, .timeout = 1000})
      .waitUntilDone();

  //   chassis.moveToPoint(-58.75, 17.75, {.forwards = false, .voltMax = 80, .timeout = 750}).waitUntilDone();
  chassis.swingToHeading(105, {.voltMin = 30, .lockedSide = barc::DriveSide::RIGHT, .timeout = 350}).waitUntilDone();
  pros::delay(150);
  logLeft3PinStep("SECOND_GRABBED");

  scoringMech.moveCascadeTo(400);
  chassis.moveToPoint(-47, 9.5, {.voltMin = 5, .timeout = 750}).waitUntilDone();

  chassis.turnToPoint(-47, 24, {.forwards = false, .timeout = 500}).waitUntilDone();
  chassis.moveToPoint(-47, 17.1, {.forwards = false, .timeout = 750}).waitUntilDone();
  scoringMech.moveCascadeTo(275);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logLeft3PinStep("SECOND_SCORED");

  // chassis.moveDistance(6, {.voltMin = 20, .timeout = 300}).waitUntilDone();
  // scoringMech.moveClaw(0);
  // scoringMech.moveCascadeTo(15);
  // chassis.turnToPoint(-24, 0, {.forwards = false, .timeout = 500}).waitUntilDone();
  // scoringMech.moveClaw(-12000);
  // chassis.moveToPoint(-29.25, 0.75, {.forwards = false, .voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout =
  // 1800})
  //     .waitUntilDone();
  // scoringMech.moveClaw(12000);
  // chassis.moveDistance(2, {.forwards = false, .voltMax = 40, .voltMin = 2.5, .exitRange = 0.25}).waitUntilDone();
  // pros::delay(100);

  // logLeft3PinStep("THIRD_GRABBED");
  // scoringMech.moveCascadeTo(500);
  // chassis.moveToPoint(-5, -0.75, {.forwards = false, .voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout =
  // 750})
  //     .waitUntilDone();
  // scoringMech.moveCascadeTo(375);
  // pros::delay(175);
  // scoringMech.moveClaw(-12000);
  // pros::delay(150);
  // logLeft3PinStep("THIRD_SCORED");

  // step off
  chassis.moveDistance(6, {.voltMin = 20, .timeout = 300}).waitUntilDone();
  scoringMech.moveClaw(0);
  scoringMech.moveCascadeTo(15);

  logLeft3PinStep("DONE");
}