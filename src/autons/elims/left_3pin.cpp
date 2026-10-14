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
  scoringMech.moveIntake(12000);
  scoringMech.moveCascadeTo(140);
  scoringMech.toggleRaise();
  chassis.moveDistance(2.25, {.voltMin = 5, .timeout = 300}).waitUntilDone();
  pros::delay(150);
  scoringMech.moveIntake(0);
  logLeft3PinStep("TOGGLE_FLIPPED");

  // score preload
  chassis.moveToPoint(-50.25, -19.5, {.forwards = false, .voltMax = 40, .voltMin = 5, .exitRange = 0.5, .timeout = 750})
      .waitUntilDone();
  scoringMech.moveCascadeTo(0);
  pros::delay(200);
  scoringMech.toggleClaw();
  pros::delay(200);
  scoringMech.moveCascadeTo(150);
  logLeft3PinStep("PRELOAD_SCORED");

  // grab first pin + cup
  chassis.moveToPoint(-50, -13.5, {.voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  scoringMech.moveCascadeTo(60);
  pros::delay(150);
  chassis.turnToPoint(-60.5, -17.5, {.forwards = false, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(-60.5, -17.5, {.forwards = false, .voltMax = 32.5, .voltMin = 2.5, .exitRange = 0.25})
      .waitUntilDone();
  chassis
      .swingToHeading(
          90, {.voltMax = 60, .voltMin = 10, .exitRange = 0.25, .lockedSide = barc::DriveSide::LEFT, .timeout = 750})
      .waitUntilDone();
  scoringMech.toggleClaw();
  pros::delay(150);
  logLeft3PinStep("FIRST_GRABBED");

  //   // score first pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.moveToPoint(-54, -8, {.voltMin = 5, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-40, -18, {.forwards = false, .voltMin = 5, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-47, -18, {.forwards = false, .voltMin = 5, .exitRange = 1, .timeout = 900}).waitUntilDone();
  scoringMech.moveCascadeTo(225);
  pros::delay(250);
  scoringMech.toggleClaw();
  pros::delay(100);
  logLeft3PinStep("FIRST_SCORED");

  //   // grab second pin + cup
  //   chassis.moveToPoint(-56, 10, {.voltMin = 2.5, .exitRange = 0.25}).waitUntilDone();
  //   scoringMech.moveCascadeTo(80);
  //   chassis.turnToHeading(270, {.voltMin = 2.5, .exitRange = 0.25}).waitUntilDone();
  //   chassis.moveToPose(-60.5, 16.5, 30, {.forwards = false, .voltMin = 2.5, .exitRange = 0.25, .timeout = 1000})
  //       .waitUntilDone();
  //   chassis
  //       .swingToHeading(
  //           90, {.voltMax = 75, .voltMin = 10, .exitRange = 0.25, .lockedSide = barc::DriveSide::RIGHT, .timeout =
  //           750})
  //       .waitUntilDone();
  //   scoringMech.toggleClaw();
  //   pros::delay(150);
  //   logLeft3PinStep("SECOND_GRABBED");

  //   // score second pin + cup
  //   scoringMech.moveCascadeTo(450);
  //   pros::delay(100);
  //   chassis.moveToPoint(-54, 8, {.voltMin = 10, .exitRange = 1, .angularCorrection = true, .timeout = 1000})
  //       .waitUntilDone();
  //   chassis.turnToPoint(-48, 23.625, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  //   chassis.moveToPoint(-51, 17.625, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout =
  //   650}).waitUntilDone(); scoringMech.moveCascadeTo(350); pros::delay(350); scoringMech.toggleClaw();

  //   // step off
  //   chassis.moveDistance(2, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  //   scoringMech.moveCascadeTo(80);
  //   logLeft3PinStep("DONE");
}