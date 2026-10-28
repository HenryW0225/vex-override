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
  scoringMech.moveActiveToggle(12000);
  scoringMech.moveCascadeTo(145);
  // scoringMech.toggleRaise();  // claw is a motor now - re-sequence
  chassis.moveDistance(1.75, {.voltMin = 5, .timeout = 300}).waitUntilDone();
  pros::delay(225);
  scoringMech.moveActiveToggle(0);
  logLeft3PinStep("TOGGLE_FLIPPED");

  // score preload
  chassis.moveToPoint(-50.5, -20.25, {.forwards = false, .voltMax = 45, .voltMin = 5, .exitRange = 0.5, .timeout = 950})
      .waitUntilDone();
  scoringMech.moveCascadeTo(0);
  pros::delay(300);
  // scoringMech.toggleClaw();  // claw is a motor now - re-sequence
  pros::delay(200);
  scoringMech.moveCascadeTo(60);
  logLeft3PinStep("PRELOAD_SCORED");

  // grab first pin + cup
  chassis.moveDistance(3, {.voltMax = 70, .voltMin = 5, .timeout = 500}).waitUntilDone();
  chassis.moveToPose(-56, -14, 0, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5, .timeout = 500}).waitUntilDone();
  scoringMech.moveCascadeTo(0);
  chassis.moveDistance(4, {.forwards = false, .voltMax = 80, .voltMin = 5, .timeout = 300}).waitUntilDone();
  chassis.turnToPoint(-72, -25.5, {.forwards = false, .voltMax = 40, .voltMin = 5, .exitRange = 0.5, .timeout = 750})
      .waitUntilDone();
  chassis.moveDistance(2.25, {.forwards = false, .voltMax = 80, .voltMin = 5, .timeout = 350}).waitUntilDone();

  chassis
      .swingToHeading(
          90, {.voltMax = 80, .voltMin = 5, .exitRange = 0.25, .lockedSide = barc::DriveSide::LEFT, .timeout = 650})
      .waitUntilDone();
  // scoringMech.toggleClaw();  // claw is a motor now - re-sequence
  chassis.moveDistance(1, {.voltMax = 60, .voltMin = 5, .timeout = 300});
  pros::delay(150);
  logLeft3PinStep("FIRST_GRABBED");

  // score first pin + cup
  scoringMech.moveCascadeTo(400);
  pros::delay(50);
  chassis.moveToPoint(-54, -8, {.voltMax = 80, .voltMin = 5, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-47, -24, {.forwards = false, .voltMax = 80, .voltMin = 5, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-49, -18.5, {.forwards = false, .voltMax = 60, .voltMin = 5, .exitRange = 1, .timeout = 900})
      .waitUntilDone();
  scoringMech.moveCascadeTo(225);
  pros::delay(250);
  // scoringMech.toggleClaw();  // claw is a motor now - re-sequence
  pros::delay(100);
  logLeft3PinStep("FIRST_SCORED");

  // grab second pin + cup
  chassis.moveToPoint(-57.5, 10, {.voltMax = 75, .voltMin = 2.5, .exitRange = 0.25}).waitUntilDone();
  scoringMech.moveCascadeTo(0);
  chassis.turnToHeading(180, {.voltMax = 60, .voltMin = 2.5, .exitRange = 0.25}).waitUntilDone();
  chassis.moveDistance(1.85, {.forwards = false, .voltMax = 60, .voltMin = 5, .timeout = 500}).waitUntilDone();
  chassis.turnToPoint(-72, 25.5, {.forwards = false, .voltMax = 40, .voltMin = 5, .exitRange = 0.5, .timeout = 750})
      .waitUntilDone();
  chassis.moveDistance(2.25, {.forwards = false, .voltMax = 60, .voltMin = 5, .timeout = 350}).waitUntilDone();

  chassis
      .swingToHeading(
          90, {.voltMax = 75, .voltMin = 10, .exitRange = 0.25, .lockedSide = barc::DriveSide::RIGHT, .timeout = 750})
      .waitUntilDone();
  // scoringMech.toggleClaw();  // claw is a motor now - re-sequence
  pros::delay(150);
  logLeft3PinStep("SECOND_GRABBED");

  // score second pin + cup
  scoringMech.moveCascadeTo(475);
  pros::delay(150);
  chassis.moveToPoint(-54, 8, {.voltMax = 80, .voltMin = 5, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-48, 24, {.forwards = false, .voltMax = 80, .voltMin = 5, .exitRange = 1, .timeout = 550})
      .waitUntilDone();
  chassis.moveToPoint(-50, 19, {.forwards = false, .voltMax = 60, .voltMin = 5, .exitRange = 1, .timeout = 850})
      .waitUntilDone();
  scoringMech.moveCascadeTo(225);
  pros::delay(150);
  // scoringMech.toggleClaw();  // claw is a motor now - re-sequence
  pros::delay(100);
  logLeft3PinStep("SECOND_SCORED");

  //   // step off
  chassis.moveDistance(2, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  scoringMech.moveCascadeTo(60);
  logLeft3PinStep("DONE");
}