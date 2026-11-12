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
  scoringMech.moveActiveToggleRotations(1.8);
  scoringMech.moveCascadeTo(185);
  pros::delay(450);
  logLeft3PinStep("TOGGLE_FLIPPED");
  chassis.moveDistance(2, {.forwards = false, .voltMin = 10, .timeout = 250}).waitUntilDone();

  // score preload
  chassis.moveToPose(-48.5, -18, 5, {.forwards = false, .voltMax = 120, .lead = 0.135, .timeout = 1300})
      .waitUntilDone();
  scoringMech.moveCascadeTo(0);
  pros::delay(300);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logLeft3PinStep("PRELOAD_SCORED");

  // grab first pin + cup
  scoringMech.moveCascadeTo(10);
  chassis.moveDistance(4.5, {.timeout = 350}).waitUntilDone();
  scoringMech.moveClaw(0);
  chassis.turnToPoint(-59, -18.75, {.forwards = false, .timeout = 750}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-59, -18.75, {.forwards = false, .voltMax = 70, .timeout = 750}).waitUntilDone();
  chassis.moveDistance(2, {.forwards = false, .voltMax = 50, .voltMin = 5, .timeout = 350}).waitUntilDone();
  pros::delay(150);
  logLeft3PinStep("FIRST_GRABBED");

  // score first pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.moveToPoint(-47, -9.5, {.voltMin = 5, .timeout = 750}).waitUntilDone();

  chassis.turnToPoint(-47, -24, {.forwards = false, .timeout = 500}).waitUntilDone();
  chassis.moveToPoint(-47, -17.1, {.forwards = false, .timeout = 900}).waitUntilDone();
  scoringMech.moveCascadeTo(175);
  pros::delay(175);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logLeft3PinStep("FIRST_SCORED");

  // grab second pin + cup
  chassis.moveToPoint(-47, 11, {.timeout = 1175}).waitUntilDone();
  scoringMech.moveClaw(0);
  scoringMech.moveCascadeTo(10);
  chassis.turnToPoint(-58.75, 18, {.forwards = false, .timeout = 550}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPose(-58.75, 18, 124, {.forwards = false, .voltMax = 70, .lead = 0.135, .timeout = 975})
      .waitUntilDone();

    //   chassis.moveToPoint(-58.75, 17.75, {.forwards = false, .voltMax = 80, .timeout = 750}).waitUntilDone();
  chassis.moveDistance(2, {.forwards = false, .voltMax = 50, .voltMin = 5, .timeout = 350}).waitUntilDone();
  pros::delay(150);
  logLeft3PinStep("SECOND_GRABBED");

  scoringMech.moveCascadeTo(400);
  chassis.moveToPoint(-47, 9.5, {.voltMin = 5, .timeout = 750}).waitUntilDone();

  chassis.turnToPoint(-47, 24, {.forwards = false, .timeout = 500}).waitUntilDone();
  chassis.moveToPoint(-47, 17.1, {.forwards = false, .timeout = 750}).waitUntilDone();
  scoringMech.moveCascadeTo(275);
  pros::delay(175);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logLeft3PinStep("SECOND_GRABBED");

  //   // step off
  // Grab second pin + cup
  chassis.moveDistance(6, {.voltMin = 5, .timeout = 350}).waitUntilDone();
  // Grab second pin + cup
  scoringMech.moveCascadeTo(15);

  // Cup is at approximately (-28.75, -18.5).
  // Target slightly past it toward the goal.
  chassis.turnToPoint(-24, -24, {.forwards = false, .timeout = 675}).waitUntilDone();
  chassis.moveToPoint(-28.75, -18.9, {.forwards = false, .voltMax = 80, .timeout = 1050}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveDistance(1, {.forwards = false, .voltMin = 5, .timeout = 200}).waitUntilDone();

  logLeft3PinStep("THIRD_GRABBED");

  logLeft3PinStep("DONE");
}