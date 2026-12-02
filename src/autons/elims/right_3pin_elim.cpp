#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logRight3PinElimStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::INFO,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::right3PinElim() {
  // setting initial value
  chassis.getOdometry().setPose({-6.375f + chassis.getOdometry().getPose().x,
                                 -54.375f + chassis.getOdometry().getPose().y,
                                 0.0f + chassis.getOdometry().getPose().theta},
                                false);
  logRight3PinElimStep("START");

  // flip toggle twice
  scoringMech.moveActiveToggleRotations(1.8);
  // wait till the roller mech finishes
  if (scoringMech.waitUntilToggleDone(1000)) {
    logRight3PinElimStep("TOGGLE_FLIPPED");
  } else {
    logRight3PinElimStep("TOGGLE_TIMEOUT");
  }
  // cascade needs to run after the toggle mech, because of ratchet PTO
  scoringMech.moveCascadeTo(160);
  chassis.moveDistance(5, {.forwards = false, .voltMin = 10, .timeout = 600}).waitUntilDone();
  chassis.moveToPose(-18, -48, 90, {.forwards = false, .voltMax = 90, .lead = 0.135, .timeout = 1200}).waitUntilDone();
  scoringMech.moveCascadeTo(80);
  pros::delay(300);
  scoringMech.moveClaw(-12000);
  pros::delay(250);
  logRight3PinElimStep("PRELOAD_SCORED");

  // grab first pin + cup
  scoringMech.moveCascadeTo(10);
  chassis.moveDistance(4.75, {.timeout = 600}).waitUntilDone();
  scoringMech.moveClaw(0);

  chassis.turnToPoint(-18.25, -57.5, {.forwards = false, .voltMax = 90, .voltMin = 10, .timeout = 1000})
      .waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-18.25, -57.5, {.forwards = false, .voltMax = 60, .voltMin = 10, .timeout = 1350})
      .waitUntilDone();
  pros::delay(100);
  chassis.swingToHeading(10, {.voltMin = 10, .lockedSide = barc::DriveSide::RIGHT, .timeout = 350}).waitUntilDone();
  pros::delay(150);
  logRight3PinElimStep("FIRST_GRABBED");

  // score first pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.moveToPoint(-9.5, -47, {.voltMin = 10, .timeout = 750}).waitUntilDone();

  chassis.turnToPoint(-24, -47, {.forwards = false, .voltMin = 10, .timeout = 750}).waitUntilDone();
  chassis.moveToPoint(-17, -47, {.forwards = false, .voltMin = 10, .timeout = 1000}).waitUntilDone();
  scoringMech.moveCascadeTo(150);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logRight3PinElimStep("FIRST_SCORED");

  // grab second pin + cup
  chassis.turnToPoint(11.32, -47, {.voltMin = 10, .timeout = 700}).waitUntilDone();
  chassis.moveToPoint(11.32, -47, {.voltMin = 10, .timeout = 1100}).waitUntilDone();
  scoringMech.moveClaw(0);
  scoringMech.moveCascadeTo(25);
  pros::delay(100);
  chassis.turnToPoint(17.95, -57.37, {.forwards = false, .voltMax = 70, .voltMin = 10, .timeout = 1000})
      .waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(17.95, -57.37, {.forwards = false, .voltMax = 60, .voltMin = 10, .timeout = 1100})
      .waitUntilDone();
  pros::delay(100);
  chassis.swingToHeading(350, {.voltMin = 10, .lockedSide = barc::DriveSide::LEFT, .timeout = 450}).waitUntilDone();
  pros::delay(150);
  logRight3PinElimStep("SECOND_GRABBED");

  // score second pin + cup

  scoringMech.moveCascadeTo(550);
  chassis.moveToPoint(9, -47, {.voltMax = 80, .voltMin = 10, .timeout = 1000}).waitUntilDone();
  chassis.turnToPoint(-24, -47, {.forwards = false, .voltMin = 10, .timeout = 1000}).waitUntilDone();
  chassis.moveToPoint(-17.5, -47, {.forwards = false, .voltMax = 90, .voltMin = 10, .timeout = 1000}).waitUntilDone();
  scoringMech.moveCascadeTo(400);

  pros::delay(500);
  scoringMech.moveClaw(0);
  logRight3PinElimStep("DONE");
}
