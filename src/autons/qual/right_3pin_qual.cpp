#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logRight3PinQualStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::INFO,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::right3PinQual() {
  // setting initial value
  chassis.getOdometry().setPose({-6.375f + chassis.getOdometry().getPose().x,
                                 -54.375f + chassis.getOdometry().getPose().y,
                                 0.0f + chassis.getOdometry().getPose().theta},
                                false);
  logRight3PinQualStep("START");

  // flip toggle twice
  scoringMech.moveActiveToggleRotations(1.8);
  // wait till the roller mech finishes
  if (scoringMech.waitUntilToggleDone(1000)) {
    logRight3PinQualStep("TOGGLE_FLIPPED");
  } else {
    logRight3PinQualStep("TOGGLE_TIMEOUT");
  }
  // cascade needs to run after the toggle mech, because of ratchet PTO
  scoringMech.moveCascadeTo(160);
  chassis.moveDistance(5, {.forwards = false, .voltMin = 10, .timeout = 600}).waitUntilDone();
  chassis.moveToPose(-18, -48, 90, {.forwards = false, .voltMax = 90, .lead = 0.135, .timeout = 1200}).waitUntilDone();
  scoringMech.moveCascadeTo(80);
  pros::delay(300);
  scoringMech.moveClaw(-12000);
  pros::delay(250);
  logRight3PinQualStep("PRELOAD_SCORED");

  // grab first pin + cup
  scoringMech.moveCascadeTo(10);
  chassis.moveDistance(4.75, {.timeout = 600}).waitUntilDone();
  scoringMech.moveClaw(0);

  chassis.turnToPoint(-18.25, -58, {.forwards = false, .voltMax = 90, .voltMin = 10, .timeout = 1000}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-18.25, -58, {.forwards = false, .voltMax = 50, .voltMin = 10, .timeout = 1350}).waitUntilDone();
  chassis.swingToHeading(20, {.voltMax = 70, .voltMin = 20, .lockedSide = barc::DriveSide::RIGHT, .timeout = 400})
      .waitUntilDone();
  pros::delay(150);
  logRight3PinQualStep("FIRST_GRABBED");

  // score first pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.moveToPoint(-9.5, -47, {.voltMin = 10, .timeout = 750}).waitUntilDone();

  chassis.turnToPoint(-24, -47, {.forwards = false, .timeout = 500}).waitUntilDone();
  chassis.moveToPoint(-17.1, -47, {.forwards = false, .timeout = 900}).waitUntilDone();
  scoringMech.moveCascadeTo(175);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logRight3PinQualStep("FIRST_SCORED");

  // grab second pin + cup
  chassis.moveToPoint(11.5, -47, {.timeout = 1175}).waitUntilDone();
  scoringMech.moveClaw(0);
  scoringMech.moveCascadeTo(25);
  chassis.turnToPoint(19.75, -58.5, {.forwards = false, .voltMax = 80, .timeout = 750}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPose(19.75, -58.5, 325, {.forwards = false, .voltMax = 55, .lead = 0.3, .timeout = 1400})
      .waitUntilDone();
  chassis.swingToHeading(345, {.voltMax = 70, .voltMin = 30, .lockedSide = barc::DriveSide::LEFT, .timeout = 400})
      .waitUntilDone();

  pros::delay(150);
  logRight3PinQualStep("SECOND_GRABBED");

  // score second pin + cup

  scoringMech.moveCascadeTo(400);
  chassis.moveToPoint(9.5, -47, {.voltMax = 80, .voltMin = 10, .timeout = 750}).waitUntilDone();

  chassis.turnToPoint(24, -47, {.forwards = false, .timeout = 750}).waitUntilDone();
  chassis.moveToPoint(16.5, -47, {.forwards = false, .voltMax = 70, .voltMin = 20, .timeout = 750}).waitUntilDone();
  scoringMech.moveCascadeTo(275);
  pros::delay(250);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logRight3PinQualStep("SECOND_SCORED");

  // move to matchloader
  chassis.moveDistance(18, {.voltMax = 100, .voltMin = 20, .timeout = 800}).waitUntilDone();
  scoringMech.moveClaw(0);
  scoringMech.moveCascadeTo(0);
  scoringMech.moveActiveToggle(0);
  chassis.turnToPoint(24, -47, {.forwards = true, .timeout = 750}).waitUntilDone();

  logRight3PinQualStep("DONE");
}
