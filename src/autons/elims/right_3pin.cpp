#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logRight3PinStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::INFO,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::right3Pin() {
  // setting initial value
  chassis.getOdometry().setPose({-6.375f + chassis.getOdometry().getPose().x,
                                 -54.375f + chassis.getOdometry().getPose().y,
                                 0.0f + chassis.getOdometry().getPose().theta},
                                false);
  logRight3PinStep("START");

  // flip toggle twice
  scoringMech.moveActiveToggleRotations(1.8);
  // wait till the roller mech finishes
  if (scoringMech.waitUntilToggleDone(1000)) {
    logRight3PinStep("TOGGLE_FLIPPED");
  } else {
    logRight3PinStep("TOGGLE_TIMEOUT");
  }
  // cascade needs to run after the toggle mech, because of ratchet PTO
  scoringMech.moveCascadeTo(185);

  chassis.moveDistance(5, {.forwards = false, .voltMin = 10, .timeout = 600}).waitUntilDone();
  // score preload
  chassis.moveToPose(-18, -48, 90, {.forwards = false, .voltMax = 90, .lead = 0.135, .timeout = 1200})
      .waitUntilDone();
  // chassis.moveToPose(-18, -47.8, 90, {.forwards = false, .voltMax = 90, .lead = 0.135, .timeout = 1200})
  //     .waitUntilDone(); // ATTN: some fields may need small adjustment to X or Y
  scoringMech.moveCascadeTo(50);
  pros::delay(275);
  scoringMech.moveClaw(-12000);
  pros::delay(175);

  logRight3PinStep("PRELOAD_SCORED");

  // grab first pin + cup
  scoringMech.moveCascadeTo(25);
  chassis.moveDistance(4.5, {.timeout = 350}).waitUntilDone();
  scoringMech.moveClaw(0);
  chassis.turnToPoint(-18.5, -59, {.forwards = false, .timeout = 750}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-18.4, -58.75, {.forwards = false, .voltMax = 60, .timeout = 1000}).waitUntilDone();
  chassis.moveDistance(3, {.forwards = false, .voltMax = 50, .voltMin = 10, .timeout = 350}).waitUntilDone();
  pros::delay(150);
  logRight3PinStep("FIRST_GRABBED");

  // score first pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.moveToPoint(-9.5, -47, {.voltMin = 5, .timeout = 750}).waitUntilDone();

  chassis.turnToPoint(-24, -47, {.forwards = false, .timeout = 500}).waitUntilDone();
  chassis.moveToPoint(-17.1, -47, {.forwards = false, .timeout = 900}).waitUntilDone();
  scoringMech.moveCascadeTo(175);
  pros::delay(175);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logRight3PinStep("FIRST_SCORED");

  // grab second pin + cup
  chassis.moveToPoint(11.25, -47, {.timeout = 1175}).waitUntilDone();
  scoringMech.moveClaw(0);
  scoringMech.moveCascadeTo(25);
  chassis.turnToPoint(19, -58.75, {.forwards = false, .voltMax = 80, .timeout = 550}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPose(19.5, -59.75, 326, {.forwards = false, .voltMax = 60, .lead = 0.3, .timeout = 1250})
      .waitUntilDone();
  chassis.moveDistance(2, {.forwards = false, .voltMax = 50, .voltMin = 5, .timeout = 350}).waitUntilDone();

  pros::delay(150);
  logRight3PinStep("SECOND_GRABBED");

  // score second pin + cup

  scoringMech.moveCascadeTo(400);
  chassis.moveToPoint(9.5, -47, {.voltMin = 5, .timeout = 750}).waitUntilDone();

  chassis.turnToPoint(24, -47, {.forwards = false, .timeout = 500}).waitUntilDone();
  chassis.moveToPoint(17.1, -47, {.forwards = false, .timeout = 750}).waitUntilDone();
  scoringMech.moveCascadeTo(275);
  pros::delay(250);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logRight3PinStep("SECOND_SCORED");

  // move to matchloader
  chassis.moveDistance(5, {.voltMin = 20, .timeout = 300}).waitUntilDone();
  scoringMech.moveClaw(0);
  scoringMech.moveCascadeTo(0);
  scoringMech.moveActiveToggle(0);
  /*chassis.turnToPoint(-24, -60, {.voltMin = 10, .exitRange = 1.5}).waitUntilDone();
  chassis.moveToPoint(-24, -60, {.voltMin = 10, .exitRange = 1.5}).waitUntilDone();
  chassis.turnToPoint(-40, -58, {.voltMin = 10, .exitRange = 1.5}).waitUntilDone();
  chassis.moveToPoint(-40, -58, {.voltMin = 10, .exitRange = 1.5}).waitUntilDone();
  chassis.turnToHeading(90, {.voltMin = 10}).waitUntilDone();*/

  logRight3PinStep("DONE");
}
