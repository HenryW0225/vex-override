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
  scoringMech.moveActiveToggleRotations(1.8);
  // wait till the roller mech finishes
  if (scoringMech.waitUntilToggleDone(1000)) {
    logRight4PinStep("TOGGLE_FLIPPED");
  } else {
    logRight4PinStep("TOGGLE_TIMEOUT");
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
  logRight4PinStep("PRELOAD_SCORED");

  // grab first pin + cup
  scoringMech.moveCascadeTo(25);
  chassis.moveDistance(4.5, {.timeout = 350}).waitUntilDone();
  scoringMech.moveClaw(0);
  chassis.turnToPoint(-18.5, -59, {.forwards = false, .timeout = 750}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-18.4, -58.75, {.forwards = false, .voltMax = 70, .timeout = 750}).waitUntilDone();
  chassis.moveDistance(2, {.forwards = false, .voltMax = 50, .voltMin = 5, .timeout = 350}).waitUntilDone();
  pros::delay(150);
  logRight4PinStep("FIRST_GRABBED");

  // score first pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.moveToPoint(-9.5, -47, {.voltMin = 5, .timeout = 750}).waitUntilDone();

  chassis.turnToPoint(-24, -47, {.forwards = false, .timeout = 500}).waitUntilDone();
  chassis.moveToPoint(-17.1, -47, {.forwards = false, .timeout = 900}).waitUntilDone();
  scoringMech.moveCascadeTo(175);
  pros::delay(175);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logRight4PinStep("FIRST_SCORED");


  // grab second pin + cup
  chassis.moveDistance(6, {.voltMax = 70, .voltMin = 5, .timeout = 500}).waitUntilDone();
  scoringMech.moveCascadeTo(60);
  chassis.turnToPoint(-24, -24, {.forwards = false, .voltMax = 90, .voltMin = 5, .exitRange = 1}).waitUntilDone();
  scoringMech.moveClaw(-12000);
  chassis
      .moveToPoint(-19.75, -29.55, {.forwards = false, .voltMax = 75, .voltMin = 2.5, .exitRange = 0.5, .timeout = 1800})
      .waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveDistance(2, {.forwards = false, .voltMax = 40, .voltMin = 2.5, .exitRange = 0.25}).waitUntilDone();
  pros::delay(100);
  logRight4PinStep("SECOND_GRABBED");


  // score second pin + cup
  scoringMech.moveCascadeTo(575);

  chassis.turnToPoint(-24, -47.5, {.forwards = false, .timeout = 500}).waitUntilDone();
  chassis.moveToPoint(-23, -39.75, {.forwards = false, .timeout = 800}).waitUntilDone();
  scoringMech.moveCascadeTo(425);
  pros::delay(175);
  scoringMech.moveClaw(-12000);
  pros::delay(175);
  logRight4PinStep("SECOND_SCORED");


  // Grab third pin + cup
  chassis.moveDistance(4.75, {.voltMin = 5, .timeout = 350}).waitUntilDone();
  scoringMech.moveCascadeTo(60);
  pros::delay(500);
  chassis.turnToPoint(-48, -48, {.forwards = false, .timeout = 500}).waitUntilDone();
  scoringMech.moveClaw(-12000);
  chassis.moveToPoint(-40.25, -42.15, {.forwards = false, .voltMax = 75, .timeout = 850}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveDistance(1, {.forwards = false, .voltMin = 5, .timeout = 200}).waitUntilDone();
  logRight4PinStep("THIRD_GRABBED");


  // Score third pin + cup
  scoringMech.moveCascadeTo(800);
  chassis.turnToPoint(-24, -47.5, {.forwards = false, .voltMax = 70, .timeout = 750}).waitUntilDone();
  chassis.moveToPoint(-31, -44.5, {.forwards = false, .timeout = 600}).waitUntilDone();
  scoringMech.moveCascadeTo(600);
  pros::delay(175);
  scoringMech.moveClaw(-12000);
  pros::delay(175);
  logRight4PinStep("THIRD_SCORED");

  chassis.moveDistance(4, {.voltMin = 5, .timeout = 450}).waitUntilDone();
  scoringMech.moveClaw(0);
  pros::delay(150);
  scoringMech.moveCascadeTo(0);
  logRight4PinStep("DONE");
}
