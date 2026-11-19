#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logLeft4PinStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::INFO,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::left4Pin() {
  // setting initial value
  chassis.getOdometry().setPose({-54.375f + chassis.getOdometry().getPose().y,
                                 -6.375f - chassis.getOdometry().getPose().x,
                                 90.0f + chassis.getOdometry().getPose().theta},
                                false);
  logLeft4PinStep("START");

  // flip toggle twice
  scoringMech.moveActiveToggleRotations(1.8);
  // wait till the roller mech finishes
  if (scoringMech.waitUntilToggleDone(1000)) {
    logLeft4PinStep("TOGGLE_FLIPPED");
  } else {
    logLeft4PinStep("TOGGLE_TIMEOUT");
  }
  // cascade needs to run after the toggle mech, because of ratchet PTO
  scoringMech.moveCascadeTo(185);

  chassis.moveDistance(5, {.forwards = false, .voltMin = 10, .timeout = 600}).waitUntilDone();
  // score preload
  chassis.moveToPose(-48, -18, 0, {.forwards = false, .voltMax = 90, .lead = 0.135, .timeout = 1200})
      .waitUntilDone();
  // chassis.moveToPose(-47.8, -18, 0, {.forwards = false, .voltMax = 90, .lead = 0.135, .timeout = 1200})
  //     .waitUntilDone(); // ATTN: some fields may need small adjustment to X or Y
  scoringMech.moveCascadeTo(50);
  pros::delay(275);
  scoringMech.moveClaw(-12000);
  pros::delay(175);
  logLeft4PinStep("PRELOAD_SCORED");

  // grab first pin + cup
  chassis.moveDistance(6, {.voltMax = 70, .voltMin = 5, .timeout = 500}).waitUntilDone();
  scoringMech.moveCascadeTo(15);
  chassis.turnToPoint(-24, -24, {.forwards = false, .voltMax = 90, .voltMin = 5, .exitRange = 1}).waitUntilDone();
  scoringMech.moveClaw(-12000);
  chassis.moveToPoint(-31.5, -19.75, {.forwards = false, .voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout = 1000})
      .waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveDistance(3, {.forwards = false, .voltMax = 40, .voltMin = 2.5, .exitRange = 0.25}).waitUntilDone();
  pros::delay(100);
  logLeft4PinStep("FIRST_GRABBED");

  scoringMech.moveCascadeTo(300);

  chassis.turnToPoint(-47.5, -24, {.forwards = false, .timeout = 600}).waitUntilDone();
  chassis.moveToPoint(-39.75, -23, {.forwards = false, .timeout = 800}).waitUntilDone();
  scoringMech.moveCascadeTo(200);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeft4PinStep("FIRST_SCORED");

  // Grab third pin + cup
  scoringMech.moveCascadeTo(10);
  chassis.moveDistance(6, {.voltMin = 5, .timeout = 500}).waitUntilDone();
  chassis.turnToPoint(-48, -48, {.forwards = false, .timeout = 500}).waitUntilDone();
  scoringMech.moveClaw(-12000);
  chassis.moveToPoint(-44, -41.15, {.forwards = false, .voltMax = 75, .timeout = 850}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveDistance(2, {.forwards = false, .voltMin = 5, .timeout = 200}).waitUntilDone();
  pros::delay(100);
  logLeft4PinStep("SECOND_GRABBED");

  // Score third pin + cup
  scoringMech.moveCascadeTo(550);
  chassis.turnToPoint(-47.5, -24, {.forwards = false, .voltMax = 70, .timeout = 750}).waitUntilDone();
  chassis.moveToPoint(-47, -31.25, {.forwards = false, .timeout = 600}).waitUntilDone();
  scoringMech.moveCascadeTo(400);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeft4PinStep("SECOND_SCORED");

  // grab third pin + cup off the wall
  scoringMech.moveCascadeTo(10);
  chassis.moveDistance(4.5, {.timeout = 600}).waitUntilDone();
  scoringMech.moveClaw(0);
  chassis.turnToPoint(-58.25, -29.25, {.forwards = false, .voltMax = 90, .timeout = 1000}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-58.25, -29.25, {.forwards = false, .voltMax = 60, .timeout = 1000}).waitUntilDone();
  chassis.swingToHeading(105, {.voltMin = 20, .lockedSide = barc::DriveSide::RIGHT, .timeout = 350}).waitUntilDone();
  pros::delay(150);
  logLeft4PinStep("THIRD_GRABBED");

  // // score first pin + cup
  scoringMech.moveCascadeTo(800);
  chassis.moveToPoint(-47, -38, {.voltMin = 5, .timeout = 750}).waitUntilDone();

  chassis.turnToPoint(-47, -24, {.forwards = false, .timeout = 500}).waitUntilDone();
  chassis.moveToPoint(-47, -30.9, {.forwards = false, .timeout = 900}).waitUntilDone();
  scoringMech.moveCascadeTo(600);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeft4PinStep("THIRD_SCORED");

  chassis.moveDistance(5, {.voltMin = 20, .timeout = 300}).waitUntilDone();
  scoringMech.moveClaw(0);
  scoringMech.moveCascadeTo(0);
  logLeft4PinStep("DONE");
}
