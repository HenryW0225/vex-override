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
  scoringMech.moveClaw(500);
  scoringMech.moveActiveToggleRotations(1.8);
  if (scoringMech.waitUntilToggleDone(1000)) {
    logLeft4PinStep("TOGGLE_FLIPPED");
  } else {
    logLeft4PinStep("TOGGLE_TIMEOUT");
  }

  // score preload
  scoringMech.moveCascadeTo(160);
  chassis.moveDistance(5, {.forwards = false, .voltMin = 10, .timeout = 600}).waitUntilDone();
  chassis.moveToPose(-48, -18, 0, {.forwards = false, .voltMax = 90, .lead = 0.135, .timeout = 1200}).waitUntilDone();
  scoringMech.moveClaw(0);
  scoringMech.moveCascadeTo(80);
  pros::delay(300);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logLeft4PinStep("PRELOAD_SCORED");

  // grab first pin + cup
  chassis.moveDistance(6, {.voltMax = 70, .voltMin = 10, .timeout = 500}).waitUntilDone();
  scoringMech.moveCascadeTo(15);
  chassis.turnToPoint(-24, -24, {.forwards = false, .voltMax = 90, .voltMin = 5, .exitRange = 1}).waitUntilDone();
  scoringMech.moveClaw(-12000);
  chassis
      .moveToPoint(-30.5, -19.75, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 0.5, .timeout = 900})
      .waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveDistance(2.5, {.forwards = false, .voltMax = 40, .voltMin = 10, .exitRange = 0.25}).waitUntilDone();
  pros::delay(100);
  logLeft4PinStep("FIRST_GRABBED");

  // Score first pin + cup
  scoringMech.moveCascadeTo(300);
  scoringMech.moveClaw(3000);
  chassis.turnToPoint(-47.5, -24, {.forwards = false, .voltMin = 10, .timeout = 600}).waitUntilDone();
  chassis.moveToPoint(-38.65, -23.25, {.forwards = false, .voltMax = 90, .voltMin = 10, .timeout = 800})
      .waitUntilDone();
  scoringMech.moveCascadeTo(200);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeft4PinStep("FIRST_SCORED");

  // Grab second pin + cup
  scoringMech.moveCascadeTo(10);
  chassis.moveDistance(6, {.voltMin = 10, .timeout = 500}).waitUntilDone();
  chassis.turnToPoint(-48, -48, {.forwards = false, .timeout = 500}).waitUntilDone();
  scoringMech.moveClaw(-12000);
  chassis.moveToPoint(-44, -41.15, {.forwards = false, .voltMax = 75, .voltMin = 10, .timeout = 850}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveDistance(2, {.forwards = false, .voltMin = 10, .timeout = 200}).waitUntilDone();
  pros::delay(100);
  logLeft4PinStep("SECOND_GRABBED");

  // Score second pin + cup
  scoringMech.moveCascadeTo(550);
  scoringMech.moveClaw(3000);
  chassis.turnToPoint(-46.85, -24, {.forwards = false, .voltMax = 70, .voltMin = 20, .timeout = 850}).waitUntilDone();
  chassis.moveToPoint(-47, -31.75, {.forwards = false, .voltMax = 90, .voltMin = 20, .timeout = 700}).waitUntilDone();
  scoringMech.moveCascadeTo(450);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeft4PinStep("SECOND_SCORED");

  // grab third pin + cup off the wall
  scoringMech.moveCascadeTo(10);
  chassis.moveDistance(5.5, {.timeout = 700}).waitUntilDone();
  scoringMech.moveClaw(0);
  chassis.turnToPoint(-57.5, -29, {.forwards = false, .voltMax = 90, .voltMin = 10, .timeout = 1000}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-57.5, -29, {.forwards = false, .voltMax = 60, .voltMin = 10, .timeout = 1100}).waitUntilDone();
  chassis.swingToHeading(100, {.voltMin = 10, .lockedSide = barc::DriveSide::RIGHT, .timeout = 375}).waitUntilDone();
  pros::delay(150);
  logLeft4PinStep("THIRD_GRABBED");

  // // score third pin + cup
  scoringMech.moveCascadeTo(750);
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-47, -38, {.voltMax = 90, .voltMin = 10, .timeout = 750}).waitUntilDone();

  chassis.turnToPoint(-47, -24, {.forwards = false, .voltMax = 70, .voltMin = 10, .timeout = 500}).waitUntilDone();
  chassis.moveToPoint(-47, -30.5, {.forwards = false, .voltMax = 60, .voltMin = 10, .timeout = 900}).waitUntilDone();
  scoringMech.moveCascadeTo(600);
  pros::delay(250);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logLeft4PinStep("THIRD_SCORED");

  chassis.moveDistance(5, {.voltMin = 20, .timeout = 300}).waitUntilDone();
  scoringMech.moveClaw(0);
  scoringMech.moveCascadeTo(0);
  logLeft4PinStep("DONE");
}
