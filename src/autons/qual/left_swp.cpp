#include "autons.h"
#include "barc/chassis.hpp"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logLeftSWPStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::INFO,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::leftSwp() {
  // setting initial value
  chassis.getOdometry().setPose({-54.375f + chassis.getOdometry().getPose().y,
                                 -6.375f - chassis.getOdometry().getPose().x,
                                 90.0f + chassis.getOdometry().getPose().theta},
                                false);
  logLeftSWPStep("START");

  // flip toggle twice
  scoringMech.moveActiveToggleRotations(1.8);
  // wait till the roller mech finishes
  if (scoringMech.waitUntilToggleDone(1000)) {
    logLeftSWPStep("TOGGLE_FLIPPED");
  } else {
    logLeftSWPStep("TOGGLE_TIMEOUT");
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
  logLeftSWPStep("PRELOAD_SCORED");

  // grab first pin + cup
  scoringMech.moveCascadeTo(25);
  chassis.moveDistance(4.4, {.timeout = 600}).waitUntilDone();
  scoringMech.moveClaw(0);
  chassis.turnToPoint(-58.25, -18.25, {.forwards = false, .voltMax = 90, .timeout = 1000}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-58.25, -18.25, {.forwards = false, .voltMax = 60, .timeout = 1000}).waitUntilDone();
  chassis.swingToHeading(75, {.voltMin = 20, .lockedSide = barc::DriveSide::LEFT, .timeout = 350}).waitUntilDone();
  pros::delay(100);
  logLeftSWPStep("FIRST_GRABBED");

  // Score first pin + cup
  scoringMech.moveCascadeTo(250);

  chassis.moveToPoint(-47, -9.5, {.voltMin = 10, .timeout = 750}).waitUntilDone();
  chassis.turnToPoint(-46.5, 16.5, {.forwards = false, .voltMin = 10, .timeout = 1000}).waitUntilDone();
  scoringMech.moveCascadeTo(425);
  chassis.moveToPoint(-46.5, 16.5, {.forwards = false, .voltMin = 10, .timeout = 1100}).waitUntilDone();
  scoringMech.moveCascadeTo(300);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeftSWPStep("FIRST_SCORED");

  // Grab second pin + cup
  chassis.moveDistance(6, {.voltMin = 10, .timeout = 350}).waitUntilDone();
  scoringMech.moveCascadeTo(15);

  // Cup is at approximately (-28.75, -18.5).
  // Target slightly past it toward the goal.
  chassis.turnToPoint(-24, -24, {.forwards = false, .timeout = 800}).waitUntilDone();
  chassis.moveToPoint(-28.75, -18.9, {.forwards = false, .voltMax = 90, .voltMin = 10, .timeout = 1100})
      .waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveDistance(1, {.forwards = false, .voltMin = 5, .timeout = 150}).waitUntilDone();

  logLeftSWPStep("SECOND_GRABBED");

  // Immediately begin the second movement.
  // The matching heading minimizes the direction change.

  // Score second pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.turnToHeading(350, {.voltMin = 20, .timeout = 200}).waitUntilDone();
  chassis.moveToPoint(-24, -42, {.forwards = false, .voltMin = 10, .timeout = 1000}).waitUntilDone();
  scoringMech.moveCascadeTo(200);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(100);

  logLeftSWPStep("SECOND_SCORED");

  // Grab third pin + cup
  chassis.moveDistance(5, {.voltMin = 10, .timeout = 350}).waitUntilDone();
  scoringMech.moveCascadeTo(25);
  chassis.turnToPoint(-43.5, -44, {.forwards = false, .voltMin = 5, .timeout = 800}).waitUntilDone();
  chassis.moveToPoint(-43.5, -44, {.forwards = false, .voltMax = 80, .voltMin = 5, .timeout = 1000}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveDistance(1, {.forwards = false, .voltMin = 5, .timeout = 150}).waitUntilDone();
  logLeftSWPStep("THIRD_GRABBED");

  // Score third pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.turnToPoint(-47, -30.5, {.forwards = false, .voltMax = 70, .voltMin = 10, .timeout = 800}).waitUntilDone();
  chassis.moveToPoint(-47, -32, {.forwards = false, .voltMin = 5, .timeout = 800}).waitUntilDone();
  scoringMech.moveCascadeTo(150);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(100);

  logLeftSWPStep("THIRD_SCORED");

  chassis.moveDistance(5, {.voltMin = 20, .timeout = 300}).waitUntilDone();
  scoringMech.moveClaw(0);
  scoringMech.moveCascadeTo(0);
  logLeftSWPStep("DONE");
}
