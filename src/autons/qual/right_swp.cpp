#include "autons.h"
#include "barc/chassis.hpp"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logRightSwpStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::INFO,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::rightSwp() {
  // setting initial value
  chassis.getOdometry().setPose({-6.375f + chassis.getOdometry().getPose().x,
                                 -54.375f + chassis.getOdometry().getPose().y,
                                 0.0f + chassis.getOdometry().getPose().theta},
                                false);
  logRightSwpStep("START");

  // flip toggle twice
  scoringMech.moveActiveToggleRotations(1.8);
  // wait till the roller mech finishes
  if (scoringMech.waitUntilToggleDone(1000)) {
    logRightSwpStep("TOGGLE_FLIPPED");
  } else {
    logRightSwpStep("TOGGLE_TIMEOUT");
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
  logRightSwpStep("PRELOAD_SCORED");

  // grab first pin + cup
  scoringMech.moveCascadeTo(10);
  chassis.moveDistance(4.5, {.timeout = 350}).waitUntilDone();
  scoringMech.moveClaw(0);
  chassis.turnToPoint(-18.75, -59, {.forwards = false, .timeout = 550}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-18.75, -59, {.forwards = false, .voltMax = 80, .timeout = 750}).waitUntilDone();
  chassis.moveDistance(2, {.forwards = false, .voltMax = 50, .voltMin = 5, .timeout = 350}).waitUntilDone();
  pros::delay(150);
  logRightSwpStep("FIRST_GRABBED");


  // Score first pin + cup
  scoringMech.moveCascadeTo(250);

  chassis.moveToPoint(-9.5, -47, {.voltMin = 5, .timeout = 750}).waitUntilDone();
  chassis.turnToPoint(16, -46.5, {.forwards = false, .timeout = 650}).waitUntilDone();
  scoringMech.moveCascadeTo(425);
  chassis.moveToPoint(16, -46.5, {.forwards = false, .timeout = 1100}).waitUntilDone();
  scoringMech.moveCascadeTo(300);
  pros::delay(175);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logRightSwpStep("FIRST_SCORED");


  // Grab second pin + cup
  chassis.moveDistance(6, {.voltMin = 5, .timeout = 350}).waitUntilDone();
  // Grab second pin + cup
  scoringMech.moveCascadeTo(15);

  // Cup is at approximately (-18.5, -28.75).
  // Target slightly past it toward the goal.
  chassis.turnToPoint(-24, -24, {.forwards = false, .timeout = 675}).waitUntilDone();
  chassis.moveToPoint(-18.9, -28.75, {.forwards = false, .voltMax = 80, .timeout = 1050}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveDistance(1, {.forwards = false, .voltMin = 5, .timeout = 200}).waitUntilDone();

  logRightSwpStep("SECOND_GRABBED");

  // Immediately begin the second movement.
  // The matching heading minimizes the direction change.

  // Score second pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.turnToPoint(-48, -24, {.forwards = false, .timeout = 350}).waitUntilDone();
  chassis.moveToPoint(-42.5, -26.25, {.forwards = false, .timeout = 950}).waitUntilDone();
  scoringMech.moveCascadeTo(200);
  pros::delay(150);
  scoringMech.moveClaw(-12000);
  pros::delay(150);

  logRightSwpStep("SECOND_SCORED");


  // Grab third pin + cup
  chassis.moveDistance(4.75, {.voltMin = 5, .timeout = 350}).waitUntilDone();
  scoringMech.moveCascadeTo(25);
  chassis.turnToPoint(-44.75, -43.5, {.forwards = false, .timeout = 500}).waitUntilDone();
  chassis.moveToPoint(-44.65, -43.25, {.forwards = false, .voltMax = 70, .timeout = 850}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveDistance(1, {.forwards = false, .voltMin = 5, .timeout = 200}).waitUntilDone();
  logRightSwpStep("THIRD_GRABBED");

  // Score third pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.turnToPoint(-31, -46.75, {.forwards = false, .voltMax = 70, .timeout = 750}).waitUntilDone();
  chassis.moveToPoint(-32.5, -46.75, {.forwards = false, .timeout = 750}).waitUntilDone();
  scoringMech.moveCascadeTo(175);
  scoringMech.moveClaw(-12000);

  logRightSwpStep("THIRD_SCORED");

  chassis.moveDistance(3, {.voltMin = 5, .timeout = 350}).waitUntilDone();
  scoringMech.moveClaw(0);
  pros::delay(150);
  scoringMech.moveCascadeTo(0);
  logRightSwpStep("DONE");
}
