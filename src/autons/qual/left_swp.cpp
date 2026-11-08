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
  scoringMech.moveCascadeTo(185);
  pros::delay(450);
  logLeftSWPStep("TOGGLE_FLIPPED");
  chassis.moveDistance(2, {.forwards = false, .voltMin = 10, .timeout = 250}).waitUntilDone();

  // score preload
  chassis.moveToPose(-48.5, -18, 5, {.forwards = false, .voltMax = 120, .lead = 0.135, .timeout = 1300})
      .waitUntilDone();
  scoringMech.moveCascadeTo(0);
  pros::delay(300);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeftSWPStep("PRELOAD_SCORED");

  // grab first pin + cup
  scoringMech.moveCascadeTo(10);
  chassis.moveDistance(4.5, {.timeout = 350}).waitUntilDone();
  scoringMech.moveClaw(25);
  chassis.turnToPoint(-59, -18.75, {.forwards = false, .timeout = 550}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-59, -18.75, {.forwards = false, .voltMax = 80, .timeout = 750}).waitUntilDone();
  chassis.moveDistance(2, {.forwards = false, .voltMax = 50, .voltMin = 5, .timeout = 350}).waitUntilDone();
  pros::delay(150);
  logLeftSWPStep("FIRST_GRABBED");

  
  // Score first pin + cup
  scoringMech.moveCascadeTo(250);
  
  chassis.moveToPoint(-47, -9.5, {.voltMin = 5, .timeout = 750}).waitUntilDone();
  chassis.turnToPoint(-46.5, 16, {.forwards = false, .timeout = 650}).waitUntilDone();
  scoringMech.moveCascadeTo(425);
  chassis.moveToPoint(-46.5, 16, {.forwards = false, .timeout = 1100}).waitUntilDone();
  scoringMech.moveCascadeTo(300);
  pros::delay(175);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeftSWPStep("FIRST_SCORED");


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

  logLeftSWPStep("SECOND_GRABBED");

  // Immediately begin the second movement.
  // The matching heading minimizes the direction change.
  
  // Score second pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.turnToPoint(-24, -48, {.forwards = false, .timeout = 350}).waitUntilDone();
  chassis.moveToPoint(-26.25, -42.5, {.forwards = false, .timeout = 950}).waitUntilDone();
  scoringMech.moveCascadeTo(200);
  pros::delay(150);
  scoringMech.moveClaw(-12000);
  pros::delay(150);

  logLeftSWPStep("SECOND_SCORED");

  
  // Grab third pin + cup
  chassis.moveDistance(4.75, {.voltMin = 5, .timeout = 350}).waitUntilDone();
  scoringMech.moveCascadeTo(25);
  chassis.turnToPoint(-43.5, -44.75, {.forwards = false, .timeout = 500}).waitUntilDone();
  chassis.moveToPoint(-43.25, -44.65, {.forwards = false, .voltMax = 70, .timeout = 850}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveDistance(1, {.forwards = false, .voltMin = 5, .timeout = 200}).waitUntilDone();
  logLeftSWPStep("THIRD_GRABBED");

  // Score third pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.turnToPoint(-46.75, -31, {.forwards = false, .voltMax = 70, .timeout = 750}).waitUntilDone();
  chassis.moveToPoint(-46.75, -32.5, {.forwards = false, .timeout = 750}).waitUntilDone();
  scoringMech.moveCascadeTo(175);
  scoringMech.moveClaw(-12000);

  logLeftSWPStep("THIRD_SCORED");

  chassis.moveDistance(3, {.voltMin = 5, .timeout = 350}).waitUntilDone();
  scoringMech.moveClaw(0);
  pros::delay(150);
  scoringMech.moveCascadeTo(0);
  logLeftSWPStep("DONE");
}
