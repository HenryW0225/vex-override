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
  scoringMech.moveActiveToggle(12700);
  scoringMech.moveCascadeTo(175);
  pros::delay(500);
  scoringMech.moveActiveToggle(0);
  logLeftSWPStep("TOGGLE_FLIPPED");

  // score preload
  chassis.moveToPose(-48.5, -18, 5, {.forwards = false, .voltMax = 120, .lead = 0.135, .timeout = 1350})
      .waitUntilDone();
  scoringMech.moveCascadeTo(0);
  pros::delay(150);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeftSWPStep("PRELOAD_SCORED");

  // grab first pin + cup
  chassis.moveDistance(4.5, {}).waitUntilDone();
  scoringMech.moveClaw(0);
  chassis.turnToPoint(-59, -18.75, {.forwards = false, .voltMax = 80}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-59, -18.75, {.forwards = false, .voltMax = 80}).waitUntilDone();
  pros::delay(450);
  logLeftSWPStep("FIRST_GRABBED");

  // Score first pin + cup
  scoringMech.moveCascadeTo(250);
  chassis.moveToPoint(-47, -9.5, {.voltMin = 5}).waitUntilDone();
  chassis.turnToPoint(-46.5, 16, {.forwards = false}).waitUntilDone();
  scoringMech.moveCascadeTo(400);
  chassis.moveToPoint(-46.5, 16, {.forwards = false, .timeout = 1250}).waitUntilDone();
  scoringMech.moveCascadeTo(300);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logLeftSWPStep("FIRST_SCORED");

  // Grab second pin + cup
  chassis.moveDistance(6, {.voltMin = 5}).waitUntilDone();
  scoringMech.moveCascadeTo(0);
  chassis.turnToPoint(-28.75, -18.5, {.forwards = false}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-28.75, -18.5, {.forwards = false}).waitUntilDone();
  pros::delay(200);
  logLeftSWPStep("SECOND_GRABBED");

  // Score second pin + cup
  scoringMech.moveCascadeTo(350);
  chassis.turnToPoint(-26.5, -43, {.forwards = false}).waitUntilDone();
  chassis.moveToPoint(-26.5, -43, {.forwards = false}).waitUntilDone();
  scoringMech.moveCascadeTo(275);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logLeftSWPStep("SECOND_SCORED");

  // Grab third pin + cup
  chassis.moveDistance(4.75, {.voltMin = 5}).waitUntilDone();
  scoringMech.moveCascadeTo(0);
  scoringMech.moveClaw(12000);
  chassis.turnToPoint(-43.5, -44.75, {.forwards = false}).waitUntilDone();
  chassis.moveToPoint(-43.5, -44.75, {.forwards = false}).waitUntilDone();
  pros::delay(200);
  logLeftSWPStep("THIRD_GRABBED");

  // Score third pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.turnToPoint(-46.75, -31, {.forwards = false}).waitUntilDone();
  chassis.moveToPoint(-46.75, -31, {.forwards = false}).waitUntilDone();
  scoringMech.moveCascadeTo(200);
  logLeftSWPStep("DONE");
}
