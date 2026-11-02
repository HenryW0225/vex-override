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
  pros::delay(475);
  scoringMech.moveActiveToggle(0);
  logLeftSWPStep("TOGGLE_FLIPPED");

  // score preload
  chassis.moveToPose(-48, -18, 5, {.forwards = false, .voltMax = 120, .lead = 0.175, .timeout = 1350}).waitUntilDone();
  scoringMech.moveCascadeTo(0);
  pros::delay(150);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeftSWPStep("PRELOAD_SCORED");

  // grab first pin + cup
  chassis.moveDistance(5.25, {}).waitUntilDone();
  scoringMech.moveClaw(0);
  chassis.turnToPoint(-57.5, -19, {.forwards = false}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-57.5, -19, {.forwards = false, .voltMax = 80}).waitUntilDone();
  chassis
      .swingToHeading(
          80, {.forwards = false, .voltMax = 80, .voltMin = 10, .lockedSide = barc::DriveSide::LEFT, .timeout = 750})
      .waitUntilDone();
  chassis.moveDistance(1, {.forwards = false, .voltMax = 60, .voltMin = 15, .timeout = 150}).waitUntilDone();
  pros::delay(100);
  logLeftSWPStep("FIRST_GRABBED");

  // Score first pin + cup
  scoringMech.moveCascadeTo(200);
  chassis.swingToHeading(45, {.voltMin = 15, .lockedSide = barc::DriveSide::LEFT, .timeout = 625}).waitUntilDone();
  chassis.moveToPoint(-47, 0, {.voltMin = 10}).waitUntilDone();
  chassis.turnToPoint(-46.5, 16.25, {.forwards = false}).waitUntilDone();
  scoringMech.moveCascadeTo(400);
  chassis.moveToPoint(-46.5, 16.25, {.forwards = false, .timeout = 1000}).waitUntilDone();
  scoringMech.moveCascadeTo(350);
  pros::delay(150);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeftSWPStep("FIRST_SCORED");

  // Grab second pin + cup
  chassis.moveDistance(4, {.voltMin = 10}).waitUntilDone();
  scoringMech.moveCascadeTo(0);
  chassis.turnToHeading(285, {.voltMin = 20, .timeout = 650}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPose(-24, -13, 0, {.forwards = false, .lead = 1.5, .timeout = 1500}).waitUntilDone();
  chassis.moveToPoint(-24, -20, {.forwards = false, .voltMax = 70}).waitUntilDone();
  logLeftSWPStep("SECOND_GRABBED");

  // Score second pin + cup
  scoringMech.moveCascadeTo(350);
  chassis.moveToPoint(-24, -40, {.forwards = false}).waitUntilDone();
  scoringMech.moveCascadeTo(300);
  pros::delay(150);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeftSWPStep("SECOND_SCORED");

  // Grab third pin + cup
  /*chassis.moveDistance(6, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  pros::delay(150);
  // scoringMech.moveCascadeTo(0);
  chassis.waitUntilDone();
  chassis.turnToPoint(0, 0, {.voltMin = 10, .exitRange = 3, .timeout = 600}).waitUntilDone();
  chassis
      .moveToPoint(-41.75, -44, {.forwards = false, .voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout = 1400})
      .waitUntilDone();
  chassis.moveDistance(1, {.forwards = false, .voltMax = 40, .voltMin = 10, .exitRange = 0.25, .timeout = 100})
      .waitUntilDone();
  // scoringMech.toggleClaw();
  pros::delay(200);
  logLeftSwpStep("THIRD_GRABBED");

  // Score third pin + cup
  // scoringMech.moveCascadeTo(800);
  chassis.turnToPoint(-45, -31, {.forwards = false, .voltMin = 10, .exitRange = 3, .timeout = 1100}).waitUntilDone();
  chassis.moveToPoint(-45, -31, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 850}).waitUntilDone();
  // scoringMech.moveCascadeTo(300);
  // pros::delay(300);
  // scoringMech.toggleClaw();
  // chassis.moveDistance(2, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  logLeftSwpStep("DONE");
  */
}
