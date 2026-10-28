#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logLeftSwpStep(const char *step) {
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
  logLeftSwpStep("START");

  // Flip the toggle
  // scoringMech.moveActiveToggle(12000);
  // scoringMech.toggleRaise();
  chassis.moveDistance(2.75, {.voltMin = 5, .timeout = 350}).waitUntilDone();
  pros::delay(250);
  // scoringMech.moveActiveToggle(0);
  logLeftSwpStep("PRELOAD_FLIPPED");

  // Score preload
  chassis.moveToPoint(-50.6875, -17.875, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 600})
      .waitUntilDone();
  pros::delay(50);
  // scoringMech.toggleClaw();
  pros::delay(100);
  logLeftSwpStep("PRELOAD_SCORED");

  // Grab first pin + cup
  chassis.moveToPoint(-57.75, -14.75, {.voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToPoint(-67.25, -27.25, {.forwards = false, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(-62.25, -17.7, {.forwards = false, .voltMax = 40, .voltMin = 5, .exitRange = 0.25})
      .waitUntilDone();
  chassis
      .swingToHeading(
          90, {.voltMax = 60, .voltMin = 5, .exitRange = 0.25, .lockedSide = barc::DriveSide::LEFT, .timeout = 750})
      .waitUntilDone();
  // scoringMech.toggleClaw();
  chassis.moveDistance(1, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  // pros::delay(50);
  logLeftSwpStep("FIRST_GRABBED");

  // Score first pin + cup
  // scoringMech.moveCascadeTo(1100);
  chassis.moveToPoint(-56, -5, {.voltMin = 10, .exitRange = 1, .angularCorrection = true}).waitUntilDone();
  chassis
      .turnToPoint(-48, 24,
                   {.forwards = false,
                    .voltMin = 10,
                    .exitRange = 1,
                    .direction = barc::AngularDirection::CW_CLOCKWISE,
                    .timeout = 900})
      .waitUntilDone();
  chassis.moveToPoint(-50, 16.0, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 1200}).waitUntilDone();
  // scoringMech.moveCascadeTo(600);
  pros::delay(300);
  // scoringMech.toggleClaw();
  logLeftSwpStep("FIRST_SCORED");

  // Grab second pin + cup
  chassis.moveDistance(6, {.voltMin = 10, .exitRange = 1, .timeout = 200});
  // scoringMech.moveCascadeTo(0);
  chassis.waitUntilDone();
  chassis.turnToPoint(-24.35, -24.35, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 900})
      .waitUntilDone();
  chassis
      .moveToPoint(-34.6, -12.35, {.forwards = false, .voltMax = 80, .voltMin = 5, .exitRange = 0.5, .timeout = 1300})
      .waitUntilDone();
  chassis
      .moveToPoint(-29.35, -19.35, {.forwards = false, .voltMax = 40, .voltMin = 2.5, .exitRange = 0.5, .timeout = 850})
      .waitUntilDone();
  // scoringMech.toggleClaw();
  pros::delay(200);
  logLeftSwpStep("SECOND_GRABBED");

  // Score second pin + cup
  // scoringMech.moveCascadeTo(800);
  chassis.moveToPoint(-23.5, -40.5, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000})
      .waitUntilDone();
  // scoringMech.moveCascadeTo(400);
  pros::delay(300);
  // scoringMech.toggleClaw();
  logLeftSwpStep("SECOND_SCORED");

  // Grab third pin + cup
  chassis.moveDistance(6, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  pros::delay(150);
  // scoringMech.moveCascadeTo(0);
  chassis.waitUntilDone();
  chassis.turnToPoint(0, 0, {.voltMin = 10, .exitRange = 3, .timeout = 600}).waitUntilDone();
  chassis
      .moveToPoint(-41.75, -44, {.forwards = false, .voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout = 1400})
      .waitUntilDone();
  chassis.moveDistance(1, {.forwards = false, .voltMax = 40, .voltMin = 10, .exitRange = 0.25, .timeout = 100}).waitUntilDone();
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
}
