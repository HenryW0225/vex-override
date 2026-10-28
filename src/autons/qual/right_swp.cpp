#include "autons.h"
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

  // Flip the toggle
  // scoringMech.moveActiveToggle(-12000);
  // scoringMech.toggleRaise();
  chassis.moveDistance(3, {.voltMin = 5, .timeout = 225}).waitUntilDone();
  // scoringMech.moveActiveToggle(0);
  logRightSwpStep("TOGGLE_FLIPPED");

  // Score preload
  chassis.moveToPoint(-17.875, -50.6875, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 600})
      .waitUntilDone();
  pros::delay(50);
  // scoringMech.toggleClaw();
  pros::delay(100);
  logRightSwpStep("PRELOAD_SCORED");

  // Grab first pin + cup
  chassis.moveToPoint(-15, -57.5, {.voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToPoint(-27.65, -67.25, {.forwards = false, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(-18.15, -62.25, {.forwards = false, .voltMax = 40, .voltMin = 5, .exitRange = 0.25})
      .waitUntilDone();
  chassis
      .swingToHeading(
          0, {.voltMax = 60, .voltMin = 5, .exitRange = 0.25, .lockedSide = barc::DriveSide::RIGHT, .timeout = 750})
      .waitUntilDone();
  // scoringMech.toggleClaw();
  chassis.moveDistance(1, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  pros::delay(200);
  logRightSwpStep("FIRST_GRABBED");

  // Score first pin + cup
  // scoringMech.moveCascadeTo(1100);
  chassis.moveToPoint(-7, -58.5, {.voltMin = 10, .exitRange = 1, .angularCorrection = true}).waitUntilDone();
  chassis
      .turnToPoint(23.625, -49,
                   {.forwards = false,
                    .voltMin = 10,
                    .exitRange = 1,
                    .direction = barc::AngularDirection::CCW_COUNTERCLOCKWISE,
                    .timeout = 900})
      .waitUntilDone();
  chassis.moveToPoint(16.0, -51, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 1200}).waitUntilDone();
  logRightSwpStep("AT_NEUTRAL_GOAL");
  // scoringMech.moveCascadeTo(600);
  pros::delay(400);
  // scoringMech.toggleClaw();
  logRightSwpStep("FIRST_SCORED");

  // Grab second pin + cup
  chassis.moveDistance(5, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  pros::delay(150);
  // scoringMech.moveCascadeTo(0);
  chassis.waitUntilDone();
  chassis.turnToPoint(-24, -24, {.forwards = false, .voltMin = 10, .exitRange = 3, .timeout = 900}).waitUntilDone();
  chassis
      .moveToPoint(-11.4, -34.25, {.forwards = false, .voltMax = 80, .voltMin = 5, .exitRange = 0.5, .timeout = 1300})
      .waitUntilDone();
  chassis
      .moveToPoint(-18.1, -28.9, {.forwards = false, .voltMax = 40, .voltMin = 2.5, .exitRange = 0.5, .timeout = 900})
      .waitUntilDone();
  // scoringMech.toggleClaw();
  pros::delay(200);
  logRightSwpStep("SECOND_GRABBED");

  // Score second pin + cup
  // scoringMech.moveCascadeTo(850);
  chassis.moveToPoint(-40.5, -23.5, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 1000})
      .waitUntilDone();
  // scoringMech.moveCascadeTo(400);
  pros::delay(300);
  // scoringMech.toggleClaw();
  logRightSwpStep("SECOND_SCORED");

  // Grab third pin + cup
  chassis.moveDistance(6.5, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  pros::delay(150);
  // scoringMech.moveCascadeTo(0);
  chassis.waitUntilDone();
  chassis.turnToPoint(8, 0, {.voltMin = 10, .exitRange = 3, .timeout = 600}).waitUntilDone();
  chassis
      .moveToPoint(-45, -41.25, {.forwards = false, .voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout = 1400})
      .waitUntilDone();
  // scoringMech.toggleClaw();
  pros::delay(200);
  logRightSwpStep("THIRD_GRABBED");

  // Score third pin + cup
  // scoringMech.moveCascadeTo(850);
  chassis.turnToPoint(-31, -45, {.forwards = false, .voltMin = 10, .exitRange = 3, .timeout = 1100}).waitUntilDone();
  chassis.moveToPoint(-31, -45, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 850}).waitUntilDone();
  // scoringMech.moveCascadeTo(300);
  pros::delay(300);
  // scoringMech.toggleClaw();
  chassis.moveDistance(2, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  logRightSwpStep("DONE");

}
