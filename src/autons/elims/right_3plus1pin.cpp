#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logRight3Plus1PinStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::INFO,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::right3Plus1Pin() {
  // Mirrored initialized/manual-movement starting transform for the right side.
  chassis.getOdometry().setPose({-6.375f + chassis.getOdometry().getPose().y,
                                 -54.375f - chassis.getOdometry().getPose().x,
                                 chassis.getOdometry().getPose().theta},
                                false);
  logRight3Plus1PinStep("START");

  // Flip and score the preload on the left alliance goal.
  scoringMech.moveIntake(-12000);
  scoringMech.toggleRaise();
  chassis.moveDistance(2, {.voltMin = 5, .timeout = 300}).waitUntilDone();
  scoringMech.moveIntake(0);
  logRight3Plus1PinStep("TOGGLE_FLIPPED");

  chassis.moveToPoint(-17.875, -50.6875,
                      {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 600})
      .waitUntilDone();
  pros::delay(50);
  scoringMech.toggleClaw();
  pros::delay(100);
  logRight3Plus1PinStep("PRELOAD_SCORED");

  // Mirrored wall approach, swing, and clamp.
  chassis.moveToPoint(-15.125, -57.4375, {.voltMin = 10, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToPoint(-27.725, -67.9375, {.forwards = false, .voltMin = 10, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(-18.125, -62.9375,
                      {.forwards = false, .voltMax = 40, .voltMin = 10, .exitRange = 0.25})
      .waitUntilDone();
  chassis
      .swingToHeading(
          0, {.voltMax = 60, .voltMin = 10, .exitRange = 0.25, .lockedSide = barc::DriveSide::RIGHT, .timeout = 500})
      .waitUntilDone();
  scoringMech.toggleClaw();
  chassis.moveDistance(1, {.voltMin = 10, .timeout = 100}).waitUntilDone();
  pros::delay(200);
  logRight3Plus1PinStep("FIRST_GRABBED");

  // Leave the wall, move between the goals, and face the rear clamp toward the right neutral goal.
  scoringMech.moveCascadeTo(1100);
  chassis.moveToPoint(-7, -58.5, {.voltMin = 10, .exitRange = 1, .angularCorrection = true}).waitUntilDone();
  chassis
      .turnToPoint(23.625, -49,
                   {.forwards = false,
                    .voltMin = 10,
                    .exitRange = 1,
                    .direction = barc::AngularDirection::CCW_COUNTERCLOCKWISE,
                    .timeout = 900})
      .waitUntilDone();
  chassis
      .moveToPoint(16, -51,
                   {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 1200})
      .waitUntilDone();
  logRight3Plus1PinStep("AT_NEUTRAL_GOAL");
  scoringMech.moveCascadeTo(600);
  pros::delay(300);
  scoringMech.toggleClaw();
  logRight3Plus1PinStep("FIRST_SCORED");

  // Clear the neutral goal and grab the free-standing second pin + cup.
  chassis.moveDistance(5, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  pros::delay(150);
  scoringMech.moveCascadeTo(0);
  chassis.waitUntilDone();
  chassis
      .turnToPoint(-24, -24, {.forwards = false, .voltMin = 10, .exitRange = 3, .timeout = 900})
      .waitUntilDone();
  chassis
      .moveToPoint(-11.4, -34.25,
                   {.forwards = false, .voltMax = 80, .voltMin = 5,
                    .exitRange = 0.5, .timeout = 1300})
      .waitUntilDone();
  chassis
      .moveToPoint(-18, -29,
                   {.forwards = false, .voltMax = 40, .voltMin = 2.5,
                    .exitRange = 0.5, .timeout = 900})
      .waitUntilDone();
  pros::delay(50);
  scoringMech.toggleClaw();
  pros::delay(200);
  logRight3Plus1PinStep("SECOND_GRABBED");

  // Score it on the partner alliance goal used by the left-side autons.
  scoringMech.moveCascadeTo(850);
  chassis
      .moveToPoint(-40.5, -23.5,
                   {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 1000})
      .waitUntilDone();
  scoringMech.moveCascadeTo(400);
  pros::delay(300);
  scoringMech.toggleClaw();
  logRight3Plus1PinStep("SECOND_SCORED");

  // Clear the partner alliance goal and grab the free-standing third pin + cup.
  chassis.moveDistance(5, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  pros::delay(150);
  scoringMech.moveCascadeTo(0);
  chassis.waitUntilDone();
  chassis.turnToPoint(0, 0, {.voltMin = 10, .exitRange = 3, .timeout = 600}).waitUntilDone();
  chassis
      .moveToPoint(-43.75, -41.75,
                   {.forwards = false, .voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout = 1400})
      .waitUntilDone();
  pros::delay(50);
  scoringMech.toggleClaw();
  pros::delay(200);
  logRight3Plus1PinStep("THIRD_GRABBED");

  // Score the third pin + cup on our alliance goal.
  scoringMech.moveCascadeTo(850);
  chassis
      .turnToPoint(-32, -47.5, {.forwards = false, .voltMin = 10, .exitRange = 3, .timeout = 1100})
      .waitUntilDone();
  chassis
      .moveToPoint(-32, -47.25,
                   {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 850})
      .waitUntilDone();
  scoringMech.moveCascadeTo(300);
  pros::delay(300);
  scoringMech.toggleClaw();
  chassis.moveDistance(2, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  logRight3Plus1PinStep("DONE");
}
