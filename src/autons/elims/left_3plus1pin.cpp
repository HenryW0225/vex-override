#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logLeft3Plus1PinStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::INFO,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::left3Plus1Pin() {
  // Use the same initialized/manual-movement starting transform as Left 4 Pin.
  chassis.getOdometry().setPose({-54.375f + chassis.getOdometry().getPose().y,
                                 -6.375f - chassis.getOdometry().getPose().x,
                                 90.0f + chassis.getOdometry().getPose().theta},
                                false);
  logLeft3Plus1PinStep("START");

  // Flip and score the preload on the right alliance goal.
  scoringMech.moveIntake(-12000);
  scoringMech.toggleRaise();
  chassis.moveDistance(2, {.voltMin = 5, .timeout = 300}).waitUntilDone();
  scoringMech.moveIntake(0);
  logLeft3Plus1PinStep("TOGGLE_FLIPPED");

  chassis.moveToPoint(-50.6875, -17.875,
                      {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 600})
      .waitUntilDone();
  pros::delay(50);
  scoringMech.toggleClaw();
  pros::delay(100);
  logLeft3Plus1PinStep("PRELOAD_SCORED");

  // Use the validated Left 4 Pin wall approach, swing, and clamp.
  chassis.moveToPoint(-57.4375, -15.125, {.voltMin = 10, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToPoint(-67.9375, -27.725, {.forwards = false, .voltMin = 10, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(-62.9375, -18.125,
                      {.forwards = false, .voltMax = 40, .voltMin = 10, .exitRange = 0.25})
      .waitUntilDone();
  chassis
      .swingToHeading(
          90, {.voltMax = 60, .voltMin = 10, .exitRange = 0.25, .lockedSide = barc::DriveSide::LEFT, .timeout = 500})
      .waitUntilDone();
  scoringMech.toggleClaw();
  chassis.moveDistance(1, {.voltMin = 10, .timeout = 100}).waitUntilDone();
  pros::delay(200);
  logLeft3Plus1PinStep("FIRST_GRABBED");

  // Leave the wall, move between the goals, and face the rear clamp toward the left neutral goal.
  scoringMech.moveCascadeTo(1100);
  chassis.moveToPoint(-58.5, -7, {.voltMin = 10, .exitRange = 1, .angularCorrection = true}).waitUntilDone();
  chassis
      .turnToPoint(-49, 23.625, {.forwards = false, .voltMin = 10, .exitRange = 1, .direction = barc::AngularDirection::CW_CLOCKWISE,.timeout = 900})
      .waitUntilDone();
  chassis
      .moveToPoint(-51, 16.0,
                   {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 1200})
      .waitUntilDone();
  logLeft3Plus1PinStep("AT_NEUTRAL_GOAL");
  scoringMech.moveCascadeTo(600);
  pros::delay(300);
  scoringMech.toggleClaw();
  logLeft3Plus1PinStep("FIRST_SCORED");

  // Clear the neutral goal and grab the free-standing second pin + cup.
  chassis.moveDistance(5, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  pros::delay(150);
  scoringMech.moveCascadeTo(0);
  chassis.waitUntilDone();
  chassis
      .turnToPoint(-24, -24, {.forwards = false, .voltMin = 10, .exitRange = 3, .timeout = 900})
      .waitUntilDone();
  // Fast approach to the successful line
  chassis
      .moveToPoint(-34.25, -11.4,
                   {.forwards = false, .voltMax = 80, .voltMin = 5,
                    .exitRange = 0.5, .timeout = 1300})
      .waitUntilDone();

  // Controlled final approach
  chassis
      .moveToPoint(-29, -18,
                   {.forwards = false, .voltMax = 40, .voltMin = 2.5,
                    .exitRange = 0.5, .timeout = 900})
      .waitUntilDone();
  pros::delay(50);
  scoringMech.toggleClaw();
  pros::delay(200);
  logLeft3Plus1PinStep("SECOND_GRABBED");

  // Score it on the partner alliance goal used by the right-side autons.
  scoringMech.moveCascadeTo(850);
  chassis
      .moveToPoint(-23.5, -40.5,
                   {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 1000})
      .waitUntilDone();
  scoringMech.moveCascadeTo(400);
  pros::delay(300);
  scoringMech.toggleClaw();
  logLeft3Plus1PinStep("SECOND_SCORED");

  // Clear the partner alliance goal and grab the free-standing third pin + cup.
  chassis.moveDistance(5, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  pros::delay(150);
  scoringMech.moveCascadeTo(0);
  chassis.waitUntilDone();
  chassis.turnToPoint(0, 0, {.voltMin = 10, .exitRange = 3, .timeout = 600}).waitUntilDone();
  chassis
      .moveToPoint(-41.75, -43.75,
                   {.forwards = false, .voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout = 1400})
      .waitUntilDone();
  pros::delay(50);
  scoringMech.toggleClaw();
  pros::delay(200);
  logLeft3Plus1PinStep("THIRD_GRABBED");

  // Score the third pin + cup on our alliance goal.
  scoringMech.moveCascadeTo(850);
  chassis
      .turnToPoint(-47.5, -32, {.forwards = false, .voltMin = 10, .exitRange = 3, .timeout = 1100})
      .waitUntilDone();
  chassis
      .moveToPoint(-47.25, -32,
                   {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 850})
      .waitUntilDone();
  scoringMech.moveCascadeTo(300);
  pros::delay(300);
  scoringMech.toggleClaw();
  chassis.moveDistance(2, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  logLeft3Plus1PinStep("DONE");
}
