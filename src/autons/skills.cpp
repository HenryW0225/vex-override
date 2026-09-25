#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logSkillsStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::TELEMETRY,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::skills() {
  // Use the same Red-side initialization and first four Pins as Left 4 Pin.
  chassis.getOdometry().setPose({-54.375f + chassis.getOdometry().getPose().y,
                                 -6.375f - chassis.getOdometry().getPose().x,
                                 90.0f + chassis.getOdometry().getPose().theta},
                                false);
  logSkillsStep("START");

  // Flip the red Toggle.
  // scoringMech.moveIntake(12000);
  // scoringMech.toggleRaise();
  chassis.moveDistance(2.75, {.voltMin = 5, .timeout = 350}).waitUntilDone();
  pros::delay(275);
  // scoringMech.moveIntake(0);
  logSkillsStep("PRELOAD_FLIPPED");

  // score preload
  chassis.moveToPoint(-50.6875, -18.65, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 600})
      .waitUntilDone();
  pros::delay(250);
  // scoringMech.toggleClaw();
  pros::delay(250);
  logSkillsStep("PRELOAD_SCORED");

  // grab first pin + cup
  chassis.moveToPoint(-57.75, -14.75, {.voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToPoint(-67.5, -27.4, {.forwards = false, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(-62.5, -17.8, {.forwards = false, .voltMax = 40, .voltMin = 5, .exitRange = 0.25})
      .waitUntilDone();
  chassis
      .swingToHeading(
          90, {.voltMax = 60, .voltMin = 5, .exitRange = 0.25, .lockedSide = barc::DriveSide::LEFT, .timeout = 750})
      .waitUntilDone();
  // scoringMech.toggleClaw();
  chassis.moveDistance(1, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  pros::delay(200);
  logSkillsStep("FIRST_GRABBED");

  // score first pin + cup
  // scoringMech.moveCascadeTo(850);
  pros::delay(100);
  chassis.moveToPoint(-58.9375, -7.625, {.voltMin = 10, .exitRange = 1, .angularCorrection = true}).waitUntilDone();
  chassis.turnToPoint(-50, -23.625, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-51, -18, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 900}).waitUntilDone();
  // scoringMech.moveCascadeTo(400);
  pros::delay(600);
  // scoringMech.toggleClaw();
  chassis.moveDistance(2, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  // scoringMech.moveCascadeTo(0);
  logSkillsStep("FIRST_SCORED");

  // Grab second Pin + Cup.
  chassis.moveToPoint(-53, -4, {.voltMin = 10, .exitRange = 1, .timeout = 900}).waitUntilDone();
  chassis
      .moveToPoint(-31.6, -21.25, {.forwards = false, .voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout = 1800})
      .waitUntilDone();
  chassis.moveDistance(3.25, {.forwards = false, .voltMax = 40, .voltMin = 2.5, .exitRange = 0.25}).waitUntilDone();
  pros::delay(200);
  // scoringMech.toggleClaw();
  pros::delay(300);
  logSkillsStep("SECOND_GRABBED");

  // Score second Pin + Cup.
  // scoringMech.moveCascadeTo(1450);
  chassis.turnToPoint(-40.5, -23, {.forwards = false, .voltMin = 10, .exitRange = 3, .timeout = 900}).waitUntilDone();
  chassis.moveToPoint(-40.5, -23, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 1250}).waitUntilDone();
  // scoringMech.moveCascadeTo(1000);
  pros::delay(500);
  // scoringMech.toggleClaw();
  logSkillsStep("SECOND_SCORED");

  // Grab third Pin + Cup.
  chassis.turnToHeading(95, {.voltMin = 10, .exitRange = 3, .timeout = 500}).waitUntilDone();
  chassis.moveDistance(7.5, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  pros::delay(150);
  // scoringMech.moveCascadeTo(0);
  chassis.waitUntilDone();
  chassis.turnToPoint(0, 0, {.voltMin = 10, .exitRange = 3, .timeout = 600}).waitUntilDone();
  chassis.moveToPoint(-43, -40, {.forwards = false, .voltMax = 60, .voltMin = 2.5, .exitRange = 0.5, .timeout = 1400})
      .waitUntilDone();
  chassis.moveDistance(2.75, {.forwards = false, .voltMax = 40, .voltMin = 2.5, .exitRange = 0.25}).waitUntilDone();
  pros::delay(200);
  // scoringMech.toggleClaw();
  pros::delay(250);
  logSkillsStep("THIRD_GRABBED");

  // Score third Pin + Cup. This leaves four Pins on the red Alliance Goal.
  // scoringMech.moveCascadeTo(2100);
  chassis.turnToPoint(-46, -32.75, {.forwards = false, .voltMin = 10, .exitRange = 3, .timeout = 1100}).waitUntilDone();
  chassis.moveToPoint(-46, -32.75, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 1000})
      .waitUntilDone();
  // scoringMech.moveCascadeTo(1700);
  pros::delay(500);
  // scoringMech.toggleClaw();
  logSkillsStep("FOUR_PINS_SCORED");

  // Clear the Goal and lower the cascade while driving toward the right red Match Loader.
  chassis.moveDistance(7, {.voltMin = 10, .timeout = 1000});
  // scoringMech.moveCascadeTo(0);
  chassis.waitUntilDone();
  chassis.moveToPoint(-54, -58.75, {.voltMin = 10, .exitRange = 1, .timeout = 1400}).waitUntilDone();

  // Put the rear claw square to the Loader, then back in slowly to collect one nested Pin + Cup.
  chassis.turnToHeading(90, {.voltMin = 10, .exitRange = 1, .timeout = 700}).waitUntilDone();
  chassis.moveToPoint(-64.5, -59.5, {.forwards = false, .voltMax = 40, .voltMin = 5, .exitRange = 0.25, .timeout = 900})
      .waitUntilDone();
  pros::delay(200);
  // scoringMech.toggleClaw();
  chassis.moveDistance(1, {.voltMin = 10, .timeout = 200}).waitUntilDone();
  pros::delay(200);
  logSkillsStep("MATCHLOAD_GRABBED");

  // Return to the proven south-side scoring position and add the fifth Pin.
  // scoringMech.moveCascadeTo(2750);
  pros::delay(100);
  chassis.moveToPoint(-54, -58.75, {.voltMin = 10, .exitRange = 1, .timeout = 900}).waitUntilDone();
  chassis.turnToPoint(-48, -31.75, {.forwards = false, .voltMin = 10, .exitRange = 3, .timeout = 900}).waitUntilDone();
  chassis.moveToPoint(-49, -31.75, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 1400})
      .waitUntilDone();
  // scoringMech.moveCascadeTo(2350);
  pros::delay(500);
  // scoringMech.toggleClaw();
  logSkillsStep("FIFTH_SCORED");

  // Clear the five-Pin Goal before turning toward the next Pin.
  chassis.moveDistance(8, {.voltMin = 10, .timeout = 1000});
  // scoringMech.moveCascadeTo(0);
  chassis.waitUntilDone();

  // Take the short path around the east side of the Goal.
  chassis.turnToPoint(-36, -36, {.forwards = false, .voltMin = 10, .exitRange = 2, .timeout = 700}).waitUntilDone();
  chassis.moveToPoint(-36, -36, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1, .timeout = 900})
      .waitUntilDone();
  // scoringMech.moveCascadeTo(230);

  // park
  chassis.turnToPoint(-10, -10, {.forwards = false, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(-10, -10, {.forwards = false, .voltMax = 80, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  /*
  // Align the rear claw with the Pin at (-24, 0), then approach on one straight line.
  chassis.turnToPoint(-24, 0, {.forwards = false, .voltMin = 10, .exitRange = 2, .timeout = 700}).waitUntilDone();
  chassis.moveToPoint(-30, -15, {.forwards = false, .voltMax = 70, .voltMin = 5, .exitRange = 1, .timeout = 900})
      .waitUntilDone();
  chassis
      .moveToPoint(-26.8, -8.25, {.forwards = false, .voltMax = 40, .voltMin = 2.5, .exitRange = 0.5, .timeout = 700})
      .waitUntilDone();
  // scoringMech.setClaw(false);
  pros::delay(300);
  // scoringMech.moveCascadeTo(850);
  pros::delay(500);

  // Temporary position-evaluation pause before the raised claw closes on the Pin.
  logSkillsStep("PIN_ONLY_GRABBED");

  chassis.moveDistance(8, {.voltMax = 40, .voltMin = 10, .timeout = 400});
  chassis.moveToPoint(-44, 18, {.forwards = false, .voltMax = 50, .voltMin = 2.5, .exitRange = 0.5, .timeout = 2700})
      .waitUntilDone();
  // scoringMech.moveCascadeTo(400);
  pros::delay(400);
  // scoringMech.toggleClaw();
  logSkillsStep("PIN_ONLY_SCORED");*/
}
