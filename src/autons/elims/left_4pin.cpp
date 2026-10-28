#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logLeft4PinStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::INFO,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::left4Pin() {
  // setting initial value
  chassis.getOdometry().setPose({-54.375f + chassis.getOdometry().getPose().y,
                                 -6.375f - chassis.getOdometry().getPose().x,
                                 90.0f + chassis.getOdometry().getPose().theta},
                                false);
  logLeft4PinStep("START");

  // flip toggle twice
  scoringMech.moveActiveToggle(12000);
  scoringMech.moveCascadeTo(140);
  // scoringMech.toggleRaise();  // claw is a motor now - re-sequence
  chassis.moveDistance(1.5, {.voltMin = 5, .timeout = 300}).waitUntilDone();
  pros::delay(150);
  scoringMech.moveActiveToggle(0);
  logLeft4PinStep("TOGGLE_FLIPPED");

  // score preload
  chassis.moveToPoint(-50.25, -19.5, {.forwards = false, .voltMax = 50, .voltMin = 5, .exitRange = 0.5, .timeout = 950})
      .waitUntilDone();
  scoringMech.moveCascadeTo(0);
  pros::delay(150);
  // scoringMech.toggleClaw();  // claw is a motor now - re-sequence
  pros::delay(150);
  scoringMech.moveCascadeTo(60);
  logLeft4PinStep("PRELOAD_SCORED");

   // grab first pin + cup
  chassis.moveDistance(3, {.voltMax = 70, .voltMin = 5, .timeout = 500}).waitUntilDone();
  chassis.moveToPose(-56, -14, 0, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5, .timeout = 500}).waitUntilDone();
  chassis.moveDistance(4, {.forwards = false, .voltMax = 80, .voltMin = 5, .timeout = 300}).waitUntilDone();
  chassis.turnToPoint(-72, -25.5, {.forwards = false, .voltMax = 40, .voltMin = 5, .exitRange = 0.5, .timeout = 750}).waitUntilDone();
  chassis.moveDistance(2.25, {.forwards = false, .voltMax = 80, .voltMin = 5, .timeout = 350}).waitUntilDone();
  chassis
      .swingToHeading(
          90, {.voltMax = 80, .voltMin = 5, .exitRange = 0.25, .lockedSide = barc::DriveSide::LEFT, .timeout = 650})
      .waitUntilDone();
  // scoringMech.toggleClaw();  // claw is a motor now - re-sequence
  chassis.moveDistance(1, {.voltMax = 60, .voltMin = 5, .timeout = 300});
  pros::delay(150);
  logLeft4PinStep("FIRST_GRABBED");

  // score first pin + cup
  scoringMech.moveCascadeTo(400);
  pros::delay(50);
  chassis.moveToPoint(-54, -8, {.voltMax = 80, .voltMin = 5, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-48, -24, {.forwards = false, .voltMax = 80, .voltMin = 5, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-50.25, -17, {.forwards = false, .voltMin = 5, .exitRange = 1, .timeout = 900}).waitUntilDone();
  scoringMech.moveCascadeTo(225);
  pros::delay(250);
  // scoringMech.toggleClaw();  // claw is a motor now - re-sequence
  pros::delay(100);
  logLeft4PinStep("FIRST_SCORED");
  
  // grab second pin + cup
  chassis.moveDistance(4, {.voltMax = 70, .voltMin = 5, .timeout = 500}).waitUntilDone();
  scoringMech.moveCascadeTo(60);
  chassis.turnToPoint(-24, -24, {.forwards = false, .voltMax = 70, .voltMin = 5, .exitRange = 1}).waitUntilDone();
  pros::delay(50);
  chassis
      .moveToPoint(-31, -20, {.forwards = false, .voltMax = 70, .voltMin = 2.5, .exitRange = 0.5, .timeout = 1800})
      .waitUntilDone();
  chassis.moveDistance(2, {.forwards = false, .voltMax = 40, .voltMin = 2.5, .exitRange = 0.25}).waitUntilDone();
  // scoringMech.toggleClaw();  // claw is a motor now - re-sequence
  pros::delay(100);
  logLeft4PinStep("SECOND_GRABBED");

  // score second pin + cup
  scoringMech.moveCascadeTo(600);
  chassis.turnToPoint(-48, -24, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 3, .timeout = 900}).waitUntilDone();
  chassis.moveToPoint(-40, -22, {.forwards = false, .voltMax = 80, .voltMin = 5, .exitRange = 0.5, .timeout = 1250}).waitUntilDone();
  scoringMech.moveCascadeTo(475);
  pros::delay(250);
  // scoringMech.toggleClaw();  // claw is a motor now - re-sequence
  logLeft4PinStep("SECOND_SCORED");

  // grab third pin + cup
  chassis.turnToHeading(95, {.voltMin = 10, .exitRange = 3, .timeout = 500}).waitUntilDone();
  chassis.moveDistance(7, {.voltMin = 10, .exitRange = 1, .timeout = 400});
  scoringMech.moveCascadeTo(60);
  chassis.waitUntilDone();
  chassis.turnToPoint(0, 0, {.voltMin = 10, .exitRange = 3, .timeout = 600}).waitUntilDone();
  chassis.moveToPoint(-41.25, -39.25, {.forwards = false, .voltMax = 60, .voltMin = 2.5, .exitRange = 0.5, .timeout = 1400})
      .waitUntilDone();
  chassis.moveDistance(3, {.forwards = false, .voltMax = 40, .voltMin = 2.5, .exitRange = 0.25}).waitUntilDone();
  // scoringMech.toggleClaw();  // claw is a motor now - re-sequence
  pros::delay(150);
  logLeft4PinStep("THIRD_GRABBED");

  // score third pin + cup
  scoringMech.moveCascadeTo(800);
  chassis.turnToPoint(-45, -32.5, {.forwards = false, .voltMin = 10, .exitRange = 3, .timeout = 1100}).waitUntilDone();
  chassis.moveToPoint(-45, -32.5, {.forwards = false, .voltMin = 5, .exitRange = 0.5, .timeout = 1000}).waitUntilDone();
  scoringMech.moveCascadeTo(675);
  pros::delay(200);
  // scoringMech.toggleClaw();  // claw is a motor now - re-sequence
  logLeft4PinStep("DONE");
}
