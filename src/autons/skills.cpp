#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logSkillsStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::INFO,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::skills() {
  // setting initial value
  chassis.getOdometry().setPose({-54.375f + chassis.getOdometry().getPose().y,
                                 -6.375f - chassis.getOdometry().getPose().x,
                                 90.0f + chassis.getOdometry().getPose().theta},
                                false);
  logSkillsStep("START");

  // flip toggle twice
  scoringMech.moveActiveToggleRotations(1.8);
  if (scoringMech.waitUntilToggleDone(1000)) {
    logSkillsStep("TOGGLE_FLIPPED");
  } else {
    logSkillsStep("TOGGLE_TIMEOUT");
  }

  // score preload
  scoringMech.moveCascadeTo(160);
  chassis.moveDistance(5, {.forwards = false, .voltMin = 10, .timeout = 600}).waitUntilDone();
  chassis.moveToPose(-48, -18, 0, {.forwards = false, .voltMax = 90, .lead = 0.135, .timeout = 1200}).waitUntilDone();
  scoringMech.moveCascadeTo(90);
  pros::delay(300);
  scoringMech.moveClaw(-12000);
  pros::delay(150);
  logSkillsStep("PRELOAD_SCORED");

  // // grab first pin + cup
  // chassis.moveDistance(6, {.voltMax = 70, .voltMin = 5, .timeout = 500}).waitUntilDone();
  // scoringMech.moveCascadeTo(15);
  // chassis.turnToPoint(-24, -24, {.forwards = false, .voltMax = 90, .voltMin = 5, .exitRange = 1}).waitUntilDone();
  // scoringMech.moveClaw(-12000);
  // chassis
  //     .moveToPoint(-31.5, -19.75, {.forwards = false, .voltMax = 80, .voltMin = 2.5, .exitRange = 0.5, .timeout =
  //     1000}) .waitUntilDone();
  // scoringMech.moveClaw(12000);
  // chassis.moveDistance(3, {.forwards = false, .voltMax = 40, .voltMin = 2.5, .exitRange = 0.25}).waitUntilDone();
  // pros::delay(100);
  // logSkillsStep("FIRST_GRABBED");

  // // Score first pin + cup
  // scoringMech.moveCascadeTo(300);
  // chassis.turnToPoint(-47.5, -24, {.forwards = false, .timeout = 600}).waitUntilDone();
  // chassis.moveToPoint(-39.75, -23, {.forwards = false, .timeout = 800}).waitUntilDone();
  // scoringMech.moveCascadeTo(200);
  // pros::delay(200);
  // scoringMech.moveClaw(-12000);
  // pros::delay(100);
  // logSkillsStep("FIRST_SCORED");

  // // Grab second pin + cup
  // scoringMech.moveCascadeTo(10);
  // chassis.moveDistance(6, {.voltMin = 5, .timeout = 500}).waitUntilDone();
  // chassis.turnToPoint(-48, -48, {.forwards = false, .timeout = 500}).waitUntilDone();
  // scoringMech.moveClaw(-12000);
  // chassis.moveToPoint(-44, -41.15, {.forwards = false, .voltMax = 75, .timeout = 850}).waitUntilDone();
  // scoringMech.moveClaw(12000);
  // chassis.moveDistance(2, {.forwards = false, .voltMin = 5, .timeout = 200}).waitUntilDone();
  // pros::delay(100);
  // logSkillsStep("SECOND_GRABBED");

  // // Score second pin + cup
  // scoringMech.moveCascadeTo(550);
  // chassis.turnToPoint(-47.5, -24, {.forwards = false, .voltMax = 70, .timeout = 750}).waitUntilDone();
  // chassis.moveToPoint(-47, -31.25, {.forwards = false, .timeout = 600}).waitUntilDone();
  // scoringMech.moveCascadeTo(400);
  // pros::delay(200);
  // scoringMech.moveClaw(-12000);
  // pros::delay(100);
  // logSkillsStep("SECOND_SCORED");

  // scoringMech.moveCascadeTo(10);
  // chassis.moveToPoint(-48, -59, {.forwards = true, .timeout = 1000}).waitUntilDone();
  // scoringMech.moveClaw(0);
  // chassis.turnToPoint(-60, -59, {.forwards = false, .voltMax = 70, .timeout = 1000}).waitUntilDone();

  // scoringMech.moveClaw(12000);
  // chassis.moveToPoint(-59.5, -59, {.forwards = false, .timeout = 1250}).waitUntilDone();
  // pros::delay(150);
  // logSkillsStep("FIRST_MATCHLOAD_GRABBED");

  // scoringMech.moveCascadeTo(800);
  // chassis.moveDistance(11.5, {.voltMax = 80, .voltMin = 5, .timeout = 1000}).waitUntilDone();
  // chassis.turnToPoint(-47.5, -24, {.forwards = false, .voltMax = 70, .timeout = 1000}).waitUntilDone();
  // chassis.moveToPoint(-47.6, -30.5, {.forwards = false, .voltMax = 70, .timeout = 1400}).waitUntilDone();
  // scoringMech.moveCascadeTo(600);
  // pros::delay(200);
  // scoringMech.moveClaw(-12000);
  // pros::delay(150);

  // logSkillsStep("FIRST_MATCHLOAD_SCORED");

  // scoringMech.moveCascadeTo(15);
  // chassis.moveToPoint(-48, -59, {.forwards = true, .voltMax = 70, .timeout = 1000}).waitUntilDone();
  // scoringMech.moveClaw(0);
  // chassis.turnToPoint(-60, -59, {.forwards = false, .voltMax = 70, .timeout = 1000}).waitUntilDone();

  // scoringMech.moveClaw(12000);
  // chassis.moveToPoint(-59.5, -59, {.forwards = false, .timeout = 1100}).waitUntilDone();
  // pros::delay(175);
  // logSkillsStep("SECOND_MATCHLOAD_GRABBED");

  // scoringMech.moveCascadeTo(1050);
  // chassis.moveDistance(11.5, {.voltMax = 80, .voltMin = 5, .timeout = 1000}).waitUntilDone();
  // chassis.turnToPoint(-47.5, -24, {.forwards = false, .voltMax = 60, .timeout = 1000}).waitUntilDone();
  // chassis.moveToPoint(-47.5, -30.5, {.forwards = false, .voltMax = 60, .timeout = 1400}).waitUntilDone();
  // scoringMech.moveCascadeTo(900);
  // pros::delay(200);
  // scoringMech.moveClaw(-12000);
  // pros::delay(150);

  // logSkillsStep("SECOND_MATCHLOAD_SCORED");

  // // grab third pin + cup off the wall
  // scoringMech.moveCascadeTo(10);
  // chassis.moveDistance(4.5, {.timeout = 600}).waitUntilDone();
  // scoringMech.moveClaw(0);
  // chassis.turnToPoint(-58.25, -29.25, {.forwards = false, .voltMax = 90, .timeout = 1000}).waitUntilDone();
  // scoringMech.moveClaw(12000);
  // chassis.moveToPoint(-58.25, -29.25, {.forwards = false, .voltMax = 70, .timeout = 1000}).waitUntilDone();
  // chassis.swingToHeading(105, {.voltMin = 20, .lockedSide = barc::DriveSide::RIGHT, .timeout = 350}).waitUntilDone();
  // pros::delay(150);
  // logSkillsStep("THIRD_GRABBED");

  // // // score third pin + cup
  // scoringMech.moveCascadeTo(1275);
  // chassis.moveToPoint(-47, -38, {.voltMin = 5, .timeout = 750}).waitUntilDone();

  // chassis.turnToPoint(-47, -24, {.forwards = false, .timeout = 500}).waitUntilDone();
  // chassis.moveToPoint(-47, -30.9, {.forwards = false, .timeout = 900}).waitUntilDone();
  // scoringMech.moveCascadeTo(1050);
  // pros::delay(200);
  // scoringMech.moveClaw(-12000);
  // pros::delay(100);
  // logSkillsStep("THIRD_SCORED");

  // scoringMech.moveCascadeTo(0);
  // chassis.moveToPoint(-48, -58.5, {.forwards = true, .voltMax = 70, .timeout = 1000}).waitUntilDone();
  // scoringMech.moveClaw(0);
  // chassis.turnToPoint(-60, -59, {.forwards = false, .voltMax = 70, .timeout = 1000}).waitUntilDone();
  // scoringMech.moveClaw(12000);
  // chassis.moveToPoint(-59.5, -59, {.forwards = false, .timeout = 1100}).waitUntilDone();
  // pros::delay(200);
  // logSkillsStep("THIRD_MATCHLOAD_GRABBED"); // pin only

  // scoringMech.moveCascadeTo(80);
  // chassis.moveDistance(12, {.voltMax = 80, .voltMin = 5, .timeout = 1000}).waitUntilDone();
  // scoringMech.moveCascadeTo(160);
  // chassis.turnToPoint(-24, -47.5, {.forwards = false, .voltMax = 70, .timeout = 1000}).waitUntilDone();
  // chassis.moveToPoint(-29.75, -50.5, {.forwards = false, .voltMax = 70, .timeout = 1400}).waitUntilDone();
  // scoringMech.moveClaw(0);
  // scoringMech.moveCascadeTo(15);
  // pros::delay(250);
  // scoringMech.moveClaw(-12000);
  // pros::delay(200);

  // logSkillsStep("THIRD_MATCHLOAD_SCORED"); // pin only

  // // /*
  // //   // grab first pin + cup
  // //   scoringMech.moveCascadeTo(15);
  // //   chassis.moveToPoint(-44, -60, {.forwards = true, .timeout = 1000}).waitUntilDone();
  // //   scoringMech.moveClaw(0);
  // //   chassis.turnToPoint(-24, -72, {.forwards = false, .timeout = 750}).waitUntilDone();
  // //   scoringMech.moveClaw(12000);
  // //   pros::delay(50);
  // //   chassis.moveToPoint(-29.4, -58.75, {.forwards = false, .voltMax = 70, .timeout = 750}).waitUntilDone();
  // //   chassis.moveDistance(2, {.forwards = false, .voltMax = 50, .voltMin = 5, .timeout = 350}).waitUntilDone();
  // //   pros::delay(150);
  // //   logSkillsStep("ASPIRATIONAL_GRABBED");

  // //   // score first pin + cup
  // //   scoringMech.moveCascadeTo(300);
  // //   chassis.moveToPoint(-38.5, -47, {.voltMin = 5, .timeout = 750}).waitUntilDone();

  // //   chassis.turnToPoint(-24, -47, {.forwards = false, .timeout = 500}).waitUntilDone();
  // //   chassis.moveToPoint(-30.9, -47, {.forwards = false, .timeout = 900}).waitUntilDone();
  // //   scoringMech.moveCascadeTo(200);
  // //   pros::delay(200);
  // //   scoringMech.moveClaw(-12000);
  // //   pros::delay(150);
  // //   logSkillsStep("ASPIRATIONAL_SCORED");
  // // */

  // // chassis.moveToPoint(-45, -58, {.forwards = true, .timeout = 1000}).waitUntilDone();
  // // scoringMech.moveCascadeTo(15);
  // // scoringMech.moveClaw(0);
  // // chassis
  // //     .turnToPoint(-70, -58,
  // //                  {.forwards = false,
  // //                   .voltMax = 70,
  // //                   .direction = barc::AngularDirection::CCW_COUNTERCLOCKWISE,
  // //                   .timeout = 1000})
  // //     .waitUntilDone();

  // // scoringMech.moveClaw(12000);
  // // chassis.moveToPoint(-61.5, -58, {.forwards = false, .timeout = 1250}).waitUntilDone();
  // // pros::delay(200);
  // // logSkillsStep("FORTH_MATCHLOAD_GRABBED");

  // // scoringMech.moveCascadeTo(300);
  // // chassis.moveDistance(12, {.voltMax = 80, .voltMin = 5, .timeout = 1000}).waitUntilDone();
  // // chassis.turnToPoint(-24, -46.5, {.forwards = false, .voltMax = 70, .timeout = 1000}).waitUntilDone();
  // // chassis.moveToPoint(-32, -50, {.forwards = false, .voltMax = 60, .timeout = 1250}).waitUntilDone();
  // // scoringMech.moveCascadeTo(150);
  // // pros::delay(250);
  // // scoringMech.moveClaw(-12000);
  // // pros::delay(100);

  // // logSkillsStep("FORTH_MATCHLOAD_SCORED");

  // // scoringMech.moveCascadeTo(15);
  // // chassis.moveToPoint(-45, -58, {.forwards = true, .timeout = 1000}).waitUntilDone();
  // // scoringMech.moveClaw(0);
  // // chassis
  // //     .turnToPoint(-70, -58,
  // //                  {.forwards = false,
  // //                   .voltMax = 70,
  // //                   .direction = barc::AngularDirection::CCW_COUNTERCLOCKWISE,
  // //                   .timeout = 1000})
  // //     .waitUntilDone();

  // // scoringMech.moveClaw(12000);
  // // chassis.moveToPoint(-61.5, -58, {.forwards = false, .timeout = 1250}).waitUntilDone();
  // // pros::delay(200);
  // // logSkillsStep("FIFTH_MATCHLOAD_GRABBED");

  // // scoringMech.moveCascadeTo(550);
  // // chassis.moveDistance(12, {.voltMax = 80, .voltMin = 5, .timeout = 1000}).waitUntilDone();
  // // chassis.turnToPoint(-24, -46.5, {.forwards = false, .voltMax = 70, .timeout = 1000}).waitUntilDone();
  // // chassis.moveToPoint(-32, -50, {.forwards = false, .voltMax = 60, .timeout = 1400}).waitUntilDone();
  // // scoringMech.moveCascadeTo(350);
  // // pros::delay(250);
  // // scoringMech.moveClaw(-12000);
  // // pros::delay(100);

  // // logSkillsStep("FIFTH_MATCHLOAD_SCORED");

  // // scoringMech.moveCascadeTo(15);
  // // chassis.moveToPoint(-45, -58, {.forwards = true, .timeout = 1000}).waitUntilDone();
  // // scoringMech.moveClaw(0);
  // // chassis
  // //     .turnToPoint(-70, -58,
  // //                  {.forwards = false,
  // //                   .voltMax = 70,
  // //                   .direction = barc::AngularDirection::CCW_COUNTERCLOCKWISE,
  // //                   .timeout = 1000})
  // //     .waitUntilDone();

  // // scoringMech.moveClaw(12000);
  // // chassis.moveToPoint(-61.5, -58, {.forwards = false, .timeout = 1250}).waitUntilDone();
  // // pros::delay(200);
  // // logSkillsStep("SIXTH_MATCHLOAD_GRABBED");

  // // scoringMech.moveCascadeTo(850);
  // // chassis.moveDistance(12, {.voltMax = 80, .voltMin = 5, .timeout = 1000}).waitUntilDone();
  // // chassis.turnToPoint(-24, -46.5, {.forwards = false, .voltMax = 70, .timeout = 1000}).waitUntilDone();
  // // chassis.moveToPoint(-32, -50, {.forwards = false, .voltMax = 60, .timeout = 1400}).waitUntilDone();
  // // scoringMech.moveCascadeTo(600);
  // // pros::delay(250);
  // // scoringMech.moveClaw(-12000);
  // // pros::delay(100);

  // // logSkillsStep("SIXTH_MATCHLOAD_SCORED");

  // // scoringMech.moveCascadeTo(5);
  // // chassis.moveToPoint(-45, -58, {.forwards = true, .timeout = 1000}).waitUntilDone();
  // // scoringMech.moveClaw(0);
  // // chassis
  // //     .turnToPoint(-70, -58,
  // //                  {.forwards = false,
  // //                   .voltMax = 70,
  // //                   .direction = barc::AngularDirection::CCW_COUNTERCLOCKWISE,
  // //                   .timeout = 1000})
  // //     .waitUntilDone();

  // // scoringMech.moveClaw(12000);
  // // chassis.moveToPoint(-63, -58, {.forwards = false, .timeout = 1350}).waitUntilDone();
  // // pros::delay(200);
  // // logSkillsStep("SEVENTH_MATCHLOAD_GRABBED");

  // // chassis.moveToPoint(-48, -59, {.forwards = true, .timeout = 1000}).waitUntilDone();
  // // scoringMech.moveCascadeTo(50);
  // // scoringMech.moveClaw(0);
  // // chassis.turnToPoint(0, -59, {.forwards = true, .voltMax = 70, .timeout = 1000}).waitUntilDone();
  // // chassis.moveToPoint(-8, -59, {.forwards = true, .timeout = 1100}).waitUntilDone();
  // // chassis.turnToPoint(-8, -72, {.forwards = true, .voltMax = 70, .timeout = 1250}).waitUntilDone();
  // // chassis.moveToPoint(-8, -62.5, {.forwards = true, .voltMax = 80, .timeout = 1200}).waitUntilDone();

  // // scoringMech.moveActiveToggleRotations(2.25);
  // // pros::delay(650); // 550
  // // logSkillsStep("SECOND_TOGGLE_FLIPPED");

  // // scoringMech.moveCascadeTo(350);
  // // chassis.moveToPoint(-8, -24, {.forwards = false, .voltMax = 80, .timeout = 1200}).waitUntilDone();
  // // chassis.turnToPoint(-2.5, -7, {.forwards = false, .timeout = 1000}).waitUntilDone();
  // // chassis.moveToPoint(-2.5, -7, {.forwards = false, .voltMax = 80, .timeout = 800}).waitUntilDone();
  // // scoringMech.moveCascadeTo(250);
  // // pros::delay(200);
  // // scoringMech.moveClaw(-12000);
  // // pros::delay(150);
  // // chassis.moveDistance(6, {.voltMax = 80, .voltMin = 10, .timeout = 500}).waitUntilDone();

  // // logSkillsStep("SCORED AND PARKED");
  // logSkillsStep("DONE");
}
