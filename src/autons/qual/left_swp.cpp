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
  pros::delay(150);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeftSWPStep("PRELOAD_SCORED");

  // grab first pin + cup
  scoringMech.moveCascadeTo(10);
  chassis.moveDistance(4.5, {.timeout = 350}).waitUntilDone();
  scoringMech.moveClaw(25);
  chassis.turnToPoint(-59, -18.75, {.forwards = false, .timeout = 550}).waitUntilDone();
  scoringMech.moveClaw(12000);
  chassis.moveToPoint(-59, -18.75, {.forwards = false, .voltMax = 80, .timeout = 600}).waitUntilDone();
  pros::delay(250);
  logLeftSWPStep("FIRST_GRABBED");

  
  // Score first pin + cup
  scoringMech.moveCascadeTo(250);
  
  chassis.moveToPoint(-47, -9.5, {.voltMin = 5, .timeout = 750}).waitUntilDone();
  chassis.turnToPoint(-46.5, 16, {.forwards = false, .timeout = 675}).waitUntilDone();
  scoringMech.moveCascadeTo(450);
  chassis.moveToPoint(-46.5, 16, {.forwards = false, .timeout = 1100}).waitUntilDone();
  scoringMech.moveCascadeTo(300);
  pros::delay(150);
  scoringMech.moveClaw(-12000);
  pros::delay(100);
  logLeftSWPStep("FIRST_SCORED");


  // Grab second pin + cup
  chassis.moveDistance(6, {.voltMin = 5}).waitUntilDone();
  // Grab second pin + cup
  scoringMech.moveCascadeTo(25);
  scoringMech.moveClaw(12000);

  // Cup is at approximately (-28.75, -18.5).
  // Target slightly past it toward the goal.
  chassis.turnToPoint(-24, -24, {.forwards = false, .timeout = 675}).waitUntilDone();
  chassis.moveToPoint(-27.6, -18.25, {.forwards = false, .timeout = 1500}).waitUntilDone();
//   chassis.moveToPose(-28.6, -20.5, 95, { .forwards = false, .voltMax = 65, .voltMin = 10, .lead = 0.1,.timeout = 1700})
//       .waitUntilDone();

  logLeftSWPStep("SECOND_GRABBED");

  /*
  // Immediately begin the second movement.
  // The matching heading minimizes the direction change.
  

  chassis
      .moveToPose(
          -26.5, -43, 95,
          {
              .forwards = false,
              .voltMax = 95,
              .voltMin = 10,
              .lead = 0.1,
              .timeout = 1300
          })
      .waitUntilDone();

  // Score second pin + cup
  scoringMech.moveCascadeTo(260);
  pros::delay(200);
  scoringMech.moveClaw(-12000);
  pros::delay(150);

  logLeftSWPStep("SECOND_SCORED");

  // Grab third pin + cup
  chassis.moveDistance(4.75, {.voltMin = 5}).waitUntilDone();
  scoringMech.moveCascadeTo(25);
  scoringMech.moveClaw(12000);
  chassis.turnToPoint(-43.5, -44.75, {.forwards = false}).waitUntilDone();
  chassis.moveToPoint(-43.5, -44.75, {.forwards = false, .voltMax = 70}).waitUntilDone();
  pros::delay(200);
  logLeftSWPStep("THIRD_GRABBED");

  // Score third pin + cup
  scoringMech.moveCascadeTo(300);
  chassis.turnToPoint(-46.75, -31, {.forwards = false, .voltMax = 70}).waitUntilDone();
  chassis.moveToPoint(-46.75, -31, {.forwards = false}).waitUntilDone();
  scoringMech.moveCascadeTo(175);
  logLeftSWPStep("DONE");
  */
}
