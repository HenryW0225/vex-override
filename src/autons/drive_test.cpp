#include "autons.h"
#include "config.hpp"

void auton::driveTest() {
  
  if (distanceReset.resetTask != nullptr) {
    distanceReset.resetTask->remove();
    distanceReset.resetTask = nullptr;
  }
  chassis.getOdometry().setPose({0, 0, 0}, false);

  pros::delay(500);

  chassis
      .moveDistance(47,
                    {
                        .voltMax = 127,
                        .voltMin = 0,
                        .exitRange = 0.01,
                        .angularCorrection = false,
                        .timeout = 5000,
                        .lateralPID = &lateralPID_4ft.pid,
                    })
      .waitUntilDone();

  chassis.stop();

  const barc::Pose finalPose = chassis.getOdometry().getPose();
  controller.print(0, 0, "T:47 Y:%.1f   ", finalPose.y);
  pros::delay(50);
  controller.print(1, 0, "Error:%.2f    ", 47.0 - finalPose.y);
  pros::delay(50);
  controller.print(2, 0, "Theta:%.2f    ", finalPose.theta);
  /*

  // Save the pod reading at the beginning of the test.
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  const float startingDistance = verticalWheel.getDistanceTraveled();

  while (pros::competition::is_autonomous()) {
    const float currentDistance =
        verticalWheel.getDistanceTraveled() - startingDistance;

    controller.print(
        0,
        0,
        "Pod:%.2f in   ",
        currentDistance
    );

    pros::delay(100);
  }
  */
}
