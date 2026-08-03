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
      .moveDistance(23.75,
                    {
                        .voltMax = 127,
                        .voltMin = 0,
                        .exitRange = 0.01,
                        .angularCorrection = false,
                        .timeout = 5000,
                        .lateralPID = &lateralPID_2ft.pid,
                    })
      .waitUntilDone();

  chassis.stop();

  const barc::Pose finalPose = chassis.getOdometry().getPose();
  controller.print(0, 0, "T:24 Y:%.1f   ", finalPose.y);
  pros::delay(50);
  controller.print(1, 0, "Error:%.2f    ", 24.0 - finalPose.y);
  pros::delay(50);
  controller.print(2, 0, "Theta:%.2f    ", finalPose.theta);
}
