#include "autons.h"
#include "barc/pose.hpp"
#include "barc/test.hpp"
#include "config.hpp"

void auton::driveTest() {
  if (distanceReset.resetTask != nullptr) {
    distanceReset.resetTask->remove();
    distanceReset.resetTask = nullptr;
  }

  pros::delay(500);

  // pick one — the heading set inside turnToHeading selects which angular band is tested
  // barc::test::turnToHeading(chassis, chassis.getOdometry());
  // barc::test::driveForward(chassis, chassis.getOdometry(), 24, 2, true);
  // barc::test::driveSquare(chassis, chassis.getOdometry(), 24);

  chassis.getOdometry().setPose({0, 0, 0}, false);
  pros::delay(500);
  chassis.moveToPoint(0, 48, {.voltMin = 15}).waitUntilDone();
  chassis.move(0);
  pros::delay(1000);
  chassis.turnToHeading(180).waitUntilDone();
  chassis.stop();
}
