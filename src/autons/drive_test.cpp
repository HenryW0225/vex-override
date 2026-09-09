#include "autons.h"
#include "barc/test.hpp"
#include "config.hpp"

void auton::driveTest() {
  if (distanceReset.resetTask != nullptr) {
    distanceReset.resetTask->remove();
    distanceReset.resetTask = nullptr;
  }

  pros::delay(500);

  // pick one — the heading set inside turnToHeading selects which angular band is tested
  barc::test::turnToHeading(chassis, chassis.getOdometry());
  // barc::test::driveForward(chassis, chassis.getOdometry(), 47, 3, false);
  // barc::test::driveSquare(chassis, chassis.getOdometry(), 24);

  chassis.stop();
}
