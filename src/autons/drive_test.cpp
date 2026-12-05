#include "autons.h"
#include "barc/test.hpp"
#include "config.hpp"

void auton::driveTest() {
  // chassis.getOdometry().setPose({0, 0, 0}, false);
  barc::test::turnToHeading(chassis, chassis.getOdometry());
}
