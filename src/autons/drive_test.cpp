#include "autons.h"
#include "barc/test.hpp"
#include "config.hpp"

void auton::driveTest() {
  chassis.getOdometry().setPose({0, 0, 0}, false);
  chassis.moveToPose(24, 24, 90, {}).waitUntilDone();
}
