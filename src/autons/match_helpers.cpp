#include "autons.h"
#include "config.hpp"
#include <cmath>

void auton::setMatchStartPosition(float x, float y, float heading) {
  if (color == barc::BLUE) {
    x = -x;
    y = -y;
    heading = std::fmod(heading + 180.0f, 360.0f);
  }

  chassis.getOdometry().setPose({x, y, heading}, false);
}

void auton::finishAuton() {
  // Clearance is mandatory; lowering is best-effort with whatever autonomous time remains.
  chassis.moveDistance(3, {.voltMin = 10, .timeout = 500}).waitUntilDone();

  if (pros::competition::is_autonomous() && !pros::competition::is_disabled()) {
    scoringMech.moveCascadeTo(0);
  }
}
