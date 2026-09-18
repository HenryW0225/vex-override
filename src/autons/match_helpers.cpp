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
