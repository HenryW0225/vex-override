#include "autons.h"
#include "barc/scorer.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::skills() {
  chassis.getOdometry().setPose({0, 0, 0}, false);
  chassis.moveToPoint(0, 24, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
}