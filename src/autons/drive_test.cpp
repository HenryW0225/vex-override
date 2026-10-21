#include "autons.h"
#include "barc/test.hpp"
#include "config.hpp"

void auton::driveTest() { barc::test::turnToHeading(chassis, chassis.getOdometry()); }
