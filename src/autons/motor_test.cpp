#include "autons.h"
#include "barc/calibrationDriveTest.hpp"
#include "config.hpp"

void auton::motorTest() {
  chassis.setMovementsEnabled(false);
  leftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  rightMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  barc::calibration_drive_test::run(controller, leftMotors, rightMotors);
}
