#include "autons.h"
#include "barc/calibrationDriveTest.hpp"
#include "barc/log.hpp"
#include "config.hpp"

void auton::motorTest() {
  // Reproduce how Speedway's CalibrationMode ran the drivebase health test:
  // the per-sample DRIVE_TEST_DATA rows are logged at TELEMETRY, so raise the
  // level to make them show, set the drive to coast, and print the CSV header
  // those rows line up with. run() itself is unchanged from Speedway.
  barc::currentLevel = barc::TELEMETRY;

  chassis.setMovementsEnabled(false);
  chassis.move(0);
  leftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  rightMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);

  barc::logMessage(barc::TELEMETRY,
                   "DRIVE_TEST_HEADER,time_ms,phase,group,direction,command_mV,expected_11W_rpm,expected_5W_rpm,"
                   "phase_ms,motor,port,installed,rpm,normalized_speed_pct,wheel_rpm,current_mA,voltage_mV,"
                   "electrical_input_W,power_W,torque_Nm,wheel_torque_Nm,efficiency_pct,temperature_C,faults\n");

  barc::calibration_drive_test::run(controller, leftMotors, rightMotors);
}
