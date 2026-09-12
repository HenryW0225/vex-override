#include "barc/calibrationDriveCommon.hpp"

#if CALIBRATION_BUILD

#include "pros/error.h"
#include <cmath>

namespace barc::calibration_drive_common {

MotorArray makeMotors(pros::MotorGroup &leftDrive, pros::MotorGroup &rightDrive) {
  return {pros::Motor(leftDrive.get_port(0)), pros::Motor(leftDrive.get_port(1)),
          pros::Motor(leftDrive.get_port(2)), pros::Motor(rightDrive.get_port(0)),
          pros::Motor(rightDrive.get_port(1)), pros::Motor(rightDrive.get_port(2))};
}

MotorSample readMotor(MotorArray &motors, int index) {
  pros::Motor &motor = motors[index];
  MotorSample sample{};
  sample.port = std::abs(int(motor.get_port()));
  if (!motor.is_installed())
    return sample;

  const double signedRpm = motor.get_actual_velocity();
  const int current = motor.get_current_draw();
  const int voltage = motor.get_voltage();
  const double power = motor.get_power();
  const double torque = motor.get_torque();
  const double efficiency = motor.get_efficiency();
  const double temperature = motor.get_temperature();
  const std::uint32_t faults = motor.get_faults();
  if (!std::isfinite(signedRpm) || current == PROS_ERR || voltage == PROS_ERR ||
      !std::isfinite(power) || !std::isfinite(torque) ||
      !std::isfinite(efficiency) || !std::isfinite(temperature) ||
      faults == static_cast<std::uint32_t>(PROS_ERR))
    return sample;

  sample.installed = true;
  sample.signedRpm = signedRpm;
  sample.rpm = std::fabs(signedRpm);
  sample.normalizedSpeed = sample.rpm / expectedRpm(index) * 100.0;
  sample.wheelRpm = sample.rpm * (isSmallMotor(index) ? 2.25 : 0.75);
  sample.current = current;
  sample.voltage = voltage;
  sample.electricalInput = std::fabs(double(voltage) * current) / 1000000.0;
  sample.power = std::fabs(power);
  sample.torque = std::fabs(torque);
  sample.wheelTorque = sample.torque * (isSmallMotor(index) ? 4.0 / 9.0 : 4.0 / 3.0);
  sample.efficiency = efficiency;
  sample.temperature = temperature;
  sample.faults = faults;
  return sample;
}

void stopMotors(MotorArray &motors) {
  for (pros::Motor &motor : motors)
    motor.brake();
}

const char *motorName(int index) {
  static constexpr const char *names[] = {"L1", "L2", "L3", "R1", "R2", "R3"};
  return names[index];
}

const char *motorTypeName(int index) {
  return isSmallMotor(index) ? "5.5W" : "11W";
}

const char *faultName(std::uint32_t faults) {
  if (faults == pros::E_MOTOR_FAULT_NO_FAULTS)
    return "NONE";
  if (faults & pros::E_MOTOR_FAULT_MOTOR_OVER_TEMP)
    return "HOT";
  if ((faults & pros::E_MOTOR_FAULT_OVER_CURRENT) &&
      (faults & pros::E_MOTOR_FAULT_DRIVER_FAULT))
    return "CURRENT+DRIVER";
  if (faults & pros::E_MOTOR_FAULT_OVER_CURRENT)
    return "CURRENT";
  if (faults & pros::E_MOTOR_FAULT_DRV_OVER_CURRENT)
    return "DRV_CURRENT";
  if (faults & pros::E_MOTOR_FAULT_DRIVER_FAULT)
    return "DRIVER";
  return "UNKNOWN";
}

bool isSmallMotor(int index) {
  return index == 2 || index == 5;
}

int expectedRpm(int index) {
  return isSmallMotor(index) ? 200 : 600;
}

int gearsetRpm(pros::MotorGears gearset) {
  if (gearset == pros::MotorGears::red)
    return 100;
  if (gearset == pros::MotorGears::green)
    return 200;
  if (gearset == pros::MotorGears::blue)
    return 600;
  return 0;
}

int peerIndex(int index) {
  static constexpr int peers[] = {1, 0, 5, 4, 3, 2};
  return peers[index];
}

int sideIndex(int index) {
  return index < motorsPerSide ? 0 : 1;
}

double differencePercent(double first, double second) {
  const double average = (std::fabs(first) + std::fabs(second)) / 2.0;
  return average > 0.001 ? std::fabs(first - second) / average * 100.0 : 0.0;
}

} // namespace barc::calibration_drive_common

#endif
