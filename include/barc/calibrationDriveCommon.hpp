#pragma once

#include "barc/buildConfig.hpp"

#if CALIBRATION_BUILD

#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include <array>
#include <cstdint>

namespace barc::calibration_drive_common {

inline constexpr int motorCount = 6;
inline constexpr int motorsPerSide = 3;

using MotorArray = std::array<pros::Motor, motorCount>;

struct MotorSample {
  int port = 0;
  bool installed = false;
  double signedRpm = 0;
  double rpm = 0;
  double normalizedSpeed = 0;
  double wheelRpm = 0;
  int current = 0;
  int voltage = 0;
  double electricalInput = 0;
  double power = 0;
  double torque = 0;
  double wheelTorque = 0;
  double efficiency = 0;
  double temperature = 0;
  std::uint32_t faults = 0;
};

MotorArray makeMotors(pros::MotorGroup &leftDrive, pros::MotorGroup &rightDrive);
MotorSample readMotor(MotorArray &motors, int index);
void stopMotors(MotorArray &motors);

const char *motorName(int index);
const char *motorTypeName(int index);
const char *faultName(std::uint32_t faults);
bool isSmallMotor(int index);
int expectedRpm(int index);
int gearsetRpm(pros::MotorGears gearset);
int peerIndex(int index);
int sideIndex(int index);
double differencePercent(double first, double second);

} // namespace barc::calibration_drive_common

#endif
