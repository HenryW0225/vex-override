#pragma once

#include "barc/buildConfig.hpp"

#if CALIBRATION_BUILD

#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include <cstdint>

namespace barc::calibration_individual_drive_test {

inline constexpr std::uint32_t phaseTimeMs = 5000;
inline constexpr std::uint32_t coastTimeMs = 300;
inline constexpr int commandVoltageMv = 12000;

void run(pros::Controller &controller, pros::MotorGroup &leftDrive,
         pros::MotorGroup &rightDrive);

} // namespace barc::calibration_individual_drive_test

#endif
