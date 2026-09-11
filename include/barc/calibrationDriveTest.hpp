#pragma once

#include "barc/buildConfig.hpp"

#if CALIBRATION_BUILD

#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include <cstdint>

namespace barc::calibration_drive_test {

inline constexpr std::uint32_t smallMotorPhaseTimeMs = 10000;
inline constexpr std::uint32_t smallMotorCoastTimeMs = 1000;
inline constexpr std::uint32_t largeMotorPhaseTimeMs = 15000;
inline constexpr std::uint32_t largeMotorCoastTimeMs = 3000;
inline constexpr int commandVoltageMv = 12000;

void run(pros::Controller &controller, pros::MotorGroup &leftDrive, pros::MotorGroup &rightDrive);

} // namespace barc::calibration_drive_test

#endif
