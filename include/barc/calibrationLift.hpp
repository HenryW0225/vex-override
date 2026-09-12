#pragma once

#include "barc/buildConfig.hpp"

#if CALIBRATION_BUILD

#include "pros/misc.hpp"
#include "pros/motors.hpp"
#include <cstdint>

namespace barc {
class ScoringMech;
}

namespace barc::calibration_lift {

inline constexpr int tensionVoltageMv = 1000;
inline constexpr std::uint32_t tensionGraceMs = 100;
inline constexpr std::uint32_t tensionTimeoutMs = 1000;
inline constexpr double tensionMaximumRpm = 10;
inline constexpr int tensionMinimumCurrentMa = 250;
inline constexpr int tensionConfirmCycles = 5;

bool tensionMotor(pros::Motor &motor, int &resistanceCycles, bool checkResistance);
void runCycle(pros::Controller &controller, ScoringMech &scoringMech,
              pros::Motor &cascadeLeft, pros::Motor &cascadeRight, int &cycleNumber);

} // namespace barc::calibration_lift

#endif
