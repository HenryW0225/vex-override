#pragma once

#include "pros/imu.hpp"

namespace barc {
class Inertial : public pros::IMU {
public:
  Inertial(const std::uint8_t port, const double gyroScale);
  double get_scaled_rotation();

private:
  double gyroScale; // number of degrees the robot thinks its spinning when it spins 360 degrees
};
} // namespace barc