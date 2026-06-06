#include "barc/imu.hpp"

using namespace barc;

Inertial::Inertial(const std::uint8_t port, const double gyroScale) : pros::IMU(port), gyroScale(gyroScale){};

double Inertial::get_scaled_rotation() { return pros::IMU::get_rotation() * (360.0 / gyroScale); }