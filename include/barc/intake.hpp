#pragma once

#include "pros/motors.hpp"

namespace barc {

class Intake {
public:
  Intake(pros::Motor &motor) : motor(motor) {};

  void move(int voltage) { motor.move_voltage(voltage); }
  void setBrakeMode(pros::motor_brake_mode_e_t mode) { motor.set_brake_mode(mode); }

private:
  pros::Motor &motor;
};

} // namespace barc
