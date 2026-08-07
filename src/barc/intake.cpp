#include "barc/intake.hpp"
#include <algorithm>

using namespace barc;

Intake::Intake(pros::Motor &motor) : motor(motor) {}

void Intake::initialize() {
  motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  stop();
}

void Intake::forward() { motor.move_voltage(12000); }

void Intake::forward(int percent) { motor.move_velocity(SPEED * std::clamp(percent, 0, 100) / 100); }

void Intake::reverse() { motor.move_velocity(-SPEED); }

void Intake::stop() { motor.move_velocity(0); }
