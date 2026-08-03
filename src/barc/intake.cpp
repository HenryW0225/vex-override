#include "barc/intake.hpp"

using namespace barc;

Intake::Intake(pros::Motor &motor) : motor(motor) {}

void Intake::initialize() {
  motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  stop();
}

void Intake::forward() { motor.move_velocity(SPEED); }

void Intake::reverse() { motor.move_velocity(-SPEED); }

void Intake::stop() { motor.move_velocity(0); }
