#include "barc/scoringMech.hpp"

using namespace barc;

// Cascade
Cascade::Cascade(pros::Motor &motor, pros::Rotation &rotation) : motor(motor), rotation(rotation) {}

void Cascade::move(int voltage) { motor.move(voltage); }

void Cascade::setBrakeMode(pros::motor_brake_mode_e brakeMode) { motor.set_brake_mode(brakeMode); }

void Cascade::moveToPosition(int stage) {}

// FourBar
FourBar::FourBar(pros::Motor &motor) : motor(motor) {}

void FourBar::move(int voltage) { motor.move(voltage); }

void FourBar::setBrakeMode(pros::motor_brake_mode_e brakeMode) { motor.set_brake_mode(brakeMode); }

// Intake

Intake::Intake(pros::Motor &motor) : motor(motor) {}

void Intake::move(int voltage) { motor.move(voltage); }

void Intake::setBrakeMode(pros::motor_brake_mode_e brakeMode) { motor.set_brake_mode(brakeMode); }
